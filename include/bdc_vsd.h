/* BDC_VSD_28mm host library.
 *
 * Lets a customer's own embedded hardware drive a BDC_VSD motor drive over
 * RS-485: set speed, run and stop, read telemetry, change any register, and
 * characterise and tune a new motor, all from their MCU.
 *
 * Design:
 *   - portable C99, no dependency beyond <stdint.h> and <stddef.h>
 *   - no floating point, no dynamic memory, no printf
 *   - the caller supplies the transport (three small callbacks), so the library
 *     works over any UART, RS-485 transceiver or bus bridge
 *   - blocking calls with a caller-set timeout; the transport's read callback
 *     is non-blocking, which suits both bare-metal and RTOS use
 *
 * Blocking behaviour: every call polls the transport's read callback and the
 * millisecond clock until a complete reply arrives or the timeout expires. If
 * the caller cannot block, the same calls can be made from a cooperative task
 * with a delay in the loop - each call still bounds itself.
 */
#ifndef BDC_VSD_H
#define BDC_VSD_H

#include <stdint.h>
#include <stddef.h>

#include "bdc_regs.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------- version */

#define BDC_VSD_VERSION_MAJOR 0
#define BDC_VSD_VERSION_MINOR 1
#define BDC_VSD_VERSION_PATCH 0
#define BDC_VSD_VERSION_STR   "0.1.0"

/* Earliest drive firmware this library is verified against. Older firmware
 * lacks INTEG_LIMIT_PM, START_GRACE_MS and DUTY_SLEW_DOWN_PM, so the profile
 * calls report an exception on those registers. */
#define BDC_VSD_FW_MIN 0x0016u

/* The library version as a string, for logs and support. */
const char *bdc_vsd_version(void);

/* Non-zero if the library supports the given firmware version.
 *
 *     uint16_t v;
 *     if (bdc_read_version(&drive, &v) == BDC_OK && !bdc_fw_supported(v)) {
 *         printf("update the drive firmware\n");
 *     }
 */
int bdc_fw_supported(uint16_t firmware_version);

/* Largest reply we can receive: addr + fn + count + 125*2 data + CRC. */
#ifndef BDC_FRAME_MAX
#define BDC_FRAME_MAX 256u
#endif

/* Compile out the tuning helpers to save code space. */
#ifndef BDC_ENABLE_TUNING
#define BDC_ENABLE_TUNING 1
#endif

#define BDC_READ_MAX  125u
#define BDC_WRITE_MAX 123u

typedef enum {
    BDC_OK = 0,
    BDC_ERR_TIMEOUT,     /* no complete reply before the deadline          */
    BDC_ERR_CRC,         /* a frame arrived but its CRC was wrong         */
    BDC_ERR_FRAME,       /* reply was malformed or the wrong length       */
    BDC_ERR_EXCEPTION,   /* the drive returned a Modbus exception         */
    BDC_ERR_ARG          /* bad argument to the library                   */
} bdc_status;

/* ---------------------------------------------------------------- port */

/* The three things the library needs from the platform.
 *
 *   write      transmit len bytes. Return 0 on success, non-zero on failure.
 *              This must handle the RS-485 driver enable: raise DE, send,
 *              wait for the last stop bit, drop DE.
 *   read       copy up to max bytes that have ALREADY arrived. Must not block.
 *              Return the number copied (0 if nothing is waiting).
 *   millis     a free-running millisecond counter. Used only for timeouts.
 */
typedef struct {
    int      (*write)(void *ctx, const uint8_t *data, uint16_t len);
    uint16_t (*read)(void *ctx, uint8_t *data, uint16_t max);
    uint32_t (*millis)(void *ctx);
    void     *ctx;
} bdc_port;

/* ------------------------------------------------------------- objects */

typedef struct {
    uint8_t  status;
    uint8_t  mode;            /* BDC_MODE_*                            */
    uint16_t speed;           /* 0.1 %                                 */
    uint16_t setpoint_active; /* 0.1 %                                 */
    uint16_t target;          /* 0.1 %                                 */
    uint16_t duty_pm;         /* permille                              */
    uint16_t e_counts;        /* back-EMF plateau, ADC counts          */
    uint16_t vbus_counts;     /* supply rail, ADC counts               */
    uint8_t  rise_pct;
} bdc_state;

typedef struct {
    uint16_t kp_q8, ki_q8, kd_q8;
    uint16_t ff_gain_q8, ff_offset_pm;
    uint16_t ramp_pm_s, max_duty_pm, min_run_duty_pm;
    uint16_t loop_period_ms, sample_dt_us, sample_n, discard_n;
    uint16_t min_e_counts, rise_tol_pct, max_invalid;
    uint16_t slave_addr, baud_code, iir_shift;
    uint16_t char_start_pm, char_step_pm, char_steps, char_settle_ms;
    uint16_t integ_limit_pm, start_grace_ms, duty_slew_down_pm;
} bdc_profile;

typedef struct {
    uint16_t duty_pm;
    uint16_t speed;     /* 0.1 %      */
    uint8_t  valid;
    uint8_t  rise_pct;
} bdc_sweep_row;

typedef struct {
    uint8_t  addr;
    bdc_port port;
    uint32_t timeout_ms;

    /* diagnostics, reset by bdc_init */
    uint32_t tx_frames;
    uint32_t rx_frames;
    uint32_t timeouts;
    uint32_t crc_errors;
    uint32_t exceptions;
    uint8_t  last_exception;
} bdc;

/* ------------------------------------------------------------- lifetime */

/* Wire the library to a port. Returns BDC_OK or BDC_ERR_ARG. */
bdc_status bdc_init(bdc *d, const bdc_port *port, uint8_t addr);

/* Set the per-call timeout in milliseconds (default 500). */
void bdc_set_timeout(bdc *d, uint32_t ms);

/* --------------------------------------------------------- raw registers */

bdc_status bdc_read_holding(bdc *d, uint16_t reg, uint16_t count,
                            uint16_t *out);
bdc_status bdc_read_input(bdc *d, uint16_t reg, uint16_t count,
                          uint16_t *out);
bdc_status bdc_write_reg(bdc *d, uint16_t reg, uint16_t value);
bdc_status bdc_write_regs(bdc *d, uint16_t start, const uint16_t *values,
                          uint16_t count);

/* ------------------------------------------------------------ telemetry */

bdc_status bdc_read_state(bdc *d, bdc_state *st);
bdc_status bdc_read_version(bdc *d, uint16_t *version);
bdc_status bdc_read_active_addr(bdc *d, uint8_t *addr);

/* Convenience: the measured speed as a percentage, rounded to 0.1 %. */
uint16_t bdc_speed_percent10(const bdc_state *st);

/* -------------------------------------------------------------- control */

bdc_status bdc_set_setpoint(bdc *d, uint16_t setpoint);   /* 0..1000 */
bdc_status bdc_run(bdc *d, uint16_t setpoint);            /* 0..1000 */
bdc_status bdc_stop(bdc *d);
bdc_status bdc_save(bdc *d, uint8_t *ee_step);            /* 0 = success */
bdc_status bdc_restore_defaults(bdc *d);

/* -------------------------------------------------------------- profile */

bdc_status bdc_read_profile(bdc *d, bdc_profile *p);
bdc_status bdc_write_profile(bdc *d, const bdc_profile *p);

/* ------------------------------------------------------ characterisation
 *
 * The sweep runs on the drive; the host starts it, watches progress and reads
 * the finished table. THE MOTOR RUNS FROM REST TO FULL SPEED during this.
 */

bdc_status bdc_char_start(bdc *d, uint16_t start_pm, uint16_t step_pm,
                          uint16_t steps, uint16_t settle_ms);
/* Poll once: state is BDC_CHAR_*; row is how many steps are done. */
bdc_status bdc_char_poll(bdc *d, uint8_t *state, uint8_t *row);
/* Abort a sweep in progress (writes CONTROL = stop). */
bdc_status bdc_char_abort(bdc *d);
/* Read one completed row of the table. */
bdc_status bdc_char_read_row(bdc *d, uint8_t row, bdc_sweep_row *out);

#if BDC_ENABLE_TUNING
typedef struct {
    uint16_t ff_gain_q8;
    uint16_t ff_offset_pm;
    uint16_t min_run_duty_pm;
    uint16_t lowest_turning_pm;
    uint8_t  points;      /* turning points used */
} bdc_tuning;

/* Fit duty = a * speed + b over the turning points and derive the feedforward
 * and the duty floor.
 *
 * Only rows with valid != 0 and speed >= 50 (5 %) are used: the lower points
 * sit on the breakaway edge and do not lie on the line. The floor is the
 * lowest turning duty plus one step of margin, because that edge varies from
 * run to run.
 *
 * Returns BDC_ERR_ARG if fewer than 3 points qualify.
 */
bdc_status bdc_derive_tuning(const bdc_sweep_row *rows, uint8_t count,
                             uint16_t step_pm, bdc_tuning *out);

/* Write ff_gain_q8, ff_offset_pm and min_run_duty_pm in one transaction. */
bdc_status bdc_apply_tuning(bdc *d, const bdc_tuning *t);
#endif

/* ----------------------------------------------------------- diagnostics */

/* CRC-16/MODBUS, exposed so a user can check their own transport. */
uint16_t bdc_crc16_impl(const uint8_t *data, uint16_t len);
#define bdc_crc16(data, len) bdc_crc16_impl((data), (len))

#ifdef __cplusplus
}
#endif

#endif /* BDC_VSD_H */
