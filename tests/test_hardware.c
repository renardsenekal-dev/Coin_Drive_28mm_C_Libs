/* Tests the library against the real drive.
 *
 * Read-only unless --motor is given, which runs the motor at 30 % briefly.
 *
 *     make hardware && ./build/test_hardware [/dev/ttyUSB0] [--motor]
 */
#define _DEFAULT_SOURCE

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "bdc_vsd.h"

static int failures;
static int checks;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        checks++;                                                           \
        if (!(cond)) {                                                      \
            printf("  FAIL  %s  (line %d)\n", msg, __LINE__);               \
            failures++;                                                     \
        } else {                                                            \
            printf("  ok    %s\n", msg);                                    \
        }                                                                   \
    } while (0)

typedef struct { int fd; } ser_t;

static int ser_write(void *ctx, const uint8_t *d, uint16_t n)
{
    ser_t *s = (ser_t *)ctx;
    ssize_t w = write(s->fd, d, n);

    if (w != (ssize_t)n) {
        return -1;
    }
    (void)tcdrain(s->fd);
    return 0;
}

static uint16_t ser_read(void *ctx, uint8_t *d, uint16_t max)
{
    ser_t *s = (ser_t *)ctx;
    ssize_t n = read(s->fd, d, max);

    return (n > 0) ? (uint16_t)n : 0u;
}

static uint32_t ser_millis(void *ctx)
{
    struct timespec ts;

    (void)ctx;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u);
}

static int ser_open(const char *path)
{
    struct termios tio;
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (fd < 0 || tcgetattr(fd, &tio) != 0) {
        return -1;
    }
    cfmakeraw(&tio);
    (void)cfsetispeed(&tio, B115200);
    (void)cfsetospeed(&tio, B115200);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    return (tcsetattr(fd, TCSANOW, &tio) == 0) ? fd : -1;
}

int main(int argc, char **argv)
{
    const char *dev = "/dev/ttyUSB0";
    int run_motor = 0;
    ser_t ctx;
    bdc_port port;
    bdc d;
    bdc_state st;
    bdc_profile prof;
    uint16_t version = 0;
    uint16_t v;
    uint8_t active = 0;
    int i;

    for (i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--motor") == 0) {
            run_motor = 1;
        } else {
            dev = argv[i];
        }
    }

    ctx.fd = ser_open(dev);
    if (ctx.fd < 0) {
        printf("cannot open %s\n", dev);
        return 2;
    }
    port.write = ser_write;
    port.read = ser_read;
    port.millis = ser_millis;
    port.ctx = &ctx;

    printf("BDC_VSD hardware test on %s\n\n", dev);

    (void)bdc_init(&d, &port, 1u);
    bdc_set_timeout(&d, 300u);

    printf("identity\n");
    CHECK(bdc_read_version(&d, &version) == BDC_OK, "reads firmware version");
    printf("       firmware %u.%u\n", version >> 8, version & 0xFFu);
    CHECK(version >= 0x0016u, "firmware is at least 0.22");
    CHECK(bdc_read_active_addr(&d, &active) == BDC_OK, "reads the live address");
    CHECK(active == 1u, "address is 1");

    printf("\ntelemetry\n");
    CHECK(bdc_read_state(&d, &st) == BDC_OK, "reads the status block");
    CHECK(st.mode <= BDC_MODE_RUN, "mode is valid");
    CHECK(st.vbus_counts > 1000u && st.vbus_counts < 4096u, "supply looks sane");

    printf("\nprofile\n");
    CHECK(bdc_read_profile(&d, &prof) == BDC_OK, "reads all 25 registers");
    CHECK(prof.max_duty_pm >= 50u && prof.max_duty_pm <= 1000u, "max duty in range");
    CHECK(prof.sample_n >= 8u && prof.sample_n <= 128u, "sample count in range");
    CHECK(prof.min_run_duty_pm <= prof.max_duty_pm, "floor below ceiling");
    printf("       ff %u/%u  min_run %u  kp %u ki %u  n %u dt %u us\n",
           prof.ff_gain_q8, prof.ff_offset_pm, prof.min_run_duty_pm,
           prof.kp_q8, prof.ki_q8, prof.sample_n, prof.sample_dt_us);

    printf("\nerror handling\n");
    /* 0x001B is past the end of the holding map. */
    CHECK(bdc_read_holding(&d, 0x001Bu, 1u, &v) == BDC_ERR_EXCEPTION,
          "unmapped register raises an exception");
    CHECK(d.last_exception == 0x02u, "exception code is illegal address");

    {
        bdc ghost;

        (void)bdc_init(&ghost, &port, 9u);
        bdc_set_timeout(&ghost, 150u);
        CHECK(bdc_read_input(&ghost, BDC_I_STATUS, 1u, &v) == BDC_ERR_TIMEOUT,
              "absent slave times out");
    }

    printf("\ncharacterisation table\n");
    {
        bdc_sweep_row rows[BDC_CHAR_MAX_ROWS];
        bdc_tuning t;
        uint8_t n = (prof.char_steps <= BDC_CHAR_MAX_ROWS) ? (uint8_t)prof.char_steps
                                                           : (uint8_t)BDC_CHAR_MAX_ROWS;
        uint8_t k;
        int good = 0;

        for (k = 0u; k < n; k++) {
            if (bdc_char_read_row(&d, k, &rows[k]) == BDC_OK) {
                good++;
            }
        }
        CHECK(good == (int)n, "reads every sweep row");
        printf("       %u rows, last duty %u speed %u\n", n,
               rows[n - 1u].duty_pm, rows[n - 1u].speed);
        if (bdc_derive_tuning(rows, n, prof.char_step_pm, &t) == BDC_OK) {
            printf("       derived ff %u/%u  min_run %u from %u points\n",
                   t.ff_gain_q8, t.ff_offset_pm, t.min_run_duty_pm, t.points);
            CHECK(t.ff_gain_q8 > 100u && t.ff_gain_q8 < 800u,
                  "derived gain is plausible");
            CHECK(t.min_run_duty_pm > 0u && t.min_run_duty_pm <= prof.max_duty_pm,
                  "derived floor is plausible");
        } else {
            printf("  FAIL  derive returned an error\n");
            failures++;
        }
    }

    if (run_motor) {
        printf("\nmotor (30 %% for 1.5 s)\n");
        CHECK(bdc_run(&d, 300u) == BDC_OK, "starts");
        {
            uint32_t end = ser_millis(&ctx) + 1500u;
            uint16_t peak = 0;

            while ((int32_t)(ser_millis(&ctx) - end) < 0) {
                if (bdc_read_state(&d, &st) == BDC_OK && st.speed > peak) {
                    peak = st.speed;
                }
            }
            CHECK(bdc_stop(&d) == BDC_OK, "stops");
            printf("       peak speed %.1f %%\n", peak / 10.0);
            CHECK(peak > 100u, "motor turned");
        }
    } else {
        printf("\n(motor not run: pass --motor to test it)\n");
    }

    printf("\n%d checks, %d failures\n", checks, failures);
    (void)close(ctx.fd);
    return (failures == 0) ? 0 : 1;
}
