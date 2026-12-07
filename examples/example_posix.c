/* BDC_VSD host library - POSIX example.
 *
 * Shows the three port callbacks a platform must provide, then uses the
 * library to read the drive and run it briefly.
 *
 * This is the pattern for any target: replace the three callbacks with your
 * UART driver and the rest of the code is unchanged. On a bare-metal MCU the
 * RS-485 driver-enable pins are handled inside `port_write`.
 *
 * Build and run:
 *     make example && ./build/example_posix [/dev/ttyUSB0]
 */
#define _DEFAULT_SOURCE

#include <fcntl.h>
#include <stdio.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "bdc_vsd.h"

/* ---------------------------------------------------------- the platform */

typedef struct {
    int fd;
} posix_port;

static int port_write(void *ctx, const uint8_t *data, uint16_t len)
{
    posix_port *p = (posix_port *)ctx;
    ssize_t n = write(p->fd, data, len);

    if (n != (ssize_t)len) {
        return -1;
    }
    /* On real RS-485 hardware: assert DE before the write and release it once
     * the last stop bit has shifted out - usually tcdrain() on the host, or a
     * UART "transmission complete" interrupt on an MCU. */
    (void)tcdrain(p->fd);
    return 0;
}

static uint16_t port_read(void *ctx, uint8_t *data, uint16_t max)
{
    posix_port *p = (posix_port *)ctx;
    ssize_t n = read(p->fd, data, max);

    return (n > 0) ? (uint16_t)n : 0u;
}

static uint32_t port_millis(void *ctx)
{
    struct timespec ts;

    (void)ctx;
    (void)clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint32_t)((uint64_t)ts.tv_sec * 1000u +
                      (uint64_t)ts.tv_nsec / 1000000u);
}

static int open_serial(const char *path, speed_t baud)
{
    struct termios tio;
    int fd = open(path, O_RDWR | O_NOCTTY | O_NONBLOCK);

    if (fd < 0) {
        return -1;
    }
    if (tcgetattr(fd, &tio) != 0) {
        (void)close(fd);
        return -1;
    }
    cfmakeraw(&tio);
    (void)cfsetispeed(&tio, baud);
    (void)cfsetospeed(&tio, baud);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 0;
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
        (void)close(fd);
        return -1;
    }
    return fd;
}

/* ------------------------------------------------------------- the app */

int main(int argc, char **argv)
{
    const char *dev = (argc > 1) ? argv[1] : "/dev/ttyUSB0";
    posix_port ctx;
    bdc_port port;
    bdc drive;
    bdc_state st;
    bdc_profile prof;
    uint16_t version = 0;
    uint8_t ee = 0xFFu;

    ctx.fd = open_serial(dev, B115200);
    if (ctx.fd < 0) {
        printf("cannot open %s\n", dev);
        return 1;
    }

    port.write = port_write;
    port.read = port_read;
    port.millis = port_millis;
    port.ctx = &ctx;

    /* Address 1 is the factory default. */
    if (bdc_init(&drive, &port, 1u) != BDC_OK) {
        printf("init failed\n");
        return 1;
    }
    bdc_set_timeout(&drive, 300u);

    if (bdc_read_version(&drive, &version) != BDC_OK) {
        printf("no reply from the drive\n");
        return 1;
    }
    printf("firmware %u.%u\n", version >> 8, version & 0xFFu);

    if (bdc_read_state(&drive, &st) != BDC_OK) {
        printf("cannot read telemetry\n");
        return 1;
    }
    printf("mode %u  speed %.1f %%  duty %.1f %%  supply %u\n",
           st.mode, st.speed / 10.0, st.duty_pm / 10.0, st.vbus_counts);

    if (bdc_read_profile(&drive, &prof) == BDC_OK) {
        printf("feedforward %u/%u  min_run %u  kp %u ki %u\n",
               prof.ff_gain_q8, prof.ff_offset_pm, prof.min_run_duty_pm,
               prof.kp_q8, prof.ki_q8);
    }

    /* Run at 30 % for two seconds, then stop. */
    if (bdc_run(&drive, 300u) != BDC_OK) {
        printf("run failed\n");
        return 1;
    }
    {
        uint32_t end = port_millis(&ctx) + 2000u;

        while ((int32_t)(port_millis(&ctx) - end) < 0) {
            if (bdc_read_state(&drive, &st) == BDC_OK) {
                printf("\r  speed %.1f %%  duty %.1f %%   ",
                       st.speed / 10.0, st.duty_pm / 10.0);
                fflush(stdout);
            }
        }
    }
    printf("\n");
    (void)bdc_stop(&drive);
    printf("stopped. tx %lu rx %lu timeouts %lu crc %lu exceptions %lu\n",
           (unsigned long)drive.tx_frames, (unsigned long)drive.rx_frames,
           (unsigned long)drive.timeouts, (unsigned long)drive.crc_errors,
           (unsigned long)drive.exceptions);
    (void)ee;
    (void)close(ctx.fd);
    return 0;
}
