/* Tests for the BDC_VSD host library, using a fake port.
 *
 * No hardware, no serial port: the mock parses whatever the library sends and
 * synthesises a plausible reply. What it cannot catch is a disagreement with
 * the real drive - that is what tests/test_hardware.c is for.
 *
 *   make test
 */
#include <stdio.h>
#include <string.h>

#include "bdc_vsd.h"

#define MOCK_MAX 300

typedef struct {
    uint8_t  req[MOCK_MAX];
    uint16_t req_len;
    uint8_t  rep[MOCK_MAX];
    uint16_t rep_len, rep_pos;
    uint32_t now;

    /* what the next reply should contain */
    uint16_t gen_values[32];   /* 25 for a profile read */
    uint16_t gen_count;
    uint8_t  gen_exception;      /* non-zero: reply with this exception code */
    uint8_t  gen_bad_crc;
    uint8_t  gen_noise;          /* prepend a stray byte                    */
    uint8_t  gen_silent;         /* no reply at all                         */
    int      fail_write;
} mock;

static int failures;
static int checks;

#define CHECK(cond, msg)                                                    \
    do {                                                                    \
        checks++;                                                           \
        if (!(cond)) {                                                      \
            printf("  FAIL  %s  (%s:%d)\n", msg, __FILE__, __LINE__);       \
            failures++;                                                     \
        }                                                                   \
    } while (0)

static void put_crc(uint8_t *buf, uint16_t start, uint16_t end)
{
    uint16_t crc = bdc_crc16_impl(&buf[start], (uint16_t)(end - start));

    buf[end] = (uint8_t)(crc & 0xFFu);
    buf[end + 1u] = (uint8_t)(crc >> 8);
}

static void generate(mock *m)
{
    uint8_t *r = m->rep;
    uint16_t n = 0;
    uint16_t start;
    uint8_t addr = m->req[0];
    uint8_t fn = m->req[1];

    if (m->gen_silent) {
        m->rep_len = 0;
        m->rep_pos = 0;
        return;
    }
    if (m->gen_noise) {
        r[n++] = 0x0Au;                     /* stray byte before the frame */
    }
    start = n;                              /* CRC covers from here */

    if (m->gen_exception != 0u) {
        r[n++] = addr;
        r[n++] = (uint8_t)(fn | 0x80u);
        r[n++] = m->gen_exception;
        put_crc(r, start, n);
        n = (uint16_t)(n + 2u);
    } else if (fn == 0x03u || fn == 0x04u) {
        /* read request: [addr][fn][start hi][start lo][qty hi][qty lo] */
        uint16_t qty = (uint16_t)(((uint16_t)m->req[4] << 8) | m->req[5]);
        uint16_t i;

        r[n++] = addr;
        r[n++] = fn;
        r[n++] = (uint8_t)(qty * 2u);
        for (i = 0u; i < qty; i++) {
            uint16_t v = (i < m->gen_count) ? m->gen_values[i] : 0u;
            r[n++] = (uint8_t)(v >> 8);
            r[n++] = (uint8_t)(v & 0xFFu);
        }
        put_crc(r, start, n);
        n = (uint16_t)(n + 2u);
    } else if (fn == 0x06u || fn == 0x10u) {
        r[n++] = addr;
        r[n++] = fn;
        r[n++] = m->req[2];
        r[n++] = m->req[3];
        r[n++] = m->req[4];
        r[n++] = m->req[5];
        put_crc(r, start, n);
        n = (uint16_t)(n + 2u);
    } else {
        n = 0u;
    }

    if (m->gen_bad_crc && n >= 2u) {
        r[n - 1u] ^= 0xFFu;
    }
    m->rep_len = n;
    m->rep_pos = 0;
}

static int mock_write(void *ctx, const uint8_t *data, uint16_t len)
{
    mock *m = (mock *)ctx;

    if (m->fail_write) {
        return -1;
    }
    if (len > MOCK_MAX) {
        return -1;
    }
    (void)memcpy(m->req, data, len);
    m->req_len = len;
    generate(m);
    return 0;
}

static uint16_t mock_read(void *ctx, uint8_t *data, uint16_t max)
{
    mock *m = (mock *)ctx;
    uint16_t avail = (uint16_t)(m->rep_len - m->rep_pos);
    uint16_t n = (avail < max) ? avail : max;

    if (n != 0u) {
        (void)memcpy(data, &m->rep[m->rep_pos], n);
        m->rep_pos = (uint16_t)(m->rep_pos + n);
    }
    return n;
}

static uint32_t mock_millis(void *ctx)
{
    mock *m = (mock *)ctx;

    return m->now++;
}

static void reset(mock *m)
{
    (void)memset(m, 0, sizeof *m);
}

static bdc_port make_port(mock *m)
{
    bdc_port p;

    p.write = mock_write;
    p.read = mock_read;
    p.millis = mock_millis;
    p.ctx = m;
    return p;
}

/* ---------------------------------------------------------------- tests */

static void test_version(void)
{
    printf("version and compatibility\n");
    CHECK(strcmp(bdc_vsd_version(), BDC_VSD_VERSION_STR) == 0,
          "version string matches the header");
    CHECK(bdc_fw_supported(0x0016u) != 0, "firmware 0x0016 is supported");
    CHECK(bdc_fw_supported(0x0017u) != 0, "a newer firmware is supported");
    CHECK(bdc_fw_supported(0x0015u) == 0, "older firmware is refused");
}

static void test_crc(void)
{
    /* Anchored to frames captured from the drive itself. */
    static const uint8_t f1[] = { 0x01, 0x04, 0x00, 0x00, 0x00, 0x02 };
    static const uint8_t f2[] = { 0x01, 0x06, 0x00, 0x02, 0x00, 0xA0 };

    printf("CRC\n");
    CHECK(bdc_crc16_impl(f1, sizeof f1) == 0xCB71u, "read frame CRC");
    CHECK(bdc_crc16_impl(f2, sizeof f2) == 0x7228u, "write frame CRC");
    CHECK(bdc_crc16_impl(f2, 0u) == 0xFFFFu, "empty CRC is the initial value");
}

static void test_read_input(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v = 0;

    printf("read input registers\n");
    reset(&m);
    p = make_port(&m);
    CHECK(bdc_init(&d, &p, 1u) == BDC_OK, "init");

    m.gen_values[0] = 0x0016u;
    m.gen_count = 1u;
    CHECK(bdc_read_version(&d, &v) == BDC_OK, "read version");
    CHECK(v == 0x0016u, "version value");
    CHECK(m.req_len == 8u && m.req[0] == 0x01u && m.req[1] == 0x04u,
          "request function and address");
    CHECK(d.rx_frames == 1u && d.timeouts == 0u, "counters");
}

static void test_read_state(void)
{
    mock m;
    bdc d;
    bdc_port p;
    bdc_state st;
    uint16_t i;

    printf("read telemetry block\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);

    /* status running+valid, mode run, speed 500, sp 500, tgt 500,
     * duty 550, e 1800, vbus 3600, rise 2 */
    m.gen_values[0] = 0x0003u;
    m.gen_values[1] = BDC_MODE_RUN;
    m.gen_values[2] = 500u;
    m.gen_values[3] = 500u;
    m.gen_values[4] = 500u;
    m.gen_values[5] = 550u;
    m.gen_values[6] = 1800u;
    m.gen_values[7] = 3600u;
    m.gen_values[8] = 2u;
    m.gen_count = 9u;

    for (i = 0u; i < 9u; i++) {
        (void)i;
    }
    CHECK(bdc_read_state(&d, &st) == BDC_OK, "read state");
    CHECK(st.mode == BDC_MODE_RUN, "mode");
    CHECK(st.speed == 500u, "speed");
    CHECK(st.duty_pm == 550u, "duty");
    CHECK((st.status & BDC_ST_VALID) != 0u, "valid flag");
    CHECK(bdc_speed_percent10(&st) == 50u, "speed percent");
}

static void test_exception(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v;

    printf("exception reply\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);
    m.gen_exception = 0x02u;            /* illegal data address */

    CHECK(bdc_read_holding(&d, 0x0018u, 1u, &v) == BDC_ERR_EXCEPTION,
          "exception reported");
    CHECK(d.last_exception == 0x02u, "exception code recorded");
    CHECK(d.exceptions == 1u, "exception counter");
}

static void test_timeout(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v;

    printf("no reply\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);
    bdc_set_timeout(&d, 20u);
    m.gen_silent = 1u;

    CHECK(bdc_read_input(&d, BDC_I_STATUS, 1u, &v) == BDC_ERR_TIMEOUT,
          "timeout reported");
    CHECK(d.timeouts == 1u, "timeout counter");
}

static void test_bad_crc(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v;

    printf("corrupt reply\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);
    bdc_set_timeout(&d, 20u);
    m.gen_values[0] = 1u;
    m.gen_count = 1u;
    m.gen_bad_crc = 1u;

    CHECK(bdc_read_input(&d, BDC_I_STATUS, 1u, &v) == BDC_ERR_TIMEOUT,
          "corrupt frame rejected");
    CHECK(d.crc_errors > 0u, "CRC error counted");
}

static void test_resync(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v = 0;

    printf("stray byte before the reply\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);
    m.gen_values[0] = 0x0016u;
    m.gen_count = 1u;
    m.gen_noise = 1u;

    CHECK(bdc_read_version(&d, &v) == BDC_OK, "frame found after noise");
    CHECK(v == 0x0016u, "value intact");
}

static void test_write(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t vals[3];

    printf("writes\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);

    CHECK(bdc_write_reg(&d, BDC_H_KP_Q8, 160u) == BDC_OK, "write single");
    CHECK(m.req_len == 8u, "write frame length");
    CHECK(m.req[1] == 0x06u, "function 0x06");
    CHECK(m.req[2] == 0x00u && m.req[3] == 0x02u, "register");
    CHECK(m.req[4] == 0x00u && m.req[5] == 0xA0u, "value");

    vals[0] = 192u;
    vals[1] = 40u;
    vals[2] = 150u;
    CHECK(bdc_write_regs(&d, BDC_H_FF_GAIN_Q8, vals, 3u) == BDC_OK,
          "write multiple");
    CHECK(m.req[1] == 0x10u, "function 0x10");
    CHECK(m.req[6] == 6u, "byte count");
    CHECK(m.req[7] == 0x00u && m.req[8] == 0xC0u, "first value 192");
}

static void test_profile(void)
{
    mock m;
    bdc d;
    bdc_port p;
    bdc_profile prof;
    uint16_t i;

    printf("profile mapping\n");
    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);

    for (i = 0u; i < 25u; i++) {
        m.gen_values[i] = (uint16_t)(100u + i);
    }
    m.gen_count = 25u;

    CHECK(bdc_read_profile(&d, &prof) == BDC_OK, "read profile");
    CHECK(prof.kp_q8 == 100u, "first field");
    CHECK(prof.duty_slew_down_pm == 124u, "last field");
    CHECK(m.req[2] == 0x00u && m.req[3] == 0x02u, "starts at KP");
    CHECK(m.req[5] == 25u, "reads 25 registers");
}

static void test_tuning(void)
{
    /* The reference motor from the verification record. */
    static const bdc_sweep_row rows[] = {
        {  50u,   0u, 0u, 0u }, { 100u,  58u, 1u, 0u },
        { 150u, 106u, 1u, 2u }, { 200u, 161u, 1u, 0u },
        { 250u, 217u, 1u, 0u }, { 300u, 268u, 1u, 0u },
        { 350u, 317u, 1u, 0u }, { 400u, 372u, 1u, 0u },
        { 450u, 429u, 1u, 0u }, { 500u, 480u, 1u, 0u },
        { 550u, 530u, 1u, 7u }, { 600u, 590u, 1u, 0u },
        { 650u, 641u, 1u, 1u }, { 700u, 688u, 1u, 0u },
        { 750u, 743u, 1u, 0u }, { 800u, 801u, 1u, 0u },
        { 850u, 848u, 1u, 0u }, { 900u, 902u, 1u, 0u },
        { 950u, 953u, 1u, 0u }, { 1000u, 978u, 1u, 0u },
    };
    bdc_tuning t;
    mock m;
    bdc d;
    bdc_port p;
    bdc_sweep_row too_few[2] = { { 100u, 200u, 1u, 0u },
                                 { 150u, 300u, 1u, 0u } };

    printf("tuning derivation\n");
    CHECK(bdc_derive_tuning(rows, (uint8_t)(sizeof rows / sizeof rows[0]),
                            50u, &t) == BDC_OK, "derive");
    CHECK(t.points == 19u, "19 turning points");
    CHECK(t.ff_gain_q8 == 244u, "feedforward gain");
    CHECK(t.ff_offset_pm == 44u, "feedforward offset");
    CHECK(t.lowest_turning_pm == 100u, "lowest turning duty");
    CHECK(t.min_run_duty_pm == 150u, "floor with one step of margin");
    CHECK(bdc_derive_tuning(too_few, 2u, 50u, &t) == BDC_ERR_ARG,
          "rejects fewer than three points");

    reset(&m);
    p = make_port(&m);
    (void)bdc_init(&d, &p, 1u);
    CHECK(bdc_derive_tuning(rows, 20u, 50u, &t) == BDC_OK, "derive again");
    CHECK(bdc_apply_tuning(&d, &t) == BDC_OK, "apply tuning");
    CHECK(m.req[1] == 0x10u && m.req[6] == 6u, "one 0x10 transaction");
}

static void test_arguments(void)
{
    mock m;
    bdc d;
    bdc_port p;
    uint16_t v[2];

    printf("argument validation\n");
    reset(&m);
    p = make_port(&m);
    CHECK(bdc_init(NULL, &p, 1u) == BDC_ERR_ARG, "null handle");
    CHECK(bdc_init(&d, NULL, 1u) == BDC_ERR_ARG, "null port");
    CHECK(bdc_init(&d, &p, 0u) == BDC_ERR_ARG, "address 0");

    (void)bdc_init(&d, &p, 1u);
    CHECK(bdc_set_setpoint(&d, 1001u) == BDC_ERR_ARG, "setpoint range");
    CHECK(bdc_read_input(&d, 0u, 0u, v) == BDC_ERR_ARG, "zero count");
    CHECK(bdc_read_input(&d, 0u, 126u, v) == BDC_ERR_ARG, "count too large");
    CHECK(bdc_write_regs(&d, 0u, v, 124u) == BDC_ERR_ARG, "too many writes");
    CHECK(bdc_char_start(&d, 50u, 0u, 20u, 300u) == BDC_ERR_ARG, "zero step");
    CHECK(bdc_char_start(&d, 50u, 50u, 25u, 300u) == BDC_ERR_ARG, "too many steps");
    CHECK(bdc_char_start(&d, 50u, 50u, 20u, 10u) == BDC_ERR_ARG, "settle too short");
}

int main(void)
{
    printf("BDC_VSD host library tests\n\n");
    test_crc();
    test_version();
    test_read_input();
    test_read_state();
    test_exception();
    test_timeout();
    test_bad_crc();
    test_resync();
    test_write();
    test_profile();
    test_tuning();
    test_arguments();

    printf("\n%d checks, %d failures\n", checks, failures);
    return (failures == 0) ? 0 : 1;
}
