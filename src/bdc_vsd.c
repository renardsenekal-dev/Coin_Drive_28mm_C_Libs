/* BDC_VSD_28mm host library implementation.
 *
 * No floating point, no dynamic memory, no printf. The only bulk object is the
 * receive buffer, sized by BDC_FRAME_MAX so a small MCU can shrink it if it
 * never reads long blocks.
 */
#include "bdc_vsd.h"

#include <string.h>

/* ------------------------------------------------------------- version */

const char *bdc_vsd_version(void)
{
    return BDC_VSD_VERSION_STR;
}

int bdc_fw_supported(uint16_t firmware_version)
{
    return (firmware_version >= BDC_VSD_FW_MIN) ? 1 : 0;
}

/* --------------------------------------------------------------- CRC */

uint16_t bdc_crc16_impl(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (bit = 0u; bit < 8u; bit++) {
            if ((crc & 1u) != 0u) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001u);
            } else {
                crc = (uint16_t)(crc >> 1);
            }
        }
    }
    return crc;
}

/* ------------------------------------------------------------- framing */

/* Length of a plausible reply starting at buf[i], or 0 if it is not yet
 * possible to tell. */
static uint16_t reply_len(const uint8_t *buf, uint16_t avail, uint16_t i)
{
    uint8_t fn;

    if ((uint16_t)(i + 2u) > avail) {
        return 0u;
    }
    fn = buf[i + 1u];

    if ((fn & 0x80u) != 0u) {
        return 5u;                                  /* exception           */
    }
    if (fn == 0x03u || fn == 0x04u) {
        if ((uint16_t)(i + 3u) > avail) {
            return 0u;
        }
        return (uint16_t)(3u + buf[i + 2u] + 2u);   /* header + data + CRC */
    }
    if (fn == 0x06u || fn == 0x10u) {
        return 8u;
    }
    return 0u;
}

/* Send a PDU and wait for a reply. The reply includes the CRC. */
static bdc_status transact(bdc *d, const uint8_t *pdu, uint16_t pdu_len,
                           uint8_t *reply, uint16_t *reply_len_out)
{
    uint8_t frame[BDC_FRAME_MAX];
    uint8_t buf[BDC_FRAME_MAX];
    uint16_t flen;
    uint16_t blen = 0u;
    uint16_t crc;
    uint32_t deadline;
    uint16_t i;
    uint16_t n;

    if (d == NULL || d->port.write == NULL || d->port.read == NULL ||
        d->port.millis == NULL) {
        return BDC_ERR_ARG;
    }
    if ((uint16_t)(pdu_len + 3u) > BDC_FRAME_MAX) {
        return BDC_ERR_ARG;
    }

    frame[0] = d->addr;
    (void)memcpy(&frame[1], pdu, pdu_len);
    crc = bdc_crc16_impl(frame, (uint16_t)(pdu_len + 1u));
    frame[pdu_len + 1u] = (uint8_t)(crc & 0xFFu);
    frame[pdu_len + 2u] = (uint8_t)(crc >> 8);
    flen = (uint16_t)(pdu_len + 3u);

    if (d->port.write(d->port.ctx, frame, flen) != 0) {
        return BDC_ERR_TIMEOUT;
    }
    d->tx_frames++;

    deadline = d->port.millis(d->port.ctx) + d->timeout_ms;

    for (;;) {
        if ((int32_t)(d->port.millis(d->port.ctx) - deadline) >= 0) {
            break;
        }

        if (blen < BDC_FRAME_MAX) {
            blen = (uint16_t)(blen + d->port.read(d->port.ctx, &buf[blen],
                                                  (uint16_t)(BDC_FRAME_MAX - blen)));
        }

        /* Resynchronise: the bus floats between frames, so a stray byte can
         * precede a valid reply. Scan rather than assume offset zero. */
        for (i = 0u; i < blen; i++) {
            if (buf[i] != d->addr) {
                continue;
            }
            n = reply_len(buf, blen, i);
            if (n == 0u || (uint16_t)(i + n) > blen) {
                continue;
            }
            crc = bdc_crc16_impl(&buf[i], (uint16_t)(n - 2u));
            if ((uint8_t)(crc & 0xFFu) != buf[i + n - 2u] ||
                (uint8_t)(crc >> 8) != buf[i + n - 1u]) {
                d->crc_errors++;
                continue;
            }
            if (n > *reply_len_out) {
                return BDC_ERR_FRAME;
            }
            (void)memcpy(reply, &buf[i], n);
            *reply_len_out = n;
            d->rx_frames++;
            return BDC_OK;
        }
    }

    d->timeouts++;
    return BDC_ERR_TIMEOUT;
}

/* Map an exception reply onto the error enum, recording the code. */
static bdc_status check_exception(bdc *d, const uint8_t *reply,
                                  uint16_t len, uint8_t fn)
{
    if (len >= 3u && reply[1] == (uint8_t)(fn | 0x80u)) {
        d->exceptions++;
        d->last_exception = reply[2];
        return BDC_ERR_EXCEPTION;
    }
    return BDC_OK;
}

/* ------------------------------------------------------------- lifetime */

bdc_status bdc_init(bdc *d, const bdc_port *port, uint8_t addr)
{
    if (d == NULL || port == NULL || port->write == NULL ||
        port->read == NULL || port->millis == NULL || addr == 0u) {
        return BDC_ERR_ARG;
    }
    (void)memset(d, 0, sizeof *d);
    d->addr = addr;
    d->port = *port;
    d->timeout_ms = 500u;
    return BDC_OK;
}

void bdc_set_timeout(bdc *d, uint32_t ms)
{
    if (d != NULL) {
        d->timeout_ms = ms;
    }
}

/* ------------------------------------------------------- raw registers */

static bdc_status read_regs(bdc *d, uint8_t fn, uint16_t reg, uint16_t count,
                            uint16_t *out)
{
    uint8_t pdu[5];
    uint8_t reply[BDC_FRAME_MAX];
    uint16_t rlen = sizeof reply;
    bdc_status st;
    uint16_t i;

    if (d == NULL || out == NULL) {
        return BDC_ERR_ARG;
    }
    if (count == 0u || count > BDC_READ_MAX) {
        return BDC_ERR_ARG;
    }

    pdu[0] = fn;
    pdu[1] = (uint8_t)(reg >> 8);
    pdu[2] = (uint8_t)(reg & 0xFFu);
    pdu[3] = (uint8_t)(count >> 8);
    pdu[4] = (uint8_t)(count & 0xFFu);

    st = transact(d, pdu, 5u, reply, &rlen);
    if (st != BDC_OK) {
        return st;
    }
    st = check_exception(d, reply, rlen, fn);
    if (st != BDC_OK) {
        return st;
    }
    if (rlen != (uint16_t)(5u + count * 2u) || reply[1] != fn ||
        reply[2] != (uint8_t)(count * 2u)) {
        return BDC_ERR_FRAME;
    }
    for (i = 0u; i < count; i++) {
        out[i] = (uint16_t)(((uint16_t)reply[3u + i * 2u] << 8) |
                            reply[4u + i * 2u]);
    }
    return BDC_OK;
}

bdc_status bdc_read_holding(bdc *d, uint16_t reg, uint16_t count,
                            uint16_t *out)
{
    return read_regs(d, 0x03u, reg, count, out);
}

bdc_status bdc_read_input(bdc *d, uint16_t reg, uint16_t count,
                          uint16_t *out)
{
    return read_regs(d, 0x04u, reg, count, out);
}

bdc_status bdc_write_reg(bdc *d, uint16_t reg, uint16_t value)
{
    uint8_t pdu[5];
    uint8_t reply[BDC_FRAME_MAX];
    uint16_t rlen = sizeof reply;
    bdc_status st;

    if (d == NULL) {
        return BDC_ERR_ARG;
    }
    pdu[0] = 0x06u;
    pdu[1] = (uint8_t)(reg >> 8);
    pdu[2] = (uint8_t)(reg & 0xFFu);
    pdu[3] = (uint8_t)(value >> 8);
    pdu[4] = (uint8_t)(value & 0xFFu);

    st = transact(d, pdu, 5u, reply, &rlen);
    if (st != BDC_OK) {
        return st;
    }
    st = check_exception(d, reply, rlen, 0x06u);
    if (st != BDC_OK) {
        return st;
    }
    if (rlen != 8u || reply[1] != 0x06u) {
        return BDC_ERR_FRAME;
    }
    return BDC_OK;
}

bdc_status bdc_write_regs(bdc *d, uint16_t start, const uint16_t *values,
                          uint16_t count)
{
    uint8_t pdu[6u + BDC_WRITE_MAX * 2u];
    uint8_t reply[BDC_FRAME_MAX];
    uint16_t rlen = sizeof reply;
    bdc_status st;
    uint16_t i;

    if (d == NULL || values == NULL) {
        return BDC_ERR_ARG;
    }
    if (count == 0u || count > BDC_WRITE_MAX) {
        return BDC_ERR_ARG;
    }

    pdu[0] = 0x10u;
    pdu[1] = (uint8_t)(start >> 8);
    pdu[2] = (uint8_t)(start & 0xFFu);
    pdu[3] = (uint8_t)(count >> 8);
    pdu[4] = (uint8_t)(count & 0xFFu);
    pdu[5] = (uint8_t)(count * 2u);
    for (i = 0u; i < count; i++) {
        pdu[6u + i * 2u] = (uint8_t)(values[i] >> 8);
        pdu[7u + i * 2u] = (uint8_t)(values[i] & 0xFFu);
    }

    st = transact(d, pdu, (uint16_t)(6u + count * 2u), reply, &rlen);
    if (st != BDC_OK) {
        return st;
    }
    st = check_exception(d, reply, rlen, 0x10u);
    if (st != BDC_OK) {
        return st;
    }
    if (rlen != 8u || reply[1] != 0x10u) {
        return BDC_ERR_FRAME;
    }
    return BDC_OK;
}

/* ------------------------------------------------------------ telemetry */

bdc_status bdc_read_state(bdc *d, bdc_state *st)
{
    uint16_t v[9];
    bdc_status r;

    if (st == NULL) {
        return BDC_ERR_ARG;
    }
    r = bdc_read_input(d, BDC_I_STATUS, 9u, v);
    if (r != BDC_OK) {
        return r;
    }
    st->status          = (uint8_t)v[0];
    st->mode            = (uint8_t)v[1];
    st->speed           = v[2];
    st->setpoint_active = v[3];
    st->target          = v[4];
    st->duty_pm         = v[5];
    st->e_counts        = v[6];
    st->vbus_counts     = v[7];
    st->rise_pct        = (uint8_t)v[8];
    return BDC_OK;
}

bdc_status bdc_read_version(bdc *d, uint16_t *version)
{
    if (version == NULL) {
        return BDC_ERR_ARG;
    }
    return bdc_read_input(d, BDC_I_FW_VERSION, 1u, version);
}

bdc_status bdc_read_active_addr(bdc *d, uint8_t *addr)
{
    uint16_t v;
    bdc_status r;

    if (addr == NULL) {
        return BDC_ERR_ARG;
    }
    r = bdc_read_input(d, BDC_I_ACTIVE_ADDR, 1u, &v);
    if (r == BDC_OK) {
        *addr = (uint8_t)v;
    }
    return r;
}

uint16_t bdc_speed_percent10(const bdc_state *st)
{
    return (st == NULL) ? 0u : (uint16_t)((st->speed + 5u) / 10u);
}

/* -------------------------------------------------------------- control */

bdc_status bdc_set_setpoint(bdc *d, uint16_t setpoint)
{
    if (setpoint > BDC_SPEED_FULL) {
        return BDC_ERR_ARG;
    }
    return bdc_write_reg(d, BDC_H_SETPOINT, setpoint);
}

bdc_status bdc_run(bdc *d, uint16_t setpoint)
{
    bdc_status r;

    r = bdc_set_setpoint(d, setpoint);
    if (r != BDC_OK) {
        return r;
    }
    return bdc_write_reg(d, BDC_H_CONTROL, BDC_CTRL_RUN);
}

bdc_status bdc_stop(bdc *d)
{
    return bdc_write_reg(d, BDC_H_CONTROL, BDC_CTRL_STOP);
}

bdc_status bdc_save(bdc *d, uint8_t *ee_step)
{
    uint16_t v;
    bdc_status r;

    r = bdc_write_reg(d, BDC_H_CONTROL, BDC_CTRL_SAVE);
    if (r != BDC_OK) {
        return r;
    }
    r = bdc_read_input(d, BDC_I_EE_STEP, 1u, &v);
    if (r == BDC_OK && ee_step != NULL) {
        *ee_step = (uint8_t)v;
    }
    return r;
}

bdc_status bdc_restore_defaults(bdc *d)
{
    return bdc_write_reg(d, BDC_H_CONTROL, BDC_CTRL_DEFAULTS);
}

/* -------------------------------------------------------------- profile */

bdc_status bdc_read_profile(bdc *d, bdc_profile *p)
{
    uint16_t v[25];
    bdc_status r;

    if (p == NULL) {
        return BDC_ERR_ARG;
    }
    r = bdc_read_holding(d, BDC_H_KP_Q8, 25u, v);
    if (r != BDC_OK) {
        return r;
    }
    p->kp_q8            = v[0];
    p->ki_q8            = v[1];
    p->kd_q8            = v[2];
    p->ff_gain_q8       = v[3];
    p->ff_offset_pm     = v[4];
    p->ramp_pm_s        = v[5];
    p->max_duty_pm      = v[6];
    p->min_run_duty_pm  = v[7];
    p->loop_period_ms   = v[8];
    p->sample_dt_us     = v[9];
    p->sample_n         = v[10];
    p->discard_n        = v[11];
    p->min_e_counts     = v[12];
    p->rise_tol_pct     = v[13];
    p->max_invalid      = v[14];
    p->slave_addr       = v[15];
    p->baud_code        = v[16];
    p->iir_shift        = v[17];
    p->char_start_pm    = v[18];
    p->char_step_pm     = v[19];
    p->char_steps       = v[20];
    p->char_settle_ms   = v[21];
    p->integ_limit_pm   = v[22];
    p->start_grace_ms   = v[23];
    p->duty_slew_down_pm= v[24];
    return BDC_OK;
}

bdc_status bdc_write_profile(bdc *d, const bdc_profile *p)
{
    uint16_t v[25];

    if (p == NULL) {
        return BDC_ERR_ARG;
    }
    v[0]  = p->kp_q8;
    v[1]  = p->ki_q8;
    v[2]  = p->kd_q8;
    v[3]  = p->ff_gain_q8;
    v[4]  = p->ff_offset_pm;
    v[5]  = p->ramp_pm_s;
    v[6]  = p->max_duty_pm;
    v[7]  = p->min_run_duty_pm;
    v[8]  = p->loop_period_ms;
    v[9]  = p->sample_dt_us;
    v[10] = p->sample_n;
    v[11] = p->discard_n;
    v[12] = p->min_e_counts;
    v[13] = p->rise_tol_pct;
    v[14] = p->max_invalid;
    v[15] = p->slave_addr;
    v[16] = p->baud_code;
    v[17] = p->iir_shift;
    v[18] = p->char_start_pm;
    v[19] = p->char_step_pm;
    v[20] = p->char_steps;
    v[21] = p->char_settle_ms;
    v[22] = p->integ_limit_pm;
    v[23] = p->start_grace_ms;
    v[24] = p->duty_slew_down_pm;
    return bdc_write_regs(d, BDC_H_KP_Q8, v, 25u);
}

/* ------------------------------------------------------ characterisation */

bdc_status bdc_char_start(bdc *d, uint16_t start_pm, uint16_t step_pm,
                          uint16_t steps, uint16_t settle_ms)
{
    uint16_t v[4];
    bdc_status r;

    if (start_pm > 1000u || step_pm == 0u || step_pm > 1000u ||
        steps == 0u || steps > BDC_CHAR_MAX_ROWS ||
        settle_ms < 50u || settle_ms > 5000u) {
        return BDC_ERR_ARG;
    }
    v[0] = start_pm;
    v[1] = step_pm;
    v[2] = steps;
    v[3] = settle_ms;
    r = bdc_write_regs(d, BDC_H_CHAR_START_PM, v, 4u);
    if (r != BDC_OK) {
        return r;
    }
    return bdc_write_reg(d, BDC_H_CONTROL, BDC_CTRL_CHAR);
}

bdc_status bdc_char_poll(bdc *d, uint8_t *state, uint8_t *row)
{
    uint16_t v[2];
    bdc_status r;

    r = bdc_read_input(d, BDC_I_CHAR_STATE, 2u, v);
    if (r != BDC_OK) {
        return r;
    }
    if (state != NULL) {
        *state = (uint8_t)v[0];
    }
    if (row != NULL) {
        *row = (uint8_t)v[1];
    }
    return BDC_OK;
}

bdc_status bdc_char_abort(bdc *d)
{
    return bdc_stop(d);
}

bdc_status bdc_char_read_row(bdc *d, uint8_t row, bdc_sweep_row *out)
{
    uint16_t v[4];
    bdc_status r;

    if (out == NULL || row >= BDC_CHAR_MAX_ROWS) {
        return BDC_ERR_ARG;
    }
    r = bdc_read_input(d, (uint16_t)(BDC_I_CHAR_TABLE + row * BDC_CHAR_ROW_REGS),
                       4u, v);
    if (r != BDC_OK) {
        return r;
    }
    out->duty_pm  = v[0];
    out->speed    = v[1];
    out->valid    = (uint8_t)v[2];
    out->rise_pct = (uint8_t)v[3];
    return BDC_OK;
}

#if BDC_ENABLE_TUNING

bdc_status bdc_derive_tuning(const bdc_sweep_row *rows, uint8_t count,
                             uint16_t step_pm, bdc_tuning *out)
{
    int32_t sx = 0, sy = 0, sxx = 0, sxy = 0;
    int32_t n = 0;
    int32_t den, num_a;
    uint16_t lowest = 0xFFFFu;
    uint8_t i;

    if (rows == NULL || out == NULL) {
        return BDC_ERR_ARG;
    }

    for (i = 0u; i < count; i++) {
        int32_t x, y;

        if (rows[i].valid == 0u || rows[i].speed < 50u) {
            continue;               /* below breakaway: not on the line */
        }
        x = (int32_t)rows[i].speed;
        y = (int32_t)rows[i].duty_pm;
        sx += x;
        sy += y;
        sxx += x * x;
        sxy += x * y;
        if (rows[i].duty_pm < lowest) {
            lowest = rows[i].duty_pm;
        }
        n++;
    }

    /* n <= 24 and x,y <= 1000, so every product below stays inside int32. */
    if (n < 3) {
        return BDC_ERR_ARG;
    }

    den = n * sxx - sx * sx;
    if (den == 0) {
        return BDC_ERR_ARG;
    }
    num_a = n * sxy - sx * sy;

    /* a in Q8.8: (num_a << 8) / den. Scale first to avoid a 32-bit overflow
     * on the multiply, which needs 64 bits. */
    {
        int64_t a_q8 = ((int64_t)num_a * (int64_t)BDC_Q8) / (int64_t)den;
        /* b = (sy - a*sx)/n, with both terms scaled by den. sy*den is far
         * beyond int32, so the intermediate must be 64-bit. */
        int64_t b_pm = (((int64_t)sy * den - (int64_t)num_a * sx)
                        / ((int64_t)den * (int64_t)n));

        if (a_q8 < 1 || a_q8 > 4096) {
            return BDC_ERR_ARG;
        }
        if (b_pm < 0 || b_pm > 1000) {
            return BDC_ERR_ARG;
        }
        out->ff_gain_q8   = (uint16_t)a_q8;
        out->ff_offset_pm = (uint16_t)b_pm;
    }

    out->lowest_turning_pm = lowest;
    out->min_run_duty_pm = (uint16_t)(lowest + step_pm);
    if (out->min_run_duty_pm > 1000u) {
        out->min_run_duty_pm = 1000u;
    }
    out->points = (uint8_t)n;
    return BDC_OK;
}

bdc_status bdc_apply_tuning(bdc *d, const bdc_tuning *t)
{
    uint16_t v[3];

    if (t == NULL) {
        return BDC_ERR_ARG;
    }
    v[0] = t->ff_gain_q8;
    v[1] = t->ff_offset_pm;
    v[2] = t->min_run_duty_pm;
    return bdc_write_regs(d, BDC_H_FF_GAIN_Q8, v, 3u);
}

#endif /* BDC_ENABLE_TUNING */
