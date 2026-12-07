/* BDC_VSD register map.
 *
 * One definition, shared by the library and its users. Nothing in a customer's
 * application should ever contain a bare register number.
 */
#ifndef BDC_REGS_H
#define BDC_REGS_H

/* Holding registers: read/write, persisted by a save. */
#define BDC_H_CONTROL           0x0000u
#define BDC_H_SETPOINT          0x0001u
#define BDC_H_KP_Q8             0x0002u
#define BDC_H_KI_Q8             0x0003u
#define BDC_H_KD_Q8             0x0004u
#define BDC_H_FF_GAIN_Q8        0x0005u
#define BDC_H_FF_OFFSET_PM      0x0006u
#define BDC_H_RAMP_PM_S         0x0007u
#define BDC_H_MAX_DUTY_PM       0x0008u
#define BDC_H_MIN_RUN_DUTY_PM   0x0009u
#define BDC_H_LOOP_PERIOD_MS    0x000Au
#define BDC_H_SAMPLE_DT_US      0x000Bu
#define BDC_H_SAMPLE_N          0x000Cu
#define BDC_H_DISCARD_N         0x000Du
#define BDC_H_MIN_E_COUNTS      0x000Eu
#define BDC_H_RISE_TOL_PCT      0x000Fu
#define BDC_H_MAX_INVALID       0x0010u
#define BDC_H_SLAVE_ADDR        0x0011u
#define BDC_H_BAUD_CODE         0x0012u
#define BDC_H_IIR_SHIFT         0x0013u
#define BDC_H_CHAR_START_PM     0x0014u
#define BDC_H_CHAR_STEP_PM      0x0015u
#define BDC_H_CHAR_STEPS        0x0016u
#define BDC_H_CHAR_SETTLE_MS    0x0017u
#define BDC_H_INTEG_LIMIT_PM    0x0018u
#define BDC_H_START_GRACE_MS    0x0019u
#define BDC_H_DUTY_SLEW_DOWN_PM 0x001Au

/* Input registers: read only. */
#define BDC_I_STATUS            0x0000u
#define BDC_I_MODE              0x0001u
#define BDC_I_SPEED             0x0002u
#define BDC_I_SETPOINT_ACTIVE   0x0003u
#define BDC_I_TARGET            0x0004u
#define BDC_I_DUTY_PM           0x0005u
#define BDC_I_E_COUNTS          0x0006u
#define BDC_I_VBUS_COUNTS       0x0007u
#define BDC_I_RISE_PCT          0x0008u
#define BDC_I_UPTIME_S          0x0009u
#define BDC_I_FW_VERSION        0x000Au
#define BDC_I_MB_ERR_COUNT      0x000Bu
#define BDC_I_CAP_N             0x000Cu
#define BDC_I_CAP_DT_US         0x000Du
#define BDC_I_RESET_FLAGS       0x000Eu
#define BDC_I_EE_STEP           0x000Fu
#define BDC_I_EE_SR             0x0010u
#define BDC_I_CHAR_STATE        0x0011u
#define BDC_I_CHAR_ROW          0x0012u
#define BDC_I_CAP_MS            0x0013u
#define BDC_I_WIN_MS            0x0014u
#define BDC_I_ACTIVE_ADDR       0x0015u
#define BDC_I_ACTIVE_BAUD       0x0016u

/* The characterisation table: 24 rows of 4 registers. */
#define BDC_I_CHAR_TABLE        0x0200u
#define BDC_CHAR_ROW_REGS       4u
#define BDC_CHAR_MAX_ROWS       24u

/* CONTROL values. */
#define BDC_CTRL_STOP           0u
#define BDC_CTRL_RUN            1u
#define BDC_CTRL_SAVE           3u
#define BDC_CTRL_DEFAULTS       4u
#define BDC_CTRL_CHAR           5u

/* MODE values. */
#define BDC_MODE_STOP           0u
#define BDC_MODE_MANUAL         1u
#define BDC_MODE_RUN            2u

/* STATUS bits. */
#define BDC_ST_RUNNING          0x0001u
#define BDC_ST_VALID            0x0002u
#define BDC_ST_FEEDFORWARD      0x0020u
#define BDC_ST_CHAR             0x0040u

/* CHAR_STATE values. */
#define BDC_CHAR_IDLE           0u
#define BDC_CHAR_RUNNING        1u
#define BDC_CHAR_DONE           2u
#define BDC_CHAR_ABORTED        3u

/* Units: speed and setpoints are 0.1 % (1000 = full scale), duty is
 * permille, gains are Q8.8 (256 = 1.0). */
#define BDC_SPEED_FULL          1000u
#define BDC_DUTY_FULL           1000u
#define BDC_Q8                  256u

#endif /* BDC_REGS_H */
