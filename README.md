# BDC_VSD_28mm host library (C)

Drive a BDC_VSD_28mm motor drive from your own embedded hardware over RS-485.
Set speed, run and stop, read telemetry, change any register, and characterise
and tune a new motor — all from your MCU, with no PC in the loop.

```c
bdc drive;
bdc_init(&drive, &port, 1);          /* your UART, address 1     */
bdc_run(&drive, 500);                /* half speed               */
bdc_state st;
bdc_read_state(&drive, &st);         /* speed, duty, supply      */
bdc_stop(&drive);
```

## Version and compatibility

| | |
|---|---|
| **Library version** | `BDC_VSD_VERSION_STR` - currently `0.1.0` |
| **Drive firmware** | 0.22 (`0x0016`) or later |
| **Older firmware** | not supported: it lacks `INTEG_LIMIT_PM`, `START_GRACE_MS` and `DUTY_SLEW_DOWN_PM` |

Check at runtime rather than guessing:

```c
uint16_t fw;
if (bdc_read_version(&drive, &fw) == BDC_OK && !bdc_fw_supported(fw)) {
    /* tell the user to update the drive */
}
```

`bdc_vsd_version()` returns the library version, for logs and support calls.

## Why it looks like this

- **C99, no dependencies** beyond `<stdint.h>` and `<stddef.h>`
- **No floating point, no malloc, no printf** — nothing to port
- **The port is yours.** Three callbacks supply the transport, so the library
  works over any UART, RS-485 transceiver, or bus bridge
- **6.4 KB of flash, zero static RAM.** 5.8 KB with the tuning helpers compiled
  out (`-DBDC_ENABLE_TUNING=0`)
- **Blocking calls with a timeout.** The read callback must not block, so the
  same code works bare-metal or under an RTOS

## Integrating it

1. Copy `include/bdc_vsd.h`, `include/bdc_regs.h` and `src/bdc_vsd.c` into your
   project, or link `libbdc_vsd.a`.
2. Implement three callbacks:

```c
typedef struct {
    int      (*write)(void *ctx, const uint8_t *data, uint16_t len);
    uint16_t (*read)(void *ctx, uint8_t *data, uint16_t max);
    uint32_t (*millis)(void *ctx);
    void     *ctx;
} bdc_port;
```

| Callback | Contract |
|---|---|
| `write` | Send `len` bytes. Return 0 on success. **This is where you drive the RS-485 direction pin.** |
| `read` | Copy bytes that have **already** arrived. Must not block. Return the count, 0 if nothing. |
| `millis` | A free-running millisecond counter, used only for timeouts. |

3. Hand it to the library:

```c
bdc drive;
bdc_init(&drive, &port, 1);      /* returns BDC_ERR_ARG if a callback is NULL */
bdc_set_timeout(&drive, 300);    /* per call, milliseconds */
```

See `examples/example_posix.c` for a complete Linux implementation.

### The RS-485 direction pin

The `write` callback is the right place, because the library must not release
the bus before the last stop bit has gone out:

```c
static int port_write(void *ctx, const uint8_t *data, uint16_t len)
{
    DE_HIGH();                      /* driver enable            */
    uart_send(data, len);           /* start the transfer       */
    while (!uart_tx_complete()) { } /* last stop bit shifted out*/
    DE_LOW();
    return 0;
}
```

A blocking `uart_send` that returns before the shift register empties will
truncate frames at high baud rates.

## What you can do

| Group | Functions |
|---|---|
| Registers | `bdc_read_holding`, `bdc_read_input`, `bdc_write_reg`, `bdc_write_regs` |
| Telemetry | `bdc_read_state`, `bdc_read_version`, `bdc_read_active_addr` |
| Control | `bdc_set_setpoint`, `bdc_run`, `bdc_stop`, `bdc_save`, `bdc_restore_defaults` |
| Profile | `bdc_read_profile`, `bdc_write_profile` |
| Characterisation | `bdc_char_start`, `bdc_char_poll`, `bdc_char_read_row`, `bdc_char_abort` |
| Tuning | `bdc_derive_tuning`, `bdc_apply_tuning` |

Everything the drive exposes is reachable: the typed calls are conveniences,
and `bdc_read_holding` / `bdc_write_reg` cover any register the structs do not.

## Tuning a motor from your MCU

```c
bdc_char_start(&drive, 50, 50, 20, 300);   /* 20 steps of 5 % from 5 % */

uint8_t state, row;
do {
    bdc_char_poll(&drive, &state, &row);   /* call from your main loop */
} while (state == BDC_CHAR_RUNNING);

bdc_sweep_row rows[BDC_CHAR_MAX_ROWS];
for (uint8_t i = 0; i < 20; i++) {
    bdc_char_read_row(&drive, i, &rows[i]);
}

bdc_tuning t;
if (bdc_derive_tuning(rows, 20, 50, &t) == BDC_OK) {
    bdc_apply_tuning(&drive, &t);
    bdc_save(&drive, NULL);                /* survive a power cycle    */
}
```

**The motor runs from rest to full speed during this.** The derivation ignores
rows below 5 % speed (they sit on the breakaway edge and do not lie on the
line) and places the duty floor one step above the lowest turning point,
because that edge varies from run to run.

`bdc_derive_tuning` returns the same numbers as the Python tuning app:
on the reference motor it produces gain 244, offset 40, floor 150.

## Units

Speed and setpoints are **0.1 %** — `1000` is full scale. Duty is **permille**.
Gains are **Q8.8** — `256` is 1.0. Every value crossing the API is an integer
in those units; the library contains no floating point at all.

## Errors

Every call returns a `bdc_status`. `BDC_ERR_TIMEOUT` is the common one: no
complete reply before the deadline. For an exception the drive raised, the code
is in `drive.last_exception` (0x01 illegal function, 0x02 illegal address,
0x03 illegal value, 0x04 device failure).

Counters on the handle help diagnose a noisy bus:

```c
drive.timeouts, drive.crc_errors, drive.exceptions,
drive.last_exception, drive.tx_frames, drive.rx_frames
```

A rising `crc_errors` with successful reads means noise on the line; a rising
`timeouts` with no `crc_errors` usually means wrong address, wrong baud, or A/B
swapped.

## Testing

```bash
make            # build and run the mock tests (57 checks, no hardware)
make hardware   # build the real-drive test
./build/test_hardware /dev/ttyUSB0            # read-only
./build/test_hardware /dev/ttyUSB0 --motor    # also runs the motor briefly
```

The mock tests verify framing, CRC, resynchronisation on a noisy bus, exception
handling, timeouts, the profile mapping and the tuning derivation against the
reference motor. The hardware test verifies the same code against a real drive,
including that an unmapped register raises the right exception and an absent
slave times out.

## Limits worth knowing

- **No current sensing on the drive.** It cannot protect a motor from
  overcurrent. Do not rely on it as a safety layer.
- Speed is estimated from back-EMF, so it is unreliable below roughly 10 % and
  near standstill. The drive reports `BDC_ST_VALID` in the status word for
  exactly this reason — check it before trusting a speed reading.
- The supply voltage reading matters: the estimator divides by it, so a sagging
  rail shifts the reported speed.

## Licence

Proprietary. See `LICENSE`. In short: use it freely in software that controls a
genuine Vosteq BDC_VSD drive, including compiled into your own product; do not
redistribute the source or use it to drive anything else. For anything beyond
that, contact renard@vosteq.tech.
