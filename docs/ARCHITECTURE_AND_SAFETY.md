# Architecture and safety — V3 deterministic runtime

## Ownership

### PC
- Owns configuration entry, operator actions, logging and visualization.
- Sends one `START_TEST` request containing effort, hold duration, test Iq limit and slew; it does not stream current targets.
- The ENABLE Iq limit is the MKS hard ceiling. A test may use the same or a lower limit, never a higher one.
- Runs a background 10 Hz session keepalive only while enabled.

### UNO Q USB service
- Sole owner of USB `Serial`.
- Parses PC commands and drains PC-facing output.
- Never writes to the MKS UART.

### UNO Q link/control task
- Sole owner of `Serial3` to MKS.
- Runs independently from the USB service.
- Sends a 100 Hz `CONTROL_CMD` stream.
- Owns effort mapping, slew and timed-test state.
- Owns normal command transactions, retries, STOP priority and link supervision.

### MKS ESP32
- Owns motor driver, encoder, current sensing, SimpleFOC and current PI.
- Owns final motor enable/disable and command watchdog.
- The fast FOC task performs no UART writes.

## Shared data between UNO Q contexts

Only bounded structures are shared:
- PC command FIFO: 8 entries.
- Priority STOP mailbox: 1 entry.
- Critical PC-output FIFO: 32 entries.
- Latest telemetry slot: 1 entry.
- PC keepalive timestamp: 1 value.

All are protected by one mutex. No dynamic allocation is used.

## Timed-test state machine

`IDLE → RAMP_UP → HOLD → RAMP_DOWN → IDLE`

- `TEST_STARTED` is emitted only on the same 100 Hz cycle in which the first test control frame is successfully written to the MKS link.
- `HOLD` begins only when the internally applied target reaches the requested target and that control frame is successfully written.
- Hold duration is measured only in `HOLD`.
- Normal completion reaches zero through the configured slew.
- `ABORT_TEST` performs ramp-to-zero.
- `STOP`, PC timeout, MKS link timeout or fault cancels the test and requests immediate disable.

## Watchdogs

1. **MKS startup command watchdog: 500 ms**
   - Active after `motor.enable()` until the first valid `CONTROL_CMD`.
2. **MKS rolling command watchdog: 200 ms**
   - Active after the first valid command.
3. **UNO Q PC-session watchdog: 1 s**
   - Active during `ENABLE_PENDING` and `ENABLED`.
   - Keepalive is generated independently from GUI rendering.
4. **UNO Q MKS receive watchdog**
   - Minimum 500 ms.
   - Automatically scales to `3 × telemetry period + 100 ms` so a legal slow telemetry setting cannot create a false fault.

## Required invariants

- Motor disabled at boot and after FOC init.
- Enable always starts with target zero.
- No USB operation can delay the 100 Hz MKS stream.
- One normal MKS transaction is outstanding at a time.
- STOP bypasses the normal command queue.
- Telemetry is best-effort; critical responses are reliable and bounded.
- Unsolicited reliable MKS events use unique sequence numbers, so one event cannot overwrite another pending event.
- Corrupt binary frames are rejected by COBS/CRC without changing target.
- A communication fault never clears a latched motor fault silently.
