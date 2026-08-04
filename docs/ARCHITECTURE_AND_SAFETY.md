# Architecture and safety — UNO R4 WiFi gateway

## Runtime ownership

### PC / USB service
- Uses `Serial` over USB-C.
- Receives ASCII commands.
- Sends ACK/NACK/events and compact binary telemetry.
- Stores test data on the PC; the R4 does not retain a full trial in RAM.

### UNO R4 cooperative gateway
- Uses `Serial1` on D1/TX and D0/RX for the MKS link.
- Runs one non-blocking cooperative loop.
- Services MKS/STOP/watchdogs before PC output.
- Sends the active `CONTROL_CMD` at 100 Hz.
- Maintains only a small bounded live telemetry queue.

### MKS actuator controller
- Owns AS5600, current sensing, SimpleFOC, PWM and hard output disable.
- Enforces its independent command watchdog.

## Safety invariants

1. Motor disabled at boot.
2. CONFIG and INIT_FOC must complete before ENABLE.
3. ENABLE starts at zero target.
4. STOP has priority over normal commands.
5. PC command timeout requests STOP/DISABLE.
6. R4–MKS link timeout requests STOP/DISABLE.
7. MKS command timeout independently disables output.
8. Faults do not auto-clear and the motor does not auto-enable.
9. Test telemetry loss never changes the motor command path.

## Memory policy

- No full-test capture buffer in R4 RAM.
- No large USB transmission batches.
- Small bounded queues only.
- Telemetry sequence numbers expose any dropped samples.
