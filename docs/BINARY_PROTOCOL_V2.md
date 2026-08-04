# Binary protocol V2 — retained by Runtime V3

Runtime V3 does not replace the proven embedded binary framing.
The byte-identical source of truth is `BinaryLinkProtocol.h` in both firmware folders.

## Frame

```text
COBS(
  version:u8
  type:u8
  sequence:u16 little-endian
  payload_length:u8
  flags:u8
  payload:0..40 bytes
  CRC16-CCITT-FALSE:u16 little-endian
) + 0x00
```

Maximum wire frame: 50 bytes.

## Main requests

- `SYNC_REQ`
- `CONFIG_INIT_REQ`
- `INIT_FOC_REQ`
- `APPLY_PI_REQ`
- `ENABLE_REQ`
- `STOP_REQ`
- `RESET_FAULT_REQ`
- `CONTROL_CMD`

## Main responses

- `SYNC_RESP`
- `ACK` / `NACK`
- `INIT_STARTED` / `INIT_PROGRESS` / `INIT_RESULT`
- `TELEMETRY`
- `EVENT`
- `LINK_DIAGNOSTICS`

`START_TEST` and `ABORT_TEST` are PC→UNO Q ASCII commands. They are not sent to MKS.
The UNO Q converts the test state into 100 Hz `CONTROL_CMD` frames.

## Reliability

- One normal request is outstanding at a time.
- If a response is lost, UNO retries the original request; MKS replays its cached response for the duplicate sequence.
- FOC initialization is event-based; no periodic status polling during alignment.
- Telemetry is not acknowledged and is sequence-numbered.
- COBS delimiter and CRC permit rejection and resynchronization after corruption.

## Runtime events added without changing framing

- `COMMAND_TIMEOUT`
- `LINK_UNCONFIRMED`
- `STARTUP_MISSED_TICKS`
