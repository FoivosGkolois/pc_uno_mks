# Binary protocol V3 — protocol simplification step 1

The byte-identical source of truth remains `BinaryLinkProtocol.h` in both firmware folders.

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

- `HELLO_REQ`
- `SAFE_SYNC_REQ`
- `CONFIG_INIT_REQ`
- `INIT_FOC_REQ`
- `APPLY_PI_REQ`
- `ENABLE_REQ`
- `STOP_REQ`
- `RESET_FAULT_REQ`
- `CONTROL_CMD`
- `RECEIPT_ACK`
- `LINK_DIAGNOSTICS_REQ`

`STATUS_REQ / STATUS` no longer exist.

`START_TEST` and `ABORT_TEST` remain PC→UNO Q ASCII commands. The UNO Q converts the test state into 100 Hz `CONTROL_CMD` frames.

## Startup state snapshot

`HELLO_RESP` contains:

- board ID,
- protocol version,
- maximum wire-frame size,
- capabilities,
- runtime state,
- initialized flag,
- motor-enabled flag,
- fault code.

This one startup snapshot replaces the removed `STATUS_REQ / STATUS` transaction without losing reconnect-state information.

## Link diagnostics

The MKS no longer publishes periodic link-diagnostic frames.

At the end of a normal or aborted test:

```text
UNO Q → LINK_DIAGNOSTICS_REQ
MKS   → LINK_DIAGNOSTICS
```

The UNO Q then forwards one combined diagnostics frame to the PC logger. No diagnostics stream runs in idle or during the test.

## Reliability retained in this step

- One normal request is outstanding at a time.
- Critical MKS responses still use the existing bounded reliable-response mechanism.
- Telemetry and link diagnostics are not acknowledged.
- Telemetry remains sequence-numbered and best-effort.
- COBS and CRC reject corrupted frames and allow resynchronization.

Removal of `RECEIPT_ACK` is intentionally deferred to protocol simplification step 2.
