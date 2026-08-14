from __future__ import annotations

from dataclasses import dataclass
import struct

PROTOCOL_VERSION = 1
MARKER = 0xA5
MAX_ENCODED_FRAME = 128

TELEMETRY_TYPE = 1
LINK_DIAGNOSTICS_TYPE = 2
TELEMETRY_BATCH_TYPE = 3

_TELEMETRY_V1 = struct.Struct("<HIhhhihHiBH")
_TELEMETRY = struct.Struct("<HIhhhihHiBHB12hii")
_TELEMETRY_BATCH_MAX_SAMPLES = 3
_LINK_DIAGNOSTICS = struct.Struct("<IHIHHHHHIHHHHIIIIH")

FAULT_NAMES = {
    0: "NONE",
    1: "COMMAND_TIMEOUT",
    2: "INIT_FAILED",
    3: "INTERNAL_ERROR",
}


@dataclass(frozen=True)
class BinaryFrame:
    frame_type: str
    frame_sequence: int
    values: dict[str, int | str]


@dataclass(frozen=True)
class StreamError:
    code: str
    detail: str


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def cobs_encode(data: bytes) -> bytes:
    output = bytearray([0])
    code_index = 0
    code = 1
    for value in data:
        if value == 0:
            output[code_index] = code
            code_index = len(output)
            output.append(0)
            code = 1
        else:
            output.append(value)
            code += 1
            if code == 0xFF:
                output[code_index] = code
                code_index = len(output)
                output.append(0)
                code = 1
    output[code_index] = code
    return bytes(output)


def cobs_decode(data: bytes) -> bytes:
    if not data:
        raise ValueError("empty COBS frame")
    output = bytearray()
    index = 0
    while index < len(data):
        code = data[index]
        if code == 0:
            raise ValueError("zero byte inside COBS frame")
        index += 1
        end = index + code - 1
        if end > len(data):
            raise ValueError("truncated COBS block")
        output.extend(data[index:end])
        index = end
        if code != 0xFF and index < len(data):
            output.append(0)
    return bytes(output)


def encode_test_frame(frame_type: int, frame_sequence: int, payload: bytes) -> bytes:
    """Used by tests and replay tools; the UNO R4 uses the matching C++ encoder."""
    if len(payload) > 64:
        raise ValueError("payload too large")
    raw = struct.pack("<BBHB", PROTOCOL_VERSION, frame_type, frame_sequence & 0xFFFF, len(payload)) + payload
    raw += struct.pack("<H", crc16_ccitt_false(raw))
    return b"\x00" + bytes([MARKER]) + cobs_encode(raw) + b"\x00"



def _telemetry_values_v1(values: tuple[int, ...]) -> dict[str, int | str]:
    (mks_sequence, t_ms, target_iq_ma, iq_ma, id_ma, velocity_mrad_s,
     effort_milli, thread_force_raw_adc, thread_force_mN, fault_code,
     last_control_seq) = values
    return {
        "seq": mks_sequence,
        "t_ms": t_ms,
        "target_iq_ma": target_iq_ma,
        "iq_ma": iq_ma,
        "id_ma": id_ma,
        "velocity_mrad_s": velocity_mrad_s,
        "effort_milli": effort_milli,
        "thread_force_raw_adc": thread_force_raw_adc,
        "thread_force_mN": thread_force_mN,
        "fault_code": fault_code,
        "fault": FAULT_NAMES.get(fault_code, f"UNKNOWN_{fault_code}"),
        "mks_last_control_seq": last_control_seq,
        "imu_status": 0,
        "knee_angle_mdeg": 0,
        "knee_speed_mdeg_s": 0,
    }


def _telemetry_values(values: tuple[int, ...]) -> dict[str, int | str]:
    (mks_sequence, t_ms, target_iq_ma, iq_ma, id_ma, velocity_mrad_s,
     effort_milli, thread_force_raw_adc, thread_force_mN, fault_code,
     last_control_seq, imu_status,
     thigh_gx_raw, thigh_gy_raw, thigh_gz_raw,
     thigh_ax_raw, thigh_ay_raw, thigh_az_raw,
     shank_gx_raw, shank_gy_raw, shank_gz_raw,
     shank_ax_raw, shank_ay_raw, shank_az_raw,
     knee_angle_mdeg, knee_speed_mdeg_s) = values
    result = {
        "seq": mks_sequence,
        "t_ms": t_ms,
        "target_iq_ma": target_iq_ma,
        "iq_ma": iq_ma,
        "id_ma": id_ma,
        "velocity_mrad_s": velocity_mrad_s,
        "effort_milli": effort_milli,
        "thread_force_raw_adc": thread_force_raw_adc,
        "thread_force_mN": thread_force_mN,
        "fault_code": fault_code,
        "fault": FAULT_NAMES.get(fault_code, f"UNKNOWN_{fault_code}"),
        "mks_last_control_seq": last_control_seq,
        "imu_status": imu_status,
        "thigh_gx_raw": thigh_gx_raw,
        "thigh_gy_raw": thigh_gy_raw,
        "thigh_gz_raw": thigh_gz_raw,
        "thigh_ax_raw": thigh_ax_raw,
        "thigh_ay_raw": thigh_ay_raw,
        "thigh_az_raw": thigh_az_raw,
        "shank_gx_raw": shank_gx_raw,
        "shank_gy_raw": shank_gy_raw,
        "shank_gz_raw": shank_gz_raw,
        "shank_ax_raw": shank_ax_raw,
        "shank_ay_raw": shank_ay_raw,
        "shank_az_raw": shank_az_raw,
        "knee_angle_mdeg": knee_angle_mdeg,
        "knee_speed_mdeg_s": knee_speed_mdeg_s,
    }
    result.update({
        "thigh_imu_configured": 1 if imu_status & 0x01 else 0,
        "thigh_imu_ok": 1 if imu_status & 0x02 else 0,
        "shank_imu_configured": 1 if imu_status & 0x04 else 0,
        "shank_imu_ok": 1 if imu_status & 0x08 else 0,
        "knee_angle_valid": 1 if imu_status & 0x10 else 0,
    })
    return result


def decode_binary_frame(encoded: bytes) -> BinaryFrame:
    raw = cobs_decode(encoded)
    if len(raw) < 7:
        raise ValueError("binary frame too short")
    version, frame_type, frame_sequence, payload_length = struct.unpack_from("<BBHB", raw, 0)
    if version != PROTOCOL_VERSION:
        raise ValueError(f"unsupported version {version}")
    expected_length = 5 + payload_length + 2
    if len(raw) != expected_length:
        raise ValueError("binary frame length mismatch")
    expected_crc = crc16_ccitt_false(raw[:-2])
    received_crc = struct.unpack_from("<H", raw, len(raw) - 2)[0]
    if expected_crc != received_crc:
        raise ValueError("CRC mismatch")
    payload = raw[5:-2]

    if frame_type == TELEMETRY_TYPE:
        if len(payload) == _TELEMETRY.size:
            values = _telemetry_values(_TELEMETRY.unpack(payload))
        elif len(payload) == _TELEMETRY_V1.size:
            # Backward-compatible replay of pre-IMU characterization recordings.
            values = _telemetry_values_v1(_TELEMETRY_V1.unpack(payload))
        else:
            raise ValueError("telemetry payload size mismatch")
        return BinaryFrame(
            frame_type="TELEMETRY",
            frame_sequence=frame_sequence,
            values=values,
        )

    if frame_type == TELEMETRY_BATCH_TYPE:
        if not payload:
            raise ValueError("telemetry batch payload is empty")
        sample_count = payload[0]
        if sample_count < 1 or sample_count > _TELEMETRY_BATCH_MAX_SAMPLES:
            raise ValueError("telemetry batch sample count invalid")
        if len(payload) == 1 + sample_count * _TELEMETRY.size:
            sample_struct = _TELEMETRY
            value_decoder = _telemetry_values
        elif len(payload) == 1 + sample_count * _TELEMETRY_V1.size:
            sample_struct = _TELEMETRY_V1
            value_decoder = _telemetry_values_v1
        else:
            raise ValueError("telemetry batch payload size mismatch")
        samples = []
        offset = 1
        for _ in range(sample_count):
            samples.append(value_decoder(sample_struct.unpack_from(payload, offset)))
            offset += sample_struct.size
        return BinaryFrame(
            frame_type="TELEMETRY_BATCH",
            frame_sequence=frame_sequence,
            values={"sample_count": sample_count, "samples": samples},
        )

    if frame_type == LINK_DIAGNOSTICS_TYPE:
        if len(payload) != _LINK_DIAGNOSTICS.size:
            raise ValueError("link diagnostics payload size mismatch")
        values = _LINK_DIAGNOSTICS.unpack(payload)
        keys = (
            "t_ms",
            "uno_last_control_seq_sent",
            "uno_control_frames_sent",
            "uno_control_frames_late",
            "uno_max_control_gap_us",
            "uno_link_tx_errors",
            "uno_mks_rx_error_total",
            "mks_last_control_seq_received",
            "mks_control_frames_received",
            "mks_rx_error_total",
            "mks_tx_errors",
            "mks_command_age_ms",
            "mks_telemetry_last_seq",
            "mks_telemetry_gaps",
            "usb_binary_frames_produced",
            "usb_binary_frames_sent",
            "usb_binary_frames_dropped",
            "usb_critical_drops",
        )
        return BinaryFrame(
            frame_type="LINK_DIAGNOSTICS",
            frame_sequence=frame_sequence,
            values=dict(zip(keys, values, strict=True)),
        )

    raise ValueError(f"unknown binary frame type {frame_type}")


class MixedStreamParser:
    """Parses ASCII lines and marker-delimited COBS frames from one USB stream."""

    def __init__(self, max_ascii: int = 512):
        self.max_ascii = max_ascii
        self.ascii_buffer = bytearray()
        self.binary_buffer = bytearray()
        self.after_zero = False
        self.in_binary = False
        self.drop_binary_until_delimiter = False

    def feed(self, data: bytes) -> list[tuple[str, str | BinaryFrame | StreamError]]:
        records: list[tuple[str, str | BinaryFrame | StreamError]] = []
        for value in data:
            if self.in_binary:
                if value == 0:
                    if self.drop_binary_until_delimiter:
                        records.append(("error", StreamError("BINARY_OVERFLOW", "frame exceeded parser capacity")))
                    elif self.binary_buffer:
                        try:
                            records.append(("binary", decode_binary_frame(bytes(self.binary_buffer))))
                        except ValueError as exc:
                            code = "BINARY_CRC" if "CRC" in str(exc) else "BINARY_FORMAT"
                            records.append(("error", StreamError(code, str(exc))))
                    self.binary_buffer.clear()
                    self.in_binary = False
                    self.drop_binary_until_delimiter = False
                    self.after_zero = True
                elif not self.drop_binary_until_delimiter:
                    if len(self.binary_buffer) >= MAX_ENCODED_FRAME:
                        self.binary_buffer.clear()
                        self.drop_binary_until_delimiter = True
                    else:
                        self.binary_buffer.append(value)
                continue

            if self.after_zero:
                if value == MARKER:
                    self.in_binary = True
                    self.after_zero = False
                    self.binary_buffer.clear()
                    continue
                if value == 0:
                    continue
                self.after_zero = False
                self._feed_ascii(value, records)
                continue

            if value == 0:
                if self.ascii_buffer:
                    records.append(("error", StreamError("ASCII_TRUNCATED", "zero delimiter inside ASCII record")))
                    self.ascii_buffer.clear()
                self.after_zero = True
            else:
                self._feed_ascii(value, records)
        return records

    def _feed_ascii(
        self,
        value: int,
        records: list[tuple[str, str | BinaryFrame | StreamError]],
    ) -> None:
        if value == 10:
            line = self.ascii_buffer.rstrip(b"\r").decode("utf-8", errors="replace")
            self.ascii_buffer.clear()
            if line:
                records.append(("ascii", line))
            return
        if len(self.ascii_buffer) >= self.max_ascii:
            self.ascii_buffer.clear()
            records.append(("error", StreamError("ASCII_OVERFLOW", "ASCII line exceeded parser capacity")))
            return
        self.ascii_buffer.append(value)
