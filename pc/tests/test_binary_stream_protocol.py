from __future__ import annotations

import struct
import unittest

from pc.binary_stream_protocol import (
    LINK_DIAGNOSTICS_TYPE,
    TELEMETRY_TYPE,
    TELEMETRY_BATCH_TYPE,
    BinaryFrame,
    MixedStreamParser,
    StreamError,
    encode_test_frame,
)


class BinaryStreamProtocolTests(unittest.TestCase):
    def test_fragmented_mixed_stream_round_trip(self):
        telemetry_payload = struct.pack("<HIhhhihHiBH", 42, 123456, 1000, 973, -12, 2450, 500, 321, 12340, 0, 500)
        frame = encode_test_frame(TELEMETRY_TYPE, 7, telemetry_payload)
        stream = b"ACK,id=8,name=START_TEST,detail=TEST_ACCEPTED\n" + frame + b"EVENT,level=INFO,name=TEST_COMPLETE,detail=TARGET_ZERO\n"
        parser = MixedStreamParser()
        records = []
        for index in range(0, len(stream), 3):
            records.extend(parser.feed(stream[index:index + 3]))

        self.assertEqual([kind for kind, _ in records], ["ascii", "binary", "ascii"])
        binary = records[1][1]
        self.assertIsInstance(binary, BinaryFrame)
        assert isinstance(binary, BinaryFrame)
        self.assertEqual(binary.frame_sequence, 7)
        self.assertEqual(binary.values["seq"], 42)
        self.assertEqual(binary.values["target_iq_ma"], 1000)
        self.assertEqual(binary.values["iq_ma"], 973)
        self.assertEqual(binary.values["id_ma"], -12)
        self.assertEqual(binary.values["velocity_mrad_s"], 2450)
        self.assertEqual(binary.values["effort_milli"], 500)
        self.assertEqual(binary.values["thread_force_raw_adc"], 321)
        self.assertEqual(binary.values["thread_force_mN"], 12340)
        self.assertEqual(binary.values["mks_last_control_seq"], 500)


    def test_extended_telemetry_with_two_imus_round_trip(self):
        telemetry_payload = struct.pack(
            "<HIhhhihHiBHB12hii",
            77, 2000, 1200, 1180, -5, 900, 600, 250, 8200, 0, 450,
            0x1F,
            100, -200, 300, 400, -500, 16000,
            -100, 200, -300, -400, 500, 15800,
            42500, -1250,
        )
        records = MixedStreamParser().feed(
            encode_test_frame(TELEMETRY_TYPE, 12, telemetry_payload)
        )
        frame = records[0][1]
        assert isinstance(frame, BinaryFrame)
        self.assertEqual(frame.values["seq"], 77)
        self.assertEqual(frame.values["imu_status"], 0x1F)
        self.assertEqual(frame.values["thigh_imu_ok"], 1)
        self.assertEqual(frame.values["shank_imu_ok"], 1)
        self.assertEqual(frame.values["knee_angle_valid"], 1)
        self.assertEqual(frame.values["thigh_ay_raw"], -500)
        self.assertEqual(frame.values["shank_az_raw"], 15800)
        self.assertEqual(frame.values["knee_angle_mdeg"], 42500)
        self.assertEqual(frame.values["knee_speed_mdeg_s"], -1250)

    def test_telemetry_batch_round_trip(self):
        sample_a = struct.pack("<HIhhhihHiBH", 41, 1000, 1500, 1490, 10, 1200, 750, 200, 5500, 0, 300)
        sample_b = struct.pack("<HIhhhihHiBH", 42, 1010, 1500, 1492, 9, 1210, 750, 201, 5600, 0, 301)
        payload = bytes([2]) + sample_a + sample_b
        records = MixedStreamParser().feed(
            encode_test_frame(TELEMETRY_BATCH_TYPE, 9, payload)
        )
        frame = records[0][1]
        assert isinstance(frame, BinaryFrame)
        self.assertEqual(frame.frame_type, "TELEMETRY_BATCH")
        self.assertEqual(frame.values["sample_count"], 2)
        self.assertEqual(frame.values["samples"][0]["seq"], 41)
        self.assertEqual(frame.values["samples"][1]["iq_ma"], 1492)
        self.assertEqual(frame.values["samples"][1]["velocity_mrad_s"], 1210)

    def test_multiple_binary_frames_in_one_chunk(self):
        payload = struct.pack("<HIhhhihHiBH", 1, 10, 0, 0, 0, 0, 0, 0, 0, 0, 5)
        data = encode_test_frame(TELEMETRY_TYPE, 1, payload) + encode_test_frame(TELEMETRY_TYPE, 2, payload)
        records = MixedStreamParser().feed(data)
        self.assertEqual([record[1].frame_sequence for record in records], [1, 2])

    def test_crc_error_is_reported_without_losing_following_ascii(self):
        payload = struct.pack("<HIhhhihHiBH", 1, 10, 0, 0, 0, 0, 0, 0, 0, 0, 5)
        frame = bytearray(encode_test_frame(TELEMETRY_TYPE, 1, payload))
        frame[-3] ^= 0x01
        records = MixedStreamParser().feed(bytes(frame) + b"ACK,id=1,name=HELLO,detail=OK\n")
        self.assertIsInstance(records[0][1], StreamError)
        self.assertEqual(records[-1][0], "ascii")

    def test_link_diagnostics_payload(self):
        values = (
            1000, 10, 100, 0, 10000, 0, 0, 10, 100, 0, 0, 5, 20, 0, 20, 20, 0, 0
        )
        payload = struct.pack("<IHIHHHHHIHHHHIIIIH", *values)
        records = MixedStreamParser().feed(encode_test_frame(LINK_DIAGNOSTICS_TYPE, 3, payload))
        frame = records[0][1]
        assert isinstance(frame, BinaryFrame)
        self.assertEqual(frame.frame_type, "LINK_DIAGNOSTICS")
        self.assertEqual(frame.values["uno_control_frames_sent"], 100)
        self.assertEqual(frame.values["mks_control_frames_received"], 100)


if __name__ == "__main__":
    unittest.main()
