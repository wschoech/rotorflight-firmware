import json
import struct
import sys
import unittest
from pathlib import Path


REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "src" / "utils"))

import blackbox_tlv_parser as tlv


def record(tag, value_type, payload=b""):
    return struct.pack("<HHH", tag, value_type, len(payload)) + payload


class BlackboxTlvParserTest(unittest.TestCase):
    def test_decodes_scalar_string_and_marker_records(self):
        data = b"".join([
            record(0x0102, tlv.TlvType.UINT16, struct.pack("<H", 2048)),
            record(0x0006, tlv.TlvType.STRING, b"heli"),
            record(0xFFFF, tlv.TlvType.MARKER),
        ])

        records = list(tlv.parse_tlv_records(data))

        self.assertEqual([r.tag_name for r in records], [
            "BB_TLV_TAG_ACC_1G",
            "BB_TLV_TAG_CRAFT_NAME",
            "BB_TLV_TAG_END_OF_HEADERS",
        ])
        self.assertEqual(records[0].value, 2048)
        self.assertEqual(records[1].value, "heli")
        self.assertIsNone(records[2].value)

    def test_decodes_firmware_log_header_before_frame_data(self):
        data = b"".join([
            tlv.BLACKBOX_TLV_MAGIC,
            struct.pack("<H", 3),
            record(0x0006, tlv.TlvType.STRING, b"heli"),
            record(0xFFFF, tlv.TlvType.MARKER),
            b"frame data is not TLV",
        ])

        parsed = list(tlv.parse_tlv_records(data, stop_at_end=True))

        self.assertEqual([(r.offset, r.tag_name, r.value) for r in parsed], [
            (9, "BB_TLV_TAG_CRAFT_NAME", "heli"),
            (19, "BB_TLV_TAG_END_OF_HEADERS", None),
        ])

    def test_rejects_full_log_without_end_marker(self):
        prefix = tlv.BLACKBOX_TLV_MAGIC + struct.pack("<H", 3)
        for suffix in (b"", record(0x0006, tlv.TlvType.STRING, b"heli")):
            for stop_at_end in (False, True):
                with self.subTest(suffix=suffix, stop_at_end=stop_at_end):
                    with self.assertRaises(tlv.TlvParseError):
                        list(tlv.parse_tlv_records(prefix + suffix, stop_at_end=stop_at_end))

    def test_accepts_bare_tlv_stream_without_end_marker(self):
        data = record(0x0103, tlv.TlvType.UINT8, b"\x02")

        parsed = list(tlv.parse_tlv_records(data, stop_at_end=True))

        self.assertEqual([(r.tag_name, r.value) for r in parsed], [
            ("BB_TLV_TAG_INITIAL_PID_PROFILE", 2),
        ])

    def test_can_continue_after_end_marker(self):
        data = b"".join([
            tlv.BLACKBOX_TLV_MAGIC,
            struct.pack("<H", 3),
            record(0xFFFF, tlv.TlvType.MARKER),
            record(0x0104, tlv.TlvType.UINT8, b"\x03"),
        ])

        parsed = list(tlv.parse_tlv_records(data, stop_at_end=False))

        self.assertEqual([(r.tag_name, r.value) for r in parsed], [
            ("BB_TLV_TAG_END_OF_HEADERS", None),
            ("BB_TLV_TAG_INITIAL_RATE_PROFILE", 3),
        ])

    def test_rejects_malformed_end_marker(self):
        prefix = tlv.BLACKBOX_TLV_MAGIC + struct.pack("<H", 3)
        malformed_markers = (
            record(0xFFFF, tlv.TlvType.UINT8, b"\x00"),
            record(0xFFFF, tlv.TlvType.MARKER, b"\x00"),
        )

        for marker in malformed_markers:
            for stop_at_end in (False, True):
                with self.subTest(marker=marker, stop_at_end=stop_at_end):
                    with self.assertRaisesRegex(
                        tlv.TlvParseError,
                        "END_OF_HEADERS must use MARKER type with empty payload",
                    ):
                        list(tlv.parse_tlv_records(prefix + marker, stop_at_end=stop_at_end))

    def test_rejects_incomplete_or_unsupported_firmware_version(self):
        for suffix in (b"", b"\x03"):
            with self.subTest(suffix=suffix):
                with self.assertRaisesRegex(tlv.TlvParseError, "truncated Blackbox version"):
                    list(tlv.parse_tlv_records(tlv.BLACKBOX_TLV_MAGIC + suffix))

        with self.assertRaisesRegex(tlv.TlvParseError, "unsupported Blackbox version"):
            list(tlv.parse_tlv_records(tlv.BLACKBOX_TLV_MAGIC + struct.pack("<H", 4)))

    def test_decodes_indexed_rpm_notch_tags(self):
        data = b"".join([
            record(0x0551, tlv.TlvType.UINT8, b"\x05"),
            record(0x05CF, tlv.TlvType.INT16, struct.pack("<h", -32)),
        ])

        parsed = list(tlv.parse_tlv_records(data))

        self.assertEqual([(r.tag_name, r.value) for r in parsed], [
            ("BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_PITCH_1", 5),
            ("BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_YAW_15", -32),
        ])

    def test_decodes_rate_profile_tags_from_stride_range(self):
        tag = tlv.RATE_PROFILE_BASE_TAGS["BB_TLV_TAG_RC_RATE_ROLL"] + 2 * tlv.RATE_PROFILE_TAG_STRIDE + 1
        data = record(tag, tlv.TlvType.UINT8, struct.pack("<B", 117))

        parsed = list(tlv.parse_tlv_records(data))[0]

        self.assertEqual(parsed.value, 117)
        self.assertEqual(parsed.tag_name, "BB_TLV_TAG_RC_RATE_PITCH")
        self.assertEqual(parsed.profile, {
            "kind": "rate",
            "index": 2,
            "field": "rc_rate",
            "axis": "pitch",
        })

    def test_decodes_pid_profile_tags_from_stride_range(self):
        tag = tlv.PID_PROFILE_BASE_TAGS["BB_TLV_TAG_YAW_TTA_LIMIT"] + 3 * tlv.PID_PROFILE_TAG_STRIDE
        data = record(tag, tlv.TlvType.UINT8, struct.pack("<B", 88))

        parsed = list(tlv.parse_tlv_records(data))[0]

        self.assertEqual(parsed.value, 88)
        self.assertEqual(parsed.tag_name, "BB_TLV_TAG_YAW_TTA_LIMIT")
        self.assertEqual(parsed.profile, {
            "kind": "pid",
            "index": 3,
            "field": "yaw_tta_limit",
        })

    def test_decodes_pid_profile_master_gain_tags(self):
        data = b"".join([
            record(0x0FE1, tlv.TlvType.UINT8, struct.pack("<B", 125)),
            record(0x0FE2, tlv.TlvType.UINT8, struct.pack("<B", 75)),
        ])

        parsed = list(tlv.parse_tlv_records(data))

        self.assertEqual([(r.tag_name, r.value) for r in parsed], [
            ("BB_TLV_TAG_CYCLIC_MASTER_GAIN", 125),
            ("BB_TLV_TAG_YAW_MASTER_GAIN", 75),
        ])
        self.assertEqual(parsed[0].profile, {
            "kind": "pid",
            "index": 2,
            "field": "cyclic_master_gain",
        })
        self.assertEqual(parsed[1].profile, {
            "kind": "pid",
            "index": 2,
            "field": "yaw_master_gain",
        })

    def test_pid_profile_tags_are_not_misclassified_as_rate_profiles(self):
        data = record(tlv.PID_PROFILE_BASE_TAGS["BB_TLV_TAG_ROLL_PID_P"], tlv.TlvType.UINT16, struct.pack("<H", 44))

        parsed = list(tlv.parse_tlv_records(data))[0]

        self.assertEqual(parsed.tag_name, "BB_TLV_TAG_ROLL_PID_P")
        self.assertEqual(parsed.profile, {
            "kind": "pid",
            "index": 0,
            "field": "roll_pid_p",
        })

    def test_decodes_pid_profile_axis_fields_with_nonzero_base_offsets(self):
        tag = tlv.PID_PROFILE_BASE_TAGS["BB_TLV_TAG_ITERM_RELAX_CUTOFF_ROLL"] + tlv.PID_PROFILE_TAG_STRIDE + 2
        data = record(tag, tlv.TlvType.UINT8, struct.pack("<B", 35))

        parsed = list(tlv.parse_tlv_records(data))[0]

        self.assertEqual(parsed.tag_name, "BB_TLV_TAG_ITERM_RELAX_CUTOFF_YAW")
        self.assertEqual(parsed.profile, {
            "kind": "pid",
            "index": 1,
            "field": "iterm_relax_cutoff",
            "axis": "yaw",
        })

    def test_rejects_truncated_record_payload(self):
        data = struct.pack("<HHH", 0x0102, tlv.TlvType.UINT16, 2) + b"\x00"

        with self.assertRaisesRegex(tlv.TlvParseError, "truncated TLV payload"):
            list(tlv.parse_tlv_records(data))

    def test_json_rows_are_serializable(self):
        data = record(0x0210, tlv.TlvType.INT16, struct.pack("<h", -14))

        rows = [r.to_dict() for r in tlv.parse_tlv_records(data)]

        self.assertEqual(json.loads(json.dumps(rows))[0]["value"], -14)


if __name__ == "__main__":
    unittest.main()
