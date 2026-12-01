#!/usr/bin/env python3
"""Parse Rotorflight Blackbox TLV header records."""

from __future__ import annotations

import argparse
import json
import struct
import sys
from dataclasses import dataclass
from enum import IntEnum
from pathlib import Path
from typing import Any, BinaryIO, Iterable


BLACKBOX_TLV_MAGIC = b"RTFLBBL"
BLACKBOX_DATA_VERSION = 3

RATE_PROFILE_TAG_STRIDE = 0x0100
PID_PROFILE_TAG_STRIDE = 0x0100
MAX_RATE_PROFILE_COUNT = 6
MAX_PID_PROFILE_COUNT = 6


class TlvType(IntEnum):
    UINT8 = 0
    UINT16 = 1
    UINT32 = 2
    INT8 = 3
    INT16 = 4
    INT32 = 5
    STRING = 6
    RAW = 7
    MARKER = 8


class TlvParseError(ValueError):
    pass


TAG_NAMES = {
    0x0001: "BB_TLV_TAG_FIRMWARE_TYPE",
    0x0002: "BB_TLV_TAG_FIRMWARE_REVISION",
    0x0003: "BB_TLV_TAG_FIRMWARE_DATE",
    0x0004: "BB_TLV_TAG_BOARD_INFO",
    0x0005: "BB_TLV_TAG_LOG_START_DATETIME",
    0x0006: "BB_TLV_TAG_CRAFT_NAME",
    0x0010: "BB_TLV_TAG_I_INTERVAL",
    0x0011: "BB_TLV_TAG_P_INTERVAL",
    # Older version-3 writers emitted this redundant tag; new writers omit it.
    0x0012: "BB_TLV_TAG_P_RATIO",
    0x0020: "BB_TLV_TAG_FIELD_DEF_MAIN",
    0x0021: "BB_TLV_TAG_FIELD_DEF_GPS_H",
    0x0022: "BB_TLV_TAG_FIELD_DEF_GPS_G",
    0x0023: "BB_TLV_TAG_FIELD_DEF_SLOW",
    0x0100: "BB_TLV_TAG_FEATURES",
    0x0101: "BB_TLV_TAG_GYRO_SCALE",
    0x0102: "BB_TLV_TAG_ACC_1G",
    0x0103: "BB_TLV_TAG_INITIAL_PID_PROFILE",
    0x0104: "BB_TLV_TAG_INITIAL_RATE_PROFILE",
    0x0200: "BB_TLV_TAG_VBAT_SCALE",
    0x0201: "BB_TLV_TAG_VBAT_CELL_VOLTAGE_MIN",
    0x0202: "BB_TLV_TAG_VBAT_CELL_VOLTAGE_WARNING",
    0x0203: "BB_TLV_TAG_VBAT_CELL_VOLTAGE_MAX",
    0x0204: "BB_TLV_TAG_VBAT_REF",
    0x0210: "BB_TLV_TAG_CURRENT_SENSOR_OFFSET",
    0x0211: "BB_TLV_TAG_CURRENT_SENSOR_SCALE",
    0x0220: "BB_TLV_TAG_LOOPTIME",
    0x0221: "BB_TLV_TAG_GYRO_SYNC_DENOM",
    0x0222: "BB_TLV_TAG_PID_PROCESS_DENOM",
    0x0223: "BB_TLV_TAG_FILTER_PROCESS_DENOM",
    0x04F0: "BB_TLV_TAG_DEADBAND",
    0x04F1: "BB_TLV_TAG_YAW_DEADBAND",
    0x0500: "BB_TLV_TAG_GYRO_TO_USE",
    0x0501: "BB_TLV_TAG_GYRO_HARDWARE_LPF",
    0x0502: "BB_TLV_TAG_GYRO_DECIMATION_HZ",
    0x0503: "BB_TLV_TAG_GYRO_LPF1_TYPE",
    0x0504: "BB_TLV_TAG_GYRO_LPF1_STATIC_HZ",
    0x0505: "BB_TLV_TAG_GYRO_LPF1_DYN_MIN_HZ",
    0x0506: "BB_TLV_TAG_GYRO_LPF1_DYN_MAX_HZ",
    0x0507: "BB_TLV_TAG_GYRO_LPF2_TYPE",
    0x0508: "BB_TLV_TAG_GYRO_LPF2_STATIC_HZ",
    0x0510: "BB_TLV_TAG_GYRO_NOTCH1_HZ",
    0x0511: "BB_TLV_TAG_GYRO_NOTCH2_HZ",
    0x0512: "BB_TLV_TAG_GYRO_NOTCH1_CUTOFF",
    0x0513: "BB_TLV_TAG_GYRO_NOTCH2_CUTOFF",
    0x0520: "BB_TLV_TAG_DYN_NOTCH_COUNT",
    0x0521: "BB_TLV_TAG_DYN_NOTCH_Q",
    0x0522: "BB_TLV_TAG_DYN_NOTCH_MIN_HZ",
    0x0523: "BB_TLV_TAG_DYN_NOTCH_MAX_HZ",
    0x0530: "BB_TLV_TAG_DSHOT_BIDIR",
    0x0540: "BB_TLV_TAG_GYRO_RPM_NOTCH_PRESET",
    0x0541: "BB_TLV_TAG_GYRO_RPM_NOTCH_MIN_HZ",
    0x0550: "BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_PITCH_0",
    0x0560: "BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_PITCH_0",
    0x0570: "BB_TLV_TAG_GYRO_RPM_NOTCH_Q_PITCH_0",
    0x0580: "BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_ROLL_0",
    0x0590: "BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_ROLL_0",
    0x05A0: "BB_TLV_TAG_GYRO_RPM_NOTCH_Q_ROLL_0",
    0x05B0: "BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_YAW_0",
    0x05C0: "BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_YAW_0",
    0x05D0: "BB_TLV_TAG_GYRO_RPM_NOTCH_Q_YAW_0",
    0x05E0: "BB_TLV_TAG_ACC_LPF_HZ",
    0x05E1: "BB_TLV_TAG_ACC_HARDWARE",
    0x05E2: "BB_TLV_TAG_BARO_HARDWARE",
    0x05E3: "BB_TLV_TAG_MAG_HARDWARE",
    0x05E4: "BB_TLV_TAG_GYRO_CAL_ON_FIRST_ARM",
    0x05E5: "BB_TLV_TAG_SERIAL_RX_PROVIDER",
    0x0600: "BB_TLV_TAG_USE_UNSYNCED_PWM",
    0x0601: "BB_TLV_TAG_MOTOR_PWM_PROTOCOL",
    0x0602: "BB_TLV_TAG_MOTOR_PWM_RATE",
    0x0603: "BB_TLV_TAG_MINTHROTTLE",
    0x0604: "BB_TLV_TAG_MAXTHROTTLE",
    0x0610: "BB_TLV_TAG_COLLECTIVE_RANGE_MIN",
    0x0611: "BB_TLV_TAG_COLLECTIVE_RANGE_MAX",
    0x0620: "BB_TLV_TAG_DEBUG_MODE",
    0x0621: "BB_TLV_TAG_DEBUG_AXIS",
    0x0622: "BB_TLV_TAG_FIELDS_MASK",
    0xFFFF: "BB_TLV_TAG_END_OF_HEADERS",
}

RATE_PROFILE_BASE_TAGS = {
    "BB_TLV_TAG_RATES_TYPE": 0x0700,
    "BB_TLV_TAG_RC_RATE_ROLL": 0x0710,
    "BB_TLV_TAG_RC_EXPO_ROLL": 0x0720,
    "BB_TLV_TAG_RATE_ROLL": 0x0730,
    "BB_TLV_TAG_RESPONSE_TIME_ROLL": 0x0740,
    "BB_TLV_TAG_ACCEL_LIMIT_ROLL": 0x0750,
}

PID_PROFILE_BASE_TAGS = {
    "BB_TLV_TAG_ROLL_PID_P": 0x0D00,
    "BB_TLV_TAG_ROLL_PID_I": 0x0D01,
    "BB_TLV_TAG_ROLL_PID_D": 0x0D02,
    "BB_TLV_TAG_ROLL_PID_F": 0x0D03,
    "BB_TLV_TAG_ROLL_PID_B": 0x0D04,
    "BB_TLV_TAG_PITCH_PID_P": 0x0D10,
    "BB_TLV_TAG_PITCH_PID_I": 0x0D11,
    "BB_TLV_TAG_PITCH_PID_D": 0x0D12,
    "BB_TLV_TAG_PITCH_PID_F": 0x0D13,
    "BB_TLV_TAG_PITCH_PID_B": 0x0D14,
    "BB_TLV_TAG_YAW_PID_P": 0x0D20,
    "BB_TLV_TAG_YAW_PID_I": 0x0D21,
    "BB_TLV_TAG_YAW_PID_D": 0x0D22,
    "BB_TLV_TAG_YAW_PID_F": 0x0D23,
    "BB_TLV_TAG_YAW_PID_B": 0x0D24,
    "BB_TLV_TAG_LEVEL_ANGLE_STRENGTH": 0x0D30,
    "BB_TLV_TAG_LEVEL_ANGLE_LIMIT": 0x0D31,
    "BB_TLV_TAG_LEVEL_HORIZON_STRENGTH": 0x0D32,
    "BB_TLV_TAG_LEVEL_HORIZON_TRANSITION": 0x0D33,
    "BB_TLV_TAG_GOVERNOR_PID_P": 0x0D40,
    "BB_TLV_TAG_GOVERNOR_PID_I": 0x0D41,
    "BB_TLV_TAG_GOVERNOR_PID_D": 0x0D42,
    "BB_TLV_TAG_GOVERNOR_PID_F": 0x0D43,
    "BB_TLV_TAG_GOVERNOR_GAIN": 0x0D44,
    "BB_TLV_TAG_ROLL_BW_GYRO": 0x0D50,
    "BB_TLV_TAG_PITCH_BW_GYRO": 0x0D51,
    "BB_TLV_TAG_YAW_BW_GYRO": 0x0D52,
    "BB_TLV_TAG_ROLL_BW_DTERM": 0x0D60,
    "BB_TLV_TAG_PITCH_BW_DTERM": 0x0D61,
    "BB_TLV_TAG_YAW_BW_DTERM": 0x0D62,
    "BB_TLV_TAG_ROLL_BW_BTERM": 0x0D70,
    "BB_TLV_TAG_PITCH_BW_BTERM": 0x0D71,
    "BB_TLV_TAG_YAW_BW_BTERM": 0x0D72,
    "BB_TLV_TAG_ITERM_RELAX_TYPE": 0x0D80,
    "BB_TLV_TAG_ITERM_RELAX_CUTOFF_ROLL": 0x0D81,
    "BB_TLV_TAG_ERROR_LIMIT_ROLL": 0x0D90,
    "BB_TLV_TAG_ERROR_DECAY_TIME_CYCLIC": 0x0DA0,
    "BB_TLV_TAG_ERROR_DECAY_LIMIT_CYCLIC": 0x0DA1,
    "BB_TLV_TAG_ERROR_DECAY_TIME_GROUND": 0x0DA2,
    "BB_TLV_TAG_CYCLIC_COUPLING_GAIN": 0x0DB0,
    "BB_TLV_TAG_CYCLIC_COUPLING_RATIO": 0x0DB1,
    "BB_TLV_TAG_CYCLIC_COUPLING_CUTOFF": 0x0DB2,
    "BB_TLV_TAG_YAW_CW_STOP_GAIN": 0x0DC0,
    "BB_TLV_TAG_YAW_CCW_STOP_GAIN": 0x0DC1,
    "BB_TLV_TAG_YAW_PRECOMP_CUTOFF": 0x0DC2,
    "BB_TLV_TAG_YAW_CYCLIC_FF_GAIN": 0x0DC3,
    "BB_TLV_TAG_YAW_COLLECTIVE_FF_GAIN": 0x0DC4,
    "BB_TLV_TAG_YAW_INERTIA_PRECOMP_GAIN": 0x0DC5,
    "BB_TLV_TAG_YAW_INERTIA_PRECOMP_CUTOFF": 0x0DC6,
    "BB_TLV_TAG_YAW_TTA_GAIN": 0x0DC7,
    "BB_TLV_TAG_YAW_TTA_LIMIT": 0x0DC8,
    "BB_TLV_TAG_HSI_GAIN_ROLL": 0x0DD0,
    "BB_TLV_TAG_HSI_GAIN_PITCH": 0x0DD1,
    "BB_TLV_TAG_HSI_LIMIT_ROLL": 0x0DD2,
    "BB_TLV_TAG_HSI_LIMIT_PITCH": 0x0DD3,
    "BB_TLV_TAG_PITCH_COMPENSATION": 0x0DE0,
    "BB_TLV_TAG_CYCLIC_MASTER_GAIN": 0x0DE1,
    "BB_TLV_TAG_YAW_MASTER_GAIN": 0x0DE2,
}


AXES = ("roll", "pitch", "yaw")


@dataclass(frozen=True)
class TlvRecord:
    offset: int
    tag: int
    tag_name: str
    value_type: int
    type_name: str
    size: int
    value: Any
    payload: bytes
    profile: dict[str, Any] | None = None

    def to_dict(self) -> dict[str, Any]:
        row = {
            "offset": self.offset,
            "tag": self.tag,
            "tag_hex": f"0x{self.tag:04X}",
            "tag_name": self.tag_name,
            "type": self.value_type,
            "type_name": self.type_name,
            "size": self.size,
            "value": self.value,
        }
        if self.profile:
            row["profile"] = self.profile
        if isinstance(self.value, bytes):
            row["value"] = self.value.hex()
        if self.value_type == TlvType.RAW:
            row["payload_hex"] = self.payload.hex()
        return row


def parse_tlv_records(data: bytes, stop_at_end: bool = False) -> Iterable[TlvRecord]:
    offset = 0
    needs_end_marker = data.startswith(BLACKBOX_TLV_MAGIC)
    if needs_end_marker:
        offset = len(BLACKBOX_TLV_MAGIC)
        if len(data) - offset < 2:
            raise TlvParseError("truncated Blackbox version")
        version = struct.unpack_from("<H", data, offset)[0]
        if version != BLACKBOX_DATA_VERSION:
            raise TlvParseError(f"unsupported Blackbox version {version}")
        offset += 2

    while offset < len(data):
        if len(data) - offset < 6:
            raise TlvParseError(f"truncated TLV header at offset {offset}")

        record_offset = offset
        tag, value_type, size = struct.unpack_from("<HHH", data, offset)
        offset += 6

        if len(data) - offset < size:
            raise TlvParseError(f"truncated TLV payload at offset {record_offset}")

        payload = data[offset:offset + size]
        offset += size

        if tag == 0xFFFF and (value_type != TlvType.MARKER or size != 0):
            raise TlvParseError("END_OF_HEADERS must use MARKER type with empty payload")

        record = decode_record(record_offset, tag, value_type, size, payload)
        yield record

        if tag == 0xFFFF:
            needs_end_marker = False
            if stop_at_end:
                return

    if needs_end_marker:
        raise TlvParseError("incomplete Blackbox header: missing end-of-headers marker")


def decode_record(offset: int, tag: int, value_type: int, size: int, payload: bytes) -> TlvRecord:
    tag_name, profile = describe_tag(tag)
    type_name = TlvType(value_type).name if value_type in TlvType._value2member_map_ else f"UNKNOWN_{value_type}"
    value = decode_value(value_type, payload)
    return TlvRecord(offset, tag, tag_name, value_type, type_name, size, value, payload, profile)


def decode_value(value_type: int, payload: bytes) -> Any:
    if value_type == TlvType.UINT8:
        return unpack_exact("<B", payload)
    if value_type == TlvType.UINT16:
        return unpack_exact("<H", payload)
    if value_type == TlvType.UINT32:
        return unpack_exact("<I", payload)
    if value_type == TlvType.INT8:
        return unpack_exact("<b", payload)
    if value_type == TlvType.INT16:
        return unpack_exact("<h", payload)
    if value_type == TlvType.INT32:
        return unpack_exact("<i", payload)
    if value_type == TlvType.STRING:
        return payload.decode("utf-8", errors="replace")
    if value_type == TlvType.RAW:
        return payload
    if value_type == TlvType.MARKER:
        if payload:
            raise TlvParseError("marker TLV must have empty payload")
        return None
    return payload


def unpack_exact(fmt: str, payload: bytes) -> int:
    expected_size = struct.calcsize(fmt)
    if len(payload) != expected_size:
        raise TlvParseError(f"{fmt} value requires {expected_size} bytes, got {len(payload)}")
    return struct.unpack(fmt, payload)[0]


def describe_tag(tag: int) -> tuple[str, dict[str, Any] | None]:
    rate = describe_rate_profile_tag(tag)
    if rate:
        return rate

    pid = describe_pid_profile_tag(tag)
    if pid:
        return pid

    # Each RPM notch group occupies 16 consecutive tags starting at its _0 tag.
    rpm_base_name = TAG_NAMES.get(tag & ~0x0F)
    if rpm_base_name and rpm_base_name.startswith("BB_TLV_TAG_GYRO_RPM_NOTCH_") and rpm_base_name.endswith("_0"):
        return f"{rpm_base_name[:-1]}{tag & 0x0F}", None

    return TAG_NAMES.get(tag, f"UNKNOWN_0x{tag:04X}"), None


def describe_rate_profile_tag(tag: int) -> tuple[str, dict[str, Any]] | None:
    profile_index = (tag - RATE_PROFILE_BASE_TAGS["BB_TLV_TAG_RATES_TYPE"]) // RATE_PROFILE_TAG_STRIDE
    if profile_index < 0 or profile_index >= MAX_RATE_PROFILE_COUNT:
        return None
    normalized = tag - profile_index * RATE_PROFILE_TAG_STRIDE

    if normalized == RATE_PROFILE_BASE_TAGS["BB_TLV_TAG_RATES_TYPE"]:
        return "BB_TLV_TAG_RATES_TYPE", {"kind": "rate", "index": profile_index, "field": "rates_type"}

    axis_ranges = (
        ("BB_TLV_TAG_RC_RATE_ROLL", "rc_rate"),
        ("BB_TLV_TAG_RC_EXPO_ROLL", "rc_expo"),
        ("BB_TLV_TAG_RATE_ROLL", "rate"),
        ("BB_TLV_TAG_RESPONSE_TIME_ROLL", "response_time"),
        ("BB_TLV_TAG_ACCEL_LIMIT_ROLL", "accel_limit"),
    )
    for base_name, field_name in axis_ranges:
        base = RATE_PROFILE_BASE_TAGS[base_name]
        if base <= normalized <= base + 2:
            axis_index = normalized - base
            axis = AXES[axis_index]
            tag_name = base_name.replace("_ROLL", f"_{axis.upper()}")
            return tag_name, {"kind": "rate", "index": profile_index, "field": field_name, "axis": axis}

    return None


def describe_pid_profile_tag(tag: int) -> tuple[str, dict[str, Any]] | None:
    profile_index = (tag - PID_PROFILE_BASE_TAGS["BB_TLV_TAG_ROLL_PID_P"]) // PID_PROFILE_TAG_STRIDE
    if profile_index < 0 or profile_index >= MAX_PID_PROFILE_COUNT:
        return None
    normalized = tag - profile_index * PID_PROFILE_TAG_STRIDE

    axis_groups = (
        ("BB_TLV_TAG_ROLL_BW_GYRO", "bw_gyro"),
        ("BB_TLV_TAG_ROLL_BW_DTERM", "bw_dterm"),
        ("BB_TLV_TAG_ROLL_BW_BTERM", "bw_bterm"),
        ("BB_TLV_TAG_ITERM_RELAX_CUTOFF_ROLL", "iterm_relax_cutoff"),
        ("BB_TLV_TAG_ERROR_LIMIT_ROLL", "error_limit"),
    )
    for base_name, field_name in axis_groups:
        base = PID_PROFILE_BASE_TAGS[base_name]
        if base <= normalized <= base + 2:
            axis = AXES[normalized - base]
            tag_name = base_name.replace("_ROLL", f"_{axis.upper()}")
            return tag_name, {"kind": "pid", "index": profile_index, "field": field_name, "axis": axis}

    two_axis_groups = (
        ("BB_TLV_TAG_HSI_GAIN_ROLL", "hsi_gain"),
        ("BB_TLV_TAG_HSI_LIMIT_ROLL", "hsi_limit"),
    )
    for base_name, field_name in two_axis_groups:
        base = PID_PROFILE_BASE_TAGS[base_name]
        if base <= normalized <= base + 1:
            axis = AXES[normalized - base]
            tag_name = base_name.replace("_ROLL", f"_{axis.upper()}")
            return tag_name, {"kind": "pid", "index": profile_index, "field": field_name, "axis": axis}

    for base_name, base in PID_PROFILE_BASE_TAGS.items():
        if normalized == base:
            field = base_name.removeprefix("BB_TLV_TAG_").lower()
            return base_name, {"kind": "pid", "index": profile_index, "field": field}

    return None


def read_input(path: str | None) -> bytes:
    if path:
        return Path(path).read_bytes()
    stream: BinaryIO = sys.stdin.buffer
    return stream.read()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("path", nargs="?", help="Blackbox TLV stream or full Blackbox log. Reads stdin if omitted.")
    parser.add_argument("--no-stop-at-end", action="store_true", help="continue parsing after END_OF_HEADERS")
    parser.add_argument("--indent", type=int, default=2, help="JSON indentation; use 0 for compact output")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_arg_parser().parse_args(argv)
    try:
        records = [
            record.to_dict()
            for record in parse_tlv_records(read_input(args.path), stop_at_end=not args.no_stop_at_end)
        ]
    except TlvParseError as exc:
        print(f"blackbox_tlv_parser: {exc}", file=sys.stderr)
        return 1

    indent = None if args.indent == 0 else args.indent
    print(json.dumps(records, indent=indent))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
