/*
 * This file is part of Cleanflight and Betaflight.
 *
 * Cleanflight and Betaflight are free software. You can redistribute
 * this software and/or modify this software under the terms of the
 * GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option)
 * any later version.
 *
 * Cleanflight and Betaflight are distributed in the hope that they
 * will be useful, but WITHOUT ANY WARRANTY; without even the implied
 * warranty of MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

#include "blackbox_fielddefs.h"

#define BLACKBOX_TLV_MAGIC "RTFLBBL"
#define BLACKBOX_TLV_MAGIC_SIZE 7U
#define BLACKBOX_TLV_VERSION 3U
#define BLACKBOX_TLV_VERSION_SIZE 2U
#define BLACKBOX_TLV_PREFIX_SIZE (BLACKBOX_TLV_MAGIC_SIZE + BLACKBOX_TLV_VERSION_SIZE)
#define BLACKBOX_TLV_RECORD_HEADER_SIZE 6U

// TLV Header Format:
// - Tag: uint16_t (record identifier)
// - Type: uint16_t (payload encoding)
// - Size: uint16_t (payload size in bytes)
// - Data: variable length (Size bytes)

// TLV Tag Definitions for Blackbox Headers
#define BB_TLV_RATE_PROFILE_TAG_STRIDE 0x0100
#define BB_TLV_PID_PROFILE_TAG_STRIDE  0x0100

typedef enum {
    BB_TLV_TAG_FIRMWARE_TYPE = 0x01,
    BB_TLV_TAG_FIRMWARE_REVISION = 0x02,
    BB_TLV_TAG_FIRMWARE_DATE = 0x03,
    BB_TLV_TAG_BOARD_INFO = 0x04,
    BB_TLV_TAG_LOG_START_DATETIME = 0x05,
    BB_TLV_TAG_CRAFT_NAME = 0x06,

    BB_TLV_TAG_FIELD_DEF_MAIN = 0x20,
    BB_TLV_TAG_FIELD_DEF_GPS_H = 0x21,
    BB_TLV_TAG_FIELD_DEF_GPS_G = 0x22,
    BB_TLV_TAG_FIELD_DEF_SLOW = 0x23,

    BB_TLV_TAG_I_INTERVAL           = 0x10,
    BB_TLV_TAG_P_INTERVAL           = 0x11,
    BB_TLV_TAG_P_RATIO              = 0x12,

    BB_TLV_TAG_FEATURES = 0x0100,
    BB_TLV_TAG_GYRO_SCALE = 0x0101,
    BB_TLV_TAG_ACC_1G = 0x0102,
    BB_TLV_TAG_INITIAL_PID_PROFILE = 0x0103,
    BB_TLV_TAG_INITIAL_RATE_PROFILE = 0x0104,

    BB_TLV_TAG_VBAT_SCALE = 0x0200,
    BB_TLV_TAG_VBAT_CELL_VOLTAGE_MIN = 0x0201,
    BB_TLV_TAG_VBAT_CELL_VOLTAGE_WARNING = 0x0202,
    BB_TLV_TAG_VBAT_CELL_VOLTAGE_MAX = 0x0203,
    BB_TLV_TAG_VBAT_REF = 0x0204,
    BB_TLV_TAG_CURRENT_SENSOR_OFFSET = 0x0210,
    BB_TLV_TAG_CURRENT_SENSOR_SCALE = 0x0211,
    BB_TLV_TAG_LOOPTIME = 0x0220,
    BB_TLV_TAG_GYRO_SYNC_DENOM = 0x0221,
    BB_TLV_TAG_PID_PROCESS_DENOM = 0x0222,
    BB_TLV_TAG_FILTER_PROCESS_DENOM = 0x0223,

    BB_TLV_TAG_RATES_TYPE = 0x0700,
    BB_TLV_TAG_RC_RATE_ROLL = 0x0710,
    BB_TLV_TAG_RC_EXPO_ROLL = 0x0720,
    BB_TLV_TAG_RATE_ROLL = 0x0730,
    BB_TLV_TAG_RESPONSE_TIME_ROLL = 0x0740,
    BB_TLV_TAG_ACCEL_LIMIT_ROLL = 0x0750,

    BB_TLV_TAG_ROLL_PID_P = 0x0D00,
    BB_TLV_TAG_ROLL_PID_I = 0x0D01,
    BB_TLV_TAG_ROLL_PID_D = 0x0D02,
    BB_TLV_TAG_ROLL_PID_F = 0x0D03,
    BB_TLV_TAG_ROLL_PID_B = 0x0D04,
    BB_TLV_TAG_PITCH_PID_P = 0x0D10,
    BB_TLV_TAG_PITCH_PID_I = 0x0D11,
    BB_TLV_TAG_PITCH_PID_D = 0x0D12,
    BB_TLV_TAG_PITCH_PID_F = 0x0D13,
    BB_TLV_TAG_PITCH_PID_B = 0x0D14,
    BB_TLV_TAG_YAW_PID_P = 0x0D20,
    BB_TLV_TAG_YAW_PID_I = 0x0D21,
    BB_TLV_TAG_YAW_PID_D = 0x0D22,
    BB_TLV_TAG_YAW_PID_F = 0x0D23,
    BB_TLV_TAG_YAW_PID_B = 0x0D24,
    BB_TLV_TAG_LEVEL_ANGLE_STRENGTH = 0x0D30,
    BB_TLV_TAG_LEVEL_ANGLE_LIMIT = 0x0D31,
    BB_TLV_TAG_LEVEL_HORIZON_STRENGTH = 0x0D32,
    BB_TLV_TAG_LEVEL_HORIZON_TRANSITION = 0x0D33,
    BB_TLV_TAG_GOVERNOR_PID_P = 0x0D40,
    BB_TLV_TAG_GOVERNOR_PID_I = 0x0D41,
    BB_TLV_TAG_GOVERNOR_PID_D = 0x0D42,
    BB_TLV_TAG_GOVERNOR_PID_F = 0x0D43,
    BB_TLV_TAG_GOVERNOR_GAIN = 0x0D44,
    BB_TLV_TAG_ROLL_BW_GYRO = 0x0D50,
    BB_TLV_TAG_PITCH_BW_GYRO = 0x0D51,
    BB_TLV_TAG_YAW_BW_GYRO = 0x0D52,
    BB_TLV_TAG_ROLL_BW_DTERM = 0x0D60,
    BB_TLV_TAG_PITCH_BW_DTERM = 0x0D61,
    BB_TLV_TAG_YAW_BW_DTERM = 0x0D62,
    BB_TLV_TAG_ROLL_BW_BTERM = 0x0D70,
    BB_TLV_TAG_PITCH_BW_BTERM = 0x0D71,
    BB_TLV_TAG_YAW_BW_BTERM = 0x0D72,
    BB_TLV_TAG_ITERM_RELAX_TYPE = 0x0D80,
    BB_TLV_TAG_ITERM_RELAX_CUTOFF_ROLL = 0x0D81,
    BB_TLV_TAG_ERROR_LIMIT_ROLL = 0x0D90,
    BB_TLV_TAG_ERROR_DECAY_TIME_CYCLIC = 0x0DA0,
    BB_TLV_TAG_ERROR_DECAY_LIMIT_CYCLIC = 0x0DA1,
    BB_TLV_TAG_ERROR_DECAY_TIME_GROUND = 0x0DA2,
    BB_TLV_TAG_CYCLIC_COUPLING_GAIN = 0x0DB0,
    BB_TLV_TAG_CYCLIC_COUPLING_RATIO = 0x0DB1,
    BB_TLV_TAG_CYCLIC_COUPLING_CUTOFF = 0x0DB2,
    BB_TLV_TAG_YAW_CW_STOP_GAIN = 0x0DC0,
    BB_TLV_TAG_YAW_CCW_STOP_GAIN = 0x0DC1,
    BB_TLV_TAG_YAW_PRECOMP_CUTOFF = 0x0DC2,
    BB_TLV_TAG_YAW_CYCLIC_FF_GAIN = 0x0DC3,
    BB_TLV_TAG_YAW_COLLECTIVE_FF_GAIN = 0x0DC4,
    BB_TLV_TAG_YAW_INERTIA_PRECOMP_GAIN = 0x0DC5,
    BB_TLV_TAG_YAW_INERTIA_PRECOMP_CUTOFF = 0x0DC6,
    BB_TLV_TAG_YAW_TTA_GAIN = 0x0DC7,
    BB_TLV_TAG_YAW_TTA_LIMIT = 0x0DC8,
    BB_TLV_TAG_HSI_GAIN_ROLL = 0x0DD0,
    BB_TLV_TAG_HSI_GAIN_PITCH = 0x0DD1,
    BB_TLV_TAG_HSI_LIMIT_ROLL = 0x0DD2,
    BB_TLV_TAG_HSI_LIMIT_PITCH = 0x0DD3,
    BB_TLV_TAG_PITCH_COMPENSATION = 0x0DE0,
    BB_TLV_TAG_CYCLIC_MASTER_GAIN = 0x0DE1,
    BB_TLV_TAG_YAW_MASTER_GAIN = 0x0DE2,
    BB_TLV_TAG_DEADBAND = 0x04F0,
    BB_TLV_TAG_YAW_DEADBAND = 0x04F1,

    BB_TLV_TAG_GYRO_TO_USE = 0x0500,
    BB_TLV_TAG_GYRO_HARDWARE_LPF = 0x0501,
    BB_TLV_TAG_GYRO_DECIMATION_HZ = 0x0502,
    BB_TLV_TAG_GYRO_LPF1_TYPE = 0x0503,
    BB_TLV_TAG_GYRO_LPF1_STATIC_HZ = 0x0504,
    BB_TLV_TAG_GYRO_LPF1_DYN_MIN_HZ = 0x0505,
    BB_TLV_TAG_GYRO_LPF1_DYN_MAX_HZ = 0x0506,
    BB_TLV_TAG_GYRO_LPF2_TYPE = 0x0507,
    BB_TLV_TAG_GYRO_LPF2_STATIC_HZ = 0x0508,
    BB_TLV_TAG_GYRO_NOTCH1_HZ = 0x0510,
    BB_TLV_TAG_GYRO_NOTCH2_HZ = 0x0511,
    BB_TLV_TAG_GYRO_NOTCH1_CUTOFF = 0x0512,
    BB_TLV_TAG_GYRO_NOTCH2_CUTOFF = 0x0513,
    BB_TLV_TAG_DYN_NOTCH_COUNT = 0x0520,
    BB_TLV_TAG_DYN_NOTCH_Q = 0x0521,
    BB_TLV_TAG_DYN_NOTCH_MIN_HZ = 0x0522,
    BB_TLV_TAG_DYN_NOTCH_MAX_HZ = 0x0523,
    BB_TLV_TAG_DSHOT_BIDIR = 0x0530,
    BB_TLV_TAG_GYRO_RPM_NOTCH_PRESET = 0x0540,
    BB_TLV_TAG_GYRO_RPM_NOTCH_MIN_HZ = 0x0541,
    BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_PITCH_0 = 0x0550,
    BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_PITCH_0 = 0x0560,
    BB_TLV_TAG_GYRO_RPM_NOTCH_Q_PITCH_0 = 0x0570,
    BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_ROLL_0 = 0x0580,
    BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_ROLL_0 = 0x0590,
    BB_TLV_TAG_GYRO_RPM_NOTCH_Q_ROLL_0 = 0x05A0,
    BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_YAW_0 = 0x05B0,
    BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_YAW_0 = 0x05C0,
    BB_TLV_TAG_GYRO_RPM_NOTCH_Q_YAW_0 = 0x05D0,
    BB_TLV_TAG_ACC_LPF_HZ = 0x05E0,
    BB_TLV_TAG_ACC_HARDWARE = 0x05E1,
    BB_TLV_TAG_BARO_HARDWARE = 0x05E2,
    BB_TLV_TAG_MAG_HARDWARE = 0x05E3,
    BB_TLV_TAG_GYRO_CAL_ON_FIRST_ARM = 0x05E4,
    BB_TLV_TAG_SERIAL_RX_PROVIDER = 0x05E5,

    BB_TLV_TAG_USE_UNSYNCED_PWM = 0x0600,
    BB_TLV_TAG_MOTOR_PWM_PROTOCOL = 0x0601,
    BB_TLV_TAG_MOTOR_PWM_RATE = 0x0602,
    BB_TLV_TAG_MINTHROTTLE = 0x0603,
    BB_TLV_TAG_MAXTHROTTLE = 0x0604,
    BB_TLV_TAG_COLLECTIVE_RANGE_MIN = 0x0610,
    BB_TLV_TAG_COLLECTIVE_RANGE_MAX = 0x0611,
    BB_TLV_TAG_DEBUG_MODE = 0x0620,
    BB_TLV_TAG_DEBUG_AXIS = 0x0621,
    BB_TLV_TAG_FIELDS_MASK = 0x0622,

    BB_TLV_TAG_END_OF_HEADERS = 0xFFFF,
} blackboxTlvTag_e;

// TLV value type encodings
typedef enum {
    BB_TLV_TYPE_UINT8           = 0,
    BB_TLV_TYPE_UINT16          = 1,
    BB_TLV_TYPE_UINT32          = 2,
    BB_TLV_TYPE_INT8            = 3,
    BB_TLV_TYPE_INT16           = 4,
    BB_TLV_TYPE_INT32           = 5,
    BB_TLV_TYPE_STRING          = 6,
    BB_TLV_TYPE_RAW             = 7,
    BB_TLV_TYPE_MARKER          = 8,
} blackboxTlvType_e;

// Scalar and string writers return true after writing the entire record.
// False means no bytes were written: retain the entry and retry after replenishing the header budget.
bool blackboxTlvWriteU8(blackboxTlvTag_e tag, uint8_t value);
bool blackboxTlvWriteU16(blackboxTlvTag_e tag, uint16_t value);
bool blackboxTlvWriteU32(blackboxTlvTag_e tag, uint32_t value);
bool blackboxTlvWriteI8(blackboxTlvTag_e tag, int8_t value);
bool blackboxTlvWriteI16(blackboxTlvTag_e tag, int16_t value);
bool blackboxTlvWriteI32(blackboxTlvTag_e tag, int32_t value);
bool blackboxTlvWriteString(blackboxTlvTag_e tag, const char *str);

// Same all-or-nothing success contract as the scalar writers.
bool blackboxTlvWriteEndMarker(void);

// Initialize xmitState.u.fieldIndex to -1 before starting each field set.
// Returns true while work remains (including buffer waits), false when the set is complete.
// Preserve fieldIndex between calls; the record is emitted incrementally.
bool blackboxTlvWriteFieldDefinitions(blackboxTlvTag_e tag, const blackboxFieldDefinitionSet_t *fieldSet);

// Initialize xmitState.headerIndex to 0 before starting sysinfo.
// Returns true when all entries are complete, false while writing or waiting for buffer space.
// The caller writes the end-of-headers marker after this returns true.
bool blackboxWriteSysinfo(void);
