/*
 * This file is part of Rotorflight.
 *
 * Rotorflight is free software. You can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * Rotorflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this software. If not, see <https://www.gnu.org/licenses/>.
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
