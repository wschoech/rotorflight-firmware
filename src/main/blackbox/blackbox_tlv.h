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

// TODO some more documentation how it works etc

// TLV Header Format:
// - Tag: uint16_t (record identifier)
// - Type: uint16_t (payload encoding)
// - Size: uint16_t (payload size in bytes)
// - Data: variable length (Size bytes)

// TLV Tag Definitions for Blackbox Headers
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
} blackboxTlvType_e;

void blackboxTlvWriteU8(blackboxTlvTag_e tag, uint8_t value);
void blackboxTlvWriteU16(blackboxTlvTag_e tag, uint16_t value);
void blackboxTlvWriteU32(blackboxTlvTag_e tag, uint32_t value);
void blackboxTlvWriteI8(blackboxTlvTag_e tag, int8_t value);
void blackboxTlvWriteI16(blackboxTlvTag_e tag, int16_t value);
void blackboxTlvWriteI32(blackboxTlvTag_e tag, int32_t value);
void blackboxTlvWriteString(blackboxTlvTag_e tag, const char *str);
bool blackboxTlvWriteFieldDefinitions(blackboxTlvTag_e tag, const blackboxFieldDefinitionSet_t *fieldSet);

bool blackboxWriteSysinfo(void);
