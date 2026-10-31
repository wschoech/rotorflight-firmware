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

#include "blackbox.h"
#include "blackbox_encoding.h"
#include "blackbox_internal.h"
#include "blackbox_io.h"
#include "blackbox_tlv.h"

#include "platform.h"

#include "build/debug.h"
#include "build/version.h"

#include "common/axis.h"
#include "common/encoding.h"
#include "common/printf.h"

#include "config/config.h"
#include "config/feature.h"

#include "fc/board_info.h"
#include "fc/rc_rates.h"
#include "fc/runtime_config.h"

#include "flight/mixer.h"
#include "flight/rpm_filter.h"

#include "pg/accel.h"
#include "pg/arming.h"
#include "pg/battery.h"
#include "pg/blackbox.h"
#include "pg/current.h"
#include "pg/motor.h"
#include "pg/pilot.h"
#include "pg/pid.h"
#include "pg/rx.h"
#include "pg/voltage.h"

#include "sensors/acceleration.h"
#include "sensors/barometer.h"
#include "sensors/battery.h"
#include "sensors/compass.h"
#include "sensors/gyro.h"

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define TLV_TAG_SIZE_IN_BYTES sizeof(uint16_t)
#define TLV_TYPE_SIZE_IN_BYTES sizeof(uint16_t)
#define TLV_SIZE_SIZE_IN_BYTES sizeof(uint16_t)
#define TLV_HEADER_SIZE (TLV_TAG_SIZE_IN_BYTES + TLV_TYPE_SIZE_IN_BYTES + TLV_SIZE_SIZE_IN_BYTES)

#define SYSINFO_RATE_PROFILE_START 23
#define SYSINFO_RATE_PROFILE_ENTRY_COUNT 16
#define SYSINFO_RATE_PROFILE_TOTAL_COUNT (SYSINFO_RATE_PROFILE_ENTRY_COUNT * CONTROL_RATE_PROFILE_COUNT)
#define SYSINFO_RATE_PROFILE_END (SYSINFO_RATE_PROFILE_START + SYSINFO_RATE_PROFILE_TOTAL_COUNT)
#define SYSINFO_PID_PROFILE_START SYSINFO_RATE_PROFILE_END
enum {
    PID_SYSINFO_GYRO_CUTOFF = 24,
    PID_SYSINFO_DTERM_CUTOFF = 27,
    PID_SYSINFO_BTERM_CUTOFF = 30,
    PID_SYSINFO_ITERM_RELAX_CUTOFF = 34,
    PID_SYSINFO_ERROR_LIMIT = 37,
    PID_SYSINFO_PITCH_COMPENSATION = 59,
    PID_SYSINFO_CYCLIC_MASTER_GAIN = 60,
    PID_SYSINFO_YAW_MASTER_GAIN = 61,
    SYSINFO_PID_PROFILE_ENTRY_COUNT = PID_SYSINFO_YAW_MASTER_GAIN + 1,
};
#define SYSINFO_PID_PROFILE_TOTAL_COUNT (SYSINFO_PID_PROFILE_ENTRY_COUNT * PID_PROFILE_COUNT)
#define SYSINFO_PID_PROFILE_END (SYSINFO_PID_PROFILE_START + SYSINFO_PID_PROFILE_TOTAL_COUNT)

static bool reserveTlvSpace(uint16_t bytes)
{
    if (blackboxDeviceReserveBufferSpace(bytes) != BLACKBOX_RESERVE_SUCCESS)
        return false;

    blackboxHeaderBudget -= bytes;
    return true;
}

static void writeTlvHeader(blackboxTlvTag_e tag, blackboxTlvType_e type, uint16_t size)
{
    blackboxWriteU16(tag);
    blackboxWriteU16(type);
    blackboxWriteU16(size);
}

static bool writeTlvU8(blackboxTlvTag_e tag, blackboxTlvType_e type, uint8_t value)
{
    const uint16_t writeSize = sizeof(value);
    if (!reserveTlvSpace(TLV_HEADER_SIZE + writeSize))
        return false;

    writeTlvHeader(tag, type, writeSize);
    blackboxWrite(value);
    return true;
}

static bool writeTlvU16(blackboxTlvTag_e tag, blackboxTlvType_e type, uint16_t value)
{
    const uint16_t writeSize = sizeof(value);
    if (!reserveTlvSpace(TLV_HEADER_SIZE + writeSize))
        return false;

    writeTlvHeader(tag, type, writeSize);
    blackboxWriteU16(value);
    return true;
}

static bool writeTlvU32(blackboxTlvTag_e tag, blackboxTlvType_e type, uint32_t value)
{
    const uint16_t writeSize = sizeof(value);
    if (!reserveTlvSpace(TLV_HEADER_SIZE + writeSize))
        return false;

    writeTlvHeader(tag, type, writeSize);
    blackboxWriteU32(value);
    return true;
}

bool blackboxTlvWriteU8(blackboxTlvTag_e tag, uint8_t value)
{
    return writeTlvU8(tag, BB_TLV_TYPE_UINT8, value);
}

bool blackboxTlvWriteU16(blackboxTlvTag_e tag, uint16_t value)
{
    return writeTlvU16(tag, BB_TLV_TYPE_UINT16, value);
}

bool blackboxTlvWriteU32(blackboxTlvTag_e tag, uint32_t value)
{
    return writeTlvU32(tag, BB_TLV_TYPE_UINT32, value);
}

bool blackboxTlvWriteI8(blackboxTlvTag_e tag, int8_t value)
{
    return writeTlvU8(tag, BB_TLV_TYPE_INT8, (uint8_t)value);
}

bool blackboxTlvWriteI16(blackboxTlvTag_e tag, int16_t value)
{
    return writeTlvU16(tag, BB_TLV_TYPE_INT16, (uint16_t)value);
}

bool blackboxTlvWriteI32(blackboxTlvTag_e tag, int32_t value)
{
    return writeTlvU32(tag, BB_TLV_TYPE_INT32, (uint32_t)value);
}

// string is written without terminating 0-byte
bool blackboxTlvWriteString(blackboxTlvTag_e tag, const char* str)
{
    if (!str)   // TODO, return if str == NULL?
        str = "";

    const uint16_t length = strlen(str);
    const uint16_t totalBytes = TLV_HEADER_SIZE + length; // TODO check if this fits in uint16_t?

    if (!reserveTlvSpace(totalBytes))
        return false;

    writeTlvHeader(tag, BB_TLV_TYPE_STRING, length);
    blackboxWriteString(str);   // TODO optimize by writing directly to blackbox instead of first calculating length and then strlen again in blackboxWriteString?
    return true;
}

bool blackboxTlvWriteEndMarker(void)
{
    if (!reserveTlvSpace(TLV_HEADER_SIZE))
        return false;

    writeTlvHeader(BB_TLV_TAG_END_OF_HEADERS, BB_TLV_TYPE_MARKER, 0);
    return true;
}

bool blackboxTlvWriteFieldDefinitions(blackboxTlvTag_e tag, const blackboxFieldDefinitionSet_t *fieldSet)
{
    const char *fieldDefinitions = fieldSet->definitions;
    const bool hasConditions = fieldSet->conditionOffset >= 0;

    // Each field stores name + NUL, index, signed flag, predictor, encoding,
    // plus the P-frame predictor and encoding for delta field sets.
    // On first call, calculate total payload size
    if (xmitState.u.fieldIndex == -1) {
        uint32_t payloadSize = 0;

        for (unsigned i = 0; i < fieldSet->fieldCount; i++) {
            const blackboxFieldDefinition_t *def = (const blackboxFieldDefinition_t *)(fieldDefinitions + fieldSet->definitionStride * i);

            if (!hasConditions || testBlackboxCondition(*(const uint8_t *)((const char *)def + fieldSet->conditionOffset))) {
                const size_t nameLength = strlen(def->name);

                payloadSize += nameLength + 5 + (fieldSet->isDelta ? 2 : 0);
            }
        }

        // Write TLV header
        if (!reserveTlvSpace(TLV_HEADER_SIZE)) {
            return true; // Try again later
        }

        writeTlvHeader(tag, BB_TLV_TYPE_RAW, payloadSize);
        xmitState.u.fieldIndex = 0;
    }

    // Write field definitions in chunks
    const int FIELDS_PER_ITERATION = 5;
    int fieldsWritten = 0;

    for (; xmitState.u.fieldIndex < fieldSet->fieldCount && fieldsWritten < FIELDS_PER_ITERATION; xmitState.u.fieldIndex++) {
        const blackboxFieldDefinition_t *fieldDef = (const blackboxFieldDefinition_t *)(fieldDefinitions + fieldSet->definitionStride * xmitState.u.fieldIndex);

        if (!hasConditions || testBlackboxCondition(*(const uint8_t *)((const char *)fieldDef + fieldSet->conditionOffset))) {
            const size_t nameLength = strlen(fieldDef->name);
            const uint32_t fieldSize = nameLength + 5 + (fieldSet->isDelta ? 2 : 0);

            if (!reserveTlvSpace(fieldSize)) {
                return true; // Try again later
            }

            // Write name (null-terminated)
            const char* name = fieldDef->name;
            while (*name) {
                blackboxWrite(*name++);
            }
            blackboxWrite(0); // null terminator

            // Write field metadata
            blackboxWrite((uint8_t)fieldDef->fieldNameIndex);
            blackboxWrite(fieldDef->arr[0]);
            blackboxWrite(fieldDef->arr[1]);
            blackboxWrite(fieldDef->arr[2]);

            if (fieldSet->isDelta) {
                blackboxWrite(fieldDef->arr[3]);
                blackboxWrite(fieldDef->arr[4]);
            }

            fieldsWritten++;
        }
    }

    // Check if we've finished all fields
    return xmitState.u.fieldIndex < fieldSet->fieldCount;
}

#define SYSINFO_RPM_CASES(first, baseTag, axis, member, writeFn) \
    case (first): case (first) + 1: case (first) + 2: case (first) + 3: \
    case (first) + 4: case (first) + 5: case (first) + 6: case (first) + 7: \
    case (first) + 8: case (first) + 9: case (first) + 10: case (first) + 11: \
    case (first) + 12: case (first) + 13: case (first) + 14: case (first) + 15: { \
        const int index = xmitState.headerIndex - (first); \
        written = writeFn((blackboxTlvTag_e)((baseTag) + index), rpmFilterConfig()->custom.member[(axis)][index]); \
        break; \
    }

static blackboxTlvTag_e rateProfileTag(blackboxTlvTag_e baseTag, unsigned profileIndex, unsigned offset)
{
    return (blackboxTlvTag_e)(baseTag + profileIndex * BB_TLV_RATE_PROFILE_TAG_STRIDE + offset);
}

static blackboxTlvTag_e pidProfileTag(blackboxTlvTag_e baseTag, unsigned profileIndex, unsigned offset)
{
    return (blackboxTlvTag_e)(baseTag + profileIndex * BB_TLV_PID_PROFILE_TAG_STRIDE + offset);
}

static bool blackboxWriteRateProfileSysinfoEntry(unsigned profileIndex, unsigned entryIndex)
{
    const controlRateConfig_t *rateProfile = controlRateProfiles(profileIndex);

    if (entryIndex == 0) {
        return blackboxTlvWriteU8(rateProfileTag(BB_TLV_TAG_RATES_TYPE, profileIndex, 0), rateProfile->rates_type);
    }

    if (entryIndex >= 1 && entryIndex <= 3) {
        const unsigned axis = entryIndex - 1;
        return blackboxTlvWriteU8(rateProfileTag(BB_TLV_TAG_RC_RATE_ROLL, profileIndex, axis), rateProfile->rcRates[axis]);
    }

    if (entryIndex >= 4 && entryIndex <= 6) {
        const unsigned axis = entryIndex - 4;
        return blackboxTlvWriteU8(rateProfileTag(BB_TLV_TAG_RC_EXPO_ROLL, profileIndex, axis), rateProfile->rcExpo[axis]);
    }

    if (entryIndex >= 7 && entryIndex <= 9) {
        const unsigned axis = entryIndex - 7;
        return blackboxTlvWriteU8(rateProfileTag(BB_TLV_TAG_RATE_ROLL, profileIndex, axis), rateProfile->sRates[axis]);
    }

    if (entryIndex >= 10 && entryIndex <= 12) {
        const unsigned axis = entryIndex - 10;
        return blackboxTlvWriteU8(rateProfileTag(BB_TLV_TAG_RESPONSE_TIME_ROLL, profileIndex, axis), rateProfile->response_time[axis]);
    }

    if (entryIndex >= 13 && entryIndex <= 15) {
        const unsigned axis = entryIndex - 13;
        return blackboxTlvWriteU16(rateProfileTag(BB_TLV_TAG_ACCEL_LIMIT_ROLL, profileIndex, axis), rateProfile->accel_limit[axis]);
    }

    return true;
}

static bool blackboxWritePidProfileSysinfoEntry(unsigned profileIndex, unsigned entryIndex)
{
    const pidProfile_t *pidProfile = pidProfiles(profileIndex);

    switch (entryIndex) {
    case 0:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_ROLL_PID_P, profileIndex, 0), pidProfile->pid[PID_ROLL].P);
    case 1:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_ROLL_PID_I, profileIndex, 0), pidProfile->pid[PID_ROLL].I);
    case 2:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_ROLL_PID_D, profileIndex, 0), pidProfile->pid[PID_ROLL].D);
    case 3:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_ROLL_PID_F, profileIndex, 0), pidProfile->pid[PID_ROLL].F);
    case 4:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_ROLL_PID_B, profileIndex, 0), pidProfile->pid[PID_ROLL].B);
    case 5:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_PITCH_PID_P, profileIndex, 0), pidProfile->pid[PID_PITCH].P);
    case 6:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_PITCH_PID_I, profileIndex, 0), pidProfile->pid[PID_PITCH].I);
    case 7:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_PITCH_PID_D, profileIndex, 0), pidProfile->pid[PID_PITCH].D);
    case 8:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_PITCH_PID_F, profileIndex, 0), pidProfile->pid[PID_PITCH].F);
    case 9:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_PITCH_PID_B, profileIndex, 0), pidProfile->pid[PID_PITCH].B);
    case 10:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_YAW_PID_P, profileIndex, 0), pidProfile->pid[PID_YAW].P);
    case 11:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_YAW_PID_I, profileIndex, 0), pidProfile->pid[PID_YAW].I);
    case 12:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_YAW_PID_D, profileIndex, 0), pidProfile->pid[PID_YAW].D);
    case 13:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_YAW_PID_F, profileIndex, 0), pidProfile->pid[PID_YAW].F);
    case 14:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_YAW_PID_B, profileIndex, 0), pidProfile->pid[PID_YAW].B);
    case 15:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_LEVEL_ANGLE_STRENGTH, profileIndex, 0), pidProfile->angle.level_strength);
    case 16:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_LEVEL_ANGLE_LIMIT, profileIndex, 0), pidProfile->angle.level_limit);
    case 17:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_LEVEL_HORIZON_STRENGTH, profileIndex, 0), pidProfile->horizon.level_strength);
    case 18:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_LEVEL_HORIZON_TRANSITION, profileIndex, 0), pidProfile->horizon.transition);
    case 19:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_GOVERNOR_PID_P, profileIndex, 0), pidProfile->governor.p_gain);
    case 20:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_GOVERNOR_PID_I, profileIndex, 0), pidProfile->governor.i_gain);
    case 21:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_GOVERNOR_PID_D, profileIndex, 0), pidProfile->governor.d_gain);
    case 22:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_GOVERNOR_PID_F, profileIndex, 0), pidProfile->governor.f_gain);
    case 23:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_GOVERNOR_GAIN, profileIndex, 0), pidProfile->governor.gain);
    case PID_SYSINFO_GYRO_CUTOFF:
    case PID_SYSINFO_GYRO_CUTOFF + 1:
    case PID_SYSINFO_GYRO_CUTOFF + 2: {
        const unsigned axis = entryIndex - PID_SYSINFO_GYRO_CUTOFF;
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ROLL_BW_GYRO, profileIndex, axis), pidProfile->gyro_cutoff[axis]);
    }
    case PID_SYSINFO_DTERM_CUTOFF:
    case PID_SYSINFO_DTERM_CUTOFF + 1:
    case PID_SYSINFO_DTERM_CUTOFF + 2: {
        const unsigned axis = entryIndex - PID_SYSINFO_DTERM_CUTOFF;
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ROLL_BW_DTERM, profileIndex, axis), pidProfile->dterm_cutoff[axis]);
    }
    case PID_SYSINFO_BTERM_CUTOFF:
    case PID_SYSINFO_BTERM_CUTOFF + 1:
    case PID_SYSINFO_BTERM_CUTOFF + 2: {
        const unsigned axis = entryIndex - PID_SYSINFO_BTERM_CUTOFF;
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ROLL_BW_BTERM, profileIndex, axis), pidProfile->bterm_cutoff[axis]);
    }
    case 33:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ITERM_RELAX_TYPE, profileIndex, 0), pidProfile->iterm_relax_type);
    case PID_SYSINFO_ITERM_RELAX_CUTOFF:
    case PID_SYSINFO_ITERM_RELAX_CUTOFF + 1:
    case PID_SYSINFO_ITERM_RELAX_CUTOFF + 2: {
        const unsigned axis = entryIndex - PID_SYSINFO_ITERM_RELAX_CUTOFF;
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ITERM_RELAX_CUTOFF_ROLL, profileIndex, axis), pidProfile->iterm_relax_cutoff[axis]);
    }
    case PID_SYSINFO_ERROR_LIMIT:
    case PID_SYSINFO_ERROR_LIMIT + 1:
    case PID_SYSINFO_ERROR_LIMIT + 2: {
        const unsigned axis = entryIndex - PID_SYSINFO_ERROR_LIMIT;
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ERROR_LIMIT_ROLL, profileIndex, axis), pidProfile->error_limit[axis]);
    }
    case 40:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ERROR_DECAY_TIME_CYCLIC, profileIndex, 0), pidProfile->error_decay_time_cyclic);
    case 41:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ERROR_DECAY_LIMIT_CYCLIC, profileIndex, 0), pidProfile->error_decay_limit_cyclic);
    case 42:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_ERROR_DECAY_TIME_GROUND, profileIndex, 0), pidProfile->error_decay_time_ground);
    case 43:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_CYCLIC_COUPLING_GAIN, profileIndex, 0), pidProfile->cyclic_cross_coupling_gain);
    case 44:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_CYCLIC_COUPLING_RATIO, profileIndex, 0), pidProfile->cyclic_cross_coupling_ratio);
    case 45:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_CYCLIC_COUPLING_CUTOFF, profileIndex, 0), pidProfile->cyclic_cross_coupling_cutoff);
    case 46:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_CW_STOP_GAIN, profileIndex, 0), pidProfile->yaw_cw_stop_gain);
    case 47:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_CCW_STOP_GAIN, profileIndex, 0), pidProfile->yaw_ccw_stop_gain);
    case 48:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_PRECOMP_CUTOFF, profileIndex, 0), pidProfile->yaw_precomp_cutoff);
    case 49:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_CYCLIC_FF_GAIN, profileIndex, 0), pidProfile->yaw_cyclic_ff_gain);
    case 50:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_COLLECTIVE_FF_GAIN, profileIndex, 0), pidProfile->yaw_collective_ff_gain);
    case 51:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_INERTIA_PRECOMP_GAIN, profileIndex, 0), pidProfile->yaw_inertia_precomp_gain);
    case 52:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_INERTIA_PRECOMP_CUTOFF, profileIndex, 0), pidProfile->yaw_inertia_precomp_cutoff);
    case 53:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_TTA_GAIN, profileIndex, 0), pidProfile->governor.tta_gain);
    case 54:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_TTA_LIMIT, profileIndex, 0), pidProfile->governor.tta_limit);
    case 55:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_HSI_GAIN_ROLL, profileIndex, 0), pidProfile->pid[PID_ROLL].O);
    case 56:
        return blackboxTlvWriteU16(pidProfileTag(BB_TLV_TAG_HSI_GAIN_PITCH, profileIndex, 0), pidProfile->pid[PID_PITCH].O);
    case 57:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_HSI_LIMIT_ROLL, profileIndex, 0), pidProfile->offset_limit[0]);
    case 58:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_HSI_LIMIT_PITCH, profileIndex, 0), pidProfile->offset_limit[1]);
    case PID_SYSINFO_PITCH_COMPENSATION:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_PITCH_COMPENSATION, profileIndex, 0), pidProfile->pitch_collective_ff_gain);
    case PID_SYSINFO_CYCLIC_MASTER_GAIN:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_CYCLIC_MASTER_GAIN, profileIndex, 0), pidProfile->cyclic_master_gain);
    case PID_SYSINFO_YAW_MASTER_GAIN:
        return blackboxTlvWriteU8(pidProfileTag(BB_TLV_TAG_YAW_MASTER_GAIN, profileIndex, 0), pidProfile->yaw_master_gain);
    }

    return true;
}

bool blackboxWriteSysinfo(void)
{
    bool written = true;
    char buf[128];

    if (xmitState.headerIndex >= SYSINFO_RATE_PROFILE_START && xmitState.headerIndex < SYSINFO_RATE_PROFILE_END) {
        const unsigned rateProfileEntry = xmitState.headerIndex - SYSINFO_RATE_PROFILE_START;
        written = blackboxWriteRateProfileSysinfoEntry(
            rateProfileEntry / SYSINFO_RATE_PROFILE_ENTRY_COUNT,
            rateProfileEntry % SYSINFO_RATE_PROFILE_ENTRY_COUNT);

        if (written) {
            ++xmitState.headerIndex;
        }

        return false;
    }

    if (xmitState.headerIndex >= SYSINFO_PID_PROFILE_START && xmitState.headerIndex < SYSINFO_PID_PROFILE_END) {
        const unsigned pidProfileEntry = xmitState.headerIndex - SYSINFO_PID_PROFILE_START;
        written = blackboxWritePidProfileSysinfoEntry(
            pidProfileEntry / SYSINFO_PID_PROFILE_ENTRY_COUNT,
            pidProfileEntry % SYSINFO_PID_PROFILE_ENTRY_COUNT);

        if (written) {
            ++xmitState.headerIndex;
        }

        return false;
    }

    const int rateProfileExtraCount = SYSINFO_RATE_PROFILE_TOTAL_COUNT - SYSINFO_RATE_PROFILE_ENTRY_COUNT;
    const int pidProfileExtraCount = SYSINFO_PID_PROFILE_TOTAL_COUNT - SYSINFO_PID_PROFILE_ENTRY_COUNT;
    const int headerIndex = (xmitState.headerIndex < SYSINFO_RATE_PROFILE_END)
        ? xmitState.headerIndex
        : (xmitState.headerIndex < SYSINFO_PID_PROFILE_END)
            ? xmitState.headerIndex - rateProfileExtraCount
            : xmitState.headerIndex - rateProfileExtraCount - pidProfileExtraCount;

    switch (headerIndex) {
    case 0:
        written = blackboxTlvWriteString(BB_TLV_TAG_FIRMWARE_TYPE, "Rotorflight");
        break;
    case 1:
        tfp_sprintf(buf, "%s %s (%s) %s", FC_FIRMWARE_NAME, FC_VERSION_STRING, shortGitRevision, targetName);
        written = blackboxTlvWriteString(BB_TLV_TAG_FIRMWARE_REVISION, buf);
        break;
    case 2:
        tfp_sprintf(buf, "%s %s", buildDate, buildTime);
        written = blackboxTlvWriteString(BB_TLV_TAG_FIRMWARE_DATE, buf);
        break;
#ifdef USE_BOARD_INFO
    case 3:
        tfp_sprintf(buf, "%s %s", getManufacturerId(), getBoardName());
        written = blackboxTlvWriteString(BB_TLV_TAG_BOARD_INFO, buf);
        break;
#else
    case 3:
        break;
#endif
    case 4: {
        char *datetime;
#ifdef USE_RTC_TIME
        dateTime_t dt;
        rtcGetDateTime(&dt);
        dateTimeFormatLocal(buf, &dt);
        datetime = buf;
#else
        datetime = "0000-01-01T00:00:00.000";
#endif
        written = blackboxTlvWriteString(BB_TLV_TAG_LOG_START_DATETIME, datetime);
        break;
    }
    case 5:
        written = blackboxTlvWriteString(BB_TLV_TAG_CRAFT_NAME, pilotConfig()->name);
        break;
    case 6:
        written = blackboxTlvWriteU32(BB_TLV_TAG_I_INTERVAL, blackboxIInterval);
        break;
    case 7:
        written = blackboxTlvWriteU32(BB_TLV_TAG_P_INTERVAL, blackboxPInterval);
        break;
    case 8:
        written = blackboxTlvWriteU32(BB_TLV_TAG_P_RATIO, blackboxIInterval / blackboxPInterval);
        break;
    case 9:
        written = blackboxTlvWriteU32(BB_TLV_TAG_FEATURES, featureConfig()->enabledFeatures);
        break;
    case 10:
        written = blackboxTlvWriteU32(BB_TLV_TAG_GYRO_SCALE, castFloatBytesToInt(1.0f));
        break;
#if defined(USE_ACC)
    case 11:
        written = blackboxTlvWriteU16(BB_TLV_TAG_ACC_1G, acc.dev.acc_1G);
        break;
#else
    case 11:
        break;
#endif
    case 12:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_VOLTAGE)) {
            written = blackboxTlvWriteU16(BB_TLV_TAG_VBAT_SCALE, voltageSensorADCConfig(VOLTAGE_SENSOR_ADC_BAT)->scale);
        }
        break;
    case 13:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_VOLTAGE)) {
            written = blackboxTlvWriteU16(BB_TLV_TAG_VBAT_CELL_VOLTAGE_MIN, getBatteryMinCellVoltage());
        }
        break;
    case 14:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_VOLTAGE)) {
            written = blackboxTlvWriteU16(BB_TLV_TAG_VBAT_CELL_VOLTAGE_WARNING, getBatteryWarningCellVoltage());
        }
        break;
    case 15:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_VOLTAGE)) {
            written = blackboxTlvWriteU16(BB_TLV_TAG_VBAT_CELL_VOLTAGE_MAX, getBatteryMaxCellVoltage());
        }
        break;
    case 16:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_VOLTAGE)) {
            written = blackboxTlvWriteU16(BB_TLV_TAG_VBAT_REF, blackboxGetVbatReference());
        }
        break;
    case 17:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_CURRENT)) {
            written = blackboxTlvWriteI16(BB_TLV_TAG_CURRENT_SENSOR_OFFSET, currentSensorADCConfig(CURRENT_SENSOR_ADC_BAT)->offset);
        }
        break;
    case 18:
        if (testBlackboxCondition(FLIGHT_LOG_FIELD_CONDITION_CURRENT)) {
            written = blackboxTlvWriteI16(BB_TLV_TAG_CURRENT_SENSOR_SCALE, currentSensorADCConfig(CURRENT_SENSOR_ADC_BAT)->scale);
        }
        break;
    case 19:
        written = blackboxTlvWriteU32(BB_TLV_TAG_LOOPTIME, gyro.sampleLooptime);
        break;
    case 20:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_SYNC_DENOM, 1);
        break;
    case 21:
        written = blackboxTlvWriteU8(BB_TLV_TAG_PID_PROCESS_DENOM, activePidLoopDenom);
        break;
    case 22:
        written = blackboxTlvWriteU8(BB_TLV_TAG_FILTER_PROCESS_DENOM, activeFilterLoopDenom);
        break;
    case 99:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DEADBAND, rcControlsConfig()->rc_deadband);
        break;
    case 100:
        written = blackboxTlvWriteU8(BB_TLV_TAG_YAW_DEADBAND, rcControlsConfig()->rc_yaw_deadband);
        break;
    case 101:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_TO_USE, gyroConfig()->gyro_to_use);
        break;
    case 102:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_HARDWARE_LPF, gyroConfig()->gyro_hardware_lpf);
        break;
    case 103:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_DECIMATION_HZ, gyroConfig()->gyro_decimation_hz);
        break;
    case 104:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_LPF1_TYPE, gyroConfig()->gyro_lpf1_type);
        break;
    case 105:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_LPF1_STATIC_HZ, gyroConfig()->gyro_lpf1_static_hz);
        break;
#ifdef USE_DYN_LPF
    case 106:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_LPF1_DYN_MIN_HZ, gyroConfig()->gyro_lpf1_dyn_min_hz);
        break;
    case 107:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_LPF1_DYN_MAX_HZ, gyroConfig()->gyro_lpf1_dyn_max_hz);
        break;
#else
    case 106:
    case 107:
        break;
#endif
    case 108:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_LPF2_TYPE, gyroConfig()->gyro_lpf2_type);
        break;
    case 109:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_LPF2_STATIC_HZ, gyroConfig()->gyro_lpf2_static_hz);
        break;
    case 110:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_NOTCH1_HZ, gyroConfig()->gyro_soft_notch_hz_1);
        break;
    case 111:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_NOTCH2_HZ, gyroConfig()->gyro_soft_notch_hz_2);
        break;
    case 112:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_NOTCH1_CUTOFF, gyroConfig()->gyro_soft_notch_cutoff_1);
        break;
    case 113:
        written = blackboxTlvWriteU16(BB_TLV_TAG_GYRO_NOTCH2_CUTOFF, gyroConfig()->gyro_soft_notch_cutoff_2);
        break;
#ifdef USE_DYN_NOTCH_FILTER
    case 114:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DYN_NOTCH_COUNT, dynNotchConfig()->dyn_notch_count);
        break;
    case 115:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DYN_NOTCH_Q, dynNotchConfig()->dyn_notch_q);
        break;
    case 116:
        written = blackboxTlvWriteU16(BB_TLV_TAG_DYN_NOTCH_MIN_HZ, dynNotchConfig()->dyn_notch_min_hz);
        break;
    case 117:
        written = blackboxTlvWriteU16(BB_TLV_TAG_DYN_NOTCH_MAX_HZ, dynNotchConfig()->dyn_notch_max_hz);
        break;
#else
    case 114:
    case 115:
    case 116:
    case 117:
        break;
#endif
#ifdef USE_DSHOT_TELEMETRY
    case 118:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DSHOT_BIDIR, motorConfig()->dev.useDshotTelemetry);
        break;
#else
    case 118:
        break;
#endif
#ifdef USE_RPM_FILTER
    case 119:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_RPM_NOTCH_PRESET, rpmFilterConfig()->preset);
        break;
    case 120:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_RPM_NOTCH_MIN_HZ, rpmFilterConfig()->min_hz);
        break;
        SYSINFO_RPM_CASES(121, BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_PITCH_0, FD_PITCH, notch_source, blackboxTlvWriteU8)
        SYSINFO_RPM_CASES(137, BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_PITCH_0, FD_PITCH, notch_center, blackboxTlvWriteI16)
        SYSINFO_RPM_CASES(153, BB_TLV_TAG_GYRO_RPM_NOTCH_Q_PITCH_0, FD_PITCH, notch_q, blackboxTlvWriteU8)
        SYSINFO_RPM_CASES(169, BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_ROLL_0, FD_ROLL, notch_source, blackboxTlvWriteU8)
        SYSINFO_RPM_CASES(185, BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_ROLL_0, FD_ROLL, notch_center, blackboxTlvWriteI16)
        SYSINFO_RPM_CASES(201, BB_TLV_TAG_GYRO_RPM_NOTCH_Q_ROLL_0, FD_ROLL, notch_q, blackboxTlvWriteU8)
        SYSINFO_RPM_CASES(217, BB_TLV_TAG_GYRO_RPM_NOTCH_SOURCE_YAW_0, FD_YAW, notch_source, blackboxTlvWriteU8)
        SYSINFO_RPM_CASES(233, BB_TLV_TAG_GYRO_RPM_NOTCH_CENTER_YAW_0, FD_YAW, notch_center, blackboxTlvWriteI16)
        SYSINFO_RPM_CASES(249, BB_TLV_TAG_GYRO_RPM_NOTCH_Q_YAW_0, FD_YAW, notch_q, blackboxTlvWriteU8)
#else
    case 119 ... 264:
        break;
#endif
#if defined(USE_ACC)
    case 265:
        written = blackboxTlvWriteU16(BB_TLV_TAG_ACC_LPF_HZ, accelerometerConfig()->acc_lpf_hz * 100);
        break;
    case 266:
        written = blackboxTlvWriteU8(BB_TLV_TAG_ACC_HARDWARE, accelerometerConfig()->acc_hardware);
        break;
#else
    case 265:
    case 266:
        break;
#endif
#ifdef USE_BARO
    case 267:
        written = blackboxTlvWriteU8(BB_TLV_TAG_BARO_HARDWARE, barometerConfig()->baro_hardware);
        break;
#else
    case 267:
        break;
#endif
#ifdef USE_MAG
    case 268:
        written = blackboxTlvWriteU8(BB_TLV_TAG_MAG_HARDWARE, compassConfig()->mag_hardware);
        break;
#else
    case 268:
        break;
#endif
    case 269:
        written = blackboxTlvWriteU8(BB_TLV_TAG_GYRO_CAL_ON_FIRST_ARM, armingConfig()->gyro_cal_on_first_arm);
        break;
    case 270:
        written = blackboxTlvWriteU8(BB_TLV_TAG_SERIAL_RX_PROVIDER, rxConfig()->serialrx_provider);
        break;
    case 271:
        written = blackboxTlvWriteU8(BB_TLV_TAG_USE_UNSYNCED_PWM, motorConfig()->dev.useUnsyncedPwm);
        break;
    case 272:
        written = blackboxTlvWriteU8(BB_TLV_TAG_MOTOR_PWM_PROTOCOL, motorConfig()->dev.motorPwmProtocol);
        break;
    case 273:
        written = blackboxTlvWriteU16(BB_TLV_TAG_MOTOR_PWM_RATE, motorConfig()->dev.motorPwmRate);
        break;
    case 274:
        written = blackboxTlvWriteU16(BB_TLV_TAG_MINTHROTTLE, motorConfig()->minthrottle);
        break;
    case 275:
        written = blackboxTlvWriteU16(BB_TLV_TAG_MAXTHROTTLE, motorConfig()->maxthrottle);
        break;
    case 276:
        written = blackboxTlvWriteI16(BB_TLV_TAG_COLLECTIVE_RANGE_MIN, mixerInputs(MIXER_IN_STABILIZED_COLLECTIVE)->min);
        break;
    case 277:
        written = blackboxTlvWriteI16(BB_TLV_TAG_COLLECTIVE_RANGE_MAX, mixerInputs(MIXER_IN_STABILIZED_COLLECTIVE)->max);
        break;
    case 278:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DEBUG_MODE, debugMode);
        break;
    case 279:
        written = blackboxTlvWriteU8(BB_TLV_TAG_DEBUG_AXIS, debugAxis);
        break;
    case 280:
        written = blackboxTlvWriteU32(BB_TLV_TAG_FIELDS_MASK, blackboxConfig()->fields);
        break;
    case 281:
        written = blackboxTlvWriteU8(BB_TLV_TAG_INITIAL_PID_PROFILE, xmitState.initialPidProfileIndex);
        break;
    case 282:
        written = blackboxTlvWriteU8(BB_TLV_TAG_INITIAL_RATE_PROFILE, xmitState.initialRateProfileIndex);
        break;
    default:
        return true;
    }

    if (written) {
        ++xmitState.headerIndex;
    }

    return false;
}

#undef SYSINFO_RPM_CASES
