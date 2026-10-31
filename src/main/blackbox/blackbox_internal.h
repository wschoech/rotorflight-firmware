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

#include <stdbool.h>
#include <stdint.h>

#include "blackbox.h"

typedef struct xmitState {
    uint32_t headerIndex;
    uint8_t initialPidProfileIndex;
    uint8_t initialRateProfileIndex;

    /* Since these fields are used during different blackbox states (never simultaneously) we can
     * overlap them to save on RAM
     */
    union {
        int fieldIndex;
        uint32_t startTime;
    } u;
} xmitState_t;

extern xmitState_t xmitState;
extern uint32_t blackboxPInterval;
extern uint32_t blackboxIInterval;
extern uint32_t blackboxSInterval;
extern uint32_t blackboxGInterval;

uint32_t blackboxGetRateDenom(void);
uint16_t blackboxGetVbatReference(void);

bool isFieldEnabled(FlightLogFieldSelect_e field);
void blackboxBuildConditionCache(void);
bool testBlackboxCondition(FlightLogFieldCondition condition);
