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

/*
 * Author: jflyper@github.com
 */
#include <ctype.h>

#include "platform.h"
#include "emfat.h"
#include "emfat_file.h"

#include "blackbox/blackbox_tlv.h"

#include "common/printf.h"
#include "common/time.h"
#include "common/utils.h"

#include "drivers/flash.h"
#include "drivers/light_led.h"
#include "drivers/time.h"
#include "drivers/usb_msc.h"

#include "io/flashfs.h"

#include "pg/flash.h"
#include "pg/pilot.h"

#define EMFAT_MAX_LOG_ENTRY 100

#define DATETIME_SIZE 19

#ifdef USE_EMFAT_AUTORUN
static const char autorun_file[] =
    "[autorun]\r\n"
    "icon=icon.ico\r\n"
    "label=Rotorflight Blackbox\r\n" ;
#define AUTORUN_SIZE (sizeof(autorun_file) - 1)
#endif

#ifdef USE_EMFAT_README
static const char readme_file[] =
    "This is readme file\r\n";
#define README_SIZE  (sizeof(readme_file) - 1)
#endif

#ifdef USE_EMFAT_ICON
static const char icon_file[] =
{
    #include "icon.hex"
};
#define ICON_SIZE    (sizeof(icon_file))
#endif

enum {
    EMFAT_ENTRY_DIR = 0,
#ifdef USE_EMFAT_AUTORUN
    EMFAT_ENTRY_AUTORUN,
#endif
#ifdef USE_EMFAT_ICON
    EMFAT_ENTRY_ICON,
#endif
#ifdef USE_EMFAT_README
    EMFAT_ENTRY_README,
#endif
    EMFAT_PREDEF_FILE_COUNT,

    // Two extra entries
    EMFAT_ENTRY_ALL_LOGS = EMFAT_PREDEF_FILE_COUNT,
    EMFAT_PREDEF_ENTRY_COUNT
};

// RTFL_002_20251012_141213.bbl
//     1234567890123456789012345
#define EMFAT_MAX_NAME_LENGTH (MAX_NAME_LENGTH + 25)

#define EMFAT_MAX_ENTRY (EMFAT_MAX_LOG_ENTRY + EMFAT_PREDEF_ENTRY_COUNT + 1)

#define CMA_TIME EMFAT_ENCODE_CMA_TIME(1,1,2000, 0,0,0)
#define CMA { CMA_TIME, CMA_TIME, CMA_TIME }

#if defined (USE_EMFAT_AUTORUN) || defined (USE_EMFAT_ICON) || defined (USE_EMFAT_README)
static void memory_read_proc(uint8_t *dest, int size, uint32_t offset, emfat_entry_t *entry)
{
    int len;

    if (offset > entry->curr_size) {
        return;
    }

    if (offset + size > entry->curr_size) {
        len = entry->curr_size - offset;
    } else {
        len = size;
    }

    memcpy(dest, &((char *)entry->user_data)[offset], len);
}
#endif

static void bblog_read_proc(uint8_t *dest, int size, uint32_t offset, emfat_entry_t *entry)
{
    UNUSED(entry);

    flashfsReadAbs(offset, dest, size);
}

static const emfat_entry_t entriesPredefined[] =
{
    // index                    name            dir    attr         lvl offset  size             max_size        user                time  read               write
    [EMFAT_ENTRY_DIR]       = { "",             true,  0,           0,  0,      0,               0,              0,                  CMA,  NULL,              NULL, { 0 } },
#ifdef USE_EMFAT_AUTORUN
    [EMFAT_ENTRY_AUTORUN]   = { "autorun.inf",  false, ATTR_HIDDEN, 1,  0,      AUTORUN_SIZE,    AUTORUN_SIZE,   (long)autorun_file, CMA,  memory_read_proc,  NULL, { 0 } },
#endif
#ifdef USE_EMFAT_ICON
    [EMFAT_ENTRY_ICON]      = { "icon.ico",     false, ATTR_HIDDEN, 1,  0,      ICON_SIZE,       ICON_SIZE,      (long)icon_file,    CMA,  memory_read_proc,  NULL, { 0 } },
#endif
#ifdef USE_EMFAT_README
    [EMFAT_ENTRY_README]    = { "readme.txt",   false, 0,           1,  0,      README_SIZE,     1024*1024,      (long)readme_file,  CMA,  memory_read_proc,  NULL, { 0 } },
#endif
    [EMFAT_ENTRY_ALL_LOGS]  = { "",             false, 0,           1,  0,      0,               0,              0,                  CMA,  bblog_read_proc,   NULL, { 0 } },
};

#ifdef USE_FLASHFS
static char logFileNames[EMFAT_MAX_LOG_ENTRY + 1][EMFAT_MAX_NAME_LENGTH];
#endif

static emfat_entry_t entries[EMFAT_MAX_ENTRY];

emfat_t emfat;

static uint32_t cmaTime = CMA_TIME;

#ifdef USE_FLASHFS
static char logPrefix[MAX_NAME_LENGTH + 1];
#endif

static void emfat_set_entry_cma(emfat_entry_t *entry)
{
    // Set file creation/modification/access times to be the same, either the default date or that from the RTC
    // In practise this will be when the filesystem is mounted as the date is passed from the host over USB
    entry->cma_time[0] = cmaTime;
    entry->cma_time[1] = cmaTime;
    entry->cma_time[2] = cmaTime;
}

#ifdef USE_FLASHFS
static inline int emfat_decode_bits(uint32_t v, uint8_t starting_bit, uint8_t length)
{
    return (v >> starting_bit) & ((1 << length) - 1);
}
static inline int emfat_decode_year(uint32_t cma)
{
    return emfat_decode_bits(cma, 9 + 16, 7) + 1980;
}
static inline int emfat_decode_month(uint32_t cma)
{
    return emfat_decode_bits(cma, 5 + 16, 4);
}
static inline int emfat_decode_day(uint32_t cma)
{
    return emfat_decode_bits(cma, 0 + 16, 5);
}
static inline int emfat_decode_hour(uint32_t cma)
{
    return emfat_decode_bits(cma, 11, 5);
}
static inline int emfat_decode_minute(uint32_t cma)
{
    return emfat_decode_bits(cma, 5, 6);
}
static inline int emfat_decode_second(uint32_t cma)
{
    return emfat_decode_bits(cma, 0, 5) << 1;
}

/*
 * Change illegal filename charactors to '_'.
 */
void legalize_filename(char *name)
{
    for (int i = 0; name[i] != '\0'; i++) {
        if (isalpha(name[i])) {
            continue;
        }
        if (isdigit(name[i])) {
            continue;
        }
        switch (name[i]) {
            case '$':
            case '%':
            case '-':
            case '_':
            case '@':
            case '~':
            case '`':
            case '!':
            case '(':
            case ')':
            case '{':
            case '}':
            case '^':
            case '#':
            case '&':
            case '.': // Spec says only 1 dot is allowed. We don't care this rule.
                continue;
        }

        name[i] = '_';
    }
}

static void emfat_set_log_file_name(emfat_entry_t *entry, int number)
{
    if (entry->cma_time[0] == cmaTime && number > 0) {
        tfp_sprintf(logFileNames[number],
                    "%s_%03d.bbl",
                    logPrefix,
                    number);
    } else {
        tfp_sprintf(logFileNames[number],
                    "%s%s_%04d%02d%02d_%02d%02d%02d.bbl",
                    logPrefix,
                    number == 0 ? "_all" : "",
                    emfat_decode_year(entry->cma_time[0]),
                    emfat_decode_month(entry->cma_time[0]),
                    emfat_decode_day(entry->cma_time[0]),
                    emfat_decode_hour(entry->cma_time[0]),
                    emfat_decode_minute(entry->cma_time[0]),
                    emfat_decode_second(entry->cma_time[0]));
    }

    entry->name = logFileNames[number];
}

static void emfat_set_entry_size(emfat_entry_t *entry, uint32_t offset, uint32_t size)
{
    entry->level = 1;
    entry->offset = offset;
    entry->curr_size = size;
    entry->max_size = entry->curr_size;
}

static void emfat_set_log_entry(emfat_entry_t *entry, uint32_t offset, uint32_t size)
{
    emfat_set_entry_size(entry, offset, size);

    // Log data reader
    entry->readcb = bblog_read_proc;

    // Set file modification/access times to be the same as the creation time
    entry->cma_time[1] = entry->cma_time[0];
    entry->cma_time[2] = entry->cma_time[0];
}

static int emfat_parse_decimal(const uint8_t *text, unsigned length)
{
    int value = 0;

    for (unsigned i = 0; i < length; i++) {
        if (text[i] < '0' || text[i] > '9') {
            return -1;
        }

        value = value * 10 + text[i] - '0';
    }

    return value;
}

static uint32_t emfat_parse_datetime(const uint8_t *text)
{
    if (text[4] != '-' || text[7] != '-' || text[10] != 'T' || text[13] != ':' || text[16] != ':') {
        return 0;
    }

    const int year = emfat_parse_decimal(&text[0], 4);
    const int month = emfat_parse_decimal(&text[5], 2);
    const int day = emfat_parse_decimal(&text[8], 2);
    const int hour = emfat_parse_decimal(&text[11], 2);
    const int minute = emfat_parse_decimal(&text[14], 2);
    const int second = emfat_parse_decimal(&text[17], 2);

    if (year < 1980 || year > 2107 || month < 1 || month > 12 ||
        hour < 0 || hour > 23 || minute < 0 || minute > 59 || second < 0 || second > 59) {
        return 0;
    }

    static const uint8_t daysPerMonth[] = { 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 };
    int daysInMonth = daysPerMonth[month - 1];
    if (month == 2 && (year % 4 == 0) && (year % 100 != 0 || year % 400 == 0)) {
        daysInMonth++;
    }

    if (day < 1 || day > daysInMonth) {
        return 0;
    }

    return EMFAT_ENCODE_CMA_TIME(day, month, year, hour, minute, second);
}

static uint16_t emfat_read_u16(const uint8_t *buffer)
{
    return buffer[0] | (buffer[1] << 8);
}

static uint32_t emfat_find_tlv_time(uint32_t start, uint32_t end, uint8_t *buffer)
{
    if (end < start || end - start < BLACKBOX_TLV_PREFIX_SIZE) {
        return 0;
    }

    uint32_t offset = start + BLACKBOX_TLV_PREFIX_SIZE;
    uint32_t timestamp = 0;
    bool datetimeFound = false;

    while (offset < end) {
        const uint32_t remaining = end - offset;
        const unsigned readLength = remaining < BLACKBOX_TLV_RECORD_HEADER_SIZE
            ? remaining
            : BLACKBOX_TLV_RECORD_HEADER_SIZE;

        if (readLength != BLACKBOX_TLV_RECORD_HEADER_SIZE ||
            flashfsReadAbs(offset, buffer, readLength) != (int)readLength) {
            return 0;
        }

        const uint16_t tag = emfat_read_u16(&buffer[0]);
        const uint16_t type = emfat_read_u16(&buffer[2]);
        const uint16_t size = emfat_read_u16(&buffer[4]);
        offset += BLACKBOX_TLV_RECORD_HEADER_SIZE;

        if (size > end - offset) {
            return 0;
        }

        if (tag == BB_TLV_TAG_END_OF_HEADERS) {
            if (type != BB_TLV_TYPE_MARKER || size != 0) {
                return 0;
            }

            return timestamp;
        }

        if (!datetimeFound && tag == BB_TLV_TAG_LOG_START_DATETIME &&
            type == BB_TLV_TYPE_STRING && size >= DATETIME_SIZE) {
            const uint32_t payloadRemaining = end - offset;
            const unsigned readLength = payloadRemaining < DATETIME_SIZE ? payloadRemaining : DATETIME_SIZE;

            if (readLength != DATETIME_SIZE ||
                flashfsReadAbs(offset, buffer, readLength) != (int)readLength) {
                return 0;
            }

            timestamp = emfat_parse_datetime(buffer);
            datetimeFound = true;
        }

        offset += size;
    }

    return 0;
}

static void emfat_add_log(emfat_entry_t *entry, int fileNumber, uint32_t start, uint32_t end, uint8_t *buffer)
{
    entry->cma_time[0] = emfat_find_tlv_time(start, end, buffer);
    if (entry->cma_time[0] == 0) {
        entry->cma_time[0] = cmaTime;
    }

    emfat_set_log_file_name(entry, fileNumber);
    emfat_set_log_entry(entry, start, end - start);
}

static int emfat_find_log(emfat_entry_t *entry, int maxCount, uint32_t flashfsUsedSpace)
{
    static uint8_t buffer[DATETIME_SIZE];

    const flashGeometry_t *geometry = flashGetGeometry();
    if (maxCount <= 0 || !geometry || geometry->pageSize == 0) {
        return 0;
    }

    uint32_t currOffset = 0;
    uint32_t lastOffset = 0;
    bool haveLog = false;
    int logCount = 0;

    while (currOffset < flashfsUsedSpace) {
        mscSetActive();
        mscActivityLed();

        const uint32_t remaining = flashfsUsedSpace - currOffset;
        const unsigned readLength = remaining < BLACKBOX_TLV_PREFIX_SIZE
            ? remaining
            : BLACKBOX_TLV_PREFIX_SIZE;

        if (flashfsReadAbs(currOffset, buffer, readLength) != (int)readLength) {
            break;
        }

        if (readLength == BLACKBOX_TLV_PREFIX_SIZE &&
            memcmp(buffer, BLACKBOX_TLV_MAGIC, BLACKBOX_TLV_MAGIC_SIZE) == 0 &&
            emfat_read_u16(&buffer[BLACKBOX_TLV_MAGIC_SIZE]) == BLACKBOX_TLV_VERSION) {
            if (haveLog) {
                emfat_add_log(entry, logCount + 1, lastOffset, currOffset, buffer);
                entry++;
                logCount++;

                if (logCount == maxCount) {
                    return logCount;
                }
            }

            lastOffset = currOffset;
            haveLog = true;
        }

        if (remaining <= geometry->pageSize) {
            break;
        }

        currOffset += geometry->pageSize;
    }

    if (haveLog && logCount < maxCount) {
        emfat_add_log(entry, logCount + 1, lastOffset, flashfsUsedSpace, buffer);
        logCount++;
    }

    return logCount;
}
#endif  // USE_FLASHFS

void emfat_init_files(void)
{
    emfat_entry_t *entry = entries;

    memset(entries, 0, sizeof(entries));

#ifdef USE_PERSISTENT_MSC_RTC
    rtcTime_t mscRebootRtc;
    if (rtcPersistRead(&mscRebootRtc)) {
        const int32_t rtcSeconds = rtcTimeGetSeconds(&mscRebootRtc);
        cmaTime = emfat_cma_time_from_unix((uint32_t)rtcSeconds);
    }
#endif

    // create the predefined entries
    for (size_t i = 0 ; i < EMFAT_PREDEF_FILE_COUNT ; i++) {
        memcpy(entry, &entriesPredefined[i], sizeof(emfat_entry_t));
        emfat_set_entry_cma(entry);
        entry++;
    }

#ifdef USE_FLASHFS
    strcpy(logPrefix, pilotConfig()->name[0] ? pilotConfig()->name : "rtfl");
    legalize_filename(logPrefix);

    flashInit(flashConfig());
    flashfsInit();
    LED0_OFF;

    const uint32_t flashfsUsedSpace = flashfsGetOffset();

    // Detect and create entries for each individual log
    const int logCount = emfat_find_log(entry, EMFAT_MAX_LOG_ENTRY, flashfsUsedSpace);
    entry += logCount;

    if (logCount > 0) {
        // Create the all logs entry that represents all used flash space to
        // allow downloading the entire log in one file
        memcpy(entry, &entriesPredefined[EMFAT_ENTRY_ALL_LOGS], sizeof(emfat_entry_t));

        emfat_set_entry_cma(entry);
        emfat_set_log_file_name(entry, 0);
        emfat_set_log_entry(entry, 0, flashfsUsedSpace);

        entry++;
    }
#endif // USE_FLASHFS

    emfat_init(&emfat, "Rotorflight", entries);

    LED0_OFF;
}
