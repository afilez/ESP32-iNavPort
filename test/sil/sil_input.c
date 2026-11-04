/*
 * T3 - scenario input replay implementation.
 */
#include "sil_input.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define SIL_LINE_MAX 1024
#define SIL_HEADER_MAX 32

static void trimLine(char *text)
{
    size_t len = strlen(text);

    while (len > 0) {
        char c = text[len - 1U];

        if (c == '\n' || c == '\r' || c == ' ' || c == '\t') {
            text[--len] = '\0';
        } else {
            break;
        }
    }
}

static int splitFields(char *line, char **fields, int maxFields)
{
    int count = 0;
    char *start = line;

    while (count < maxFields) {
        char *comma = strchr(start, ',');

        fields[count++] = start;
        if (comma == NULL) {
            break;
        }
        *comma = '\0';
        start = comma + 1;
    }
    return count;
}

static int findColumn(char **names, int count, const char *name)
{
    for (int i = 0; i < count; i++) {
        if (strcmp(names[i], name) == 0) {
            return i;
        }
    }
    return -1;
}

static bool parseInt(const char *text, int32_t *out)
{
    char *end = NULL;
    long value;

    if (text == NULL || *text == '\0') {
        return false;
    }
    value = strtol(text, &end, 10);
    if (end == text || *end != '\0') {
        return false;
    }
    *out = (int32_t)value;
    return true;
}

static bool ensureCapacity(void **array, size_t *capacity, size_t needed,
                           size_t elementSize)
{
    size_t next;
    void *grown;

    if (needed <= *capacity) {
        return true;
    }
    next = (*capacity == 0U) ? 256U : *capacity;
    while (next < needed) {
        next *= 2U;
    }
    grown = realloc(*array, next * elementSize);
    if (grown == NULL) {
        return false;
    }
    *array = grown;
    *capacity = next;
    return true;
}

static int headerColumns(FILE *file, char **names, int maxFields)
{
    char line[SIL_LINE_MAX];

    if (fgets(line, sizeof(line), file) == NULL) {
        return 0;
    }
    trimLine(line);
    return splitFields(line, names, maxFields);
}

static bool loadImu(const char *path, silReplay_t *replay,
                    const char **failureFile)
{
    FILE *file = fopen(path, "r");
    char line[SIL_LINE_MAX];
    char *names[SIL_HEADER_MAX];
    char *fields[SIL_HEADER_MAX];
    int nameCount;
    int fieldCount;
    int idxTime;
    int idxAx, idxAy, idxAz, idxGx, idxGy, idxGz;
    int idxTruthRoll, idxTruthPitch, idxPresent;
    int idxBaroUt, idxBaroRaw, idxBaroAlt;
    size_t capacity = 0U;
    uint32_t lastTime = 0U;
    bool haveLast = false;

    if (file == NULL) {
        *failureFile = path;
        return false;
    }
    nameCount = headerColumns(file, names, SIL_HEADER_MAX);
    for (int i = 0; i < nameCount; i++) {
        trimLine(names[i]);
    }
    idxTime = findColumn(names, nameCount, "time_ms");
    idxAx = findColumn(names, nameCount, "ax");
    idxAy = findColumn(names, nameCount, "ay");
    idxAz = findColumn(names, nameCount, "az");
    idxGx = findColumn(names, nameCount, "gx");
    idxGy = findColumn(names, nameCount, "gy");
    idxGz = findColumn(names, nameCount, "gz");
    idxTruthRoll = findColumn(names, nameCount, "truth_roll_cdeg");
    idxTruthPitch = findColumn(names, nameCount, "truth_pitch_cdeg");
    idxPresent = findColumn(names, nameCount, "i2c_present");
    idxBaroUt = findColumn(names, nameCount, "baro_ut");
    idxBaroRaw = findColumn(names, nameCount, "baro_raw24");
    idxBaroAlt = findColumn(names, nameCount, "baro_truth_alt_cm");

    if (idxTime < 0 || idxAx < 0 || idxAy < 0 || idxAz < 0 || idxGx < 0 ||
        idxGy < 0 || idxGz < 0 || idxTruthRoll < 0 || idxTruthPitch < 0 ||
        idxPresent < 0) {
        fclose(file);
        *failureFile = path;
        return false;
    }

    while (fgets(line, sizeof(line), file) != NULL) {
        silImuRow_t row;
        int32_t value;

        trimLine(line);
        if (line[0] == '\0') {
            continue;
        }
        fieldCount = splitFields(line, fields, SIL_HEADER_MAX);
        if (fieldCount <= idxPresent) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        memset(&row, 0, sizeof(row));
        if (!parseInt(fields[idxTime], &value) || value < 0) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        row.timeMs = (uint32_t)value;
        if (!parseInt(fields[idxAx], &value)) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        row.ax = (int16_t)value;
        (void)parseInt(fields[idxAy], &value);
        row.ay = (int16_t)value;
        (void)parseInt(fields[idxAz], &value);
        row.az = (int16_t)value;
        (void)parseInt(fields[idxGx], &value);
        row.gx = (int16_t)value;
        (void)parseInt(fields[idxGy], &value);
        row.gy = (int16_t)value;
        (void)parseInt(fields[idxGz], &value);
        row.gz = (int16_t)value;
        (void)parseInt(fields[idxTruthRoll], &row.truthRollCdeg);
        (void)parseInt(fields[idxTruthPitch], &row.truthPitchCdeg);
        (void)parseInt(fields[idxPresent], &value);
        row.i2cPresent = value != 0;

        if (idxBaroUt >= 0 && idxBaroRaw >= 0 && idxBaroAlt >= 0 &&
            fieldCount > idxBaroAlt && fields[idxBaroUt][0] != '\0' &&
            fields[idxBaroRaw][0] != '\0' && fields[idxBaroAlt][0] != '\0') {
            if (parseInt(fields[idxBaroUt], &row.baroUt) &&
                parseInt(fields[idxBaroRaw], &row.baroRaw24) &&
                parseInt(fields[idxBaroAlt], &row.baroTruthAltCm)) {
                row.hasBaro = true;
            }
        }

        if (haveLast && row.timeMs < lastTime) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        lastTime = row.timeMs;
        haveLast = true;

        if (!ensureCapacity((void **)&replay->imu, &capacity,
                            replay->imuCount + 1U, sizeof(replay->imu[0]))) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        replay->imu[replay->imuCount++] = row;
    }

    fclose(file);
    return true;
}

static bool loadRc(const char *path, silReplay_t *replay,
                   const char **failureFile)
{
    FILE *file = fopen(path, "r");
    char line[SIL_LINE_MAX];
    char *names[SIL_HEADER_MAX];
    char *fields[SIL_HEADER_MAX];
    int nameCount;
    int fieldCount;
    int idxTime;
    int idxChannel[16];
    int channelCount = 0;
    size_t capacity = 0U;
    uint32_t lastTime = 0U;
    bool haveLast = false;

    if (file == NULL) {
        *failureFile = path;
        return false;
    }
    nameCount = headerColumns(file, names, SIL_HEADER_MAX);
    for (int i = 0; i < nameCount; i++) {
        trimLine(names[i]);
    }
    idxTime = findColumn(names, nameCount, "time_ms");
    if (idxTime < 0) {
        fclose(file);
        *failureFile = path;
        return false;
    }
    for (int ch = 1; ch <= 16; ch++) {
        char name[8];
        int index;

        snprintf(name, sizeof(name), "ch%d", ch);
        index = findColumn(names, nameCount, name);
        if (index >= 0) {
            idxChannel[channelCount++] = index;
        }
    }
    if (channelCount == 0) {
        fclose(file);
        *failureFile = path;
        return false;
    }

    while (fgets(line, sizeof(line), file) != NULL) {
        silRcRow_t row;
        int32_t value;

        trimLine(line);
        if (line[0] == '\0') {
            continue;
        }
        fieldCount = splitFields(line, fields, SIL_HEADER_MAX);
        if (fieldCount <= idxTime) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        memset(&row, 0, sizeof(row));
        if (!parseInt(fields[idxTime], &value) || value < 0) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        row.timeMs = (uint32_t)value;
        row.count = (uint8_t)channelCount;
        for (int i = 0; i < channelCount; i++) {
            int index = idxChannel[i];

            if (index >= fieldCount || !parseInt(fields[index], &value)) {
                fclose(file);
                *failureFile = path;
                return false;
            }
            row.us[i] = (uint16_t)value;
        }
        if (haveLast && row.timeMs < lastTime) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        lastTime = row.timeMs;
        haveLast = true;
        if (!ensureCapacity((void **)&replay->rc, &capacity,
                            replay->rcCount + 1U, sizeof(replay->rc[0]))) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        replay->rc[replay->rcCount++] = row;
    }

    fclose(file);
    return true;
}

static bool loadGnss(const char *path, silReplay_t *replay,
                     const char **failureFile)
{
    FILE *file = fopen(path, "r");
    char line[SIL_LINE_MAX];
    char *names[SIL_HEADER_MAX];
    char *fields[SIL_HEADER_MAX];
    int nameCount;
    int fieldCount;
    int idxTime, idxLat, idxLon, idxAlt, idxSpeed, idxCourse;
    size_t capacity = 0U;
    uint32_t lastTime = 0U;
    bool haveLast = false;

    if (file == NULL) {
        *failureFile = path;
        return false;
    }
    nameCount = headerColumns(file, names, SIL_HEADER_MAX);
    for (int i = 0; i < nameCount; i++) {
        trimLine(names[i]);
    }
    idxTime = findColumn(names, nameCount, "time_ms");
    idxLat = findColumn(names, nameCount, "lat_e7");
    idxLon = findColumn(names, nameCount, "lon_e7");
    idxAlt = findColumn(names, nameCount, "alt_mm");
    idxSpeed = findColumn(names, nameCount, "speed_cms");
    idxCourse = findColumn(names, nameCount, "course_cdeg");
    if (idxTime < 0 || idxLat < 0 || idxLon < 0 || idxAlt < 0 ||
        idxSpeed < 0 || idxCourse < 0) {
        fclose(file);
        *failureFile = path;
        return false;
    }

    while (fgets(line, sizeof(line), file) != NULL) {
        silGnssRow_t row;
        int32_t n[6];
        int indexes[6] = { idxTime, idxLat, idxLon, idxAlt, idxSpeed,
                           idxCourse };

        trimLine(line);
        if (line[0] == '\0') {
            continue;
        }
        fieldCount = splitFields(line, fields, SIL_HEADER_MAX);
        for (int i = 0; i < 6; i++) {
            if (indexes[i] >= fieldCount ||
                !parseInt(fields[indexes[i]], &n[i])) {
                fclose(file);
                *failureFile = path;
                return false;
            }
        }
        if (n[0] < 0 || n[4] < 0 || n[5] < 0) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        row.timeMs = (uint32_t)n[0];
        row.latE7 = n[1];
        row.lonE7 = n[2];
        row.altMm = n[3];
        row.speedCms = n[4];
        row.courseCdeg = n[5];
        if (haveLast && row.timeMs < lastTime) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        lastTime = row.timeMs;
        haveLast = true;
        if (!ensureCapacity((void **)&replay->gnss, &capacity,
                            replay->gnssCount + 1U, sizeof(replay->gnss[0]))) {
            fclose(file);
            *failureFile = path;
            return false;
        }
        replay->gnss[replay->gnssCount++] = row;
    }

    fclose(file);
    return true;
}

bool silReplayLoad(silReplay_t *replay, const silScenario_t *scenario,
                   const char **failureFile)
{
    if (replay == NULL || scenario == NULL) {
        return false;
    }
    memset(replay, 0, sizeof(*replay));
    replay->gnssSent = (size_t)-1;
    if (scenario->mode == SIL_MODE_REPLAY) {
        if (!loadImu(scenario->imuFile, replay, failureFile)) {
            return false;
        }
    }
    if (!loadRc(scenario->rcFile, replay, failureFile)) {
        return false;
    }
    if (!loadGnss(scenario->gnssFile, replay, failureFile)) {
        return false;
    }
    return true;
}

void silReplayFree(silReplay_t *replay)
{
    if (replay == NULL) {
        return;
    }
    free(replay->imu);
    free(replay->rc);
    free(replay->gnss);
    memset(replay, 0, sizeof(*replay));
}

const silImuRow_t *silReplayImuAt(silReplay_t *replay, uint32_t nowMs)
{
    while (replay->imuNext < replay->imuCount &&
           replay->imu[replay->imuNext].timeMs <= nowMs) {
        replay->imuCurrent = &replay->imu[replay->imuNext];
        replay->imuNext++;
    }
    return replay->imuCurrent;
}

const silRcRow_t *silReplayRcAt(silReplay_t *replay, uint32_t nowMs)
{
    while (replay->rcNext < replay->rcCount &&
           replay->rc[replay->rcNext].timeMs <= nowMs) {
        replay->rcCurrent = &replay->rc[replay->rcNext];
        replay->rcNext++;
    }
    return replay->rcCurrent;
}

const silGnssRow_t *silReplayGnssDue(silReplay_t *replay, uint32_t nowMs)
{
    bool advanced = false;

    while (replay->gnssNext < replay->gnssCount &&
           replay->gnss[replay->gnssNext].timeMs <= nowMs) {
        replay->gnssNext++;
        advanced = true;
    }
    if (!advanced || replay->gnssNext == 0U) {
        return NULL;
    }
    if (replay->gnssNext - 1U == replay->gnssSent) {
        return NULL;
    }
    replay->gnssSent = replay->gnssNext - 1U;
    return &replay->gnss[replay->gnssSent];
}

static uint32_t countMissing(uint32_t durationMs, size_t count,
                             uint32_t periodMs)
{
    uint32_t expected;

    if (count == 0U) {
        return 0U;
    }
    expected = (durationMs + periodMs - 1U) / periodMs;
    return expected > count ? expected - (uint32_t)count : 0U;
}

void silReplayCountMissing(const silReplay_t *replay, uint32_t durationMs,
                           uint32_t *missingImu, uint32_t *missingRc,
                           uint32_t *missingGnss)
{
    if (missingImu != NULL) {
        *missingImu = countMissing(durationMs, replay->imuCount,
                                   SIL_IMU_PERIOD_MS);
    }
    if (missingRc != NULL) {
        *missingRc = countMissing(durationMs, replay->rcCount,
                                  SIL_RC_PERIOD_MS);
    }
    if (missingGnss != NULL) {
        *missingGnss = countMissing(durationMs, replay->gnssCount,
                                    SIL_GNSS_PERIOD_MS);
    }
}

static int appendFormat(char *out, size_t cap, size_t used, const char *fmt,
                        ...)
{
    va_list args;
    int written;

    if (used >= cap) {
        return -1;
    }
    va_start(args, fmt);
    written = vsnprintf(out + used, cap - used, fmt, args);
    va_end(args);
    if (written < 0 || (size_t)written >= cap - used) {
        return -1;
    }
    return (int)(used + (size_t)written);
}

static int finishSentence(char *out, size_t cap, size_t sentenceStart,
                          size_t used)
{
    unsigned char checksum = 0U;
    int written;

    if (used <= sentenceStart + 1U || out[sentenceStart] != '$') {
        return -1;
    }
    for (size_t i = sentenceStart + 1U; i < used; i++) {
        checksum ^= (unsigned char)out[i];
    }
    written = appendFormat(out, cap, used, "*%02X\r\n", checksum);
    return written;
}

static void coordinateText(int32_t e7, bool latitude, char *out, size_t cap)
{
    int64_t magnitude = e7 < 0 ? -(int64_t)e7 : (int64_t)e7;
    int32_t degrees = (int32_t)(magnitude / 10000000LL);
    int64_t rem = magnitude % 10000000LL;
    int64_t scale = (rem * 6LL + 5LL) / 10LL;
    int32_t minutes = (int32_t)(scale / 100000LL);
    int32_t fraction = (int32_t)(scale % 100000LL);

    if (latitude) {
        snprintf(out, cap, "%02d%02d.%05d", degrees, minutes, fraction);
    } else {
        snprintf(out, cap, "%03d%02d.%05d", degrees, minutes, fraction);
    }
}

int silNmeaBuild(const silGnssRow_t *row, char *out, size_t cap)
{
    char lat[24];
    char lon[24];
    uint32_t secondsOfDay = (row->timeMs / 1000U) % 86400U;
    uint32_t hours = secondsOfDay / 3600U;
    uint32_t minutes = (secondsOfDay / 60U) % 60U;
    uint32_t seconds = secondsOfDay % 60U;
    uint32_t centi = (row->timeMs % 1000U) / 10U;
    int32_t altMm = row->altMm;
    int32_t altWhole = altMm / 1000;
    int32_t altDeci = (altMm < 0 ? -altMm : altMm) % 1000 / 100;
    int32_t knotsMilli;
    int32_t courseCenti = row->courseCdeg;
    int written;
    size_t used = 0U;
    size_t rmcStart;

    coordinateText(row->latE7, true, lat, sizeof(lat));
    coordinateText(row->lonE7, false, lon, sizeof(lon));

    out[0] = '\0';
    written = appendFormat(out, cap, used,
                           "$GPGGA,%02u%02u%02u.%02u,%s,%c,%s,%c,2,12,1.0,"
                           "%d.%d,M,0.0,M,,",
                           hours, minutes, seconds, centi, lat,
                           row->latE7 < 0 ? 'S' : 'N', lon,
                           row->lonE7 < 0 ? 'W' : 'E', altWhole, altDeci);
    if (written < 0) {
        return -1;
    }
    used = (size_t)written;
    written = finishSentence(out, cap, 0U, used);
    if (written < 0) {
        return -1;
    }
    used = (size_t)written;

    rmcStart = used;
    knotsMilli = (int32_t)(((int64_t)row->speedCms * 9000LL +
                            (row->speedCms >= 0 ? 231LL : -231LL)) /
                           463LL);
    written = appendFormat(out, cap, used,
                           "$GPRMC,%02u%02u%02u.%02u,A,%s,%c,%s,%c,"
                           "%d.%03d,%d.%02d,010124,,",
                           hours, minutes, seconds, centi, lat,
                           row->latE7 < 0 ? 'S' : 'N', lon,
                           row->lonE7 < 0 ? 'W' : 'E',
                           knotsMilli / 1000, knotsMilli % 1000,
                           courseCenti / 100, courseCenti % 100);
    if (written < 0) {
        return -1;
    }
    used = (size_t)written;
    written = finishSentence(out, cap, rmcStart, used);
    if (written < 0) {
        return -1;
    }
    return written;
}
