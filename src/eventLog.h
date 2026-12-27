// =============================================================================
// Persistent event log for the base station
// =============================================================================
// Keeps the last LOG_SIZE events in flash (NVS), so they survive restarts and
// power cuts. Each event rewrites one small record, never the whole log. Only
// log real events here, not periodic status, to keep flash wear negligible.
// =============================================================================
#pragma once

#include <Arduino.h>
#include <Preferences.h>

#define LOG_SIZE         50
#define LOG_NAMESPACE    "rtk-log"

// Stored in flash: add new codes at the end and never renumber existing ones.
enum EventCode : uint8_t {
    EV_NONE = 0,
    EV_STARTED,            // a = restart reason
    EV_WIFI_CONNECTED,     // a = RSSI
    EV_WIFI_LOST,
    EV_WIFI_RADIO_RESET,   // a = minutes offline
    EV_WIFI_REBOOT,        // a = minutes offline
    EV_SURVEY_STARTED,     // a = target mm
    EV_SURVEY_FINISHED,    // a = seconds, b = uncertainty mm
    EV_SURVEY_NOT_SAVED,
    EV_POSITION_LOADED,
    EV_POSITION_REJECTED,
    EV_POSITION_CLEARED,
    EV_TARGET_CHANGED,     // a = target mm
    EV_GNSS_LOST,
    EV_GNSS_CONNECTED,
    EV_RTCM_STARTED,
    EV_RTCM_STOPPED,
    EV_OTA_STARTED,
    EV_OTA_FINISHED,
    EV_OTA_FAILED,         // a = error
    EV_WEB_REBOOT,
    EV_LOG_CLEARED,
};

struct LogEvent {
    uint32_t seq;      // 0 = empty slot
    uint32_t epoch;    // UTC seconds; 0 = clock not known yet
    uint32_t uptime;   // Seconds since that start of the base
    int32_t a;
    int32_t b;
    uint8_t code;
    uint8_t reserved[3];
};

const char *restartReasonName(int reason);   // Provided by the application

static LogEvent logEvents[LOG_SIZE];
static uint32_t logLastSeq = 0;
static uint32_t logFirstSeqThisBoot = 1;
static uint32_t logRevision = 0;     // Changes whenever the page should reload the log
static bool clockKnown = false;
static uint32_t clockOffset = 0;     // UTC seconds minus uptime seconds

static void writeLogSlot(uint32_t slot) {
    char key[8];
    snprintf(key, sizeof(key), "e%u", (unsigned)slot);
    Preferences store;
    if (!store.begin(LOG_NAMESPACE, false)) return;
    store.putBytes(key, &logEvents[slot], sizeof(LogEvent));
    store.end();
}

static void loadEventLog() {
    Preferences store;
    if (store.begin(LOG_NAMESPACE, true)) {
        for (uint32_t slot = 0; slot < LOG_SIZE; slot++) {
            char key[8];
            snprintf(key, sizeof(key), "e%u", (unsigned)slot);
            LogEvent event = {};
            if (!store.isKey(key) || store.getBytes(key, &event, sizeof(event)) != sizeof(event)) continue;
            if (!event.seq || event.seq % LOG_SIZE != slot) continue;
            logEvents[slot] = event;
            logLastSeq = max(logLastSeq, event.seq);
        }
        store.end();
    }
    logFirstSeqThisBoot = logLastSeq + 1;
}

static void logEvent(EventCode code, int32_t a = 0, int32_t b = 0) {
    uint32_t uptime = millis() / 1000;
    LogEvent event = {};
    event.seq = ++logLastSeq;
    event.epoch = clockKnown ? clockOffset + uptime : 0;
    event.uptime = uptime;
    event.a = a;
    event.b = b;
    event.code = code;
    uint32_t slot = event.seq % LOG_SIZE;
    logEvents[slot] = event;
    logRevision++;
    writeLogSlot(slot);
}

static void clearEventLog() {
    Preferences store;
    if (store.begin(LOG_NAMESPACE, false)) {
        store.clear();
        store.end();
    }
    memset(logEvents, 0, sizeof(logEvents));
    logFirstSeqThisBoot = logLastSeq + 1;
    logEvent(EV_LOG_CLEARED);
}

static uint32_t utcToEpoch(int year, int month, int day, int hour, int minute, int second) {
    // Days since 1970-01-01 in the Gregorian calendar, counting years from March.
    int y = month <= 2 ? year - 1 : year;
    int era = y / 400, yearOfEra = y - era * 400;
    int dayOfYear = (153 * (month + (month > 2 ? -3 : 9)) + 2) / 5 + day - 1;
    int dayOfEra = yearOfEra * 365 + yearOfEra / 4 - yearOfEra / 100 + dayOfYear;
    int32_t days = era * 146097 + dayOfEra - 719468;
    return (uint32_t)days * 86400UL + hour * 3600UL + minute * 60UL + second;
}

// Called with GNSS time. The first time, it also dates the events that were
// logged since this start, before the clock was known.
static void setLogClock(uint32_t epoch) {
    clockOffset = epoch - millis() / 1000;
    if (clockKnown) return;
    clockKnown = true;
    for (uint32_t slot = 0; slot < LOG_SIZE; slot++) {
        LogEvent &event = logEvents[slot];
        if (event.seq < logFirstSeqThisBoot || event.epoch) continue;
        event.epoch = clockOffset + event.uptime;
        writeLogSlot(slot);
    }
    logRevision++;
}

// Texts must not contain quotes or backslashes: they go into JSON unescaped.
static void describeEvent(const LogEvent &e, char *out, size_t size) {
    int a = (int)e.a, b = (int)e.b;
    switch (e.code) {
        case EV_STARTED:          snprintf(out, size, "Base started: %s", restartReasonName(a)); break;
        case EV_WIFI_CONNECTED:   snprintf(out, size, "Wi-Fi connected (%d dBm)", a); break;
        case EV_WIFI_LOST:        snprintf(out, size, "Wi-Fi lost"); break;
        case EV_WIFI_RADIO_RESET: snprintf(out, size, "Offline for %d min, Wi-Fi radio restarted", a); break;
        case EV_WIFI_REBOOT:      snprintf(out, size, "Offline for %d min, rebooting", a); break;
        case EV_SURVEY_STARTED:   snprintf(out, size, "Survey-In started, target %d mm", a); break;
        case EV_SURVEY_FINISHED:
            snprintf(out, size, "Survey-In finished after %d h %d min, position saved (%d mm)",
                     a / 3600, a % 3600 / 60, b);
            break;
        case EV_SURVEY_NOT_SAVED: snprintf(out, size, "Survey-In finished, but the position could not be read"); break;
        case EV_POSITION_LOADED:  snprintf(out, size, "Saved base position loaded"); break;
        case EV_POSITION_REJECTED: snprintf(out, size, "GNSS module rejected the saved base position"); break;
        case EV_POSITION_CLEARED: snprintf(out, size, "Saved base position cleared from the web page"); break;
        case EV_TARGET_CHANGED:   snprintf(out, size, "Target accuracy changed to %d mm", a); break;
        case EV_GNSS_LOST:        snprintf(out, size, "GNSS module not responding"); break;
        case EV_GNSS_CONNECTED:   snprintf(out, size, "GNSS module responding again"); break;
        case EV_RTCM_STARTED:     snprintf(out, size, "Sending corrections"); break;
        case EV_RTCM_STOPPED:     snprintf(out, size, "No corrections from the GNSS module for 30 s"); break;
        case EV_OTA_STARTED:      snprintf(out, size, "OTA update started"); break;
        case EV_OTA_FINISHED:     snprintf(out, size, "OTA update finished"); break;
        case EV_OTA_FAILED:       snprintf(out, size, "OTA update failed (error %d)", a); break;
        case EV_WEB_REBOOT:       snprintf(out, size, "Reboot requested from the web page"); break;
        case EV_LOG_CLEARED:      snprintf(out, size, "Event log cleared"); break;
        default:                  snprintf(out, size, "Unknown event %u", e.code); break;
    }
}

// 0 = normal, 1 = good, 2 = warning, 3 = problem
static uint8_t eventLevel(const LogEvent &e) {
    switch (e.code) {
        case EV_WIFI_CONNECTED: case EV_SURVEY_FINISHED: case EV_POSITION_LOADED:
        case EV_GNSS_CONNECTED: case EV_RTCM_STARTED: case EV_OTA_FINISHED:
            return 1;
        case EV_WIFI_LOST: case EV_WIFI_RADIO_RESET: case EV_WIFI_REBOOT: case EV_POSITION_CLEARED:
            return 2;
        case EV_GNSS_LOST: case EV_RTCM_STOPPED: case EV_OTA_FAILED:
        case EV_POSITION_REJECTED: case EV_SURVEY_NOT_SAVED:
            return 3;
        default:
            return 0;
    }
}

// Newest first: [{"t":epoch,"up":uptime,"level":n,"text":"..."}]
static String eventLogJson() {
    String j;
    j.reserve(LOG_SIZE * 120);
    j = "[";
    for (uint32_t n = 0; n < LOG_SIZE && n < logLastSeq; n++) {
        uint32_t seq = logLastSeq - n;
        const LogEvent &event = logEvents[seq % LOG_SIZE];
        if (event.seq != seq) break;   // Cleared, or older than the log
        char text[96], line[180];
        describeEvent(event, text, sizeof(text));
        snprintf(line, sizeof(line), "%s{\"t\":%u,\"up\":%u,\"level\":%u,\"text\":\"%s\"}",
                 n ? "," : "", (unsigned)event.epoch, (unsigned)event.uptime, eventLevel(event), text);
        j += line;
    }
    j += "]";
    return j;
}
