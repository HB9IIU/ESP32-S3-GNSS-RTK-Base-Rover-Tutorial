// =============================================================================
// Headless RTK Base Station -- ESP32-S3-WROOM-1 + u-blox ZED-F9P + 3DR/SiK
// =============================================================================
// Critical path:
//   ZED-F9P UART1 -> SparkFun parser -> CRC-validated RTCM3 -> 3DR UART2
//
// UBX monitoring messages remain enabled during relay. This provides live
// satellite, DOP and position-quality data without forwarding UBX bytes to the
// rover. Wi-Fi, web and OTA are optional and never cause a reboot.
// =============================================================================

#include <Arduino.h>
#include <SparkFun_u-blox_GNSS_v3.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <esp_now.h>
#ifdef RGB_LED_PIN
#include <Adafruit_NeoPixel.h>
#endif
#include "eventLog.h"
#include "myconfig.h"   // WIFI_SSID, WIFI_PASS, BASE_OTA_PASSWORD — copy from myconfig.h.example

// Generic defaults. PlatformIO build flags can override these for another
// ESP32-S3 carrier without changing the application source.
#ifndef GPS_RX_PIN
#define GPS_RX_PIN       4   // UART1 RX <- ZED-F9P TX1
#endif
#ifndef GPS_TX_PIN
#define GPS_TX_PIN       5   // UART1 TX -> ZED-F9P RX1
#endif
#ifndef TELE_RX_PIN
#define TELE_RX_PIN     17   // UART2 RX <- 3DR radio TX
#endif
#ifndef TELE_TX_PIN
#define TELE_TX_PIN     18   // UART2 TX -> 3DR radio RX
#endif
#define TELE_BAUD        57600
#define GPS_BAUD         38400

#define SVIN_MIN_TIME_S  300
#define SVIN_DEFAULT_ACC_MM 100
#define SVIN_MIN_TARGET_MM  10
#define SVIN_MAX_TARGET_MM  10000
#define GNSS_STABLE_TIME_S 15
#define GNSS_MIN_SV      12
#define GNSS_MAX_PDOP    2.5f
#define GNSS_MAX_HACC_M  5.0f
#define SVIN_PLOT_MIN_TIME_S 15
#define SVIN_RESULT_HOLD_S 15

#define WIFI_HOSTNAME    "rtk-base-tele"
#define WIFI_TIMEOUT_S   20
#define WIFI_RETRY_S     60
#define WIFI_RADIO_RESET_S 300   // Offline this long: switch the Wi-Fi radio off and on
#define WIFI_REBOOT_S    900     // Offline this long: reboot, if it is safe to do so
#define OTA_PASSWORD     BASE_OTA_PASSWORD

#define RTCM_PREAMBLE    0xD3
#define RTCM_MAX_FRAME   1029
#define SVIN_HISTORY_SIZE 600
#define MAX_SATELLITES   64
#define PROFILE_VERSION  2

HardwareSerial GPS_Serial(1);
HardwareSerial Tele_Serial(2);
SFE_UBLOX_GNSS_SERIAL myGNSS;
WebServer webServer(80);
Preferences prefs;

enum BaseState { ACQUIRING, SURVEY_IN, RELAY };
static BaseState baseState = ACQUIRING;
static bool gnssReady = false;
static uint32_t gnssRetryCount = 0;
static uint32_t gnssLastRetryDurationMs = 0;
static int gnssMaxBufferedBytes = 0;
static bool networkReady = false;
static bool wifiAttempting = false;
static uint32_t wifiAttemptStartedMs = 0;
static uint32_t lastWifiAttemptMs = 0;
static uint32_t lastWifiOnlineMs = 0;        // Stays 0 until the first connection
static bool wifiConnectedSinceBoot = false;
static bool wifiRadioResetDone = false;

// Survives a software restart (but not a power cut), so the dashboard can say
// why the base restarted.
#define WIFI_RECOVERY_MAGIC 0x57694669UL
RTC_NOINIT_ATTR static uint32_t wifiRecoveryMarker;
static bool restartedForWifi = false;

static bool rebootRequested = false;
static uint32_t rebootAtMs = 0;

#ifdef RGB_LED_PIN
static Adafruit_NeoPixel rgbLed(1, RGB_LED_PIN, NEO_GRB + NEO_KHZ800);
static uint32_t ledLastColor = 0xFFFFFFFFUL;
static uint32_t wifiFlashStartedMs = 0;
static bool wifiSuccessAnimation = false;
static bool wifiWasConnected = false;
static uint32_t rtcmBlipUntilMs = 0;
static uint32_t lastRtcmBlipMs = 0;

static void setStatusLed(uint8_t red, uint8_t green, uint8_t blue) {
    uint32_t color = rgbLed.Color(red, green, blue);
    if (color == ledLastColor) return;
    ledLastColor = color;
    rgbLed.setPixelColor(0, color);
    rgbLed.show();
}

static void triggerWifiSuccessAnimation() {
    wifiSuccessAnimation = true;
    wifiFlashStartedMs = millis();
}

static void triggerRtcmBlip() {
    uint32_t now = millis();
    if (now - lastRtcmBlipMs < 200) return;
    lastRtcmBlipMs = now;
    rtcmBlipUntilMs = now + 40;
}

static void serviceStatusLed() {
    uint32_t now = millis();

    // Five 100 ms green flashes when Wi-Fi connects.
    if (wifiSuccessAnimation) {
        uint32_t elapsed = now - wifiFlashStartedMs;
        if (elapsed < 1000) {
            bool on = ((elapsed / 100) & 1U) == 0;
            setStatusLed(0, on ? 32 : 0, 0);
            return;
        }
        wifiSuccessAnimation = false;
    }

    // A validated RTCM frame produces a short green blip during relay mode.
    if (baseState == RELAY && (int32_t)(rtcmBlipUntilMs - now) > 0) {
        setStatusLed(0, 32, 0);
        return;
    }

    if (!gnssReady) {
        setStatusLed(((now / 100) & 1U) == 0 ? 32 : 0, 0, 0);
        return;
    }
    if (wifiAttempting) {
        setStatusLed(((now / 250) & 1U) == 0 ? 24 : 0, 0, 0);
        return;
    }
    if (WiFi.status() != WL_CONNECTED && (now % 5000UL) < 80) {
        setStatusLed(20, 0, 20);
        return;
    }

    if (baseState == ACQUIRING) {
        bool on = ((now / 500) & 1U) == 0;
        setStatusLed(on ? 24 : 0, on ? 10 : 0, 0);
    } else if (baseState == SURVEY_IN) {
        setStatusLed(0, 0, (now % 1000UL) < 200 ? 32 : 0);
    } else {
        setStatusLed(0, 0, 0);
    }
}
#else
static inline void triggerWifiSuccessAnimation() {}
static inline void triggerRtcmBlip() {}
static inline void serviceStatusLed() {}
#endif

// Survey and GNSS quality
static uint32_t svInTime = 0;
static float svInAcc = 0.0f;
static bool svInValid = false;
static uint8_t baseSV = 0;
static uint8_t baseFix = 0;
static float baseHAcc = 0.0f;
static float basePDOP = 0.0f;
static bool qualityLive = false;
static int32_t liveLatitude = 0, liveLongitude = 0, liveHeightMm = 0;
static uint32_t liveHAccMm = 0, lastLivePositionMs = 0;
static bool livePositionValid = false;
static float svInHistory[SVIN_HISTORY_SIZE];
static uint16_t svInHistIdx = 0;
static uint16_t svInHistLen = 0;
static uint16_t gnssStableSec = 0;
static bool gnssQualityReady = false;
static uint32_t surveyCompletedMs = 0;
static uint32_t surveyTargetMm = SVIN_DEFAULT_ACC_MM;

// Saved high-precision LLA base profile.
static bool hasSavedPos = false;
static int32_t savedLat = 0;       // 1e-7 degrees
static int8_t savedLatHp = 0;      // 1e-9 degrees
static int32_t savedLon = 0;       // 1e-7 degrees
static int8_t savedLonHp = 0;      // 1e-9 degrees
static int32_t savedAltCm = 0;     // centimetres above ellipsoid
static int8_t savedAltHp = 0;      // 0.1 mm
static uint32_t savedSurveySec = 0;
static uint32_t savedSurveyAccMm = 0;

// Signal configuration cache
static uint8_t sigGpsEna, sigGpsL1, sigGpsL2;
static uint8_t sigGloEna, sigGloL1, sigGloL2;
static uint8_t sigGalEna, sigGalE1, sigGalE5;
static uint8_t sigBdsEna, sigBdsB1, sigBdsB2;

// Live satellite snapshot from UBX-NAV-SAT
struct SatelliteInfo {
    uint8_t gnssId;
    uint8_t svId;
    uint8_t cno;
    int8_t elevation;
    int16_t azimuth;
    bool used;
    uint8_t health;
};
static SatelliteInfo satellites[MAX_SATELLITES];
static uint8_t satelliteCount = 0;
static uint32_t lastNavSatMs = 0;

// RTCM health
static const uint16_t RTCM_TYPES[] = {1005, 1074, 1084, 1094, 1124, 1230};
static uint32_t rtcmTypeCount[] = {0, 0, 0, 0, 0, 0};
static uint32_t rtcmTypeLastMs[] = {0, 0, 0, 0, 0, 0};
static uint8_t rtcmBuf[RTCM_MAX_FRAME];
static uint16_t rtcmIdx = 0;
static int32_t rtcmExpected = -1;
static uint32_t rtcmFramesSent = 0;
static uint32_t rtcmBytesSent = 0;
static uint32_t rtcmCrcErrors = 0;
static uint32_t rtcmLengthErrors = 0;
static uint32_t lastRtcmMs = 0;
static float rtcmFramesPerSec = 0.0f;
static float rtcmBytesPerSec = 0.0f;

// ESP-NOW broadcast — a second, independent RTCM output path alongside the
// 3DR/Tele_Serial radio, for rovers that don't have a 3DR radio (e.g. the
// LC29H(EA) rover). Same validated bytes, chunked to fit ESP-NOW's per-packet
// limit; the receiving parser doesn't care where chunk boundaries fall.
// Broadcast (not paired to a specific MAC) so additional ESP-NOW rovers can
// be added later without touching this file.
#define ESPNOW_CHUNK_SIZE 200
static const uint8_t ESPNOW_BROADCAST_ADDR[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
static bool espNowReady = false;
static uint32_t espNowBytesSent = 0;
static uint32_t espNowSendErrors = 0;

static String gnssModule = "unknown";
static String gnssFirmware = "unknown";
static String gnssProtocol = "unknown";
static String gnssHardware = "unknown";
static String gnssChipId = "unknown";
static String gnssSystems = "unknown";

// Antenna and interference state, polled from the receiver every few seconds.
#define RF_POLL_MS       10000
#define RF_STALE_MS      35000   // Tolerate a few missed replies before reporting a problem
#define GNSS_QUIET_MS    60
#define WIFI_LOST_LOG_MS 10000   // Do not log shorter Wi-Fi interruptions
#define RTCM_STOPPED_MS  30000
static UBX_MON_RF_data_t rfInfo;
static bool rfInfoValid = false;
static bool gnssLostLogged = false;
static uint32_t rfFailures = 0;

// Read once at startup: getSketchSize() walks the whole image in flash.
static uint32_t firmwareSize = 0;
static uint32_t firmwareSlotSize = 0;

static void processRTCMByte(uint8_t b);

// SparkFun defines this as weak specifically so applications can consume RTCM
// while the same parser continues to process UBX monitoring messages.
void DevUBLOXGNSS::processRTCM(uint8_t incoming) {
    processRTCMByte(incoming);
}

static uint32_t crc24q(const uint8_t *data, size_t len) {
    uint32_t crc = 0;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint32_t)data[i] << 16;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc <<= 1;
            if (crc & 0x1000000UL) crc ^= 0x1864CFBUL;
        }
    }
    return crc & 0xFFFFFFUL;
}

static void resetRtcmParser() {
    rtcmIdx = 0;
    rtcmExpected = -1;
}

// Fire-and-forget: chunk the validated RTCM bytes into <=ESPNOW_CHUNK_SIZE
// pieces and broadcast each over ESP-NOW. This is independent of the
// Tele_Serial/3DR path — a send failure here never touches the radio relay.
static void sendRtcmOverEspNow(const uint8_t *data, size_t len) {
    if (!espNowReady) return;
    size_t offset = 0;
    while (offset < len) {
        size_t chunkLen = min((size_t)ESPNOW_CHUNK_SIZE, len - offset);
        esp_err_t result = esp_now_send(ESPNOW_BROADCAST_ADDR, data + offset, chunkLen);
        if (result == ESP_OK) {
            espNowBytesSent += chunkLen;
        } else {
            espNowSendErrors++;
        }
        offset += chunkLen;
    }
}

static void beginEspNow() {
    // Requires WiFi.mode(WIFI_STA) to already be set (done in
    // beginWifiAttempt(), called just before this in setup()). ESP-NOW rides
    // on whatever channel the WiFi radio ends up using, so any ESP-NOW rover
    // must join the same WiFi network to land on the same channel.
    if (esp_now_init() != ESP_OK) {
        Serial.println(F("[ESP-NOW] Init failed; LC29H-style rovers won't receive corrections"));
        return;
    }
    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, ESPNOW_BROADCAST_ADDR, 6);
    peer.channel = 0;   // 0 = use whatever channel the WiFi radio is already on
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println(F("[ESP-NOW] Failed to add broadcast peer"));
        return;
    }
    espNowReady = true;
    Serial.println(F("[ESP-NOW] Ready, broadcasting RTCM corrections"));
}

static void processRTCMByte(uint8_t b) {
    if (rtcmExpected == -1) {
        if (b != RTCM_PREAMBLE) return;
        rtcmIdx = 0;
        rtcmExpected = 0;
    }

    if (rtcmIdx >= RTCM_MAX_FRAME) {
        rtcmLengthErrors++;
        resetRtcmParser();
        return;
    }
    rtcmBuf[rtcmIdx++] = b;

    if (rtcmExpected == 0 && rtcmIdx == 3) {
        if ((rtcmBuf[1] & 0xFC) != 0) {
            rtcmLengthErrors++;
            resetRtcmParser();
            return;
        }
        uint16_t payloadLen = ((uint16_t)(rtcmBuf[1] & 0x03) << 8) | rtcmBuf[2];
        rtcmExpected = 3 + payloadLen + 3;
        if (rtcmExpected < 6 || rtcmExpected > RTCM_MAX_FRAME) {
            rtcmLengthErrors++;
            resetRtcmParser();
            return;
        }
    }

    if (rtcmExpected > 0 && rtcmIdx == (uint16_t)rtcmExpected) {
        uint32_t expectedCrc = ((uint32_t)rtcmBuf[rtcmIdx - 3] << 16) |
                               ((uint32_t)rtcmBuf[rtcmIdx - 2] << 8) |
                               rtcmBuf[rtcmIdx - 1];
        uint32_t calculatedCrc = crc24q(rtcmBuf, rtcmIdx - 3);
        if (calculatedCrc == expectedCrc) {
            // RTCM generated before the base position is valid must never be
            // sent to a rover. Parse and discard it until fixed mode is active.
            if (baseState == RELAY) {
                Tele_Serial.write(rtcmBuf, rtcmIdx);
                sendRtcmOverEspNow(rtcmBuf, rtcmIdx);
                rtcmFramesSent++;
                rtcmBytesSent += rtcmIdx;
                lastRtcmMs = millis();
                triggerRtcmBlip();
                uint16_t type = (rtcmIdx >= 5) ?
                    (((uint16_t)rtcmBuf[3] << 4) | (rtcmBuf[4] >> 4)) : 0;
                for (uint8_t i = 0; i < 6; i++) {
                    if (RTCM_TYPES[i] == type) {
                        rtcmTypeCount[i]++;
                        rtcmTypeLastMs[i] = millis();
                        break;
                    }
                }
            }
        } else {
            rtcmCrcErrors++;
        }
        resetRtcmParser();
    }
}

static void navPvtCallback(UBX_NAV_PVT_data_t *data) {
    if (data->valid.bits.validDate && data->valid.bits.validTime && data->valid.bits.fullyResolved)
        setLogClock(utcToEpoch(data->year, data->month, data->day, data->hour, data->min, data->sec));
    livePositionValid = data->flags.bits.gnssFixOK && !data->flags3.bits.invalidLlh &&
                        (data->fixType == 3 || data->fixType == 4);
    if (livePositionValid) {
        liveLatitude = data->lat;
        liveLongitude = data->lon;
        liveHeightMm = data->height;
        liveHAccMm = data->hAcc;
        lastLivePositionMs = millis();
    }
}

static void navSatCallback(UBX_NAV_SAT_data_t *data) {
    uint8_t count = min((uint16_t)data->header.numSvs, (uint16_t)MAX_SATELLITES);
    for (uint8_t i = 0; i < count; i++) {
        satellites[i].gnssId = data->blocks[i].gnssId;
        satellites[i].svId = data->blocks[i].svId;
        satellites[i].cno = data->blocks[i].cno;
        satellites[i].elevation = data->blocks[i].elev;
        satellites[i].azimuth = data->blocks[i].azim;
        satellites[i].used = data->blocks[i].flags.bits.svUsed;
        satellites[i].health = data->blocks[i].flags.bits.health;
    }
    satelliteCount = count;
    lastNavSatMs = millis();
}

static void loadBaseProfile() {
    prefs.begin("rtk-base-t", true);
    surveyTargetMm = constrain(prefs.getUInt("targetMm", SVIN_DEFAULT_ACC_MM),
                               (uint32_t)SVIN_MIN_TARGET_MM,
                               (uint32_t)SVIN_MAX_TARGET_MM);
    hasSavedPos = prefs.getBool("valid", false);
    if (hasSavedPos) {
        savedLat = prefs.getInt("lat", 0);
        savedLatHp = (int8_t)prefs.getInt("latHp", 0);
        savedLon = prefs.getInt("lon", 0);
        savedLonHp = (int8_t)prefs.getInt("lonHp", 0);
        savedAltCm = prefs.getInt("altCm", 0);
        savedAltHp = (int8_t)prefs.getInt("altHp", 0);
        savedSurveySec = prefs.getUInt("svSec", 0);
        savedSurveyAccMm = prefs.getUInt("svAccMm", 0);
    }
    prefs.end();
}

static void saveBaseProfile() {
    prefs.begin("rtk-base-t", false);
    prefs.putUInt("version", PROFILE_VERSION);
    prefs.putBool("valid", true);
    prefs.putInt("lat", savedLat);
    prefs.putInt("latHp", savedLatHp);
    prefs.putInt("lon", savedLon);
    prefs.putInt("lonHp", savedLonHp);
    prefs.putInt("altCm", savedAltCm);
    prefs.putInt("altHp", savedAltHp);
    prefs.putUInt("svSec", savedSurveySec);
    prefs.putUInt("svAccMm", savedSurveyAccMm);
    prefs.end();
    hasSavedPos = true;
}

static void prepareForSurvey() {
    // Do not let a previous Survey-In or fixed-time-mode solution leak into a
    // new survey. First return the F9P to normal navigation, then wait for a
    // continuous period of good GNSS geometry before starting Survey-In.
    myGNSS.disableSurveyMode();
    svInHistIdx = 0;
    svInHistLen = 0;
    svInTime = 0;
    svInAcc = 0;
    svInValid = false;
    gnssStableSec = 0;
    gnssQualityReady = false;
    surveyCompletedMs = 0;
    resetRtcmParser();
    rtcmFramesSent = 0;
    rtcmBytesSent = 0;
    rtcmCrcErrors = 0;
    rtcmLengthErrors = 0;
    lastRtcmMs = 0;
    rtcmFramesPerSec = 0;
    rtcmBytesPerSec = 0;
    for (uint8_t i = 0; i < 6; i++) {
        rtcmTypeCount[i] = 0;
        rtcmTypeLastMs[i] = 0;
    }
    baseState = ACQUIRING;
    Serial.printf("[BASE] Stabilizing GNSS for %us before Survey-In\n", GNSS_STABLE_TIME_S);
}

static void clearBaseProfileAndSurvey() {
    prefs.begin("rtk-base-t", false);
    prefs.clear();
    prefs.putUInt("targetMm", surveyTargetMm);
    prefs.end();
    hasSavedPos = false;
    savedSurveySec = 0;
    savedSurveyAccMm = 0;
    myGNSS.setUART1Output(COM_TYPE_UBX | COM_TYPE_RTCM3);
    logEvent(EV_POSITION_CLEARED);
    prepareForSurvey();
    Serial.println(F("[BASE] Saved profile cleared; GNSS stabilization started"));
}

static void cacheModuleInfo() {
    if (!myGNSS.getModuleInfo()) return;
    gnssModule = myGNSS.getModuleName();
    gnssFirmware = String(myGNSS.getFirmwareType()) + " " +
                   String(myGNSS.getFirmwareVersionHigh()) + "." +
                   String(myGNSS.getFirmwareVersionLow());
    gnssProtocol = String(myGNSS.getProtocolVersionHigh()) + "." +
                   String(myGNSS.getProtocolVersionLow());
}

// UBX-MON-VER text fields are fixed width and may not be zero-terminated.
static String fixedText(const uint8_t *field, size_t width) {
    String text;
    for (size_t i = 0; i < width && field[i]; i++) text += (char)field[i];
    return text;
}

// Details that getModuleInfo() does not expose: hardware version, supported
// satellite systems and the unique chip ID. Failures leave "unknown".
static void cacheModuleDetails() {
    uint8_t payload[MAX_PAYLOAD_SIZE] = {0};
    ubxPacket request = {UBX_CLASS_MON, UBX_MON_VER, 0, 0, 0, payload, 0, 0,
                         SFE_UBLOX_PACKET_VALIDITY_NOT_DEFINED,
                         SFE_UBLOX_PACKET_VALIDITY_NOT_DEFINED};
    if (myGNSS.sendCommand(&request) == SFE_UBLOX_STATUS_DATA_RECEIVED && request.len >= 40) {
        gnssHardware = fixedText(payload + 30, 10);
        String systems;
        for (uint16_t at = 40; at + 30 <= request.len && at + 30 <= sizeof(payload); at += 30) {
            String text = fixedText(payload + at, 30);
            // Constellations are listed as "GPS;GLO;GAL;BDS" and "SBAS;QZSS".
            if (text.indexOf('=') >= 0 || text.indexOf(';') < 0) continue;
            text.replace(";", ", ");
            if (systems.length()) systems += ", ";
            systems += text;
        }
        if (systems.length()) gnssSystems = systems;
    }

    UBX_SEC_UNIQID_data_t id;
    if (myGNSS.getUniqueChipId(&id)) gnssChipId = myGNSS.getUniqueChipIdStr(&id);
}

#define RESTART_WIFI_RECOVERY 100   // Stored in the event log, next to esp_reset_reason_t

static int restartReason() {
    return restartedForWifi ? RESTART_WIFI_RECOVERY : (int)esp_reset_reason();
}

const char *restartReasonName(int reason) {
    switch (reason) {
        case RESTART_WIFI_RECOVERY: return "Wi-Fi recovery";
        case ESP_RST_POWERON:   return "Power on";
        case ESP_RST_EXT:       return "Reset pin";
        case ESP_RST_SW:        return "Software restart";
        case ESP_RST_PANIC:     return "Crash";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:       return "Watchdog";
        case ESP_RST_BROWNOUT:  return "Brownout";
        case ESP_RST_DEEPSLEEP: return "Deep sleep";
        default:                return "Unknown";
    }
}

static bool configureGNSS() {
    cacheModuleInfo();
    cacheModuleDetails();
    bool ok = true;
    ok &= myGNSS.setUART1Input(COM_TYPE_UBX);
    ok &= myGNSS.setUART1Output(COM_TYPE_UBX | COM_TYPE_RTCM3);
    ok &= myGNSS.setNavigationFrequency(1);

    myGNSS.newCfgValset();
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_GGA_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_GLL_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_GSA_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_GSV_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_RMC_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_NMEA_ID_VTG_UART1, (uint8_t)0);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1005_UART1, (uint8_t)1);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1074_UART1, (uint8_t)1);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1084_UART1, (uint8_t)1);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1094_UART1, (uint8_t)1);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1124_UART1, (uint8_t)1);
    myGNSS.addCfgValset(UBLOX_CFG_MSGOUT_RTCM_3X_TYPE1230_UART1, (uint8_t)1);
    ok &= myGNSS.sendCfgValset();

    ok &= myGNSS.setAutoPVTcallbackPtr(navPvtCallback);
    ok &= myGNSS.setAutoDOP(true);
    ok &= myGNSS.setAutoNAVSATcallbackPtr(navSatCallback);

    sigGpsEna = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GPS_ENA);
    sigGpsL1 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GPS_L1CA_ENA);
    sigGpsL2 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GPS_L2C_ENA);
    sigGloEna = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GLO_ENA);
    sigGloL1 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GLO_L1_ENA);
    sigGloL2 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GLO_L2_ENA);
    sigGalEna = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GAL_ENA);
    sigGalE1 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GAL_E1_ENA);
    sigGalE5 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_GAL_E5B_ENA);
    sigBdsEna = myGNSS.getVal8(UBLOX_CFG_SIGNAL_BDS_ENA);
    sigBdsB1 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_BDS_B1_ENA);
    sigBdsB2 = myGNSS.getVal8(UBLOX_CFG_SIGNAL_BDS_B2_ENA);

    loadBaseProfile();
    if (hasSavedPos) {
        Serial.printf("[BASE] Loading saved profile: %.9f, %.9f\n",
                      savedLat / 1e7 + savedLatHp / 1e9,
                      savedLon / 1e7 + savedLonHp / 1e9);
        if (myGNSS.setStaticPosition(savedLat, savedLatHp, savedLon, savedLonHp,
                                     savedAltCm, savedAltHp, true)) {
            baseState = RELAY;
            logEvent(EV_POSITION_LOADED);
            svInTime = savedSurveySec;
            svInAcc = savedSurveyAccMm / 1000.0f;
            svInValid = true;
        } else {
            logEvent(EV_POSITION_REJECTED);
            Serial.println(F("[BASE] Saved profile rejected; preparing a new Survey-In"));
            hasSavedPos = false;
            prepareForSurvey();
        }
    } else {
        prepareForSurvey();
    }
    return ok;
}

static void appendJsonString(String &j, const String &value) {
    j += '"';
    for (size_t i = 0; i < value.length(); i++) {
        char c = value[i];
        if (c == '"' || c == '\\') j += '\\';
        j += c;
    }
    j += '"';
}

static void handleApiStatus() {
    String j;
    j.reserve(12000);
    j = F("{\"state\":\"");
    j += baseState == RELAY ? "RELAY" : (baseState == SURVEY_IN ? "SURVEY_IN" : "ACQUIRING");
    j += F("\",\"uptime\":"); j += millis() / 1000;
    j += F(",\"log\":\""); j += logLastSeq; j += '-'; j += logRevision; j += '"';
    j += F(",\"config\":{\"surveyTime\":"); j += SVIN_MIN_TIME_S;
    j += F(",\"surveyAcc\":"); j += String(surveyTargetMm / 1000.0f, 3);
    j += F(",\"surveyTargetMm\":"); j += surveyTargetMm;
    j += F(",\"teleBaud\":"); j += TELE_BAUD;
    j += F("}");

    j += F(",\"svIn\":{\"time\":"); j += svInTime;
    j += F(",\"acc\":"); j += String(svInAcc, 3);
    j += F(",\"valid\":"); j += svInValid ? F("true") : F("false");
    j += F(",\"show\":");
    j += (baseState != RELAY || (surveyCompletedMs && millis() - surveyCompletedMs < SVIN_RESULT_HOLD_S * 1000UL)) ? F("true") : F("false");
    j += F(",\"stableSec\":"); j += gnssStableSec;
    j += F(",\"stableTarget\":"); j += GNSS_STABLE_TIME_S;
    j += F(",\"qualityReady\":"); j += gnssQualityReady ? F("true") : F("false");
    j += F(",\"history\":[");
    uint16_t start = svInHistLen < SVIN_HISTORY_SIZE ? 0 : svInHistIdx;
    for (uint16_t i = 0; i < svInHistLen; i++) {
        if (i) j += ',';
        j += String(svInHistory[(start + i) % SVIN_HISTORY_SIZE], 3);
    }
    j += F("]}");

    j += F(",\"gnss\":{\"ready\":"); j += gnssReady ? F("true") : F("false");
    j += F(",\"retryCount\":"); j += gnssRetryCount;
    j += F(",\"lastRetryMs\":"); j += gnssLastRetryDurationMs;
    j += F(",\"maxBufferedBytes\":"); j += gnssMaxBufferedBytes;
    j += F(",\"baud\":"); j += GPS_BAUD;
    j += F(",\"rxPin\":"); j += GPS_RX_PIN;
    j += F(",\"txPin\":"); j += GPS_TX_PIN;
    j += F(",\"sv\":"); j += baseSV;
    j += F(",\"fix\":"); j += baseFix;
    j += F(",\"hAcc\":"); j += String(baseHAcc, 3);
    j += F(",\"pdop\":"); j += String(basePDOP, 2);
    j += F(",\"qualityLive\":"); j += qualityLive ? F("true") : F("false");
    j += F(",\"module\":"); appendJsonString(j, gnssModule);
    j += F(",\"firmware\":"); appendJsonString(j, gnssFirmware);
    j += F(",\"protocol\":"); appendJsonString(j, gnssProtocol);
    j += F(",\"hardware\":"); appendJsonString(j, gnssHardware);
    j += F(",\"chipId\":"); appendJsonString(j, gnssChipId);
    j += F(",\"systems\":"); appendJsonString(j, gnssSystems);
    j += F(",\"rfFailures\":"); j += rfFailures;
    j += F(",\"rf\":[");
    for (uint8_t i = 0; rfInfoValid && i < min((uint16_t)rfInfo.header.nBlocks, UBX_MON_RF_MAX_BLOCKS); i++) {
        if (i) j += ',';
        j += F("{\"band\":"); j += rfInfo.blocks[i].blockId;
        j += F(",\"antenna\":"); j += rfInfo.blocks[i].antStatus;
        j += F(",\"jamState\":"); j += rfInfo.blocks[i].flags.bits.jammingState;
        j += F(",\"jamInd\":"); j += rfInfo.blocks[i].jamInd;
        j += '}';
    }
    j += F("]}");

    j += F(",\"signals\":{\"gps\":["); j += sigGpsEna; j += ','; j += sigGpsL1; j += ','; j += sigGpsL2; j += ']';
    j += F(",\"glo\":["); j += sigGloEna; j += ','; j += sigGloL1; j += ','; j += sigGloL2; j += ']';
    j += F(",\"gal\":["); j += sigGalEna; j += ','; j += sigGalE1; j += ','; j += sigGalE5; j += ']';
    j += F(",\"bds\":["); j += sigBdsEna; j += ','; j += sigBdsB1; j += ','; j += sigBdsB2; j += F("]}");

    j += F(",\"satellites\":{\"ageSec\":");
    j += lastNavSatMs ? (millis() - lastNavSatMs) / 1000 : 9999;
    j += F(",\"items\":[");
    for (uint8_t i = 0; i < satelliteCount; i++) {
        if (i) j += ',';
        j += F("{\"g\":"); j += satellites[i].gnssId;
        j += F(",\"id\":"); j += satellites[i].svId;
        j += F(",\"cno\":"); j += satellites[i].cno;
        j += F(",\"el\":"); j += satellites[i].elevation;
        j += F(",\"az\":"); j += satellites[i].azimuth;
        j += F(",\"used\":"); j += satellites[i].used ? F("true") : F("false");
        j += F(",\"health\":"); j += satellites[i].health;
        j += '}';
    }
    j += F("]}");

    j += F(",\"rtcm\":{\"frames\":"); j += rtcmFramesSent;
    j += F(",\"bytes\":"); j += rtcmBytesSent;
    j += F(",\"fps\":"); j += String(rtcmFramesPerSec, 1);
    j += F(",\"bps\":"); j += String(rtcmBytesPerSec, 1);
    j += F(",\"crcErrors\":"); j += rtcmCrcErrors;
    j += F(",\"lengthErrors\":"); j += rtcmLengthErrors;
    j += F(",\"ageSec\":"); j += lastRtcmMs ? (millis() - lastRtcmMs) / 1000 : 9999;
    j += F(",\"txFree\":"); j += Tele_Serial.availableForWrite();
    j += F(",\"types\":{");
    for (uint8_t i = 0; i < 6; i++) {
        if (i) j += ',';
        j += '"'; j += RTCM_TYPES[i]; j += F("\":{\"count\":"); j += rtcmTypeCount[i];
        j += F(",\"ageSec\":"); j += rtcmTypeLastMs[i] ? (millis() - rtcmTypeLastMs[i]) / 1000 : 9999;
        j += '}';
    }
    j += F("}}");

    j += F(",\"espNow\":{\"ready\":"); j += espNowReady ? F("true") : F("false");
    j += F(",\"bytesSent\":"); j += espNowBytesSent;
    j += F(",\"sendErrors\":"); j += espNowSendErrors;
    j += F("}");

    double lat = savedLat / 1e7 + savedLatHp / 1e9;
    double lon = savedLon / 1e7 + savedLonHp / 1e9;
    double alt = savedAltCm / 100.0 + savedAltHp / 10000.0;
    j += F(",\"livePos\":{\"valid\":");
    j += (livePositionValid && lastLivePositionMs && millis() - lastLivePositionMs < 5000) ? F("true") : F("false");
    j += F(",\"lat\":"); j += String(liveLatitude / 1e7, 7);
    j += F(",\"lon\":"); j += String(liveLongitude / 1e7, 7);
    j += F(",\"altEllipsoid\":"); j += String(liveHeightMm / 1000.0, 3);
    j += F(",\"hAcc\":"); j += String(liveHAccMm / 1000.0, 3);
    j += F("}");
    j += F(",\"pos\":{\"saved\":"); j += hasSavedPos ? F("true") : F("false");
    j += F(",\"lat\":"); j += String(lat, 9);
    j += F(",\"lon\":"); j += String(lon, 9);
    j += F(",\"altEllipsoid\":"); j += String(alt, 4);
    j += F(",\"surveySec\":"); j += savedSurveySec;
    j += F(",\"surveyAccMm\":"); j += savedSurveyAccMm;
    j += F("}");

    j += F(",\"system\":{\"heap\":"); j += ESP.getFreeHeap();
    j += F(",\"minHeap\":"); j += ESP.getMinFreeHeap();
    j += F(",\"psramFree\":"); j += ESP.getFreePsram();
    j += F(",\"chip\":"); appendJsonString(j, ESP.getChipModel());
    j += F(",\"chipRev\":"); j += ESP.getChipRevision();
    j += F(",\"cores\":"); j += ESP.getChipCores();
    j += F(",\"cpuMHz\":"); j += ESP.getCpuFreqMHz();
    j += F(",\"flashSize\":"); j += ESP.getFlashChipSize();
    j += F(",\"psramSize\":"); j += ESP.getPsramSize();
    j += F(",\"tempC\":"); j += String(temperatureRead(), 0);
    j += F(",\"resetReason\":\""); j += restartReasonName(restartReason()); j += '"';
    j += F(",\"firmwareSize\":"); j += firmwareSize;
    j += F(",\"firmwareSlot\":"); j += firmwareSlotSize;
    j += F(",\"wifiConnected\":"); j += WiFi.status() == WL_CONNECTED ? F("true") : F("false");
    j += F(",\"wifiRssi\":"); j += WiFi.status() == WL_CONNECTED ? WiFi.RSSI() : 0;
    j += F(",\"ip\":"); appendJsonString(j, WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("-"));
    j += F(",\"build\":\"");
    j += F(__DATE__ " " __TIME__);
    j += F("\"}}");

    webServer.sendHeader(F("Cache-Control"), F("no-store"));
    webServer.sendHeader(F("Access-Control-Allow-Origin"), F("*"));
    webServer.send(200, F("application/json"), j);
}

// PlatformIO embeds these files in flash for the base and base-ota builds.
#define EMBEDDED_ASSET(name, path) \
    extern const uint8_t name##_start[] asm("_binary_" path "_start"); \
    extern const uint8_t name##_end[] asm("_binary_" path "_end")
EMBEDDED_ASSET(baseHtmlGz, "_pio_embed_index_html_gz");
EMBEDDED_ASSET(leafletJsGz, "_pio_embed_leaflet_js_gz");
EMBEDDED_ASSET(leafletCssGz, "_pio_embed_leaflet_css_gz");
EMBEDDED_ASSET(layersPng, "data_vendor_leaflet_images_layers_png");
EMBEDDED_ASSET(layers2xPng, "data_vendor_leaflet_images_layers_2x_png");
EMBEDDED_ASSET(markerPng, "data_vendor_leaflet_images_marker_icon_png");
EMBEDDED_ASSET(marker2xPng, "data_vendor_leaflet_images_marker_icon_2x_png");
EMBEDDED_ASSET(markerShadowPng, "data_vendor_leaflet_images_marker_shadow_png");
#undef EMBEDDED_ASSET

static void sendEmbedded(const char *contentType, const uint8_t *start, const uint8_t *end,
                         bool gzipped, bool cacheable) {
    // Libraries rarely change, so browsers keep them. The page itself is always
    // fetched again, so a firmware update shows up immediately.
    webServer.sendHeader(F("Cache-Control"),
                         cacheable ? F("public, max-age=31536000, immutable") : F("no-cache"));
    if (gzipped) webServer.sendHeader(F("Content-Encoding"), F("gzip"));
    webServer.send_P(200, contentType, reinterpret_cast<const char *>(start), end - start);
}

static void startNetworkServices() {
    if (networkReady) return;
    MDNS.begin(WIFI_HOSTNAME);
    webServer.on("/", HTTP_GET, [] { sendEmbedded("text/html; charset=utf-8", baseHtmlGz_start, baseHtmlGz_end, true, false); });
    webServer.on("/vendor/leaflet/leaflet.js", HTTP_GET, [] { sendEmbedded("application/javascript", leafletJsGz_start, leafletJsGz_end, true, true); });
    webServer.on("/vendor/leaflet/leaflet.css", HTTP_GET, [] { sendEmbedded("text/css", leafletCssGz_start, leafletCssGz_end, true, true); });
    webServer.on("/vendor/leaflet/images/layers.png", HTTP_GET, [] { sendEmbedded("image/png", layersPng_start, layersPng_end, false, true); });
    webServer.on("/vendor/leaflet/images/layers-2x.png", HTTP_GET, [] { sendEmbedded("image/png", layers2xPng_start, layers2xPng_end, false, true); });
    webServer.on("/vendor/leaflet/images/marker-icon.png", HTTP_GET, [] { sendEmbedded("image/png", markerPng_start, markerPng_end, false, true); });
    webServer.on("/vendor/leaflet/images/marker-icon-2x.png", HTTP_GET, [] { sendEmbedded("image/png", marker2xPng_start, marker2xPng_end, false, true); });
    webServer.on("/vendor/leaflet/images/marker-shadow.png", HTTP_GET, [] { sendEmbedded("image/png", markerShadowPng_start, markerShadowPng_end, false, true); });
    webServer.on("/api/status", HTTP_GET, handleApiStatus);
    webServer.on("/api/log", HTTP_GET, []() {
        webServer.sendHeader(F("Cache-Control"), F("no-store"));
        webServer.send(200, F("application/json"), eventLogJson());
    });
    webServer.on("/api/log/clear", HTTP_POST, []() {
        clearEventLog();
        webServer.send(204);
    });
    webServer.on("/api/survey-target", HTTP_POST, []() {
        if (!webServer.hasArg("targetMm")) {
            webServer.send(400, F("text/plain"), F("Missing targetMm"));
            return;
        }
        long requested = webServer.arg("targetMm").toInt();
        if (requested < SVIN_MIN_TARGET_MM || requested > SVIN_MAX_TARGET_MM) {
            webServer.send(400, F("text/plain"), F("Target must be between 10 and 10000 mm"));
            return;
        }
        surveyTargetMm = (uint32_t)requested;
        prefs.begin("rtk-base-t", false);
        prefs.putUInt("targetMm", surveyTargetMm);
        prefs.end();
        logEvent(EV_TARGET_CHANGED, surveyTargetMm);

        // The F9P receives the accuracy threshold when Survey-In starts. If a
        // survey is already active, return to acquisition so the new value is
        // applied cleanly. Never disturb an active fixed-position relay.
        if (baseState == SURVEY_IN) prepareForSurvey();
        Serial.printf("[BASE] Survey-In target set to %u mm%s\n", surveyTargetMm,
                      baseState == RELAY ? " (next re-survey)" : "");
        webServer.sendHeader(F("Location"), F("/"));
        webServer.send(303);
    });
    webServer.on("/api/resurvey", HTTP_POST, []() {
        clearBaseProfileAndSurvey();
        webServer.sendHeader(F("Location"), F("/"));
        webServer.send(303);
    });
    webServer.on("/api/reboot", HTTP_POST, []() {
        if (rebootRequested) {
            webServer.send(409, F("text/plain"), F("Reboot already scheduled"));
            return;
        }
        rebootRequested = true;
        logEvent(EV_WEB_REBOOT);
        rebootAtMs = millis() + 500;
        webServer.sendHeader(F("Cache-Control"), F("no-store"));
        webServer.send(202, F("text/plain"), F("Reboot scheduled"));
        Serial.println(F("[WEB] Base reboot requested"));
    });
    webServer.begin();

    ArduinoOTA.setHostname(WIFI_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { logEvent(EV_OTA_STARTED); Serial.println(F("[OTA] Update started; RTCM service paused")); });
    ArduinoOTA.onEnd([]() { logEvent(EV_OTA_FINISHED); Serial.println(F("[OTA] Update complete")); });
    ArduinoOTA.onError([](ota_error_t e) { logEvent(EV_OTA_FAILED, e); Serial.printf("[OTA] Error %u\n", e); });
    ArduinoOTA.begin();
    networkReady = true;
    Serial.printf("[WEB] http://%s.local  (%s)\n", WIFI_HOSTNAME, WiFi.localIP().toString().c_str());
}

enum WifiRecovery { WIFI_KEEP_RETRYING, WIFI_RESET_RADIO, WIFI_REBOOT };

// Corrections do not need the router, so a reboot must never cost more than it
// can gain. It is allowed only while relaying from a saved position (a restart
// would otherwise throw away the survey) and only if Wi-Fi has worked since the
// last start, which limits it to one reboot per router outage.
static WifiRecovery nextWifiRecovery(uint32_t offlineMs, bool radioResetDone,
                                     bool connectedSinceBoot, bool relayingSavedPosition) {
    if (offlineMs >= WIFI_REBOOT_S * 1000UL && connectedSinceBoot && relayingSavedPosition)
        return WIFI_REBOOT;
    if (offlineMs >= WIFI_RADIO_RESET_S * 1000UL && !radioResetDone)
        return WIFI_RESET_RADIO;
    return WIFI_KEEP_RETRYING;
}

static void beginWifiAttempt() {
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(WIFI_HOSTNAME);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    wifiAttempting = true;
    wifiAttemptStartedMs = millis();
    lastWifiAttemptMs = millis();
    Serial.println(F("[WiFi] Connecting in background"));
}

// ESP-NOW runs on the same radio, so it has to be stopped and started with it.
// The 3DR link is not affected.
static void resetWifiRadio() {
    Serial.println(F("[WiFi] Still offline; restarting the radio"));
    if (espNowReady) {
        espNowReady = false;
        esp_now_deinit();
    }
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    delay(100);
    beginWifiAttempt();
    beginEspNow();
}

static void serviceNetwork() {
    static bool wifiOnlineLogged = false;
    if (WiFi.status() == WL_CONNECTED) {
        lastWifiOnlineMs = millis();
        wifiConnectedSinceBoot = true;
        wifiRadioResetDone = false;
        if (!wifiOnlineLogged) {
            wifiOnlineLogged = true;
            logEvent(EV_WIFI_CONNECTED, WiFi.RSSI());
        }
#ifdef RGB_LED_PIN
        if (!wifiWasConnected) {
            wifiWasConnected = true;
            triggerWifiSuccessAnimation();
        }
#endif
        wifiAttempting = false;
        startNetworkServices();
        if (networkReady) {
            webServer.handleClient();
            ArduinoOTA.handle();
        }
        return;
    }
#ifdef RGB_LED_PIN
    wifiWasConnected = false;
#endif
    if (wifiOnlineLogged && millis() - lastWifiOnlineMs >= WIFI_LOST_LOG_MS) {
        wifiOnlineLogged = false;
        logEvent(EV_WIFI_LOST);
    }
    if (wifiAttempting && millis() - wifiAttemptStartedMs > WIFI_TIMEOUT_S * 1000UL) {
        wifiAttempting = false;
        Serial.println(F("[WiFi] Unavailable; RTK continues and Wi-Fi will retry"));
    }
    // An OTA upload runs inside ArduinoOTA.handle() above, so it cannot be
    // interrupted from here.
    if (!wifiAttempting) {
        switch (nextWifiRecovery(millis() - lastWifiOnlineMs, wifiRadioResetDone,
                                 wifiConnectedSinceBoot, baseState == RELAY && hasSavedPos)) {
            case WIFI_REBOOT:
                logEvent(EV_WIFI_REBOOT, (millis() - lastWifiOnlineMs) / 60000);
                Serial.println(F("[WiFi] Still offline; rebooting the base"));
                Serial.flush();
                wifiRecoveryMarker = WIFI_RECOVERY_MAGIC;
                ESP.restart();
                break;
            case WIFI_RESET_RADIO:
                wifiRadioResetDone = true;
                logEvent(EV_WIFI_RADIO_RESET, (millis() - lastWifiOnlineMs) / 60000);
                resetWifiRadio();
                return;
            case WIFI_KEEP_RETRYING:
                break;
        }
    }
    if (!wifiAttempting && millis() - lastWifiAttemptMs > WIFI_RETRY_S * 1000UL)
        beginWifiAttempt();
}

static void saveCompletedSurveyPosition() {
    if (!myGNSS.getHPPOSLLH()) {
        static bool failureLogged = false;   // Retried every second
        if (!failureLogged) logEvent(EV_SURVEY_NOT_SAVED);
        failureLogged = true;
        Serial.println(F("[BASE] HPPOSLLH unavailable; refusing to save imprecise profile"));
        return;
    }
    savedLat = myGNSS.getHighResLatitude();
    savedLatHp = myGNSS.getHighResLatitudeHp();
    savedLon = myGNSS.getHighResLongitude();
    savedLonHp = myGNSS.getHighResLongitudeHp();
    int64_t altTenthMm = (int64_t)myGNSS.getElipsoid() * 10 + myGNSS.getElipsoidHp();
    savedAltCm = (int32_t)(altTenthMm / 100);
    savedAltHp = (int8_t)(altTenthMm - (int64_t)savedAltCm * 100);
    savedSurveySec = svInTime;
    savedSurveyAccMm = (uint32_t)lroundf(svInAcc * 1000.0f);
    saveBaseProfile();
    baseState = RELAY;
    logEvent(EV_SURVEY_FINISHED, savedSurveySec, savedSurveyAccMm);
    surveyCompletedMs = millis();
    Serial.printf("[BASE] Profile saved: %.9f, %.9f, ellipsoid %.4fm\n",
                  savedLat / 1e7 + savedLatHp / 1e9,
                  savedLon / 1e7 + savedLonHp / 1e9,
                  savedAltCm / 100.0 + savedAltHp / 10000.0);
}

void setup() {
    Serial.begin(115200);
#ifdef RGB_LED_PIN
    rgbLed.begin();
    rgbLed.setBrightness(48);
    setStatusLed(0, 0, 0);
#endif
    delay(500);
    Serial.println(F("\n=== Headless RTK Base Station (3DR) ==="));
    restartedForWifi = esp_reset_reason() == ESP_RST_SW && wifiRecoveryMarker == WIFI_RECOVERY_MAGIC;
    wifiRecoveryMarker = 0;
    Serial.printf("[SYS] Last restart: %s\n", restartReasonName(restartReason()));
    loadEventLog();
    logEvent(EV_STARTED, restartReason());
    firmwareSize = ESP.getSketchSize();
    firmwareSlotSize = ESP.getFreeSketchSpace();

    Tele_Serial.setRxBufferSize(512);
    Tele_Serial.begin(TELE_BAUD, SERIAL_8N1, TELE_RX_PIN, TELE_TX_PIN);
    GPS_Serial.setRxBufferSize(4096);
    GPS_Serial.begin(GPS_BAUD, SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
    delay(1000);

    if (myGNSS.begin(GPS_Serial)) {
        gnssReady = true;
        bool configured = configureGNSS();
        Serial.printf("[GNSS] Connected; configuration %s\n", configured ? "OK" : "has warnings");
    } else {
        gnssLostLogged = true;
        logEvent(EV_GNSS_LOST);
        Serial.println(F("[GNSS] Not responding; background retry enabled"));
    }
    beginWifiAttempt();
    beginEspNow();
}

void loop() {
    serviceNetwork();
    serviceStatusLed();
    if (rebootRequested && (int32_t)(millis() - rebootAtMs) >= 0) {
        Serial.println(F("[WEB] Rebooting base"));
        Serial.flush();
        ESP.restart();
    }

    if (!gnssReady) {
        static uint32_t lastRetryMs = 0;
        gnssMaxBufferedBytes = max(gnssMaxBufferedBytes, GPS_Serial.available());
        if (millis() - lastRetryMs > 10000) {
            lastRetryMs = millis();
            gnssRetryCount++;
            uint32_t retryStartedMs = millis();
            bool connected = myGNSS.begin(GPS_Serial, 200);
            gnssLastRetryDurationMs = millis() - retryStartedMs;
            if (connected) {
                gnssReady = true;
                gnssLostLogged = false;
                logEvent(EV_GNSS_CONNECTED);
                configureGNSS();
                Serial.println(F("[GNSS] Reconnected"));
            }
        }
        delay(2);
        return;
    }

    static uint32_t lastGnssByteMs = 0;
    if (GPS_Serial.available()) lastGnssByteMs = millis();

    // This services UBX monitoring and invokes processRTCM for RTCM bytes.
    myGNSS.checkUblox();
    myGNSS.checkCallbacks();

    // The receiver sends its data in a burst every second, and a reply queues
    // behind it. Ask in the quiet gap after a burst so the reply comes quickly;
    // if no gap is seen for a while, ask anyway. RTCM keeps flowing meanwhile.
    static uint32_t lastRfPollMs = 0, lastRfReplyMs = 0;
    uint32_t sinceRfPoll = millis() - lastRfPollMs;
    if ((sinceRfPoll >= RF_POLL_MS && millis() - lastGnssByteMs >= GNSS_QUIET_MS) ||
        sinceRfPoll >= RF_POLL_MS + 3000) {
        UBX_MON_RF_data_t reply;
        if (myGNSS.getRFinformation(&reply)) {
            rfInfo = reply;
            rfInfoValid = true;
            if (gnssLostLogged) {
                gnssLostLogged = false;
                logEvent(EV_GNSS_CONNECTED);
            }
            lastRfReplyMs = millis();
        } else {
            rfFailures++;
        }
        lastRfPollMs = millis();
    }
    if (rfInfoValid && millis() - lastRfReplyMs > RF_STALE_MS) {
        rfInfoValid = false;
        gnssLostLogged = true;
        logEvent(EV_GNSS_LOST);
    }

    // Log when corrections start and when they stop while they are expected.
    enum RtcmFlow { RTCM_WAITING, RTCM_FLOWING, RTCM_STOPPED };
    static RtcmFlow rtcmFlow = RTCM_WAITING;
    static uint32_t rtcmExpectedSinceMs = 0;
    if (baseState != RELAY) {
        rtcmFlow = RTCM_WAITING;
        rtcmExpectedSinceMs = millis();
    } else {
        uint32_t quietMs = millis() - (lastRtcmMs ? lastRtcmMs : rtcmExpectedSinceMs);
        if (rtcmFlow != RTCM_FLOWING && lastRtcmMs && quietMs < 5000) {
            rtcmFlow = RTCM_FLOWING;
            logEvent(EV_RTCM_STARTED);
        } else if (rtcmFlow != RTCM_STOPPED && quietMs >= RTCM_STOPPED_MS) {
            rtcmFlow = RTCM_STOPPED;
            logEvent(EV_RTCM_STOPPED);
        }
    }

    static uint32_t lastStatusMs = 0;
    static uint32_t previousFrames = 0;
    static uint32_t previousBytes = 0;
    if (millis() - lastStatusMs >= 1000) {
        uint32_t elapsed = millis() - lastStatusMs;
        lastStatusMs = millis();
        // Counters are cleared when a new survey is requested. Avoid unsigned
        // wrap if that happens between two samples.
        rtcmFramesPerSec = rtcmFramesSent >= previousFrames ?
            (rtcmFramesSent - previousFrames) * 1000.0f / elapsed : 0.0f;
        rtcmBytesPerSec = rtcmBytesSent >= previousBytes ?
            (rtcmBytesSent - previousBytes) * 1000.0f / elapsed : 0.0f;
        previousFrames = rtcmFramesSent;
        previousBytes = rtcmBytesSent;

        baseSV = myGNSS.getSIV();
        baseFix = myGNSS.getFixType();
        baseHAcc = myGNSS.getHorizontalAccEst() / 1000.0f;
        basePDOP = myGNSS.getPDOP() / 100.0f;
        qualityLive = lastNavSatMs && millis() - lastNavSatMs < 3000;

        gnssQualityReady = qualityLive && baseFix == 3 && baseSV >= GNSS_MIN_SV &&
                           basePDOP > 0.0f && basePDOP <= GNSS_MAX_PDOP &&
                           baseHAcc > 0.0f && baseHAcc <= GNSS_MAX_HACC_M;

        if (baseState == ACQUIRING) {
            if (gnssQualityReady) {
                if (gnssStableSec < GNSS_STABLE_TIME_S) gnssStableSec++;
            } else {
                gnssStableSec = 0;
            }
            Serial.printf("[ACQUIRE] stable=%u/%us fix=%u SV=%u hAcc=%.3fm PDOP=%.2f\n",
                          gnssStableSec, GNSS_STABLE_TIME_S, baseFix, baseSV, baseHAcc, basePDOP);
            if (gnssStableSec >= GNSS_STABLE_TIME_S) {
                float surveyTargetM = surveyTargetMm / 1000.0f;
                Serial.printf("[BASE] Starting Survey-In: %us, %u mm\n",
                              SVIN_MIN_TIME_S, surveyTargetMm);
                if (myGNSS.enableSurveyMode(SVIN_MIN_TIME_S, surveyTargetM)) {
                    svInHistIdx = 0;
                    svInHistLen = 0;
                    svInTime = 0;
                    svInAcc = 0;
                    svInValid = false;
                    baseState = SURVEY_IN;
                    logEvent(EV_SURVEY_STARTED, surveyTargetMm);
                } else {
                    gnssStableSec = 0;
                    Serial.println(F("[BASE] Failed to start Survey-In; retrying after stabilization"));
                }
            }
        } else if (baseState == SURVEY_IN) {
            svInTime = myGNSS.getSurveyInObservationTimeFull();
            svInAcc = myGNSS.getSurveyInMeanAccuracy();
            svInValid = myGNSS.getSurveyInValid();
            if (svInTime > 0 && isfinite(svInAcc) && svInAcc > 0.0f) {
                svInHistory[svInHistIdx] = svInAcc;
                svInHistIdx = (svInHistIdx + 1) % SVIN_HISTORY_SIZE;
                if (svInHistLen < SVIN_HISTORY_SIZE) svInHistLen++;
            }
            Serial.printf("[SVIN] %us %.3fm valid=%s SV=%u PDOP=%.2f\n",
                          svInTime, svInAcc, svInValid ? "yes" : "no", baseSV, basePDOP);
            // This independent floor keeps a useful plot even if the receiver
            // configuration is shortened in the future. The current F9P
            // requirement remains the safer 300 seconds above.
            if (svInValid && svInTime >= SVIN_PLOT_MIN_TIME_S) saveCompletedSurveyPosition();
        } else {
            uint32_t age = lastRtcmMs ? (millis() - lastRtcmMs) / 1000 : 9999;
            Serial.printf("[RTCM] %.1f fps %.0f B/s total=%u CRCerr=%u age=%us\n",
                          rtcmFramesPerSec, rtcmBytesPerSec, rtcmFramesSent,
                          rtcmCrcErrors, age);
        }
    }
    serviceStatusLed();
    delay(1);
}
