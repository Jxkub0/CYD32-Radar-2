/**
 * ESP32-2432S028R ("Cheap Yellow Display" / CYD)
 * Dual-Core 60 FPS Multi-Protocol Wireless Radar Scanner
 */

#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <esp_heap_caps.h>
#include <NimBLEDevice.h>
#include <cmath>
#include <cstring>
#include <cstdio>

// ============================================================================
// 1. HARDWARE PIN CONFIGURATION (ESP32-2432S028R)
// ============================================================================
#define TFT_BL_PIN         21
#define TFT_BL_LEDC_CH     0
#define TFT_BL_BRIGHTNESS  225   // 0..255 PWM

// XPT2046 Resistive Touch (dedicated VSPI bus)
#define TOUCH_CS           33
#define TOUCH_IRQ          36
#define TOUCH_MOSI         32
#define TOUCH_MISO         39
#define TOUCH_CLK          25

// Calibration defaults for CYD landscape setRotation(1) - tweak if offset
#define TS_MINX            240
#define TS_MAXX            3750
#define TS_MINY            260
#define TS_MAXY            3800

// Onboard RGB LED (active LOW)
#define LED_R_PIN          4
#define LED_G_PIN          16
#define LED_B_PIN          17
#define LED_R_CH           1
#define LED_G_CH           2
#define LED_B_CH           3

// ============================================================================
// 2. RADAR & FRAME TIMING CONFIGURATION
// ============================================================================
static constexpr int   SCREEN_W         = 320;
static constexpr int   SCREEN_H         = 240;

static constexpr int   RADAR_CX         = 112;
static constexpr int   RADAR_CY         = 120;
static constexpr int   RADAR_R          = 102;
static constexpr int   RADAR_R_SQ       = RADAR_R * RADAR_R;

// Range ring radii (pixels) corresponding to 5m, 15m, 30m, 50m
static constexpr int   RING_R_5M        = 25;
static constexpr int   RING_R_15M       = 51;
static constexpr int   RING_R_30M       = 76;

// Sidebar geometry
static constexpr int   SB_X             = 225;
static constexpr int   SB_W             = 93;
static constexpr int   SB_INNER_X       = 230;

// Timing & sweep speed
static constexpr float TARGET_FRAME_US  = 16666.7f;               // 60.0 FPS
static constexpr float SWEEP_SPEED_RAD  = 1.65f;                  // ~3.8 sec/rev
static constexpr float TRAIL_STEP_RAD   = 0.21f;                  // 12 deg/step
static constexpr float TRAIL_TOTAL_RAD  = TRAIL_STEP_RAD * 3.0f;  // 36 deg
static constexpr float TWO_PI_F         = 6.28318530718f;
static constexpr float PI_F             = 3.14159265359f;

// Device tracking capacity
static constexpr int      MAX_DEVICES   = 32;
static constexpr uint32_t DEVICE_TTL_MS = 45000UL;
static constexpr int      HIGH_SIG_DBM  = -48;

// DMA double-buffered horizontal band pool (2 x 220 x 10 x 2 = 8.8 KB)
static constexpr int   DMA_MAX_PIXELS   = 220 * 10;

// ============================================================================
// 3. TACTICAL RGB565 COLOR PALETTE
// ============================================================================
static inline constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint16_t swap16(uint16_t c) {
    return (uint16_t)((c >> 8) | (c << 8));
}

static constexpr uint16_t COL_BG          = rgb565(0, 0, 0);
static constexpr uint16_t COL_FRAME       = rgb565(0, 145, 95);
static constexpr uint16_t COL_RING_INNER  = rgb565(0, 110, 80);
static constexpr uint16_t COL_RING_OUTER  = rgb565(0, 210, 115);
static constexpr uint16_t COL_CROSSHAIR   = rgb565(0, 72, 62);
static constexpr uint16_t COL_DIAG        = rgb565(0, 40, 38);
static constexpr uint16_t COL_LABEL_DIM   = rgb565(0, 185, 165);
static constexpr uint16_t COL_HEADER_CYAN = rgb565(0, 235, 255);
static constexpr uint16_t COL_SCAN_GREEN  = rgb565(45, 255, 105);
static constexpr uint16_t COL_TEXT_WHITE  = rgb565(225, 235, 235);
static constexpr uint16_t COL_TEXT_MUTED  = rgb565(120, 145, 145);

// Rotating sweep beam & 3-step fading phosphor trail
static constexpr uint16_t COL_BEAM_CORE   = rgb565(165, 255, 250);
static constexpr uint16_t COL_BEAM_EDGE   = rgb565(0, 235, 195);
static constexpr uint16_t COL_TRAIL_1     = rgb565(0, 105, 88);
static constexpr uint16_t COL_TRAIL_2     = rgb565(0, 58, 48);
static constexpr uint16_t COL_TRAIL_3     = rgb565(0, 28, 24);

// Device category colors
static constexpr uint16_t COL_AIRTAG      = rgb565(255, 58, 52);    // Red
static constexpr uint16_t COL_PHONE       = rgb565(40, 245, 200);   // Cyan/Green
static constexpr uint16_t COL_ROUTER      = rgb565(48, 130, 255);   // Blue
static constexpr uint16_t COL_AUDIO       = rgb565(35, 230, 95);    // Emerald
static constexpr uint16_t COL_IOT         = rgb565(255, 210, 35);   // Yellow
static constexpr uint16_t COL_MEDIA       = rgb565(185, 85, 255);   // Purple
static constexpr uint16_t COL_UNKNOWN     = rgb565(185, 195, 200);  // White/Gray

static inline uint16_t addColor565(uint16_t base, uint16_t add) {
    uint16_t r = ((base >> 11) & 0x1F) + ((add >> 11) & 0x1F);
    uint16_t g = ((base >> 5)  & 0x3F) + ((add >> 5)  & 0x3F);
    uint16_t b = ( base        & 0x1F) + ( add        & 0x1F);
    if (r > 31) r = 31;
    if (g > 63) g = 63;
    if (b > 31) b = 31;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

// ============================================================================
// 4. DEVICE TYPES, PROGMEM LOOKUP TABLES & CLASSIFICATION ENGINE
// ============================================================================
enum DeviceClass : uint8_t {
    DEV_UNKNOWN = 0,
    DEV_TRACKER,     // Apple AirTag / Find My / Tile / SmartTag
    DEV_PHONE,       // Smartphones / Tablets
    DEV_ROUTER,      // Wi-Fi AP / Router
    DEV_AUDIO,       // Headphones / Earbuds / Smartwatches / Wearables
    DEV_IOT,         // Smart Home / ESP32 / Tuya / Hue / Sonoff / HomeKit
    DEV_MEDIA        // TV / Chromecast / AirPlay / Roku
};

static uint16_t classColor(DeviceClass c) {
    switch (c) {
        case DEV_TRACKER: return COL_AIRTAG;
        case DEV_PHONE:   return COL_PHONE;
        case DEV_ROUTER:  return COL_ROUTER;
        case DEV_AUDIO:   return COL_AUDIO;
        case DEV_IOT:     return COL_IOT;
        case DEV_MEDIA:   return COL_MEDIA;
        default:          return COL_UNKNOWN;
    }
}

static const char* classShortName(DeviceClass c) {
    switch (c) {
        case DEV_TRACKER: return "AIRTAG";
        case DEV_PHONE:   return "PHONE";
        case DEV_ROUTER:  return "ROUTER";
        case DEV_AUDIO:   return "AUDIO";
        case DEV_IOT:     return "IOT";
        case DEV_MEDIA:   return "MEDIA";
        default:          return "UNKNOWN";
    }
}

static const char* classDefaultLabel(DeviceClass c) {
    switch (c) {
        case DEV_TRACKER: return "AirTag";
        case DEV_PHONE:   return "Phone";
        case DEV_ROUTER:  return "Router";
        case DEV_AUDIO:   return "Audio";
        case DEV_IOT:     return "IoT";
        case DEV_MEDIA:   return "SmartTV";
        default:          return "Dev";
    }
}

// --- PROGMEM OUI Prefix Lookup Table (expandable with zero SRAM cost) ---
struct OuiEntry {
    uint8_t oui[3];
    uint8_t devClass;
    char    label[8];
};

static const OuiEntry OUI_TABLE[] PROGMEM = {
    // Espressif (ESP32 / ESP8266)
    {{0x24, 0x0A, 0xC4}, DEV_IOT,    "ESP32"},
    {{0x30, 0xAE, 0xA4}, DEV_IOT,    "ESP32"},
    {{0x7C, 0x9E, 0xBD}, DEV_IOT,    "ESP32"},
    {{0x84, 0xCC, 0xA8}, DEV_IOT,    "ESP32"},
    {{0x94, 0xB9, 0x7E}, DEV_IOT,    "ESP32"},
    {{0xA4, 0xCF, 0x12}, DEV_IOT,    "ESP32"},
    {{0xAC, 0x67, 0xB2}, DEV_IOT,    "ESP32"},
    {{0xB8, 0xF0, 0x09}, DEV_IOT,    "ESP32"},
    {{0xC4, 0x4F, 0x33}, DEV_IOT,    "ESP32"},
    {{0xCC, 0x50, 0xE3}, DEV_IOT,    "ESP32"},
    {{0xD8, 0xA0, 0x1D}, DEV_IOT,    "ESP32"},
    {{0xE0, 0x5A, 0x1B}, DEV_IOT,    "ESP32"},
    {{0xEC, 0x62, 0x60}, DEV_IOT,    "ESP32"},
    // Tuya / Sonoff / Shelly / Philips Hue / Smart Home
    {{0x10, 0xD5, 0x61}, DEV_IOT,    "Tuya"},
    {{0x50, 0x8A, 0x06}, DEV_IOT,    "Tuya"},
    {{0x7C, 0xF6, 0x66}, DEV_IOT,    "Tuya"},
    {{0xD8, 0xF1, 0x5B}, DEV_IOT,    "Sonoff"},
    {{0xDC, 0x4F, 0x22}, DEV_IOT,    "Sonoff"},
    {{0x00, 0x17, 0x88}, DEV_IOT,    "Hue"},
    {{0xEC, 0xB5, 0xFA}, DEV_IOT,    "Hue"},
    {{0xE8, 0x68, 0xE7}, DEV_IOT,    "Shelly"},
    {{0xB0, 0xB2, 0x1C}, DEV_IOT,    "IoT"},
    {{0xFC, 0x67, 0x1F}, DEV_IOT,    "Tuya"},
    // Apple
    {{0x00, 0x17, 0xF2}, DEV_PHONE,  "Apple"},
    {{0x28, 0xCF, 0xE9}, DEV_PHONE,  "iPhone"},
    {{0x3C, 0x15, 0xC2}, DEV_PHONE,  "Apple"},
    {{0x68, 0x5B, 0x35}, DEV_PHONE,  "Apple"},
    {{0xA4, 0x5E, 0x60}, DEV_PHONE,  "Apple"},
    {{0xF0, 0x18, 0x98}, DEV_PHONE,  "iPhone"},
    // Routers / APs
    {{0x00, 0x1A, 0x2B}, DEV_ROUTER, "Router"},
    {{0x14, 0xCC, 0x20}, DEV_ROUTER, "TPLink"},
    {{0x50, 0xC7, 0xBF}, DEV_ROUTER, "TPLink"},
    {{0xB0, 0x4E, 0x26}, DEV_ROUTER, "TPLink"},
    {{0x20, 0xE5, 0x2A}, DEV_ROUTER, "Netgear"},
    {{0xA0, 0x40, 0xA0}, DEV_ROUTER, "Netgear"},
    {{0x04, 0x18, 0xD6}, DEV_ROUTER, "UniFi"},
    {{0x78, 0x8A, 0x20}, DEV_ROUTER, "UniFi"},
    {{0xAC, 0x9E, 0x17}, DEV_ROUTER, "ASUS"},
    {{0x2C, 0xFD, 0xA1}, DEV_ROUTER, "ASUS"},
    // Media / TV / Cast
    {{0x20, 0xDF, 0xB9}, DEV_MEDIA,  "Cast"},
    {{0x54, 0x60, 0x09}, DEV_MEDIA,  "Cast"},
    {{0xB8, 0x3E, 0x59}, DEV_MEDIA,  "Roku"},
    {{0xDC, 0x3A, 0x5E}, DEV_MEDIA,  "Roku"},
    {{0xB4, 0xE6, 0x2A}, DEV_MEDIA,  "LG-TV"},
    {{0xCC, 0x6E, 0xA4}, DEV_MEDIA,  "SamTV"},
    // Audio / Wearables
    {{0x04, 0x52, 0xC7}, DEV_AUDIO,  "Bose"},
    {{0x2C, 0x41, 0xA1}, DEV_AUDIO,  "Bose"},
    {{0x38, 0x18, 0x4C}, DEV_AUDIO,  "Sony"},
    {{0x70, 0x26, 0x05}, DEV_AUDIO,  "Sony"},
    {{0xE0, 0x9D, 0x13}, DEV_AUDIO,  "JBL"},
    // Phones
    {{0x3C, 0x5A, 0xB4}, DEV_PHONE,  "Pixel"},
    {{0xF4, 0xF5, 0xD8}, DEV_PHONE,  "Google"},
    {{0x34, 0x23, 0x87}, DEV_PHONE,  "Samsung"},
    {{0x88, 0x32, 0x9B}, DEV_PHONE,  "Samsung"},
};
static constexpr size_t OUI_TABLE_COUNT = sizeof(OUI_TABLE) / sizeof(OUI_TABLE[0]);

// --- PROGMEM BLE Company ID Table ---
struct BleCompanyEntry {
    uint16_t id;
    uint8_t  devClass;
    char     label[8];
};

static const BleCompanyEntry BLE_CO_TABLE[] PROGMEM = {
    {0x004C, DEV_PHONE,   "iPhone"},   // Apple (further inspected for AirTag/AirPods)
    {0x0075, DEV_PHONE,   "Samsung"},  // Samsung Electronics
    {0x00E0, DEV_PHONE,   "Google"},   // Google
    {0x0006, DEV_PHONE,   "WinPC"},    // Microsoft
    {0x009E, DEV_AUDIO,   "Bose"},     // Bose
    {0x012D, DEV_AUDIO,   "Sony"},     // Sony
    {0x0087, DEV_AUDIO,   "Garmin"},   // Garmin
    {0x0157, DEV_AUDIO,   "Amazfit"},  // Huami/Zeppelin
    {0x02D5, DEV_AUDIO,   "Jabra"},    // GN Audio
    {0x038F, DEV_IOT,     "Xiaomi"},   // Xiaomi
    {0x07D0, DEV_IOT,     "Tuya"},     // Tuya Smart
    {0x060F, DEV_IOT,     "Hue"},      // Signify / Philips Hue
    {0x0131, DEV_IOT,     "HomeKit"},  // Home accessory
    {0x02E5, DEV_IOT,     "ESP32"},    // Espressif
    {0x0639, DEV_TRACKER, "Tile"},     // Tile Inc.
};
static constexpr size_t BLE_CO_COUNT = sizeof(BLE_CO_TABLE) / sizeof(BLE_CO_TABLE[0]);

static bool strContainsICase(const char* hay, const char* needle) {
    if (!hay || !needle || !*needle) return false;
    size_t nLen = strlen(needle);
    for (const char* p = hay; *p; ++p) {
        size_t i = 0;
        while (i < nLen && p[i]) {
            char a = p[i];
            char b = needle[i];
            if (a >= 'A' && a <= 'Z') a += 32;
            if (b >= 'A' && b <= 'Z') b += 32;
            if (a != b) break;
            ++i;
        }
        if (i == nLen) return true;
    }
    return false;
}

static bool lookupOUI(const uint8_t mac[6], DeviceClass& outClass, char outLabel[8]) {
    for (size_t i = 0; i < OUI_TABLE_COUNT; ++i) {
        uint8_t b0 = pgm_read_byte(&OUI_TABLE[i].oui[0]);
        uint8_t b1 = pgm_read_byte(&OUI_TABLE[i].oui[1]);
        uint8_t b2 = pgm_read_byte(&OUI_TABLE[i].oui[2]);
        if (mac[0] == b0 && mac[1] == b1 && mac[2] == b2) {
            outClass = (DeviceClass)pgm_read_byte(&OUI_TABLE[i].devClass);
            memcpy_P(outLabel, OUI_TABLE[i].label, 8);
            outLabel[7] = '\0';
            return true;
        }
    }
    return false;
}

static bool lookupBleCompany(uint16_t companyId, DeviceClass& outClass, char outLabel[8]) {
    for (size_t i = 0; i < BLE_CO_COUNT; ++i) {
        uint16_t id = pgm_read_word(&BLE_CO_TABLE[i].id);
        if (id == companyId) {
            outClass = (DeviceClass)pgm_read_byte(&BLE_CO_TABLE[i].devClass);
            memcpy_P(outLabel, BLE_CO_TABLE[i].label, 8);
            outLabel[7] = '\0';
            return true;
        }
    }
    return false;
}

struct ClassifyResult {
    DeviceClass devClass;
    char        label[10];
};

static ClassifyResult classifyDevice(
    const uint8_t   mac[6],
    bool            isBle,
    bool            isWifiBeacon,
    const char*     nameOrSsid,
    const uint8_t*  mfgData,
    size_t          mfgLen,
    const uint16_t* advServices,
    size_t          svcCount,
    uint16_t        appearance,
    bool            isRandomMac
) {
    ClassifyResult res = { DEV_UNKNOWN, "Device" };

    // 1. BLE Manufacturer Data inspection (highest confidence)
    if (isBle && mfgData && mfgLen >= 2) {
        uint16_t cid = (uint16_t)mfgData[0] | ((uint16_t)mfgData[1] << 8);

        // Apple Continuity protocol (Company ID 0x004C)
        if (cid == 0x004C) {
            if (mfgLen >= 4) {
                uint8_t type = mfgData[2];
                uint8_t len  = mfgData[3];
                if (type == 0x12 && (len == 0x19 || len == 0x02 || len >= 0x10)) {
                    res.devClass = DEV_TRACKER;
                    strncpy(res.label, "AirTag", sizeof(res.label) - 1);
                    return res;
                }
                if (type == 0x07) {
                    res.devClass = DEV_AUDIO;
                    strncpy(res.label, "AirPods", sizeof(res.label) - 1);
                    return res;
                }
                if (type == 0x09) {
                    res.devClass = DEV_MEDIA;
                    strncpy(res.label, "AirPlay", sizeof(res.label) - 1);
                    return res;
                }
                if (type == 0x02 && len == 0x15) {
                    res.devClass = DEV_IOT;
                    strncpy(res.label, "iBeacon", sizeof(res.label) - 1);
                    return res;
                }
                if (type == 0x0C || type == 0x10 || type == 0x0F || type == 0x05) {
                    res.devClass = DEV_PHONE;
                    strncpy(res.label, "iPhone", sizeof(res.label) - 1);
                    return res;
                }
            }
            res.devClass = DEV_PHONE;
            strncpy(res.label, "Apple", sizeof(res.label) - 1);
            return res;
        }

        DeviceClass coClass = DEV_UNKNOWN;
        char coLabel[8] = {0};
        if (lookupBleCompany(cid, coClass, coLabel)) {
            res.devClass = coClass;
            strncpy(res.label, coLabel, sizeof(res.label) - 1);
            if (coClass == DEV_TRACKER) return res;
        }
    }

    // 2. BLE Service UUIDs (16-bit assigned UUIDs)
    if (isBle && advServices && svcCount > 0) {
        for (size_t i = 0; i < svcCount; ++i) {
            uint16_t u = advServices[i];
            if (u == 0xFEED) {
                res.devClass = DEV_TRACKER;
                strncpy(res.label, "Tile", sizeof(res.label) - 1);
                return res;
            }
            if (u == 0xFD5A) {
                res.devClass = DEV_TRACKER;
                strncpy(res.label, "SmartTag", sizeof(res.label) - 1);
                return res;
            }
            if (u == 0xFE2C) {
                res.devClass = DEV_PHONE;
                strncpy(res.label, "FastPair", sizeof(res.label) - 1);
                return res;
            }
            if (u == 0x180D || u == 0x184E || u == 0x184D || u == 0x110B || u == 0xFE07) {
                res.devClass = DEV_AUDIO;
                strncpy(res.label, (u == 0x180D) ? "Watch" : "Audio", sizeof(res.label) - 1);
                return res;
            }
            if (u == 0xFE0F || u == 0xFE95 || u == 0xFD50 || u == 0xA201) {
                res.devClass = DEV_IOT;
                strncpy(res.label, (u == 0xFE0F) ? "Hue" : "IoT", sizeof(res.label) - 1);
                return res;
            }
            if (u == 0xFEF3 || u == 0xFEAA) {
                res.devClass = DEV_MEDIA;
                strncpy(res.label, "Cast", sizeof(res.label) - 1);
                return res;
            }
        }
    }

    // 3. BLE Appearance codes
    if (isBle && appearance != 0) {
        if (appearance >= 0x00C0 && appearance <= 0x00C7) {
            res.devClass = DEV_AUDIO;
            strncpy(res.label, "Watch", sizeof(res.label) - 1);
            return res;
        }
        if ((appearance >= 0x0940 && appearance <= 0x0948) ||
            (appearance >= 0x0440 && appearance <= 0x0442)) {
            res.devClass = DEV_AUDIO;
            strncpy(res.label, "Headset", sizeof(res.label) - 1);
            return res;
        }
        if (appearance >= 0x0040 && appearance <= 0x0047) {
            res.devClass = DEV_PHONE;
            strncpy(res.label, "Phone", sizeof(res.label) - 1);
            return res;
        }
        if (appearance == 0x0280) {
            res.devClass = DEV_MEDIA;
            strncpy(res.label, "SmartTV", sizeof(res.label) - 1);
            return res;
        }
    }

    // 4. Name / SSID keyword heuristics
    if (nameOrSsid && nameOrSsid[0]) {
        if (strContainsICase(nameOrSsid, "airtag") || strContainsICase(nameOrSsid, "tile") ||
            strContainsICase(nameOrSsid, "smarttag")) {
            res.devClass = DEV_TRACKER;
            strncpy(res.label, "Tracker", sizeof(res.label) - 1);
            return res;
        }
        if (strContainsICase(nameOrSsid, "airpod") || strContainsICase(nameOrSsid, "buds") ||
            strContainsICase(nameOrSsid, "watch")  || strContainsICase(nameOrSsid, "bose") ||
            strContainsICase(nameOrSsid, "sony")   || strContainsICase(nameOrSsid, "jbl")  ||
            strContainsICase(nameOrSsid, "beats")  || strContainsICase(nameOrSsid, "head")) {
            res.devClass = DEV_AUDIO;
            strncpy(res.label, strContainsICase(nameOrSsid, "watch") ? "Watch" : "Audio",
                    sizeof(res.label) - 1);
            return res;
        }
        if (strContainsICase(nameOrSsid, "esp")    || strContainsICase(nameOrSsid, "tuya") ||
            strContainsICase(nameOrSsid, "shelly") || strContainsICase(nameOrSsid, "sonoff") ||
            strContainsICase(nameOrSsid, "hue")    || strContainsICase(nameOrSsid, "wled") ||
            strContainsICase(nameOrSsid, "iot")    || strContainsICase(nameOrSsid, "home")) {
            res.devClass = DEV_IOT;
            strncpy(res.label, strContainsICase(nameOrSsid, "esp") ? "ESP32" : "IoT",
                    sizeof(res.label) - 1);
            return res;
        }
        if (strContainsICase(nameOrSsid, "tv")     || strContainsICase(nameOrSsid, "roku") ||
            strContainsICase(nameOrSsid, "cast")   || strContainsICase(nameOrSsid, "firetv") ||
            strContainsICase(nameOrSsid, "appletv")|| strContainsICase(nameOrSsid, "bravia")) {
            res.devClass = DEV_MEDIA;
            strncpy(res.label, "SmartTV", sizeof(res.label) - 1);
            return res;
        }
        if (strContainsICase(nameOrSsid, "iphone") || strContainsICase(nameOrSsid, "pixel") ||
            strContainsICase(nameOrSsid, "galaxy") || strContainsICase(nameOrSsid, "ipad")) {
            res.devClass = DEV_PHONE;
            strncpy(res.label, "Phone", sizeof(res.label) - 1);
            return res;
        }
    }

    // 5. OUI Prefix Lookup (PROGMEM)
    DeviceClass ouiClass = DEV_UNKNOWN;
    char ouiLabel[8] = {0};
    if (lookupOUI(mac, ouiClass, ouiLabel)) {
        res.devClass = ouiClass;
        strncpy(res.label, ouiLabel, sizeof(res.label) - 1);
        return res;
    }

    // 6. Wi-Fi Access Point (Beacon frame) fallback
    if (isWifiBeacon) {
        res.devClass = DEV_ROUTER;
        strncpy(res.label, "Router", sizeof(res.label) - 1);
        return res;
    }

    // 7. Randomized MAC heuristic -> Smartphone/Tablet
    if (isRandomMac || ((mac[0] & 0x02) != 0)) {
        if (res.devClass == DEV_UNKNOWN) {
            res.devClass = DEV_PHONE;
            strncpy(res.label, isBle ? "BLE-Dev" : "Phone", sizeof(res.label) - 1);
        }
        return res;
    }

    if (res.devClass == DEV_UNKNOWN) {
        strncpy(res.label, classDefaultLabel(res.devClass), sizeof(res.label) - 1);
    }
    return res;
}

// ============================================================================
// 5. THREAD-SAFE DEVICE TABLE (SHARED BETWEEN CORE 0 & CORE 1)
// ============================================================================
struct DeviceEntry {
    bool        active;
    uint8_t     mac[6];
    bool        isBle;
    uint8_t     channel;
    int8_t      rssiRaw;
    float       rssiSmooth;
    DeviceClass devClass;
    char        label[10];
    char        fullName[16];
    float       bearingRad;
    uint32_t    lastSeenMs;
    uint32_t    firstSeenMs;
};

static DeviceEntry  g_devices[MAX_DEVICES];
static portMUX_TYPE g_devMux = portMUX_INITIALIZER_UNLOCKED;

static volatile bool    g_alertPending = false;
static volatile uint8_t g_alertType    = 0;

struct RenderTarget {
    bool        active;
    uint8_t     mac[6];
    bool        isBle;
    uint8_t     channel;
    int8_t      rssiInt;
    float       distMeters;
    DeviceClass devClass;
    char        label[10];
    char        fullName[16];
    float       bearingRad;
    int16_t     px, py;
    int16_t     prevPx, prevPy;
    int16_t     lblX, lblY;
    int16_t     lblW, lblH;
    bool        wasActive;
    float       pulse;
};

static RenderTarget r_targets[MAX_DEVICES];
static int          r_activeCount = 0;
static int          r_selectedIdx = -1;
static uint8_t      r_selectedMac[6] = {0};

static float macToBearing(const uint8_t mac[6]) {
    uint32_t h = 2166136261u;
    for (int i = 0; i < 6; ++i) {
        h ^= mac[i];
        h *= 16777619u;
    }
    return ((float)(h & 0xFFFFu) / 65536.0f) * TWO_PI_F;
}

static float rssiToMeters(float rssi, bool isBle) {
    float txPower = isBle ? -59.0f : -50.0f;
    constexpr float n = 2.45f;
    float d = powf(10.0f, (txPower - rssi) / (10.0f * n));
    if (d < 1.0f)  d = 1.0f;
    if (d > 50.0f) d = 50.0f;
    return d;
}

static float metersToPixels(float d) {
    if (d <= 5.0f)  return 10.0f + (d / 5.0f) * (RING_R_5M - 10.0f);
    if (d <= 15.0f) return RING_R_5M  + ((d - 5.0f)  / 10.0f) * (RING_R_15M - RING_R_5M);
    if (d <= 30.0f) return RING_R_15M + ((d - 15.0f) / 15.0f) * (RING_R_30M - RING_R_15M);
    return RING_R_30M + ((d - 30.0f) / 20.0f) * (RADAR_R - 5 - RING_R_30M);
}

static void upsertDevice(
    const uint8_t  mac[6],
    bool           isBle,
    uint8_t        channel,
    int8_t         rssi,
    const char*    nameOrSsid,
    const ClassifyResult& cls
) {
    if (rssi < -96 || rssi > 0) return;
    uint32_t now = millis();
    bool isNew = false;
    bool triggerTracker = false;
    bool triggerHighSig = false;

    portENTER_CRITICAL(&g_devMux);

    int matchIdx = -1;
    int emptyIdx = -1;
    int oldestIdx = 0;
    uint32_t oldestMs = 0xFFFFFFFFUL;

    for (int i = 0; i < MAX_DEVICES; ++i) {
        if (g_devices[i].active) {
            if (memcmp(g_devices[i].mac, mac, 6) == 0) {
                matchIdx = i;
                break;
            }
            if (g_devices[i].lastSeenMs < oldestMs) {
                oldestMs = g_devices[i].lastSeenMs;
                oldestIdx = i;
            }
        } else if (emptyIdx < 0) {
            emptyIdx = i;
        }
    }

    int idx = matchIdx;
    if (idx < 0) {
        idx = (emptyIdx >= 0) ? emptyIdx : oldestIdx;
        isNew = true;
        memset(&g_devices[idx], 0, sizeof(DeviceEntry));
        g_devices[idx].active = true;
        memcpy(g_devices[idx].mac, mac, 6);
        g_devices[idx].rssiSmooth = (float)rssi;
        g_devices[idx].bearingRad = macToBearing(mac);
        g_devices[idx].firstSeenMs = now;
        g_devices[idx].devClass = cls.devClass;
        strncpy(g_devices[idx].label, cls.label, sizeof(g_devices[idx].label) - 1);
    } else {
        g_devices[idx].rssiSmooth = g_devices[idx].rssiSmooth * 0.72f + (float)rssi * 0.28f;
        if (cls.devClass != DEV_UNKNOWN &&
            (g_devices[idx].devClass == DEV_UNKNOWN || cls.devClass == DEV_TRACKER)) {
            g_devices[idx].devClass = cls.devClass;
            strncpy(g_devices[idx].label, cls.label, sizeof(g_devices[idx].label) - 1);
        }
    }

    DeviceEntry& d = g_devices[idx];
    d.isBle      = isBle;
    if (!isBle && channel > 0) d.channel = channel;
    d.rssiRaw    = rssi;
    d.lastSeenMs = now;

    if (nameOrSsid && nameOrSsid[0] != '\0') {
        strncpy(d.fullName, nameOrSsid, sizeof(d.fullName) - 1);
        d.fullName[sizeof(d.fullName) - 1] = '\0';
    } else if (d.fullName[0] == '\0') {
        strncpy(d.fullName, d.label, sizeof(d.fullName) - 1);
    }

    if (isNew) {
        if (d.devClass == DEV_TRACKER) {
            triggerTracker = true;
        } else if (rssi >= HIGH_SIG_DBM) {
            triggerHighSig = true;
        }
    }

    if (triggerTracker) {
        g_alertPending = true;
        g_alertType = 1;
    } else if (triggerHighSig && g_alertType != 1) {
        g_alertPending = true;
        g_alertType = 2;
    }

    portEXIT_CRITICAL(&g_devMux);
}

// ============================================================================
// 6. CORE 0: WI-FI + NIMBLE PASSIVE SCANNER
// ============================================================================
static volatile bool g_wifiScanDone = false;

static void onWiFiEvent(WiFiEvent_t event) {
    if (event == ARDUINO_EVENT_WIFI_SCAN_DONE) {
        g_wifiScanDone = true;
    }
}

static bool extractSsidFromIE(const uint8_t* ie, size_t ieLen, char* outSsid, size_t outMax) {
    size_t pos = 0;
    while (pos + 2 <= ieLen) {
        uint8_t id  = ie[pos];
        uint8_t len = ie[pos + 1];
        if (pos + 2 + len > ieLen) break;
        if (id == 0) {
            if (len == 0) return false;
            size_t copyLen = (len < outMax - 1) ? len : (outMax - 1);
            for (size_t i = 0; i < copyLen; ++i) {
                char c = (char)ie[pos + 2 + i];
                outSsid[i] = (c >= 32 && c <= 126) ? c : '.';
            }
            outSsid[copyLen] = '\0';
            return true;
        }
        pos += 2 + len;
    }
    return false;
}

static void wifiPromiscCallback(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT || !buf) return;
    const wifi_promiscuous_pkt_t* pkt = (const wifi_promiscuous_pkt_t*)buf;
    uint16_t len = pkt->rx_ctrl.sig_len;
    if (len < 28) return;

    const uint8_t* frame = pkt->payload;
    uint8_t frameType    = (frame[0] >> 2) & 0x03;
    uint8_t frameSubtype = (frame[0] >> 4) & 0x0F;
    if (frameType != 0) return;

    bool isBeacon = (frameSubtype == 8);
    bool isProbe  = (frameSubtype == 4);
    if (!isBeacon && !isProbe) return;

    uint8_t mac[6];
    memcpy(mac, &frame[10], 6);
    if ((mac[0] & 0x01) != 0) return;

    char ssid[16] = {0};
    size_t ieOffset = isBeacon ? 36 : 24;
    if (len > ieOffset + 4) {
        extractSsidFromIE(frame + ieOffset, len - ieOffset - 4, ssid, sizeof(ssid));
    }

    bool isRand = ((mac[0] & 0x02) != 0);
    ClassifyResult cls = classifyDevice(
        mac, false, isBeacon, ssid, nullptr, 0, nullptr, 0, 0, isRand
    );
    upsertDevice(mac, false, pkt->rx_ctrl.channel, (int8_t)pkt->rx_ctrl.rssi, ssid, cls);
}

class RadarBleCallbacks : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* adv) override {
        if (!adv) return;

        const uint8_t* raw = adv->getAddress().getNative();
        uint8_t mac[6];
        for (int i = 0; i < 6; ++i) {
            mac[i] = raw[5 - i];
        }

        int8_t rssi = (int8_t)adv->getRSSI();
        bool isRand = (adv->getAddressType() != BLE_ADDR_PUBLIC);

        char nameBuf[16] = {0};
        if (adv->haveName()) {
            std::string nm = adv->getName();
            if (!nm.empty()) {
                size_t n = (nm.size() < 15) ? nm.size() : 15;
                for (size_t i = 0; i < n; ++i) {
                    char c = nm[i];
                    nameBuf[i] = (c >= 32 && c <= 126) ? c : '.';
                }
                nameBuf[n] = '\0';
            }
        }

        const uint8_t* mfgPtr = nullptr;
        size_t mfgLen = 0;
        std::string mfgStr;
        if (adv->haveManufacturerData()) {
            mfgStr = adv->getManufacturerData();
            mfgPtr = reinterpret_cast<const uint8_t*>(mfgStr.data());
            mfgLen = mfgStr.size();
        }

        uint16_t svcList[6];
        size_t svcCount = 0;
        if (adv->haveServiceUUID()) {
            int cnt = adv->getServiceUUIDCount();
            for (int i = 0; i < cnt && svcCount < 6; ++i) {
                NimBLEUUID uuid = adv->getServiceUUID(i);
                if (uuid.bitSize() == 16) {
                    svcList[svcCount++] = uuid.getNative()->u16.value;
                }
            }
        }

        uint16_t appearance = adv->haveAppearance() ? adv->getAppearance() : 0;

        ClassifyResult cls = classifyDevice(
            mac, true, false, nameBuf, mfgPtr, mfgLen, svcList, svcCount, appearance, isRand
        );
        upsertDevice(mac, true, 0, rssi, nameBuf, cls);
    }
};

static RadarBleCallbacks g_bleCallbacks;

static void radioScannerTask(void* pvParameters) {
    (void)pvParameters;

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false, false);
    WiFi.onEvent(onWiFiEvent);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);

    NimBLEDevice::init("");
    NimBLEScan* pScan = NimBLEDevice::getScan();
    pScan->setAdvertisedDeviceCallbacks(&g_bleCallbacks, true);
    pScan->setActiveScan(false);
    pScan->setInterval(80);
    pScan->setWindow(40);
    pScan->setDuplicateFilter(false);
    pScan->setMaxResults(0);
    pScan->start(0, nullptr, false);

    enum ScanPhase { PHASE_AP_SCAN, PHASE_PROMISC };
    ScanPhase phase = PHASE_AP_SCAN;
    uint32_t phaseStartMs = millis();
    uint32_t lastHopMs = millis();
    uint8_t hopIdx = 0;
    static const uint8_t CHANNELS[6] = {1, 6, 11, 3, 9, 13};

    wifi_scan_config_t scanCfg = {};
    scanCfg.show_hidden = true;
    scanCfg.scan_type = WIFI_SCAN_TYPE_PASSIVE;
    scanCfg.scan_time.passive = 120;

    g_wifiScanDone = false;
    esp_wifi_scan_start(&scanCfg, false);

    wifi_promiscuous_filter_t filt = {};
    filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;

    for (;;) {
        uint32_t now = millis();

        if (phase == PHASE_AP_SCAN) {
            if (g_wifiScanDone) {
                g_wifiScanDone = false;
                uint16_t apCount = 0;
                esp_wifi_scan_get_ap_num(&apCount);
                if (apCount > 0) {
                    if (apCount > 24) apCount = 24;
                    wifi_ap_record_t apRecs[24];
                    if (esp_wifi_scan_get_ap_records(&apCount, apRecs) == ESP_OK) {
                        for (uint16_t i = 0; i < apCount; ++i) {
                            char ssid[16] = {0};
                            strncpy(ssid, (const char*)apRecs[i].ssid, 15);
                            ClassifyResult cls = classifyDevice(
                                apRecs[i].bssid, false, true, ssid,
                                nullptr, 0, nullptr, 0, 0, false
                            );
                            upsertDevice(
                                apRecs[i].bssid, false, apRecs[i].primary,
                                apRecs[i].rssi, ssid, cls
                            );
                        }
                    }
                }
                esp_wifi_set_promiscuous_filter(&filt);
                esp_wifi_set_promiscuous_rx_cb(wifiPromiscCallback);
                esp_wifi_set_promiscuous(true);
                phase = PHASE_PROMISC;
                phaseStartMs = now;
                lastHopMs = now;
            }
        } else {
            if (now - lastHopMs >= 220) {
                lastHopMs = now;
                esp_wifi_set_channel(CHANNELS[hopIdx], WIFI_SECOND_CHAN_NONE);
                hopIdx = (hopIdx + 1) % 6;
            }
            if (now - phaseStartMs >= 1400) {
                esp_wifi_set_promiscuous(false);
                esp_wifi_set_promiscuous_rx_cb(nullptr);
                g_wifiScanDone = false;
                esp_wifi_scan_start(&scanCfg, false);
                phase = PHASE_AP_SCAN;
                phaseStartMs = now;
            }
        }

        if ((now & 0x3FF) < 25) {
            portENTER_CRITICAL(&g_devMux);
            for (int i = 0; i < MAX_DEVICES; ++i) {
                if (g_devices[i].active && (now - g_devices[i].lastSeenMs > DEVICE_TTL_MS)) {
                    g_devices[i].active = false;
                }
            }
            portEXIT_CRITICAL(&g_devMux);
        }

        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

// ============================================================================
// 7. DISPLAY, DMA STRIPS, TOUCH & RGB LED
// ============================================================================
static TFT_eSPI tft = TFT_eSPI();
static TFT_eSprite labelSpr = TFT_eSprite(&tft);

static SPIClass touchSPI(VSPI);
static XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);

static uint16_t* g_dmaBuf[2] = {nullptr, nullptr};
static uint8_t   g_dmaIdx = 0;

struct SidebarCache {
    int      fps;
    int      found;
    bool     scanDot;
    bool     hasTarget;
    uint8_t  mac[6];
    int8_t   rssi;
    uint8_t  devClass;
    char     fullName[16];
    bool     isBle;
    uint8_t  channel;
    int      distM;
};
static SidebarCache g_sbCache = {-1, -1, false, false, {0}, -127, 255, {0}, false, 0, -1};

static float   g_ledTimer = 0.0f;
static uint8_t g_ledMode  = 0;

static void initHardware() {
    ledcSetup(TFT_BL_LEDC_CH, 5000, 8);
    ledcAttachPin(TFT_BL_PIN, TFT_BL_LEDC_CH);
    ledcWrite(TFT_BL_LEDC_CH, TFT_BL_BRIGHTNESS);

    ledcSetup(LED_R_CH, 5000, 8);
    ledcSetup(LED_G_CH, 5000, 8);
    ledcSetup(LED_B_CH, 5000, 8);
    ledcAttachPin(LED_R_PIN, LED_R_CH);
    ledcAttachPin(LED_G_PIN, LED_G_CH);
    ledcAttachPin(LED_B_PIN, LED_B_CH);
    ledcWrite(LED_R_CH, 255);
    ledcWrite(LED_G_CH, 255);
    ledcWrite(LED_B_CH, 255);

    tft.init();
    tft.setRotation(1);
    tft.setSwapBytes(false);
    tft.fillScreen(COL_BG);
    tft.initDMA();

    g_dmaBuf[0] = (uint16_t*)heap_caps_malloc(DMA_MAX_PIXELS * sizeof(uint16_t), MALLOC_CAP_DMA);
    g_dmaBuf[1] = (uint16_t*)heap_caps_malloc(DMA_MAX_PIXELS * sizeof(uint16_t), MALLOC_CAP_DMA);

    labelSpr.setColorDepth(16);
    labelSpr.createSprite(76, 10);
    labelSpr.setTextFont(1);
    labelSpr.setTextSize(1);

    touchSPI.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS);
    ts.begin(touchSPI);
    ts.setRotation(1);
}

static void updateRgbLed(float dt) {
    if (g_alertPending) {
        portENTER_CRITICAL(&g_devMux);
        uint8_t t = g_alertType;
        g_alertPending = false;
        g_alertType = 0;
        portEXIT_CRITICAL(&g_devMux);

        if (t == 1) {
            g_ledMode = 1;
            g_ledTimer = 2.6f;
        } else if (t == 2 && g_ledMode == 0) {
            g_ledMode = 2;
            g_ledTimer = 1.4f;
        }
    }

    if (g_ledTimer > 0.0f) {
        g_ledTimer -= dt;
        if (g_ledTimer < 0.0f) g_ledTimer = 0.0f;
        float wave = 0.5f - 0.5f * cosf(g_ledTimer * 8.0f);
        uint8_t duty = (uint8_t)(255.0f - wave * 185.0f);
        if (g_ledMode == 1) {
            ledcWrite(LED_R_CH, duty);
            ledcWrite(LED_G_CH, 255);
            ledcWrite(LED_B_CH, 255);
        } else {
            ledcWrite(LED_R_CH, 255);
            ledcWrite(LED_G_CH, duty);
            ledcWrite(LED_B_CH, duty);
        }
    } else if (g_ledMode != 0) {
        g_ledMode = 0;
        ledcWrite(LED_R_CH, 255);
        ledcWrite(LED_G_CH, 255);
        ledcWrite(LED_B_CH, 255);
    }
}

// ============================================================================
// 8. PROCEDURAL RADAR PIXEL COMPOSITOR (ZERO FULL-FRAMEBUFFER RAM)
// ============================================================================
struct SweepVectors {
    float headX, headY;
    float t1X, t1Y;
    float t2X, t2Y;
    float tailX, tailY;
};

static inline void angleToUnit(float a, float& ux, float& uy) {
    ux = sinf(a);
    uy = -cosf(a);
}

static SweepVectors makeSweepVectors(float headAngle) {
    SweepVectors sv;
    angleToUnit(headAngle, sv.headX, sv.headY);
    angleToUnit(headAngle - TRAIL_STEP_RAD, sv.t1X, sv.t1Y);
    angleToUnit(headAngle - TRAIL_STEP_RAD * 2.0f, sv.t2X, sv.t2Y);
    angleToUnit(headAngle - TRAIL_STEP_RAD * 3.0f, sv.tailX, sv.tailY);
    return sv;
}

static inline float normalizeAngle(float a) {
    while (a >= TWO_PI_F) a -= TWO_PI_F;
    while (a < 0.0f)      a += TWO_PI_F;
    return a;
}

static inline float cwAngleDelta(float from, float to) {
    return normalizeAngle(to - from);
}

static inline uint16_t radarBgPixel(int dx, int dy) {
    int r2 = dx * dx + dy * dy;
    if (r2 > RADAR_R_SQ) return COL_BG;
    if (r2 >= (RADAR_R - 1) * (RADAR_R - 1)) return COL_RING_OUTER;
    if (r2 >= (RING_R_5M  - 1) * (RING_R_5M  - 1) && r2 <= RING_R_5M  * RING_R_5M)  return COL_RING_INNER;
    if (r2 >= (RING_R_15M - 1) * (RING_R_15M - 1) && r2 <= RING_R_15M * RING_R_15M) return COL_RING_INNER;
    if (r2 >= (RING_R_30M - 1) * (RING_R_30M - 1) && r2 <= RING_R_30M * RING_R_30M) return COL_RING_INNER;
    if (dx == 0 || dy == 0) return COL_CROSSHAIR;

    int adx = abs(dx), ady = abs(dy);
    if (ady <= 2 && (adx == 12 || adx == 38 || adx == 63 || adx == 89)) return COL_CROSSHAIR;
    if (adx <= 2 && (ady == 12 || ady == 38 || ady == 63 || ady == 89)) return COL_CROSSHAIR;
    if (adx == ady) return COL_DIAG;

    return COL_BG;
}

static inline uint16_t radarFieldPixel(int dx, int dy, const SweepVectors& sv) {
    uint16_t col = radarBgPixel(dx, dy);
    int r2 = dx * dx + dy * dy;
    if (r2 > (RADAR_R - 2) * (RADAR_R - 2) || r2 == 0) return col;

    float fx = (float)dx;
    float fy = (float)dy;

    float cHead = sv.headX * fy - sv.headY * fx;
    if (cHead <= 0.0f) {
        float dotHead = fx * sv.headX + fy * sv.headY;
        if (dotHead > 0.0f) {
            float dLine = -cHead;
            if (dLine <= 0.9f) return COL_BEAM_CORE;
            if (dLine <= 2.1f) return addColor565(col, COL_BEAM_EDGE);
        }
        float cT1 = sv.t1X * fy - sv.t1Y * fx;
        if (cT1 >= 0.0f) return addColor565(col, COL_TRAIL_1);

        float cT2 = sv.t2X * fy - sv.t2Y * fx;
        if (cT2 >= 0.0f) return addColor565(col, COL_TRAIL_2);

        float cTail = sv.tailX * fy - sv.tailY * fx;
        if (cTail >= 0.0f) return addColor565(col, COL_TRAIL_3);
    }
    return col;
}

static inline uint16_t compositeRadarPixel(
    int sx, int sy, const SweepVectors& sv, const int* visTargets, int visCount
) {
    int dx = sx - RADAR_CX;
    int dy = sy - RADAR_CY;
    uint16_t col = radarFieldPixel(dx, dy, sv);

    for (int i = 0; i < visCount; ++i) {
        int idx = visTargets[i];
        const RenderTarget& t = r_targets[idx];
        int bx = sx - t.px;
        int by = sy - t.py;
        int bd2 = bx * bx + by * by;

        if (bd2 <= 100) {
            uint16_t tcol = classColor(t.devClass);
            if (bd2 <= 9) {
                col = (bd2 <= 4 && t.pulse > 0.45f) ? addColor565(tcol, rgb565(90, 90, 90)) : tcol;
            } else if (t.pulse > 0.05f) {
                int pr = 4 + (int)((1.0f - t.pulse) * 5.0f);
                int pr2Min = (pr - 1) * (pr - 1);
                int pr2Max = pr * pr + 2;
                if (bd2 >= pr2Min && bd2 <= pr2Max) {
                    col = addColor565(col, tcol);
                }
            }
            if (idx == r_selectedIdx) {
                int abx = abs(bx), aby = abs(by);
                if ((abx == 6 && aby >= 3 && aby <= 6) ||
                    (aby == 6 && abx >= 3 && abx <= 6)) {
                    col = COL_TEXT_WHITE;
                }
            }
        }
    }
    return col;
}

static void renderRadarRectDMA(int x0, int y0, int x1, int y1, const SweepVectors& sv) {
    if (x0 < RADAR_CX - RADAR_R) x0 = RADAR_CX - RADAR_R;
    if (y0 < RADAR_CY - RADAR_R) y0 = RADAR_CY - RADAR_R;
    if (x1 > RADAR_CX + RADAR_R) x1 = RADAR_CX + RADAR_R;
    if (y1 > RADAR_CY + RADAR_R) y1 = RADAR_CY + RADAR_R;
    if (x0 > x1 || y0 > y1) return;

    int w = x1 - x0 + 1;

    int visTargets[MAX_DEVICES];
    int visCount = 0;
    for (int i = 0; i < MAX_DEVICES; ++i) {
        if (!r_targets[i].active) continue;
        if (r_targets[i].px + 10 >= x0 && r_targets[i].px - 10 <= x1 &&
            r_targets[i].py + 10 >= y0 && r_targets[i].py - 10 <= y1) {
            visTargets[visCount++] = i;
        }
    }

    int maxBandH = DMA_MAX_PIXELS / w;
    if (maxBandH < 1) maxBandH = 1;

    tft.startWrite();
    for (int by = y0; by <= y1; by += maxBandH) {
        int bandH = min(maxBandH, y1 - by + 1);
        uint16_t* buf = g_dmaBuf[g_dmaIdx];
        g_dmaIdx ^= 1;

        tft.dmaWait();

        int p = 0;
        for (int sy = by; sy < by + bandH; ++sy) {
            for (int sx = x0; sx <= x1; ++sx) {
                buf[p++] = swap16(compositeRadarPixel(sx, sy, sv, visTargets, visCount));
            }
        }
        tft.pushImageDMA(x0, by, w, bandH, (uint16_t const*)buf);
    }
    tft.dmaWait();
    tft.endWrite();
}

static void getSectorBBox(float aStart, float aEnd, int& x0, int& y0, int& x1, int& y1) {
    aStart = normalizeAngle(aStart);
    aEnd   = normalizeAngle(aEnd);
    float span = cwAngleDelta(aStart, aEnd);

    float sx0, sy0, sx1, sy1;
    angleToUnit(aStart, sx0, sy0);
    angleToUnit(aEnd,   sx1, sy1);

    int px0 = RADAR_CX + (int)(sx0 * RADAR_R);
    int py0 = RADAR_CY + (int)(sy0 * RADAR_R);
    int px1 = RADAR_CX + (int)(sx1 * RADAR_R);
    int py1 = RADAR_CY + (int)(sy1 * RADAR_R);

    x0 = min(RADAR_CX, min(px0, px1));
    y0 = min(RADAR_CY, min(py0, py1));
    x1 = max(RADAR_CX, max(px0, px1));
    y1 = max(RADAR_CY, max(py0, py1));

    if (cwAngleDelta(aStart, 0.0f) <= span)        y0 = RADAR_CY - RADAR_R;
    if (cwAngleDelta(aStart, PI_F * 0.5f) <= span) x1 = RADAR_CX + RADAR_R;
    if (cwAngleDelta(aStart, PI_F) <= span)        y1 = RADAR_CY + RADAR_R;
    if (cwAngleDelta(aStart, PI_F * 1.5f) <= span) x0 = RADAR_CX - RADAR_R;

    x0 -= 3; y0 -= 3; x1 += 3; y1 += 3;
}

static inline bool rectsOverlap(int ax0, int ay0, int ax1, int ay1,
                                int bx0, int by0, int bx1, int by1) {
    return !(ax1 < bx0 || ax0 > bx1 || ay1 < by0 || ay0 > by1);
}

static void drawRadarLabelSprite(int lx, int ly, const char* text, uint16_t color,
                                 const SweepVectors& sv) {
    int tw = (int)strlen(text) * 6;
    if (tw <= 0) return;
    if (tw > 74) tw = 74;
    int th = 9;

    for (int ry = 0; ry < th; ++ry) {
        int dy = (ly + ry) - RADAR_CY;
        for (int rx = 0; rx < tw; ++rx) {
            int dx = (lx + rx) - RADAR_CX;
            labelSpr.drawPixel(rx, ry, radarFieldPixel(dx, dy, sv));
        }
    }
    labelSpr.setTextColor(color);
    labelSpr.drawString(text, 0, 1);
    labelSpr.pushSprite(lx, ly, 0, 0, tw, th);
}

struct RingLabel {
    int x, y;
    const char* text;
};
static const RingLabel RING_LABELS[3] = {
    {RADAR_CX + 18, RADAR_CY - 22, "5m"},
    {RADAR_CX + 35, RADAR_CY - 40, "15m"},
    {RADAR_CX + 53, RADAR_CY - 58, "30m"},
};

// ============================================================================
// 9. STATIC CHROME & DIRTY-REGION SIDEBAR HUD
// ============================================================================
static void drawStaticUI() {
    tft.fillScreen(COL_BG);

    SweepVectors svInit = makeSweepVectors(0.0f);
    renderRadarRectDMA(RADAR_CX - RADAR_R, RADAR_CY - RADAR_R,
                       RADAR_CX + RADAR_R, RADAR_CY + RADAR_R, svInit);

    tft.setTextFont(1);
    tft.setTextSize(1);
    tft.setTextColor(COL_LABEL_DIM, COL_BG);
    tft.drawString("0",   RADAR_CX - 3, 5);
    tft.drawCircle(RADAR_CX + 4, 6, 1, COL_LABEL_DIM);
    tft.drawString("180", RADAR_CX - 9, 227);
    tft.drawString("W",   2,   RADAR_CY - 3);
    tft.drawString("E",   217, RADAR_CY - 3);
    tft.drawString("50m", RADAR_CX + 72, RADAR_CY - 82);

    for (int i = 0; i < 3; ++i) {
        drawRadarLabelSprite(RING_LABELS[i].x, RING_LABELS[i].y,
                             RING_LABELS[i].text, COL_LABEL_DIM, svInit);
    }

    tft.drawRect(SB_X, 4, SB_W, 232, COL_FRAME);

    tft.setTextColor(COL_HEADER_CYAN, COL_BG);
    tft.drawString("RADAR v1.0", SB_INNER_X + 12, 10);
    tft.drawFastHLine(SB_INNER_X, 22, 83, COL_FRAME);

    tft.setTextColor(COL_SCAN_GREEN, COL_BG);
    tft.drawString("[SCANNING]", SB_INNER_X + 12, 27);

    tft.drawFastHLine(SB_INNER_X, 54, 83, COL_FRAME);

    tft.setTextColor(COL_HEADER_CYAN, COL_BG);
    tft.drawString("LEGEND", SB_INNER_X + 2, 58);

    struct LegItem { int x, y; uint16_t c; const char* t; };
    const LegItem items[] = {
        {232, 71,  COL_ROUTER,  "WiFi"}, {276, 71,  COL_AIRTAG,  "Tag"},
        {232, 83,  COL_AUDIO,   "BLE"},  {276, 83,  COL_IOT,     "IoT"},
        {232, 95,  COL_PHONE,   "Phn"},  {276, 95,  COL_MEDIA,   "TV"},
        {232, 107, COL_UNKNOWN, "Unk"},
    };
    for (size_t i = 0; i < sizeof(items) / sizeof(items[0]); ++i) {
        tft.fillRect(items[i].x, items[i].y + 1, 6, 6, items[i].c);
        tft.setTextColor(items[i].c, COL_BG);
        tft.drawString(items[i].t, items[i].x + 9, items[i].y);
    }

    tft.drawFastHLine(SB_INNER_X, 120, 83, COL_FRAME);

    tft.setTextColor(COL_HEADER_CYAN, COL_BG);
    tft.drawString("TARGET INFO", SB_INNER_X + 2, 125);
}

static void updateSidebar(int fps, int found, bool scanDot) {
    tft.setTextFont(1);
    tft.setTextSize(1);

    if (scanDot != g_sbCache.scanDot) {
        g_sbCache.scanDot = scanDot;
        tft.fillCircle(SB_INNER_X + 5, 30, 2, scanDot ? COL_SCAN_GREEN : COL_RING_INNER);
    }

    if (fps != g_sbCache.fps) {
        g_sbCache.fps = fps;
        char buf[10];
        snprintf(buf, sizeof(buf), "FPS:%2d", fps);
        tft.setTextColor(COL_TEXT_WHITE, COL_BG);
        tft.drawString(buf, SB_INNER_X, 41);
    }

    if (found != g_sbCache.found) {
        g_sbCache.found = found;
        char buf[10];
        snprintf(buf, sizeof(buf), "FND:%2d", found);
        tft.setTextColor(COL_TEXT_WHITE, COL_BG);
        tft.drawString(buf, SB_INNER_X + 46, 41);
    }

    bool hasT = (r_selectedIdx >= 0 && r_selectedIdx < MAX_DEVICES && r_targets[r_selectedIdx].active);
    if (!hasT) {
        if (g_sbCache.hasTarget) {
            g_sbCache.hasTarget = false;
            tft.fillRect(SB_INNER_X, 138, 84, 92, COL_BG);
            tft.setTextColor(COL_TEXT_MUTED, COL_BG);
            tft.drawString("NO TARGET", SB_INNER_X + 12, 174);
        }
        return;
    }

    const RenderTarget& t = r_targets[r_selectedIdx];
    bool targetChanged = !g_sbCache.hasTarget ||
                         (memcmp(g_sbCache.mac, t.mac, 6) != 0) ||
                         (g_sbCache.devClass != (uint8_t)t.devClass) ||
                         (strncmp(g_sbCache.fullName, t.fullName, 15) != 0);

    if (targetChanged) {
        g_sbCache.hasTarget = true;
        memcpy(g_sbCache.mac, t.mac, 6);
        g_sbCache.devClass = (uint8_t)t.devClass;
        strncpy(g_sbCache.fullName, t.fullName, 15);
        g_sbCache.fullName[15] = '\0';
        g_sbCache.isBle = t.isBle;
        g_sbCache.channel = t.channel;
        g_sbCache.rssi = -127;

        tft.fillRect(SB_INNER_X, 138, 84, 50, COL_BG);

        uint16_t tcol = classColor(t.devClass);
        tft.fillRect(SB_INNER_X + 2, 140, 7, 7, tcol);
        tft.setTextColor(tcol, COL_BG);
        tft.drawString(classShortName(t.devClass), SB_INNER_X + 12, 139);

        char nameTrim[14];
        strncpy(nameTrim, t.fullName, 13);
        nameTrim[13] = '\0';
        tft.setTextColor(COL_TEXT_WHITE, COL_BG);
        tft.drawString(nameTrim, SB_INNER_X + 2, 152);

        char macL1[16], macL2[16];
        snprintf(macL1, sizeof(macL1), "MAC:%02X:%02X:%02X:", t.mac[0], t.mac[1], t.mac[2]);
        snprintf(macL2, sizeof(macL2), "    %02X:%02X:%02X",  t.mac[3], t.mac[4], t.mac[5]);
        tft.setTextColor(COL_TEXT_MUTED, COL_BG);
        tft.drawString(macL1, SB_INNER_X + 2, 165);
        tft.drawString(macL2, SB_INNER_X + 2, 175);

        tft.fillRect(SB_INNER_X, 219, 84, 11, COL_BG);
        char proto[16];
        if (t.isBle) {
            snprintf(proto, sizeof(proto), "2.4GHz  BLE");
        } else {
            snprintf(proto, sizeof(proto), "2.4G WiFi C%02u", t.channel);
        }
        tft.setTextColor(COL_LABEL_DIM, COL_BG);
        tft.drawString(proto, SB_INNER_X + 2, 220);
    }

    int distM = (int)(t.distMeters + 0.5f);
    if (t.rssiInt != g_sbCache.rssi || distM != g_sbCache.distM) {
        g_sbCache.rssi = t.rssiInt;
        g_sbCache.distM = distM;

        tft.fillRect(SB_INNER_X, 189, 84, 10, COL_BG);
        char rbuf[16];
        snprintf(rbuf, sizeof(rbuf), "%ddBm ~%dm", t.rssiInt, distM);
        tft.setTextColor(COL_TEXT_WHITE, COL_BG);
        tft.drawString(rbuf, SB_INNER_X + 2, 190);

        int bars = (t.rssiInt + 95) * 8 / 60;
        if (bars < 1) bars = 1;
        if (bars > 8) bars = 8;
        uint16_t barCol = (bars >= 6) ? COL_HEADER_CYAN :
                          (bars >= 4) ? COL_SCAN_GREEN :
                          (bars >= 2) ? COL_IOT : COL_AIRTAG;
        for (int b = 0; b < 8; ++b) {
            int bx = SB_INNER_X + 2 + b * 10;
            if (b < bars) {
                tft.fillRect(bx, 203, 8, 9, barCol);
            } else {
                tft.fillRect(bx, 203, 8, 9, COL_BG);
                tft.drawRect(bx, 203, 8, 9, COL_RING_INNER);
            }
        }
    }
}

// ============================================================================
// 10. TOUCH INPUT HANDLER
// ============================================================================
static uint32_t g_lastTouchMs = 0;

static void handleTouch() {
    if (!ts.touched()) return;
    uint32_t now = millis();
    if (now - g_lastTouchMs < 180) return;
    g_lastTouchMs = now;

    TS_Point p = ts.getPoint();
    int sx = map(p.x, TS_MINX, TS_MAXX, 0, SCREEN_W - 1);
    int sy = map(p.y, TS_MINY, TS_MAXY, 0, SCREEN_H - 1);
    sx = constrain(sx, 0, SCREEN_W - 1);
    sy = constrain(sy, 0, SCREEN_H - 1);

    if (sx < SB_X) {
        int bestIdx = -1;
        int bestD2 = 28 * 28;
        for (int i = 0; i < MAX_DEVICES; ++i) {
            if (!r_targets[i].active) continue;
            int dx = sx - r_targets[i].px;
            int dy = sy - r_targets[i].py;
            int d2 = dx * dx + dy * dy;
            if (d2 < bestD2) {
                bestD2 = d2;
                bestIdx = i;
            }
        }
        if (bestIdx >= 0) {
            r_selectedIdx = bestIdx;
            memcpy(r_selectedMac, r_targets[bestIdx].mac, 6);
        }
    } else {
        if (r_activeCount > 0) {
            int start = (r_selectedIdx >= 0) ? r_selectedIdx : 0;
            for (int step = 1; step <= MAX_DEVICES; ++step) {
                int idx = (start + step) % MAX_DEVICES;
                if (r_targets[idx].active) {
                    r_selectedIdx = idx;
                    memcpy(r_selectedMac, r_targets[idx].mac, 6);
                    break;
                }
            }
        }
    }
}

// ============================================================================
// 11. CORE 1: 60 FPS SETUP & RENDER LOOP
// ============================================================================
static float    g_sweepAngle   = 0.0f;
static uint32_t g_lastFrameUs  = 0;
static uint32_t g_fpsWindowMs  = 0;
static int      g_frameCounter = 0;
static int      g_currentFps   = 60;
static int      g_prevSelIdx   = -1;

void setup() {
    Serial.begin(115200);
    initHardware();
    drawStaticUI();

    xTaskCreatePinnedToCore(
        radioScannerTask,
        "RadioScanner",
        4096,
        nullptr,
        1,
        nullptr,
        0
    );

    g_lastFrameUs = micros();
    g_fpsWindowMs = millis();
}

void loop() {
    uint32_t frameStartUs = micros();
    float dt = (frameStartUs - g_lastFrameUs) * 1e-6f;
    g_lastFrameUs = frameStartUs;
    if (dt < 0.001f) dt = 0.0166f;
    if (dt > 0.1f)   dt = 0.05f;

    updateRgbLed(dt);
    handleTouch();

    DeviceEntry snap[MAX_DEVICES];
    portENTER_CRITICAL(&g_devMux);
    memcpy(snap, g_devices, sizeof(snap));
    portEXIT_CRITICAL(&g_devMux);

    float prevAngle = g_sweepAngle;
    g_sweepAngle = normalizeAngle(g_sweepAngle + SWEEP_SPEED_RAD * dt);
    SweepVectors sv = makeSweepVectors(g_sweepAngle);

    int count = 0;
    int firstActive = -1;
    int selFound = -1;
    bool selChanged = (r_selectedIdx != g_prevSelIdx);
    g_prevSelIdx = r_selectedIdx;

    int sx0[4], sy0[4], sx1[4], sy1[4];
    getSectorBBox(prevAngle, g_sweepAngle, sx0[0], sy0[0], sx1[0], sy1[0]);
    getSectorBBox(prevAngle - TRAIL_STEP_RAD, g_sweepAngle - TRAIL_STEP_RAD,
                  sx0[1], sy0[1], sx1[1], sy1[1]);
    getSectorBBox(prevAngle - TRAIL_STEP_RAD * 2.0f, g_sweepAngle - TRAIL_STEP_RAD * 2.0f,
                  sx0[2], sy0[2], sx1[2], sy1[2]);
    getSectorBBox(prevAngle - TRAIL_TOTAL_RAD, g_sweepAngle - TRAIL_TOTAL_RAD,
                  sx0[3], sy0[3], sx1[3], sy1[3]);

    for (int i = 0; i < MAX_DEVICES; ++i) {
        RenderTarget& rt = r_targets[i];
        rt.wasActive = rt.active;
        rt.prevPx = rt.px;
        rt.prevPy = rt.py;

        if (!snap[i].active) {
            rt.active = false;
            rt.pulse = 0.0f;
            continue;
        }

        rt.active = true;
        count++;
        if (firstActive < 0) firstActive = i;

        memcpy(rt.mac, snap[i].mac, 6);
        rt.isBle      = snap[i].isBle;
        rt.channel    = snap[i].channel;
        rt.rssiInt    = (int8_t)lroundf(snap[i].rssiSmooth);
        rt.devClass   = snap[i].devClass;
        rt.bearingRad = snap[i].bearingRad;
        rt.distMeters = rssiToMeters(snap[i].rssiSmooth, rt.isBle);
        strncpy(rt.label, snap[i].label, sizeof(rt.label) - 1);
        strncpy(rt.fullName, snap[i].fullName, sizeof(rt.fullName) - 1);

        float pixR = metersToPixels(rt.distMeters);
        float ux, uy;
        angleToUnit(rt.bearingRad, ux, uy);
        rt.px = RADAR_CX + (int16_t)lroundf(ux * pixR);
        rt.py = RADAR_CY + (int16_t)lroundf(uy * pixR);

        int tw = (int)strlen(rt.label) * 6;
        int lx = rt.px + 6;
        if (lx + tw > RADAR_CX + RADAR_R - 8) lx = rt.px - tw - 6;
        int ly = rt.py - 4;
        if (ly < RADAR_CY - RADAR_R + 10) ly = rt.py + 6;
        if (ly > RADAR_CY + RADAR_R - 14) ly = rt.py - 12;
        rt.lblX = lx;
        rt.lblY = ly;
        rt.lblW = tw;
        rt.lblH = 9;

        float dPrev = cwAngleDelta(prevAngle, rt.bearingRad);
        float dStep = cwAngleDelta(prevAngle, g_sweepAngle);
        if (dPrev <= dStep + 0.04f) {
            rt.pulse = 1.0f;
        } else if (rt.pulse > 0.0f) {
            rt.pulse -= dt * 1.1f;
            if (rt.pulse < 0.0f) rt.pulse = 0.0f;
        }

        if (r_selectedIdx >= 0 && memcmp(rt.mac, r_selectedMac, 6) == 0) {
            selFound = i;
        }
    }
    r_activeCount = count;

    if (selFound >= 0) {
        r_selectedIdx = selFound;
    } else if (firstActive >= 0) {
        int pick = firstActive;
        for (int i = 0; i < MAX_DEVICES; ++i) {
            if (r_targets[i].active && r_targets[i].devClass == DEV_TRACKER) {
                pick = i;
                break;
            }
        }
        r_selectedIdx = pick;
        memcpy(r_selectedMac, r_targets[pick].mac, 6);
        selChanged = true;
    } else {
        r_selectedIdx = -1;
    }

    for (int s = 0; s < 4; ++s) {
        renderRadarRectDMA(sx0[s], sy0[s], sx1[s], sy1[s], sv);
    }

    for (int i = 0; i < MAX_DEVICES; ++i) {
        const RenderTarget& rt = r_targets[i];
        bool expired = (!rt.active && rt.wasActive);
        bool moved   = (rt.active && rt.wasActive &&
                        (abs(rt.px - rt.prevPx) >= 2 || abs(rt.py - rt.prevPy) >= 2));

        if (expired || moved) {
            renderRadarRectDMA(rt.prevPx - 10, rt.prevPy - 10, rt.prevPx + 10, rt.prevPy + 10, sv);
            renderRadarRectDMA(rt.lblX - 2, rt.lblY - 1, rt.lblX + rt.lblW + 2, rt.lblY + rt.lblH, sv);
        }

        if (rt.active && (rt.pulse > 0.0f || moved || !rt.wasActive ||
                          (selChanged && (i == r_selectedIdx || i == g_prevSelIdx)))) {
            renderRadarRectDMA(rt.px - 10, rt.py - 10, rt.px + 10, rt.py + 10, sv);
        }
    }

    for (int i = 0; i < 3; ++i) {
        int lx = RING_LABELS[i].x, ly = RING_LABELS[i].y;
        bool hit = false;
        for (int s = 0; s < 4; ++s) {
            if (rectsOverlap(lx, ly, lx + 20, ly + 9, sx0[s], sy0[s], sx1[s], sy1[s])) {
                hit = true;
                break;
            }
        }
        if (hit) {
            drawRadarLabelSprite(lx, ly, RING_LABELS[i].text, COL_LABEL_DIM, sv);
        }
    }

    for (int i = 0; i < MAX_DEVICES; ++i) {
        const RenderTarget& rt = r_targets[i];
        if (!rt.active) continue;
        bool hit = (!rt.wasActive || abs(rt.px - rt.prevPx) >= 2 || abs(rt.py - rt.prevPy) >= 2);
        if (!hit) {
            for (int s = 0; s < 4; ++s) {
                if (rectsOverlap(rt.lblX, rt.lblY, rt.lblX + rt.lblW, rt.lblY + rt.lblH,
                                 sx0[s], sy0[s], sx1[s], sy1[s])) {
                    hit = true;
                    break;
                }
            }
        }
        if (hit) {
            drawRadarLabelSprite(rt.lblX, rt.lblY, rt.label, classColor(rt.devClass), sv);
        }
    }

    g_frameCounter++;
    uint32_t nowMs = millis();
    if (nowMs - g_fpsWindowMs >= 500) {
        g_currentFps = (int)lroundf((g_frameCounter * 1000.0f) / (float)(nowMs - g_fpsWindowMs));
        g_frameCounter = 0;
        g_fpsWindowMs = nowMs;
    }
    bool scanDot = ((nowMs / 450) & 1) == 0;
    updateSidebar(g_currentFps, r_activeCount, scanDot);

    int32_t elapsedUs = (int32_t)(micros() - frameStartUs);
    int32_t remainUs  = (int32_t)TARGET_FRAME_US - elapsedUs;
    if (remainUs > 2000) {
        vTaskDelay(pdMS_TO_TICKS((remainUs - 1000) / 1000));
    }
    while ((int32_t)(micros() - frameStartUs) < (int32_t)TARGET_FRAME_US) {
    }
}