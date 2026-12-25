// ESP32-2432S028R (USB-C CYD / TPM408-2.8 / ILI9342) Wireless Radar v2.0
// Tap "ESP32 RADAR v1.0" = toggle color inversion (saved)
// Tap "[ SCANNING ]"     = flip landscape 0 <-> 180 deg (saved)
// Tap radar blip / lower sidebar = select / cycle target
#include <Arduino.h>
#include <SPI.h>
#include <TFT_eSPI.h>
#include <XPT2046_Touchscreen.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_event.h>
#include <NimBLEDevice.h>
#include <Preferences.h>
#include <cmath>
#include <cstring>
#include <cstdio>

#define TFT_BL_PIN        21
#define TFT_BL_CH         0
#define TFT_BL_BRIGHT     225
#define TOUCH_CS          33
#define TOUCH_IRQ         36
#define TOUCH_MOSI        32
#define TOUCH_MISO        39
#define TOUCH_CLK         25
#define TS_MINX           240
#define TS_MAXX           3750
#define TS_MINY           260
#define TS_MAXY           3800
#define LED_R_PIN         4
#define LED_G_PIN         16
#define LED_B_PIN         17
#define LED_R_CH          1
#define LED_G_CH          2
#define LED_B_CH          3

static constexpr int SCREEN_W = 320, SCREEN_H = 240;
static constexpr int RADAR_CX = 105, RADAR_CY = 120, RADAR_R = 81;
static constexpr int RING_10M = 27, RING_25M = 54, RING_50M = 81;
static constexpr int SB_X = 210, SB_Y = 4, SB_W = 108, SB_H = 232;
static constexpr int SB_IX = 214, SB_IW = 100;

static constexpr float TARGET_FRAME_US = 16666.7f;
static constexpr float SWEEP_SPEED_RAD = 1.45f;
static constexpr float TRAIL_ARC_RAD   = 0.78f;
static constexpr float TWO_PI_F        = 6.2831853f;
static constexpr float PI_F            = 3.1415927f;

static constexpr int MAX_DEVICES = 36, MAX_PLOT = 12;
static constexpr uint32_t TTL_MS = 45000UL;
static constexpr int STRIP_MAX = 200 * 10;
static uint16_t g_strip[STRIP_MAX];

static inline constexpr uint16_t rgb565(uint8_t r, uint8_t g, uint8_t b) {
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
static inline uint16_t blend565(uint16_t base, int ar, int ag, int ab) {
    int r = min(255, (((base >> 11) & 0x1F) << 3) + ar);
    int g = min(255, (((base >> 5)  & 0x3F) << 2) + ag);
    int b = min(255, (( base        & 0x1F) << 3) + ab);
    return rgb565((uint8_t)r, (uint8_t)g, (uint8_t)b);
}

static constexpr uint16_t C_BG     = rgb565(0, 0, 0);
static constexpr uint16_t C_FRAME  = rgb565(0, 145, 95);
static constexpr uint16_t C_DIV    = rgb565(0, 95, 80);
static constexpr uint16_t C_ROUT   = rgb565(0, 215, 110);
static constexpr uint16_t C_RMID   = rgb565(0, 125, 110);
static constexpr uint16_t C_RIN    = rgb565(0, 195, 95);
static constexpr uint16_t C_CROSS  = rgb565(0, 82, 76);
static constexpr uint16_t C_DIAG   = rgb565(0, 44, 42);
static constexpr uint16_t C_CYAN   = rgb565(0, 230, 235);
static constexpr uint16_t C_LDIM   = rgb565(0, 190, 175);
static constexpr uint16_t C_GREEN  = rgb565(45, 255, 110);
static constexpr uint16_t C_WHITE  = rgb565(235, 242, 242);
static constexpr uint16_t C_BEAM   = rgb565(165, 255, 240);
static constexpr uint16_t C_WIFI   = rgb565(48, 125, 255);
static constexpr uint16_t C_BLE    = rgb565(45, 225, 95);
static constexpr uint16_t C_TAG    = rgb565(255, 58, 52);
static constexpr uint16_t C_IOT    = rgb565(255, 210, 40);

enum DevCls : uint8_t { D_WIFI = 0, D_BLE, D_TAG, D_IOT };
static uint16_t clsCol(DevCls c) {
    return c == D_WIFI ? C_WIFI : (c == D_TAG ? C_TAG : (c == D_IOT ? C_IOT : C_BLE));
}

struct OuiEnt { uint8_t o[3]; uint8_t c; char l[11]; };
static const OuiEnt OUI_TBL[] PROGMEM = {
    {{0x24,0x0A,0xC4},D_IOT,"ESP32"},   {{0x30,0xAE,0xA4},D_IOT,"ESP32"},
    {{0x7C,0x9E,0xBD},D_IOT,"ESP32"},   {{0x84,0xCC,0xA8},D_IOT,"ESP32"},
    {{0x94,0xB9,0x7E},D_IOT,"ESP32"},   {{0xA4,0xCF,0x12},D_IOT,"ESP32"},
    {{0xAC,0x67,0xB2},D_IOT,"ESP32"},   {{0xB8,0xF0,0x09},D_IOT,"ESP32"},
    {{0xC4,0x4F,0x33},D_IOT,"ESP32"},   {{0xCC,0x50,0xE3},D_IOT,"ESP32"},
    {{0xD8,0xA0,0x1D},D_IOT,"ESP32"},   {{0xE0,0x5A,0x1B},D_IOT,"ESP32"},
    {{0xEC,0x62,0x60},D_IOT,"ESP32"},   {{0x10,0xD5,0x61},D_IOT,"Tuya"},
    {{0x50,0x8A,0x06},D_IOT,"Tuya"},    {{0x7C,0xF6,0x66},D_IOT,"Tuya"},
    {{0xFC,0x67,0x1F},D_IOT,"Tuya"},    {{0xD8,0xF1,0x5B},D_IOT,"Sonoff"},
    {{0xDC,0x4F,0x22},D_IOT,"Sonoff"},  {{0x00,0x17,0x88},D_IOT,"Hue"},
    {{0xEC,0xB5,0xFA},D_IOT,"Hue"},     {{0xE8,0x68,0xE7},D_IOT,"Shelly"},
    {{0x14,0xCC,0x20},D_WIFI,"Router"}, {{0x50,0xC7,0xBF},D_WIFI,"Router"},
    {{0xB0,0x4E,0x26},D_WIFI,"Router"}, {{0x20,0xE5,0x2A},D_WIFI,"Netgear"},
    {{0x04,0x18,0xD6},D_WIFI,"UniFi"},  {{0x78,0x8A,0x20},D_WIFI,"UniFi"},
    {{0xAC,0x9E,0x17},D_WIFI,"ASUS"},   {{0x2C,0xFD,0xA1},D_WIFI,"ASUS"},
    {{0x00,0x17,0xF2},D_BLE,"Apple"},   {{0x28,0xCF,0xE9},D_BLE,"iPhone"},
    {{0x3C,0x15,0xC2},D_BLE,"Apple"},   {{0xA4,0x5E,0x60},D_BLE,"Apple"},
    {{0xF0,0x18,0x98},D_BLE,"iPhone"},  {{0x3C,0x5A,0xB4},D_BLE,"Pixel"},
    {{0x34,0x23,0x87},D_BLE,"Samsung"}, {{0x88,0x32,0x9B},D_BLE,"Samsung"},
    {{0x04,0x52,0xC7},D_BLE,"Headset"}, {{0x2C,0x41,0xA1},D_BLE,"Headset"},
    {{0x38,0x18,0x4C},D_BLE,"Headset"}, {{0xE0,0x9D,0x13},D_BLE,"Speaker"},
};
static constexpr size_t OUI_N = sizeof(OUI_TBL) / sizeof(OUI_TBL[0]);

struct CoEnt { uint16_t id; uint8_t c; char l[11]; };
static const CoEnt CO_TBL[] PROGMEM = {
    {0x004C,D_BLE,"iPhone"},  {0x0075,D_BLE,"Samsung"}, {0x00E0,D_BLE,"Android"},
    {0x0006,D_BLE,"Laptop"},  {0x009E,D_BLE,"Headset"}, {0x012D,D_BLE,"Headset"},
    {0x0087,D_BLE,"Watch"},   {0x0157,D_BLE,"Watch"},   {0x02D5,D_BLE,"Headset"},
    {0x038F,D_IOT,"Xiaomi"},  {0x07D0,D_IOT,"Tuya"},    {0x060F,D_IOT,"Hue"},
    {0x0131,D_IOT,"HomeKit"}, {0x02E5,D_IOT,"ESP32"},   {0x0639,D_TAG,"Tile"},
};
static constexpr size_t CO_N = sizeof(CO_TBL) / sizeof(CO_TBL[0]);

static bool hasCI(const char* h, const char* n) {
    if (!h || !n || !*n) return false;
    size_t nl = strlen(n);
    for (const char* p = h; *p; ++p) {
        size_t i = 0;
        while (i < nl && p[i] && tolower((unsigned char)p[i]) == tolower((unsigned char)n[i])) ++i;
        if (i == nl) return true;
    }
    return false;
}

struct ClsRes { DevCls c; char l[12]; };
static ClsRes classify(const uint8_t mac[6], bool isBle, bool isBcn, const char* nm,
                       const uint8_t* mfg, size_t mfgLen, const uint16_t* svc, size_t svcN, uint16_t app) {
    ClsRes r; r.c = isBle ? D_BLE : D_WIFI; strcpy(r.l, isBle ? "BLE-Dev" : "WiFi");
    if (isBle && mfg && mfgLen >= 2) {
        uint16_t cid = (uint16_t)mfg[0] | ((uint16_t)mfg[1] << 8);
        if (cid == 0x004C) {
            if (mfgLen >= 4) {
                uint8_t t = mfg[2], ln = mfg[3];
                // Only flag separated Find My accessory payloads (0x12 0x19 w/ status 0x10) as AirTag
                if (t == 0x12 && ln == 0x19 && mfgLen >= 5 && ((mfg[4] & 0x30) == 0x10)) {
                    r.c = D_TAG; strcpy(r.l, "AirTag"); return r;
                }
                if (t == 0x07) { r.c = D_BLE; strcpy(r.l, "AirPods"); return r; }
                if (t == 0x0A) { r.c = D_BLE; strcpy(r.l, "Watch");   return r; }
                if (t == 0x09) { r.c = D_IOT; strcpy(r.l, "AppleTV"); return r; }
                if (t == 0x02 && ln == 0x15) { r.c = D_IOT; strcpy(r.l, "iBeacon"); return r; }
            }
            r.c = D_BLE; strcpy(r.l, "iPhone"); return r;
        }
        for (size_t i = 0; i < CO_N; ++i) {
            if (cid == pgm_read_word(&CO_TBL[i].id)) {
                r.c = (DevCls)pgm_read_byte(&CO_TBL[i].c);
                memcpy_P(r.l, CO_TBL[i].l, 11); r.l[11] = '\0'; return r;
            }
        }
    }
    if (isBle && svc) {
        for (size_t i = 0; i < svcN; ++i) {
            uint16_t u = svc[i];
            if (u == 0xFEED) { r.c = D_TAG; strcpy(r.l, "Tile"); return r; }
            if (u == 0xFD5A) { r.c = D_TAG; strcpy(r.l, "SmartTag"); return r; }
            if (u == 0x180D) { r.c = D_BLE; strcpy(r.l, "Watch"); return r; }
            if (u == 0x184E || u == 0x184D || u == 0x110B || u == 0xFE07) { r.c = D_BLE; strcpy(r.l, "Headset"); return r; }
            if (u == 0xFE0F || u == 0xFE95 || u == 0xFD50) { r.c = D_IOT; strcpy(r.l, "IoT"); return r; }
            if (u == 0xFE2C) { r.c = D_BLE; strcpy(r.l, "Android"); return r; }
        }
    }
    if (isBle && app) {
        if (app >= 0x00C0 && app <= 0x00C7) { r.c = D_BLE; strcpy(r.l, "Watch"); return r; }
        if ((app >= 0x0940 && app <= 0x0948) || (app >= 0x0440 && app <= 0x0442)) { r.c = D_BLE; strcpy(r.l, "Headset"); return r; }
    }
    if (nm && nm[0]) {
        if (hasCI(nm,"airtag")||hasCI(nm,"tile")||hasCI(nm,"smarttag")) { r.c=D_TAG; strcpy(r.l,"AirTag"); return r; }
        if (hasCI(nm,"esp")||hasCI(nm,"tuya")||hasCI(nm,"shelly")||hasCI(nm,"sonoff")||hasCI(nm,"hue")||hasCI(nm,"iot")||hasCI(nm,"cam")) {
            r.c=D_IOT; strcpy(r.l, hasCI(nm,"esp")?"ESP32":"IoT"); return r;
        }
        if (hasCI(nm,"watch")||hasCI(nm,"garmin")||hasCI(nm,"fitbit")) { r.c=D_BLE; strcpy(r.l,"Watch"); return r; }
        if (hasCI(nm,"pod")||hasCI(nm,"buds")||hasCI(nm,"bose")||hasCI(nm,"sony")||hasCI(nm,"jbl")||hasCI(nm,"head")) { r.c=D_BLE; strcpy(r.l,"Headset"); return r; }
        if (hasCI(nm,"iphone")||hasCI(nm,"ipad")) { r.c=D_BLE; strcpy(r.l,"iPhone"); return r; }
        if (hasCI(nm,"pixel")||hasCI(nm,"galaxy")||hasCI(nm,"android")) { r.c=D_BLE; strcpy(r.l,"Android"); return r; }
    }
    for (size_t i = 0; i < OUI_N; ++i) {
        if (mac[0]==pgm_read_byte(&OUI_TBL[i].o[0]) && mac[1]==pgm_read_byte(&OUI_TBL[i].o[1]) && mac[2]==pgm_read_byte(&OUI_TBL[i].o[2])) {
            r.c = (DevCls)pgm_read_byte(&OUI_TBL[i].c);
            memcpy_P(r.l, OUI_TBL[i].l, 11); r.l[11] = '\0'; return r;
        }
    }
    if (isBcn) { r.c = D_WIFI; strcpy(r.l, "Router"); }
    return r;
}

struct DevEnt {
    bool active; uint8_t mac[6]; float rssiS, bear; DevCls c;
    char label[12], name[16]; uint32_t lastMs;
};
static DevEnt g_devs[MAX_DEVICES];
static portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint8_t g_alert = 0;

struct PlotTgt {
    bool active, wasAct; uint8_t mac[6]; int8_t rssi; DevCls c; float bear, pulse;
    char label[12], name[16];
    int16_t px, py, ppx, ppy, lx, ly, lw, lh, plx, ply, plw, plh;
};
static PlotTgt g_plot[MAX_PLOT];
static int g_total = 0, g_sel = -1, g_prevSel = -1;
static uint8_t g_selMac[6] = {0};

static float macBear(const uint8_t m[6]) {
    uint32_t h = 2166136261u;
    for (int i = 0; i < 6; ++i) { h ^= m[i]; h *= 16777619u; }
    return ((float)(h & 0xFFFFu) / 65536.0f) * TWO_PI_F;
}
static float rssiToPx(float rssi) {
    float n = constrain((-rssi - 35.0f) / 57.0f, 0.0f, 1.0f);
    return 15.0f + n * (float)(RADAR_R - 23);
}

static void upsert(const uint8_t mac[6], int8_t rssi, const char* nm, const ClsRes& cls) {
    if (rssi < -96 || rssi > -10) return;
    uint32_t now = millis();
    portENTER_CRITICAL(&g_mux);
    int m = -1, e = -1, old = 0; uint32_t oldMs = 0xFFFFFFFFUL;
    for (int i = 0; i < MAX_DEVICES; ++i) {
        if (g_devs[i].active) {
            if (!memcmp(g_devs[i].mac, mac, 6)) { m = i; break; }
            if (g_devs[i].lastMs < oldMs) { oldMs = g_devs[i].lastMs; old = i; }
        } else if (e < 0) e = i;
    }
    int idx = m;
    if (idx < 0) {
        idx = (e >= 0) ? e : old;
        memset(&g_devs[idx], 0, sizeof(DevEnt));
        g_devs[idx].active = true; memcpy(g_devs[idx].mac, mac, 6);
        g_devs[idx].rssiS = rssi; g_devs[idx].bear = macBear(mac);
        g_devs[idx].c = cls.c; strncpy(g_devs[idx].label, cls.l, 11);
        if (cls.c == D_TAG) g_alert = 1;
        else if (rssi >= -46 && g_alert != 1) g_alert = 2;
    } else {
        g_devs[idx].rssiS = g_devs[idx].rssiS * 0.70f + rssi * 0.30f;
        if (cls.c == D_TAG || cls.c == D_IOT || (!strcmp(g_devs[idx].label,"BLE-Dev") && strcmp(cls.l,"BLE-Dev"))) {
            g_devs[idx].c = cls.c; strncpy(g_devs[idx].label, cls.l, 11);
        }
    }
    g_devs[idx].lastMs = now;
    if (nm && nm[0]) { strncpy(g_devs[idx].name, nm, 15); g_devs[idx].name[15] = '\0'; }
    else if (!g_devs[idx].name[0]) strncpy(g_devs[idx].name, g_devs[idx].label, 15);
    portEXIT_CRITICAL(&g_mux);
}

static volatile bool g_scanDone = false;
static void onWifiEv(WiFiEvent_t ev) { if (ev == ARDUINO_EVENT_WIFI_SCAN_DONE) g_scanDone = true; }

static bool getSsid(const uint8_t* ie, size_t len, char* out, size_t maxO) {
    for (size_t p = 0; p + 2 <= len; ) {
        uint8_t id = ie[p], l = ie[p + 1];
        if (p + 2 + l > len) break;
        if (id == 0) {
            if (!l) return false;
            size_t n = min((size_t)l, maxO - 1);
            for (size_t i = 0; i < n; ++i) { char c = (char)ie[p+2+i]; out[i] = (c>=32 && c<=126)?c:'.'; }
            out[n] = '\0'; return true;
        }
        p += 2 + l;
    }
    return false;
}

static void promiscCb(void* buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT || !buf) return;
    const auto* pkt = (const wifi_promiscuous_pkt_t*)buf;
    if (pkt->rx_ctrl.sig_len < 28) return;
    const uint8_t* f = pkt->payload;
    uint8_t sub = (f[0] >> 4) & 0x0F;
    if (((f[0] >> 2) & 0x03) != 0 || (sub != 8 && sub != 4)) return;
    uint8_t mac[6]; memcpy(mac, &f[10], 6); if (mac[0] & 1) return;
    char ssid[16] = {0}; size_t off = (sub == 8) ? 36 : 24;
    if (pkt->rx_ctrl.sig_len > off + 4) getSsid(f + off, pkt->rx_ctrl.sig_len - off - 4, ssid, 16);
    upsert(mac, (int8_t)pkt->rx_ctrl.rssi, ssid, classify(mac, false, sub == 8, ssid, nullptr, 0, nullptr, 0, 0));
}

class BleCb : public NimBLEAdvertisedDeviceCallbacks {
    void onResult(NimBLEAdvertisedDevice* adv) override {
        if (!adv) return;
        const uint8_t* raw = adv->getAddress().getNative();
        uint8_t mac[6]; for (int i = 0; i < 6; ++i) mac[i] = raw[5 - i];
        char nm[16] = {0};
        if (adv->haveName()) {
            std::string s = adv->getName(); size_t n = min(s.size(), (size_t)15);
            for (size_t i = 0; i < n; ++i) nm[i] = (s[i]>=32 && s[i]<=126)?s[i]:'.';
        }
        std::string mfg; const uint8_t* mp = nullptr; size_t ml = 0;
        if (adv->haveManufacturerData()) { mfg = adv->getManufacturerData(); mp = (const uint8_t*)mfg.data(); ml = mfg.size(); }
        uint16_t sv[6]; size_t sn = 0;
        if (adv->haveServiceUUID()) {
            int cnt = adv->getServiceUUIDCount();
            for (int i = 0; i < cnt && sn < 6; ++i) {
                NimBLEUUID u = adv->getServiceUUID(i);
                if (u.bitSize() == 16) sv[sn++] = u.getNative()->u16.value;
            }
        }
        upsert(mac, (int8_t)adv->getRSSI(), nm,
               classify(mac, true, false, nm, mp, ml, sv, sn, adv->haveAppearance()?adv->getAppearance():0));
    }
};
static BleCb g_bleCb;

static void radioTask(void*) {
    WiFi.mode(WIFI_STA); WiFi.disconnect(false, false); WiFi.onEvent(onWifiEv);
    esp_wifi_set_ps(WIFI_PS_MIN_MODEM);
    NimBLEDevice::init("");
    NimBLEScan* sc = NimBLEDevice::getScan();
    sc->setAdvertisedDeviceCallbacks(&g_bleCb, true);
    sc->setActiveScan(false); sc->setInterval(80); sc->setWindow(36);
    sc->setDuplicateFilter(false); sc->setMaxResults(0); sc->start(0, nullptr, false);

    bool apPhase = true; uint32_t phMs = millis(), hopMs = millis(); uint8_t hop = 0;
    const uint8_t CH[6] = {1, 6, 11, 3, 9, 13};
    wifi_scan_config_t cfg = {}; cfg.show_hidden = true; cfg.scan_type = WIFI_SCAN_TYPE_PASSIVE; cfg.scan_time.passive = 110;
    wifi_promiscuous_filter_t filt = {}; filt.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_scan_start(&cfg, false);

    for (;;) {
        uint32_t now = millis();
        if (apPhase) {
            if (g_scanDone) {
                g_scanDone = false; uint16_t cnt = 0; esp_wifi_scan_get_ap_num(&cnt);
                if (cnt > 20) cnt = 20;
                if (cnt > 0) {
                    wifi_ap_record_t recs[20];
                    if (esp_wifi_scan_get_ap_records(&cnt, recs) == ESP_OK) {
                        for (uint16_t i = 0; i < cnt; ++i) {
                            char ssid[16] = {0}; strncpy(ssid, (const char*)recs[i].ssid, 15);
                            upsert(recs[i].bssid, recs[i].rssi, ssid, classify(recs[i].bssid, false, true, ssid, nullptr, 0, nullptr, 0, 0));
                        }
                    }
                }
                esp_wifi_set_promiscuous_filter(&filt); esp_wifi_set_promiscuous_rx_cb(promiscCb);
                esp_wifi_set_promiscuous(true); apPhase = false; phMs = hopMs = now;
            }
        } else {
            if (now - hopMs >= 220) { hopMs = now; esp_wifi_set_channel(CH[hop], WIFI_SECOND_CHAN_NONE); hop = (hop + 1) % 6; }
            if (now - phMs >= 1300) {
                esp_wifi_set_promiscuous(false); esp_wifi_set_promiscuous_rx_cb(nullptr);
                g_scanDone = false; esp_wifi_scan_start(&cfg, false); apPhase = true; phMs = now;
            }
        }
        if ((now & 0x3FF) < 30) {
            portENTER_CRITICAL(&g_mux);
            for (int i = 0; i < MAX_DEVICES; ++i)
                if (g_devs[i].active && now - g_devs[i].lastMs > TTL_MS) g_devs[i].active = false;
            portEXIT_CRITICAL(&g_mux);
        }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
}

static TFT_eSPI tft;
static TFT_eSprite lSpr(&tft);
static SPIClass touchSPI(VSPI);
static XPT2046_Touchscreen ts(TOUCH_CS, TOUCH_IRQ);
static Preferences prefs;
static bool g_inv = true;
static uint8_t g_rot = 0;
static float g_ledT = 0.0f; static uint8_t g_ledM = 0;
struct SbC { int fps, tot; bool blk, has; uint8_t mac[6]; int8_t rssi; char nm[16]; } g_sb;

static void applyDisp() { tft.setRotation(g_rot); tft.invertDisplay(g_inv); tft.setSwapBytes(true); }

static inline float normA(float a) { while (a >= TWO_PI_F) a -= TWO_PI_F; while (a < 0.0f) a += TWO_PI_F; return a; }
static inline float cwD(float a, float b) { return normA(b - a); }
static inline void aVec(float a, float& x, float& y) { x = sinf(a); y = -cosf(a); }

static inline uint16_t bgPx(int dx, int dy) {
    int r2 = dx * dx + dy * dy;
    if (r2 > RADAR_R * RADAR_R) return C_BG;
    if (r2 >= (RING_50M - 1) * (RING_50M - 1)) return C_ROUT;
    if (r2 >= (RING_25M - 1) * (RING_25M - 1) && r2 <= RING_25M * RING_25M) return C_RMID;
    if (r2 >= (RING_10M - 1) * (RING_10M - 1) && r2 <= RING_10M * RING_10M) return C_RIN;
    if (dx == 0 || dy == 0) return C_CROSS;
    int ax = abs(dx), ay = abs(dy);
    if ((ay <= 2 && (ax == 40 || ax == 68)) || (ax <= 2 && (ay == 40 || ay == 68))) return C_CROSS;
    return (ax == ay) ? C_DIAG : C_BG;
}

static inline uint16_t fieldPx(int dx, int dy, float hA, float hx, float hy, float tx, float ty) {
    uint16_t c = bgPx(dx, dy); int r2 = dx * dx + dy * dy;
    if (r2 > (RADAR_R - 2) * (RADAR_R - 2) || r2 == 0) return c;
    float fx = dx, fy = dy, cH = hx * fy - hy * fx;
    if (cH <= 0.0f) {
        if (fx * hx + fy * hy > 0.0f) {
            float d = -cH / sqrtf((float)r2);
            if (d < 0.025f) return C_BEAM;
            if (d < 0.055f) return blend565(c, 0, 195, 165);
        }
        if (tx * fy - ty * fx >= 0.0f) {
            float a = atan2f(fx, -fy); if (a < 0.0f) a += TWO_PI_F;
            float b = cwD(a, hA);
            if (b >= 0.0f && b <= TRAIL_ARC_RAD) {
                float t = 1.0f - b / TRAIL_ARC_RAD, k = t * t;
                return blend565(c, (int)(k * 10), (int)(k * 165), (int)(k * 115));
            }
        }
    }
    return c;
}

static void renderRect(int x0, int y0, int x1, int y1, float hA, float hx, float hy, float tx, float ty) {
    x0 = max(x0, RADAR_CX - RADAR_R); y0 = max(y0, RADAR_CY - RADAR_R);
    x1 = min(x1, RADAR_CX + RADAR_R); y1 = min(y1, RADAR_CY + RADAR_R);
    if (x0 > x1 || y0 > y1) return;
    int w = x1 - x0 + 1, vis[MAX_PLOT], vn = 0;
    for (int i = 0; i < MAX_PLOT; ++i)
        if (g_plot[i].active && g_plot[i].px+10>=x0 && g_plot[i].px-10<=x1 && g_plot[i].py+10>=y0 && g_plot[i].py-10<=y1) vis[vn++] = i;
    int mh = max(1, STRIP_MAX / w);
    for (int by = y0; by <= y1; by += mh) {
        int h = min(mh, y1 - by + 1), k = 0;
        for (int sy = by; sy < by + h; ++sy)
            for (int sx = x0; sx <= x1; ++sx) {
                uint16_t c = fieldPx(sx - RADAR_CX, sy - RADAR_CY, hA, hx, hy, tx, ty);
                for (int i = 0; i < vn; ++i) {
                    const PlotTgt& p = g_plot[vis[i]];
                    int bx = sx - p.px, by2 = sy - p.py, d2 = bx*bx + by2*by2;
                    if (d2 <= 100) {
                        uint16_t tc = clsCol(p.c);
                        if (d2 <= 9) c = (d2 <= 4 && p.pulse > 0.35f) ? blend565(tc, 70, 70, 70) : tc;
                        else if (p.pulse > 0.05f) {
                            int pr = 4 + (int)((1.0f - p.pulse) * 5.0f);
                            if (d2 >= (pr-1)*(pr-1) && d2 <= pr*pr+1)
                                c = blend565(c, (tc>>11)*8, ((tc>>5)&0x3F)*4, (tc&0x1F)*8);
                        }
                        if (vis[i] == g_sel && ((abs(bx)==6 && abs(by2)>=3 && abs(by2)<=6)||(abs(by2)==6 && abs(bx)>=3 && abs(bx)<=6))) c = C_WHITE;
                    }
                }
                g_strip[k++] = c;
            }
        tft.pushImage(x0, by, w, h, g_strip);
    }
}

static void drawLbl(int lx, int ly, const char* t, uint16_t col, float hA, float hx, float hy, float tx, float ty) {
    int tw = min((int)strlen(t) * 6, 70); if (tw <= 0) return;
    for (int ry = 0; ry < 9; ++ry)
        for (int rx = 0; rx < tw; ++rx)
            lSpr.drawPixel(rx, ry, fieldPx((lx+rx)-RADAR_CX, (ly+ry)-RADAR_CY, hA, hx, hy, tx, ty));
    lSpr.setTextColor(col); lSpr.drawString(t, 0, 1); lSpr.pushSprite(lx, ly, 0, 0, tw, 9);
}

static void sectorBox(float a0, float a1, int& x0, int& y0, int& x1, int& y1) {
    a0 = normA(a0); a1 = normA(a1); float sp = cwD(a0, a1);
    float u0, v0, u1, v1; aVec(a0, u0, v0); aVec(a1, u1, v1);
    int p0x = RADAR_CX + (int)(u0*RADAR_R), p0y = RADAR_CY + (int)(v0*RADAR_R);
    int p1x = RADAR_CX + (int)(u1*RADAR_R), p1y = RADAR_CY + (int)(v1*RADAR_R);
    x0 = min(RADAR_CX, min(p0x, p1x)) - 3; y0 = min(RADAR_CY, min(p0y, p1y)) - 3;
    x1 = max(RADAR_CX, max(p0x, p1x)) + 3; y1 = max(RADAR_CY, max(p0y, p1y)) + 3;
    if (cwD(a0, 0.0f) <= sp) y0 = RADAR_CY - RADAR_R;
    if (cwD(a0, PI_F*0.5f) <= sp) x1 = RADAR_CX + RADAR_R;
    if (cwD(a0, PI_F) <= sp) y1 = RADAR_CY + RADAR_R;
    if (cwD(a0, PI_F*1.5f) <= sp) x0 = RADAR_CX - RADAR_R;
}

static inline bool ovl(int ax0,int ay0,int ax1,int ay1,int bx0,int by0,int bx1,int by1) {
    return !(ax1<bx0 || ax0>bx1 || ay1<by0 || ay0>by1);
}

struct RLbl { int x, y; const char* t; };
static const RLbl R_LBL[2] = {{RADAR_CX+19, RADAR_CY-26, "10m"}, {RADAR_CX+38, RADAR_CY-45, "25m"}};

static void drawUI() {
    tft.fillScreen(C_BG);
    g_sb = {-1, -1, false, false, {0}, -127, {0}};
    float hx, hy, tx, ty; aVec(0.0f, hx, hy); aVec(-TRAIL_ARC_RAD, tx, ty);
    renderRect(RADAR_CX-RADAR_R, RADAR_CY-RADAR_R, RADAR_CX+RADAR_R, RADAR_CY+RADAR_R, 0.0f, hx, hy, tx, ty);

    tft.setTextFont(1); tft.setTextSize(1); tft.setTextColor(C_LDIM, C_BG);
    tft.drawString("0", RADAR_CX-3, 27); tft.drawCircle(RADAR_CX+4, 28, 1, C_LDIM);
    tft.drawString("180", RADAR_CX-9, 206); tft.drawCircle(RADAR_CX+11, 207, 1, C_LDIM);
    tft.drawString("270", 1, RADAR_CY-3); tft.drawCircle(20, RADAR_CY-2, 1, C_LDIM);
    tft.drawString("90", RADAR_CX+RADAR_R+3, RADAR_CY-3); tft.drawCircle(RADAR_CX+RADAR_R+16, RADAR_CY-2, 1, C_LDIM);
    tft.drawString("50m", RADAR_CX+58, RADAR_CY-68);
    for (int i = 0; i < 2; ++i) drawLbl(R_LBL[i].x, R_LBL[i].y, R_LBL[i].t, C_LDIM, 0.0f, hx, hy, tx, ty);

    tft.drawRect(SB_X, SB_Y, SB_W, SB_H, C_FRAME);
    tft.setTextColor(C_CYAN, C_BG); tft.drawString("ESP32 RADAR v1.0", SB_IX+2, 11);
    tft.drawFastHLine(SB_IX, 23, SB_IW, C_DIV);
    tft.setTextColor(C_GREEN, C_BG); tft.drawString("[ SCANNING ]", SB_IX+14, 29);
    tft.drawFastHLine(SB_IX, 56, SB_IW, C_DIV);
    tft.setTextColor(C_CYAN, C_BG); tft.drawString("LEGEND", SB_IX+2, 62);
    struct Lg { int y; uint16_t c; const char* t; } lg[4] = {{75,C_WIFI,"WiFi"},{89,C_BLE,"BLE"},{103,C_TAG,"AirTag"},{117,C_IOT,"IoT"}};
    for (int i = 0; i < 4; ++i) { tft.fillRect(SB_IX+3, lg[i].y+1, 7, 7, lg[i].c); tft.setTextColor(lg[i].c, C_BG); tft.drawString(lg[i].t, SB_IX+15, lg[i].y+1); }
    tft.drawFastHLine(SB_IX, 132, SB_IW, C_DIV);
    tft.setTextColor(C_CYAN, C_BG);
    tft.drawString("SELECTED TARGET", SB_IX+2, 138);
    tft.drawString("NAME:", SB_IX+2, 152); tft.drawString("MAC:", SB_IX+2, 165);
    tft.drawString("RSSI:", SB_IX+2, 189); tft.drawString("FREQ:", SB_IX+2, 221);
    tft.setTextColor(C_WHITE, C_BG); tft.drawString("2.4 GHz", SB_IX+35, 221);
}

static void updateSB(int fps, int tot, bool blk) {
    tft.setTextFont(1); tft.setTextSize(1);
    if (blk != g_sb.blk) { g_sb.blk = blk; tft.fillCircle(SB_IX+6, 32, 2, blk ? C_GREEN : C_BG); }
    if (fps != g_sb.fps) { g_sb.fps = fps; char b[10]; snprintf(b,10,"FPS:%2d",fps); tft.setTextColor(C_WHITE,C_BG); tft.drawString(b,SB_IX+2,43); }
    if (tot != g_sb.tot) { g_sb.tot = tot; char b[12]; snprintf(b,12,"TOTAL:%2d",tot); tft.setTextColor(C_WHITE,C_BG); tft.drawString(b,SB_IX+50,43); }
    bool has = (g_sel >= 0 && g_sel < MAX_PLOT && g_plot[g_sel].active);
    if (!has) {
        if (g_sb.has) { g_sb.has = false; tft.fillRect(SB_IX+34,151,66,10,C_BG); tft.fillRect(SB_IX+2,175,96,10,C_BG); tft.fillRect(SB_IX+34,188,66,10,C_BG); tft.fillRect(SB_IX+2,203,96,12,C_BG); }
        return;
    }
    const PlotTgt& t = g_plot[g_sel];
    if (!g_sb.has || memcmp(g_sb.mac, t.mac, 6) || strncmp(g_sb.nm, t.name, 15)) {
        g_sb.has = true; memcpy(g_sb.mac, t.mac, 6); strncpy(g_sb.nm, t.name, 15); g_sb.nm[15] = '\0'; g_sb.rssi = -127;
        char nm[12]; strncpy(nm, t.name, 11); nm[11] = '\0';
        tft.fillRect(SB_IX+34,151,66,10,C_BG); tft.setTextColor(C_WHITE,C_BG); tft.drawString(nm,SB_IX+34,152);
        char mb[18]; snprintf(mb,18,"%02X%02X:%02X%02X:%02X%02X",t.mac[0],t.mac[1],t.mac[2],t.mac[3],t.mac[4],t.mac[5]);
        tft.fillRect(SB_IX+2,175,96,10,C_BG); tft.drawString(mb,SB_IX+6,176);
    }
    if (t.rssi != g_sb.rssi) {
        g_sb.rssi = t.rssi; char rb[12]; snprintf(rb,12,"%d dBm",t.rssi);
        tft.fillRect(SB_IX+34,188,66,10,C_BG); tft.setTextColor(C_WHITE,C_BG); tft.drawString(rb,SB_IX+34,189);
        int bars = constrain((t.rssi + 95) * 8 / 60, 1, 8);
        for (int b = 0; b < 8; ++b) {
            int bx = SB_IX + 4 + b * 11;
            if (b < bars) tft.fillRect(bx, 203, 9, 11, C_CYAN);
            else { tft.fillRect(bx, 203, 9, 11, C_BG); tft.drawRect(bx, 203, 9, 11, C_RMID); }
        }
    }
}

static uint32_t g_lastTouch = 0;
static void doTouch() {
    if (!ts.touched() || millis() - g_lastTouch < 240) return;
    g_lastTouch = millis();
    TS_Point p = ts.getPoint();
    int sx = constrain(map(p.x, TS_MINX, TS_MAXX, 0, SCREEN_W-1), 0, SCREEN_W-1);
    int sy = constrain(map(p.y, TS_MINY, TS_MAXY, 0, SCREEN_H-1), 0, SCREEN_H-1);
    if (sx >= SB_X) {
        if (sy < 24) { g_inv = !g_inv; prefs.putBool("inv", g_inv); tft.invertDisplay(g_inv); return; }
        if (sy < 44) { g_rot = (g_rot == 0) ? 2 : 0; prefs.putUChar("rot", g_rot); applyDisp(); ts.setRotation(g_rot==0?1:3); drawUI(); return; }
        int st = g_sel >= 0 ? g_sel : 0;
        for (int s = 1; s <= MAX_PLOT; ++s) { int i = (st+s)%MAX_PLOT; if (g_plot[i].active) { g_sel = i; memcpy(g_selMac, g_plot[i].mac, 6); break; } }
    } else {
        int best = -1, bd = 28 * 28;
        for (int i = 0; i < MAX_PLOT; ++i) {
            if (!g_plot[i].active) continue;
            int dx = sx - g_plot[i].px, dy = sy - g_plot[i].py, d2 = dx*dx + dy*dy;
            if (d2 < bd) { bd = d2; best = i; }
        }
        if (best >= 0) { g_sel = best; memcpy(g_selMac, g_plot[best].mac, 6); }
    }
}

static float g_ang = 0.0f;
static uint32_t g_lastUs = 0, g_fpsMs = 0;
static int g_frames = 0, g_fps = 60;

void setup() {
    Serial.begin(115200);
    prefs.begin("cydradar", false); g_inv = prefs.getBool("inv", true); g_rot = prefs.getUChar("rot", 0);
    ledcSetup(TFT_BL_CH, 5000, 8); ledcAttachPin(TFT_BL_PIN, TFT_BL_CH); ledcWrite(TFT_BL_CH, TFT_BL_BRIGHT);
    ledcSetup(LED_R_CH, 5000, 8); ledcSetup(LED_G_CH, 5000, 8); ledcSetup(LED_B_CH, 5000, 8);
    ledcAttachPin(LED_R_PIN, LED_R_CH); ledcAttachPin(LED_G_PIN, LED_G_CH); ledcAttachPin(LED_B_PIN, LED_B_CH);
    ledcWrite(LED_R_CH, 255); ledcWrite(LED_G_CH, 255); ledcWrite(LED_B_CH, 255);
    tft.init(); applyDisp();
    lSpr.setColorDepth(16); lSpr.createSprite(72, 10); lSpr.setTextFont(1); lSpr.setTextSize(1);
    touchSPI.begin(TOUCH_CLK, TOUCH_MISO, TOUCH_MOSI, TOUCH_CS); ts.begin(touchSPI); ts.setRotation(g_rot==0?1:3);
    drawUI();
    xTaskCreatePinnedToCore(radioTask, "Radio", 4096, nullptr, 1, nullptr, 0);
    g_lastUs = micros(); g_fpsMs = millis();
}

void loop() {
    uint32_t startUs = micros();
    float dt = constrain((startUs - g_lastUs) * 1e-6f, 0.001f, 0.05f);
    g_lastUs = startUs;

    if (g_alert) { portENTER_CRITICAL(&g_mux); uint8_t t = g_alert; g_alert = 0; portEXIT_CRITICAL(&g_mux); if (t==1) { g_ledM=1; g_ledT=2.4f; } else if (!g_ledM) { g_ledM=2; g_ledT=1.4f; } }
    if (g_ledT > 0) { g_ledT = max(0.0f, g_ledT - dt); uint8_t d = (uint8_t)(255 - (0.5f - 0.5f*cosf(g_ledT*8))*180); ledcWrite(LED_R_CH, g_ledM==1?d:255); ledcWrite(LED_G_CH, g_ledM==2?d:255); ledcWrite(LED_B_CH, g_ledM==2?d:255); }
    else if (g_ledM) { g_ledM = 0; ledcWrite(LED_R_CH,255); ledcWrite(LED_G_CH,255); ledcWrite(LED_B_CH,255); }

    doTouch();

    DevEnt snap[MAX_DEVICES];
    portENTER_CRITICAL(&g_mux); memcpy(snap, g_devs, sizeof(snap)); portEXIT_CRITICAL(&g_mux);

    int cand[MAX_DEVICES], cn = 0;
    for (int i = 0; i < MAX_DEVICES; ++i) if (snap[i].active) cand[cn++] = i;
    g_total = cn;
    for (int i = 0; i < cn; ++i) for (int j = i + 1; j < cn; ++j) {
        bool ti = (snap[cand[i]].c == D_TAG), tj = (snap[cand[j]].c == D_TAG);
        if ((tj && !ti) || (ti == tj && snap[cand[j]].rssiS > snap[cand[i]].rssiS)) { int tmp = cand[i]; cand[i] = cand[j]; cand[j] = tmp; }
    }
    int src[MAX_PLOT], pn = 0; uint8_t pc[4] = {0,0,0,0};
    for (int i = 0; i < cn && pn < MAX_PLOT; ++i) if (pc[snap[cand[i]].c] < 5 || cn <= MAX_PLOT) { src[pn++] = cand[i]; pc[snap[cand[i]].c]++; }

    float prevA = g_ang; g_ang = normA(g_ang + SWEEP_SPEED_RAD * dt);
    float hx, hy, tx, ty; aVec(g_ang, hx, hy); aVec(g_ang - TRAIL_ARC_RAD, tx, ty);
    int bx0, by0, bx1, by1; sectorBox(prevA - TRAIL_ARC_RAD, g_ang, bx0, by0, bx1, by1);

    bool selChg = (g_sel != g_prevSel); g_prevSel = g_sel;
    int selF = -1, firstA = -1;
    for (int i = 0; i < MAX_PLOT; ++i) {
        PlotTgt& p = g_plot[i]; p.wasAct = p.active;
        p.ppx = p.px; p.ppy = p.py; p.plx = p.lx; p.ply = p.ly; p.plw = p.lw; p.plh = p.lh;
        if (i >= pn) { p.active = false; p.pulse = 0; continue; }
        const DevEnt& d = snap[src[i]];
        p.active = true; if (firstA < 0) firstA = i;
        memcpy(p.mac, d.mac, 6); p.rssi = (int8_t)lroundf(d.rssiS); p.c = d.c; p.bear = d.bear;
        strncpy(p.label, d.label, 11); p.label[11] = '\0'; strncpy(p.name, d.name, 15); p.name[15] = '\0';
        float rad = rssiToPx(d.rssiS), ux, uy; aVec(d.bear, ux, uy);
        int16_t cx = RADAR_CX + (int16_t)lroundf(ux * rad), cy = RADAR_CY + (int16_t)lroundf(uy * rad);
        for (int j = 0; j < i; ++j) if (g_plot[j].active) {
            int dx = cx - g_plot[j].px, dy = cy - g_plot[j].py;
            if (dx*dx + dy*dy < 256) { float ra = (rad+16<=RADAR_R-9)?rad+16:max(12.0f,rad-16); cx = RADAR_CX+(int16_t)lroundf(ux*ra); cy = RADAR_CY+(int16_t)lroundf(uy*ra); }
        }
        p.px = cx; p.py = cy;
        int tw = (int)strlen(p.label) * 6;
        int lx = p.px + 6; if (lx + tw > RADAR_CX + RADAR_R - 6) lx = p.px - tw - 6; if (lx < RADAR_CX - RADAR_R + 6) lx = RADAR_CX - RADAR_R + 6;
        p.lx = lx; p.ly = constrain(p.py - 4, RADAR_CY - RADAR_R + 10, RADAR_CY + RADAR_R - 14); p.lw = tw; p.lh = 9;
        if (cwD(prevA, p.bear) <= cwD(prevA, g_ang) + 0.04f) p.pulse = 1.0f; else p.pulse = max(0.0f, p.pulse - dt * 1.15f);
        if (g_sel >= 0 && !memcmp(p.mac, g_selMac, 6)) selF = i;
    }
    if (selF >= 0) g_sel = selF;
    else if (firstA >= 0) {
        int pick = firstA; for (int i = 0; i < MAX_PLOT; ++i) if (g_plot[i].active && g_plot[i].c == D_TAG) { pick = i; break; }
        g_sel = pick; memcpy(g_selMac, g_plot[pick].mac, 6); selChg = true;
    } else g_sel = -1;

    renderRect(bx0, by0, bx1, by1, g_ang, hx, hy, tx, ty);
    for (int i = 0; i < MAX_PLOT; ++i) {
        const PlotTgt& p = g_plot[i];
        bool mov = p.active && p.wasAct && (abs(p.px - p.ppx) >= 2 || abs(p.py - p.ppy) >= 2);
        if ((!p.active && p.wasAct) || mov) {
            renderRect(p.ppx-10, p.ppy-10, p.ppx+10, p.ppy+10, g_ang, hx, hy, tx, ty);
            renderRect(p.plx-2, p.ply-1, p.plx+p.plw+2, p.ply+p.plh, g_ang, hx, hy, tx, ty);
        }
        if (p.active && (p.pulse > 0 || mov || !p.wasAct || (selChg && (i==g_sel || i==g_prevSel))))
            renderRect(p.px-10, p.py-10, p.px+10, p.py+10, g_ang, hx, hy, tx, ty);
    }
    for (int i = 0; i < 2; ++i)
        if (ovl(R_LBL[i].x, R_LBL[i].y, R_LBL[i].x+20, R_LBL[i].y+9, bx0, by0, bx1, by1))
            drawLbl(R_LBL[i].x, R_LBL[i].y, R_LBL[i].t, C_LDIM, g_ang, hx, hy, tx, ty);
    for (int i = 0; i < MAX_PLOT; ++i) {
        const PlotTgt& p = g_plot[i]; if (!p.active) continue;
        if (!p.wasAct || abs(p.px-p.ppx)>=2 || abs(p.py-p.ppy)>=2 || selChg || ovl(p.lx,p.ly,p.lx+p.lw,p.ly+p.lh,bx0,by0,bx1,by1))
            drawLbl(p.lx, p.ly, p.label, clsCol(p.c), g_ang, hx, hy, tx, ty);
    }

    g_frames++; uint32_t nowMs = millis();
    if (nowMs - g_fpsMs >= 500) { g_fps = (int)lroundf((g_frames * 1000.0f) / (float)(nowMs - g_fpsMs)); g_frames = 0; g_fpsMs = nowMs; }
    updateSB(g_fps, g_total, ((nowMs / 450) & 1) == 0);

    int32_t rem = (int32_t)TARGET_FRAME_US - (int32_t)(micros() - startUs);
    if (rem > 2000) vTaskDelay(pdMS_TO_TICKS((rem - 1000) / 1000));
    while ((int32_t)(micros() - startUs) < (int32_t)TARGET_FRAME_US) {}
}
