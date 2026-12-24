/*
Claude   10/26
  Waage - ESP32-C3 + HX711 -> MQTT, komplett per Web-UI konfigurierbar
  Scale - ESP32-C3 + HX711 -> MQTT, fully configurable via web UI

  Board:      ESP32C3 Dev Module, USB CDC On Boot: Enabled, CPU 80 MHz
  Partition:  "Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)" - Schema MIT OTA / scheme WITH OTA
  Bibliothek: PubSubClient (HX711 wird ohne Bibliothek direkt angesprochen)

  Verdrahtung / wiring (Standard, im Web-UI aenderbar):
    HX711 DT  -> GPIO3      HX711 SCK -> GPIO4
    HX711 VCC -> 3V3        HX711 GND -> GND

  Lizenz / License: GNU General Public License v3.0 (siehe / see LICENSE), https://github.com/holgiw/ESP32-Scale
  SPDX-License-Identifier: GPL-3.0-only
  Drittsoftware / third-party software (THIRD_PARTY_LICENSES.md):
    arduino-esp32 (LGPL-2.1-or-later), ESP-IDF (Apache-2.0), PubSubClient (MIT, (c) Nicholas O'Leary)
	
Based on: https://github.com/holgiw/ESP32-Scale (GPL-3.0-only)
  Copyright (C) 2026 Alexey Gurin
  Modified 2026-12: added English/Russian web UI, disabled German UI,
                    AP SSID prefix "Scale-".
  SPDX-License-Identifier: GPL-3.0-only
*/

#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <PubSubClient.h>
#include <esp_task_wdt.h>
#include <time.h>
#include "wiring_svg.h"

#define FW_VERSION   "1.0"

// Kennung im Binary: checkDevices.ps1 liest daraus die Build-Zeit der .bin (Soll-Stand)
// Marker in the binary: checkDevices.ps1 reads the build time of the .bin from it (target state)

#define FIRMWARE_MARKER "WAAGE_FW_BUILD=" __DATE__ " " __TIME__
#define MAX_WLAN     5
#define MAX_RING     40
#define OTA_TIMEOUT_MS 180000
#define LOG_MAX      6000

// ------------------------------------------------------------------ Topics
// Gesendete Topics (Index = Position in PUB[]) / published topics (index = position in PUB[])
enum { P_WEIGHT, P_RAW, P_STABLE, P_STATE, P_RSSI, P_UPTIME, P_IP, P_VERSION, P_STATUS, P_HX, NPUB };
// Empfangene Topics / subscribed topics
enum { C_TARE, C_CAL, C_RESTART, NSUB };

struct TopicDef { const char* key; const char* suffix; bool defEn; };
const TopicDef PUB[NPUB] = {
    {"weight",  "weight",  true},
    {"raw",     "raw",     false},
    {"stable",  "stable",  false},
    {"state",   "state",   true},
    {"rssi",    "rssi",    true},
    {"uptime",  "uptime",  false},
    {"ip",      "ip",      true},
    {"version", "version", false},
    {"status",  "status",  true},
    {"hx711",   "hx711",   true}
};
const TopicDef SUB[NSUB] = {
    {"tare",    "cmd/tare",      true},
    {"cal",     "cmd/calibrate", true},
    {"restart", "cmd/restart",   false}
};

enum Lang : uint8_t { LANG_EN = 0, LANG_RU = 1 };

// ------------------------------------------------------------------ Konfiguration
struct Config {
    String host;
    String wSsid[MAX_WLAN], wPass[MAX_WLAN];
    String mqHost; uint16_t mqPort; String mqUser, mqPass, mqId;
    bool retain; uint16_t pubInt; float thr; uint16_t infoInt;
    bool pEn[NPUB]; String pTopic[NPUB];
    bool cEn[NSUB]; String cTopic[NSUB];
    int dout, sck, gain, navg;
    String unit; int dec;
    double scale, offset;
    float band, minw, maxw;
    String ntp1, ntp2, tz;
    uint8_t lang;
} cfg;

inline const char* T(const char* en, const char* ru) {
    return (cfg.lang == LANG_RU) ? ru : en;
}

const char* pubLabel(int i) {
    switch (i) {
        case P_WEIGHT:  return T("Weight", "Вес");
        case P_RAW:     return T("Raw value (counts)", "Сырое значение (отсчёты)");
        case P_STABLE:  return T("Stable (true/false)", "Стабильно (true/false)");
        case P_STATE:   return T("Overall status (JSON)", "Общий статус (JSON)");
        case P_RSSI:    return T("WiFi signal (dBm)", "Сигнал WiFi (дБм)");
        case P_UPTIME:  return T("Uptime (s)", "Время работы (с)");
        case P_IP:      return T("IP address", "IP-адрес");
        case P_VERSION: return T("Firmware version", "Версия прошивки");
        case P_STATUS:  return T("Online/Offline (LWT)", "Онлайн/Оффлайн (LWT)");
        case P_HX:      return T("HX711 status (ok/error)", "Статус HX711 (ok/error)");
    }
    return "";
}
const char* subLabel(int i) {
    switch (i) {
        case C_TARE:    return T("Run tare", "Выполнить тару");
        case C_CAL:     return T("Calibrate (payload = weight)", "Калибровать (payload = вес)");
        case C_RESTART: return T("Restart", "Перезапуск");
    }
    return "";
}

String pLast[NPUB], cLast[NSUB];

Preferences prefs;
WebServer server(80);
WiFiClient wifiClient;
PubSubClient mq(wifiClient);

// ------------------------------------------------------------------ Zustand
bool otaInProgress = false;
unsigned long otaStartMillis = 0;
unsigned long restartAt = 0;

String logBuf;
String pg;

bool apMode = false;
bool wasConn = false;
bool mdnsOn = false;
unsigned long wifiLastKick = 0;
int kickIdx = 0;
bool ntpDirty = true;

bool mqEver = false;
String lastHxPub = "";
unsigned long mqLastTry = 0;
uint8_t mqFails = 0;

// HX711
portMUX_TYPE hxMux = portMUX_INITIALIZER_UNLOCKED;
long ring[MAX_RING];
int ringCnt = 0, ringPos = 0;
double avgRaw = 0;
long winMin = 0, winMax = 0, lastRaw = 0;
uint32_t hxReads = 0, hxErrors = 0, hxLastOk = 0;
bool hxReleased = false;
uint32_t hxStuck = 0;
uint32_t hxChipReads = 0, hxSatReads = 0, hxChipLastMs = 0;
bool hxConfirmed = false;
int freshCnt = 0;
bool tarePending = false, calPending = false;
double calWeight = 0;
String actionMsg = "";

// Veroeffentlichung / publishing
unsigned long lastPub = 0, lastInfo = 0;
double lastPubW = 0;

// ------------------------------------------------------------------ Hilfsfunktionen
bool timeValid() { return time(nullptr) > 1700000000; }

void logLine(const String& msg) {
    char ts[40];
    if (timeValid()) {
        struct tm t; time_t n = time(nullptr); localtime_r(&n, &t);
        size_t l = strftime(ts, sizeof(ts), "[%Y-%m-%d %H:%M:%S", &t);
        snprintf(ts + l, sizeof(ts) - l, ".%03lu] ", millis() % 1000);
    } else {
        snprintf(ts, sizeof(ts), "[%lu ms] ", millis());
    }
    String line = String(ts) + msg + "\n";
    Serial.print(line);
    logBuf += line;
    if (logBuf.length() > LOG_MAX) {
        int cut = logBuf.indexOf('\n', LOG_MAX / 4);
        logBuf.remove(0, cut < 0 ? LOG_MAX / 4 : cut + 1);
    }
}

String esc(const String& s) {
    String o; o.reserve(s.length() + 8);
    for (size_t i = 0; i < s.length(); i++) {
        char c = s[i];
        switch (c) {
        case '&': o += "&amp;"; break;
        case '<': o += "&lt;"; break;
        case '>': o += "&gt;"; break;
        case '"': o += "&quot;"; break;
        case '\'': o += "&#39;"; break;
        default: o += c;
        }
    }
    return o;
}

String jesc(const String& s) {
    String o;
    for (size_t i = 0; i < s.length(); i++) {
        char c = s[i];
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((unsigned char)c >= 32) o += c;
    }
    return o;
}

String fmtNum(double v, int dec) {
    char b[32];
    snprintf(b, sizeof(b), "%.*f", dec, v);
    return String(b);
}

double parseNum(const String& s, double def) {
    String t = s; t.trim(); t.replace(',', '.');
    if (t.length() == 0) return def;
    return t.toDouble();
}

String macSuffix() {
    uint8_t m[6]; WiFi.macAddress(m);
    char b[8]; snprintf(b, sizeof(b), "%02x%02x%02x", m[3], m[4], m[5]);
    return String(b);
}

String cleanHost(String h) {
    h.trim(); h.toLowerCase();
    String o;
    for (size_t i = 0; i < h.length() && o.length() < 31; i++) {
        char c = h[i];
        if ((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '-') o += c;
    }
    return o.length() ? o : String("waage-") + macSuffix();
}

String defTopic(const char* suffix) { return "home/" + cfg.host + "/" + suffix; }

bool validPin(int p) { return (p >= 0 && p <= 10) || (p >= 18 && p <= 21); }

// ------------------------------------------------------------------ Preferences
void fixTopics() {
    for (int i = 0; i < NPUB; i++) { cfg.pTopic[i].trim(); if (!cfg.pTopic[i].length()) cfg.pTopic[i] = defTopic(PUB[i].suffix); }
    for (int i = 0; i < NSUB; i++) { cfg.cTopic[i].trim(); if (!cfg.cTopic[i].length()) cfg.cTopic[i] = defTopic(SUB[i].suffix); }
}

void loadConfig() {
    prefs.begin("waage", true);
    cfg.host = cleanHost(prefs.getString("host", ""));
    for (int i = 0; i < MAX_WLAN; i++) {
        cfg.wSsid[i] = prefs.getString(("ws" + String(i)).c_str(), "");
        cfg.wPass[i] = prefs.getString(("wp" + String(i)).c_str(), "");
    }
    cfg.mqHost = prefs.getString("mqhost", "");
    cfg.mqPort = prefs.getUShort("mqport", 1883);
    cfg.mqUser = prefs.getString("mquser", "");
    cfg.mqPass = prefs.getString("mqpass", "");
    cfg.mqId = prefs.getString("mqid", "");
    cfg.retain = prefs.getBool("retain", false);
    cfg.pubInt = prefs.getUShort("pubint", 10);
    cfg.thr = prefs.getFloat("thr", 0);
    cfg.infoInt = prefs.getUShort("infoint", 300);
    for (int i = 0; i < NPUB; i++) {
        cfg.pEn[i] = prefs.getBool(("pe" + String(i)).c_str(), PUB[i].defEn);
        cfg.pTopic[i] = prefs.getString(("pt" + String(i)).c_str(), "");
    }
    for (int i = 0; i < NSUB; i++) {
        cfg.cEn[i] = prefs.getBool(("ce" + String(i)).c_str(), SUB[i].defEn);
        cfg.cTopic[i] = prefs.getString(("ct" + String(i)).c_str(), "");
    }
    cfg.dout = prefs.getInt("dout", 3);
    cfg.sck = prefs.getInt("sck", 4);
    cfg.gain = prefs.getInt("gain", 128);
    cfg.navg = prefs.getInt("navg", 10);
    cfg.unit = prefs.getString("unit", "kg");
    cfg.dec = prefs.getInt("dec", 1);
    cfg.scale = prefs.getDouble("scale", 1.0);
    cfg.offset = prefs.getDouble("offset", 0.0);
    cfg.band = prefs.getFloat("band", 0.5f);
    cfg.minw = prefs.getFloat("minw", 0);
    cfg.maxw = prefs.getFloat("maxw", 0);
    cfg.ntp1 = prefs.getString("ntp1", "pool.ntp.org");
    cfg.ntp2 = prefs.getString("ntp2", "time.google.com");
    cfg.tz = prefs.getString("tz", "CET-1CEST,M3.5.0,M10.5.0/3");
    cfg.lang = prefs.getUChar("lang", LANG_EN);
    prefs.end();
    if (!validPin(cfg.dout) || !validPin(cfg.sck) || cfg.dout == cfg.sck) { cfg.dout = 3; cfg.sck = 4; }
    if (cfg.gain != 32 && cfg.gain != 64) cfg.gain = 128;
    cfg.navg = constrain(cfg.navg, 1, MAX_RING);
    cfg.dec = constrain(cfg.dec, 0, 4);
    if (cfg.scale == 0) cfg.scale = 1.0;
    fixTopics();
}

void saveConfig() {
    fixTopics();
    prefs.begin("waage", false);
    prefs.putString("host", cfg.host);
    for (int i = 0; i < MAX_WLAN; i++) {
        prefs.putString(("ws" + String(i)).c_str(), cfg.wSsid[i]);
        prefs.putString(("wp" + String(i)).c_str(), cfg.wPass[i]);
    }
    prefs.putString("mqhost", cfg.mqHost);
    prefs.putUShort("mqport", cfg.mqPort);
    prefs.putString("mquser", cfg.mqUser);
    prefs.putString("mqpass", cfg.mqPass);
    prefs.putString("mqid", cfg.mqId);
    prefs.putBool("retain", cfg.retain);
    prefs.putUShort("pubint", cfg.pubInt);
    prefs.putFloat("thr", cfg.thr);
    prefs.putUShort("infoint", cfg.infoInt);
    for (int i = 0; i < NPUB; i++) {
        prefs.putBool(("pe" + String(i)).c_str(), cfg.pEn[i]);
        prefs.putString(("pt" + String(i)).c_str(), cfg.pTopic[i]);
    }
    for (int i = 0; i < NSUB; i++) {
        prefs.putBool(("ce" + String(i)).c_str(), cfg.cEn[i]);
        prefs.putString(("ct" + String(i)).c_str(), cfg.cTopic[i]);
    }
    prefs.putInt("dout", cfg.dout);
    prefs.putInt("sck", cfg.sck);
    prefs.putInt("gain", cfg.gain);
    prefs.putInt("navg", cfg.navg);
    prefs.putString("unit", cfg.unit);
    prefs.putInt("dec", cfg.dec);
    prefs.putDouble("scale", cfg.scale);
    prefs.putDouble("offset", cfg.offset);
    prefs.putFloat("band", cfg.band);
    prefs.putFloat("minw", cfg.minw);
    prefs.putFloat("maxw", cfg.maxw);
    prefs.putString("ntp1", cfg.ntp1);
    prefs.putString("ntp2", cfg.ntp2);
    prefs.putString("tz", cfg.tz);
    prefs.putUChar("lang", cfg.lang);
    prefs.end();
}

void saveCal() {
    prefs.begin("waage", false);
    prefs.putDouble("scale", cfg.scale);
    prefs.putDouble("offset", cfg.offset);
    prefs.end();
}

// ------------------------------------------------------------------ HX711
void hxBegin() {
    pinMode(cfg.sck, OUTPUT);
    digitalWrite(cfg.sck, LOW);
    pinMode(cfg.dout, INPUT_PULLUP);
    ringCnt = 0; ringPos = 0; freshCnt = 0;
    logLine("[HX711] Init DOUT=GPIO" + String(cfg.dout) + " SCK=GPIO" + String(cfg.sck) + " gain=" + String(cfg.gain));
}

long hxReadRaw() {
    uint32_t v = 0;
    int extra = (cfg.gain == 128) ? 1 : (cfg.gain == 64) ? 3 : 2;
    portENTER_CRITICAL(&hxMux);
    for (int i = 0; i < 24; i++) {
        digitalWrite(cfg.sck, HIGH);
        delayMicroseconds(1);
        v = (v << 1) | (uint32_t)digitalRead(cfg.dout);
        digitalWrite(cfg.sck, LOW);
        delayMicroseconds(1);
    }
    for (int i = 0; i < extra; i++) {
        digitalWrite(cfg.sck, HIGH);
        delayMicroseconds(1);
        digitalWrite(cfg.sck, LOW);
        delayMicroseconds(1);
    }
    portEXIT_CRITICAL(&hxMux);

    // Nach dem 25. Takt gibt ein echter HX711 DOUT frei (HIGH); bleibt der Pin LOW, ist dort kein HX711
    // After the 25th clock a real HX711 releases DOUT (HIGH); if the pin stays LOW there is no HX711

    delayMicroseconds(3);
    hxReleased = (digitalRead(cfg.dout) == HIGH);
    if (v & 0x800000) v |= 0xFF000000;
    return (long)(int32_t)v;
}

double curWeight() {
    double s = (cfg.scale == 0) ? 1.0 : cfg.scale;
    return (avgRaw - cfg.offset) / s;
}

bool isStable() {
    int n = min(cfg.navg, ringCnt);
    if (n < cfg.navg) return false;
    if (cfg.band <= 0) return true;
    double s = fabs(cfg.scale == 0 ? 1.0 : cfg.scale);
    return ((winMax - winMin) / s) <= cfg.band;
}

unsigned long pendingSince = 0;

void doTare() { tarePending = true; calPending = false; freshCnt = 0; pendingSince = millis(); actionMsg = T("Taring ...", "Тарирование ..."); logLine("[HX711] Tare requested"); }
void doCal(double w) {
    if (!(w > 0)) { actionMsg = String("FAIL|") + T("Weight must be greater than 0", "Вес должен быть больше 0"); logLine("[HX711] Calibration rejected, weight=" + fmtNum(w, 3)); return; }
    calPending = true; tarePending = false; calWeight = w; freshCnt = 0; pendingSince = millis();
    actionMsg = T("Calibrating ...", "Калибровка ..."); logLine("[HX711] Calibration requested, weight=" + fmtNum(w, 3));
}

// Tara/Kalibrierung ohne gueltige Messwerte nach 15 s abbrechen, sonst wuerde sie spaeter unbemerkt ausgefuehrt
// Cancel tare/calibration after 15 s without valid readings, otherwise it would run unnoticed later

void hxPendingTimeout() {
    if ((tarePending || calPending) && millis() - pendingSince > 15000) {
        logLine(String("[HX711] ") + (tarePending ? "Tare" : "Calibration") + " cancelled: no valid readings");
        actionMsg = String("FAIL|") + (tarePending ? T("Tare", "Тарирование") : T("Calibration", "Калибровка")) + T(" cancelled: no valid readings from HX711", " отменено: нет валидных данных от HX711");
        tarePending = false; calPending = false;
    }
}

void hxLoop() {
    // DOUT = LOW heisst: Messwert bereit (bleibt LOW, bis er ausgelesen wird)
    // DOUT = LOW means: conversion ready (stays LOW until it is read out)

    if (digitalRead(cfg.dout) != LOW) return;
    long v = hxReadRaw();
    lastRaw = v;
    if (!hxReleased) { hxStuck++; hxErrors++; return; }

    // Der Chip hat geantwortet (DOUT wurde frei); gesaettigte Werte = Waegezelle fehlt oder ueberlastet
    // The chip answered (DOUT was released); saturated values = load cell missing or overloaded

    hxChipReads++;
    hxChipLastMs = millis();
    if (v >= 0x7FFFFF || v <= -0x800000) { hxSatReads++; hxErrors++; return; }
    if (v == 0 || v == -1) { hxErrors++; return; }
    hxReads++;
    hxLastOk = millis();
    if (!hxConfirmed && hxReads >= 5) { hxConfirmed = true; logLine("[HX711] Sensor responding"); }
    ring[ringPos] = v;
    ringPos = (ringPos + 1) % MAX_RING;
    if (ringCnt < MAX_RING) ringCnt++;
    freshCnt++;
    int n = min(cfg.navg, ringCnt);
    double sum = 0; long mn = v, mx = v;
    for (int k = 0; k < n; k++) {
        long x = ring[(ringPos - 1 - k + 2 * MAX_RING) % MAX_RING];
        sum += x;
        if (x < mn) mn = x;
        if (x > mx) mx = x;
    }
    avgRaw = sum / n; winMin = mn; winMax = mx;

    if ((tarePending || calPending) && freshCnt >= cfg.navg) {
        if (tarePending) {
            cfg.offset = avgRaw; saveCal();
            actionMsg = String("OK|") + T("Tare set (offset ", "Тара установлена (смещение ") + fmtNum(cfg.offset, 0) + ")";
            logLine("[HX711] Tare done, offset=" + fmtNum(cfg.offset, 0));
        } else {
            double d = avgRaw - cfg.offset;
            if (fabs(d) < 100 || calWeight == 0) {
                actionMsg = String("FAIL|") + T("No load detected or weight 0 - tare first, then place weight", "Нагрузка не обнаружена или вес 0 — сначала выполните тару, затем положите груз");
                logLine("[HX711] Calibration failed, delta=" + fmtNum(d, 0));
            } else {
                cfg.scale = d / calWeight; saveCal();
                actionMsg = String("OK|") + T("Calibrated (factor ", "Откалибровано (коэфф. ") + fmtNum(cfg.scale, 4) + " counts/" + cfg.unit + ")";
                logLine("[HX711] Calibration done, scale=" + fmtNum(cfg.scale, 4));
            }
        }
        tarePending = false; calPending = false;
    }
}

// ------------------------------------------------------------------ Statusermittlung
String hxState() {
    if (hxLastOk && millis() - hxLastOk < 3000) return "ok";
    if (!hxLastOk && millis() < 8000) return "syncing";
    return "bad";
}

// "ok" = gueltiger Messwert, "nocell" = HX711 antwortet, Wert aber ungueltig (z. B. Waegezelle fehlt), "nochip" = HX711 antwortet nicht
// "ok" = valid reading, "nocell" = HX711 answers but the value is invalid (e.g. load cell missing), "nochip" = HX711 does not answer
String hxDetail() {
    if (hxState() == "ok") return "ok";
    if (hxChipLastMs && millis() - hxChipLastMs < 3000) return "nocell";
    return "nochip";
}
String hxHintText() {
    if (hxDetail() == "nocell") return T("HX711 responds but no valid reading - please check the load cells at E+, E-, A+, A-.", "HX711 отвечает, но не выдаёт валидное значение — проверьте тензодатчики на E+, E-, A+, A-.");
    return String(T("HX711 not responding - please check DT (GPIO", "HX711 не отвечает — проверьте DT (GPIO")) + String(cfg.dout) + "), SCK (GPIO" + String(cfg.sck) + "), VCC, GND.";
}
String hxTitleText(const char* label, const String& st) {
    if (st != "bad") return dotText(label, st);
    return String(label) + (hxDetail() == "nocell" ? T(": no valid load cell", ": нет валидного тензодатчика") : T(": not found", ": не найден"));
}
String mqState() { if (!cfg.mqHost.length()) return "na"; return mq.connected() ? "ok" : "bad"; }
String timeState() { return timeValid() ? "ok" : "na"; }

// Gleiche Texte fuer Erstrendering und Poll / same texts for first render and poll
String dotText(const char* label, const String& st) {
    String t = label; t += ": ";
    if (st == "ok") t += "OK";
    else if (st == "syncing") t += T("Synchronizing", "Синхронизация");
    else if (st == "bad") t += T("Error", "Ошибка");
    else t += T("Not available", "Недоступно");
    return t;
}

// Build-Zeit als "yyyy-MM-dd HH:mm:ss" aus der Kennung (die Nutzung haelt die Kennung im Binary)
// Build time as "yyyy-MM-dd HH:mm:ss" from the marker (using it keeps the marker in the binary)

String fwVersion() {
    static const char mon[] = "JanFebMarAprMayJunJulAugSepOctNovDec";
    const char* s = FIRMWARE_MARKER + 15;
    char m[4] = {0};
    int d = 0, y = 0, hh = 0, mm = 0, ss = 0;
    sscanf(s, "%3s %d %d %d:%d:%d", m, &d, &y, &hh, &mm, &ss);
    const char* p = strstr(mon, m);
    int mi = p ? (int)((p - mon) / 3) + 1 : 0;
    char b[24];
    snprintf(b, sizeof(b), "%04d-%02d-%02d %02d:%02d:%02d", y, mi, d, hh, mm, ss);
    return String(b);
}

String weightText() { return fmtNum(curWeight(), cfg.dec) + " " + cfg.unit; }

String dateTimeText() {
    if (!timeValid()) return "";
    struct tm t; time_t n = time(nullptr); localtime_r(&n, &t);
    char b[24]; strftime(b, sizeof(b), "%d.%m.%Y %H:%M", &t);
    return String(b);
}

String ipText() { return apMode && WiFi.status() != WL_CONNECTED ? WiFi.softAPIP().toString() : WiFi.localIP().toString(); }

// ------------------------------------------------------------------ MQTT
void pubT(int i, const String& v) {
    if (!cfg.pEn[i] || !mq.connected()) return;
    bool r = (i == P_STATUS) || (i == P_HX) || cfg.retain;
    if (mq.publish(cfg.pTopic[i].c_str(), v.c_str(), r)) pLast[i] = v;
    else logLine("[MQTT] Publish failed: " + cfg.pTopic[i] + " len=" + String(v.length()) + " state=" + String(mq.state()));
}

String stateJson() {
    String j = "{\"weight\":" + fmtNum(curWeight(), cfg.dec);
    j += ",\"unit\":\"" + jesc(cfg.unit) + "\"";
    j += ",\"raw\":" + fmtNum(avgRaw, 0);
    j += ",\"stable\":" + String(isStable() ? "true" : "false");
    j += ",\"hx711\":\"" + String(hxState() == "ok" ? "ok" : "error") + "\"";
    j += ",\"rssi\":" + String(WiFi.RSSI());
    j += ",\"uptime\":" + String(millis() / 1000) + "}";
    return j;
}

void publishMeasure() {
    if (!mq.connected()) return;
    double w = curWeight();
    bool inRange = (cfg.minw >= cfg.maxw) || (w >= cfg.minw && w <= cfg.maxw);
    if (inRange) pubT(P_WEIGHT, fmtNum(w, cfg.dec));
    pubT(P_RAW, fmtNum(avgRaw, 0));
    pubT(P_STABLE, isStable() ? "true" : "false");
    pubT(P_STATE, stateJson());
    lastPub = millis(); lastPubW = w;
}

void publishInfo() {
    if (!mq.connected()) return;
    pubT(P_RSSI, String(WiFi.RSSI()));
    pubT(P_UPTIME, String(millis() / 1000));
    pubT(P_IP, ipText());
    pubT(P_VERSION, FW_VERSION);
    lastInfo = millis();
}

void mqttCallback(char* topic, byte* payload, unsigned int len) {
    String v; for (unsigned int i = 0; i < len && i < 64; i++) v += (char)payload[i];
    for (int i = 0; i < NSUB; i++) {
        if (!cfg.cEn[i] || cfg.cTopic[i] != topic) continue;
        cLast[i] = v;
        logLine("[MQTT] Command " + String(SUB[i].key) + " = " + v);
        if (i == C_TARE) doTare();
        else if (i == C_CAL) doCal(parseNum(v, 0));
        else if (i == C_RESTART) restartAt = millis() + 500;
    }
}

void mqttTry() {
    if (!cfg.mqHost.length() || WiFi.status() != WL_CONNECTED) return;

    // Bei dauerhaft fehlendem Broker laenger warten (5, 10, 20, 40, max. 60 s): der Verbindungsversuch blockiert die Seite
    // With a permanently missing broker wait longer (5, 10, 20, 40, max. 60 s): a connection attempt blocks the web page

    unsigned long wait = mqFails == 0 ? 5000UL : min(5000UL << min((int)mqFails, 4), 60000UL);
    if (mqLastTry && millis() - mqLastTry < wait) return;
    mqLastTry = millis();
    mq.setServer(cfg.mqHost.c_str(), cfg.mqPort);
    String id = cfg.mqId.length() ? cfg.mqId : cfg.host;
    const char* u = cfg.mqUser.length() ? cfg.mqUser.c_str() : nullptr;
    const char* p = (u && cfg.mqPass.length()) ? cfg.mqPass.c_str() : nullptr;
    bool ok;
    if (cfg.pEn[P_STATUS]) ok = mq.connect(id.c_str(), u, p, cfg.pTopic[P_STATUS].c_str(), 1, true, "offline");
    else ok = mq.connect(id.c_str(), u, p);
    if (!ok) { if (mqFails < 10) mqFails++; logLine("[MQTT] Connect failed, rc=" + String(mq.state()) + ", next try in " + String((mqFails == 0 ? 5UL : min(5UL << min((int)mqFails, 4), 60UL))) + " s"); return; }
    mqFails = 0;
    logLine("[MQTT] Connected to " + cfg.mqHost + ":" + String(cfg.mqPort));
    mqEver = true;
    pubT(P_STATUS, "online");
    lastHxPub = "";
    for (int i = 0; i < NSUB; i++) if (cfg.cEn[i]) mq.subscribe(cfg.cTopic[i].c_str());
    publishInfo();
    publishMeasure();
}

static bool mqWasConn = false;

void mqttLoop() {
    if (mqWasConn && !mq.connected()) logLine("[MQTT] Connection lost, state=" + String(mq.state()));
    mqWasConn = mq.connected();
    if (mq.connected()) {
        mq.loop();
        String hxs = hxState();
        if (hxs != "syncing") {
            String h = (hxs == "ok") ? "ok" : "error";
            if (h != lastHxPub) { pubT(P_HX, h); lastHxPub = h; if (h == "error") logLine(hxDetail() == "nocell" ? "[HX711] Chip answers but no valid reading - check load cells (E+, E-, A+, A-)" : "[HX711] No answer - check DT, SCK, VCC, GND"); }
        }
        unsigned long now = millis();
        bool due = cfg.pubInt > 0 && now - lastPub >= (unsigned long)cfg.pubInt * 1000UL;
        bool chg = cfg.thr > 0 && now - lastPub >= 1000 && fabs(curWeight() - lastPubW) >= cfg.thr;
        if (due || chg) publishMeasure();
        if (cfg.infoInt > 0 && now - lastInfo >= (unsigned long)cfg.infoInt * 1000UL) publishInfo();
    } else {
        mqttTry();
    }
}

void mqttReconnect() { if (mq.connected()) mq.disconnect(); mqLastTry = 0; mqFails = 0; }

// ------------------------------------------------------------------ WLAN
void wifiScanStart() {
    if (otaInProgress) return;
    WiFi.scanDelete();
    WiFi.scanNetworks(true, false, false, 300);
    logLine("[WiFi] Scanning for WiFi networks..");
}

int knownSlots() { int n = 0; for (int i = 0; i < MAX_WLAN; i++) if (cfg.wSsid[i].length()) n++; return n; }

bool wifiTry(int slot, int timeoutS) {
    logLine("[WiFi] Connect to: " + cfg.wSsid[slot]);
    logLine("[WiFi] Attempting connection with a timeout of " + String(timeoutS) + " seconds..");
    WiFi.begin(cfg.wSsid[slot].c_str(), cfg.wPass[slot].c_str());
    for (int i = 0; i < timeoutS * 4; i++) {
        esp_task_wdt_reset();
        if (WiFi.status() == WL_CONNECTED) return true;
        delay(250);
    }
    logLine("[WiFi] Connection failed or timed out");
    return false;
}

void wifiConnectBest() {
    int n = WiFi.scanComplete();
    int order[MAX_WLAN], score[MAX_WLAN], cnt = 0;
    for (int i = 0; i < MAX_WLAN; i++) {
        if (!cfg.wSsid[i].length()) continue;
        int rs = -999;
        for (int k = 0; k < n; k++) if (WiFi.SSID(k) == cfg.wSsid[i] && WiFi.RSSI(k) > rs) rs = WiFi.RSSI(k);
        order[cnt] = i; score[cnt] = rs; cnt++;
    }
    for (int a = 0; a < cnt; a++) for (int b = a + 1; b < cnt; b++)
        if (score[b] > score[a]) { int t = order[a]; order[a] = order[b]; order[b] = t; t = score[a]; score[a] = score[b]; score[b] = t; }
    for (int a = 0; a < cnt; a++) if (wifiTry(order[a], 15)) return;
}

void onWifiUp() {
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    logLine("[WiFi] Connected to: " + WiFi.SSID());
    logLine("[WiFi] IP address: " + WiFi.localIP().toString());
    if (apMode) { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_STA); apMode = false; logLine("[WiFi] Setup access point stopped"); }
    if (!mdnsOn && MDNS.begin(cfg.host.c_str())) { MDNS.addService("http", "tcp", 80); mdnsOn = true; }
    ntpDirty = true;
    mqLastTry = 0;
}

void startAP() {
    String name = "Scale-" + macSuffix();
    WiFi.mode(WIFI_AP_STA);
    WiFi.softAP(name.c_str());
    apMode = true;
    logLine("[WiFi] Setup access point '" + name + "' at " + WiFi.softAPIP().toString());
}

void wifiLoop() {
    bool conn = WiFi.status() == WL_CONNECTED;
    if (conn && !wasConn) { wasConn = true; onWifiUp(); }
    if (!conn && wasConn) { wasConn = false; logLine("[WiFi] Connection lost"); }
    if (!conn && millis() - wifiLastKick > 60000) {
        wifiLastKick = millis();
        if (knownSlots() == 0) return;
        for (int k = 0; k < MAX_WLAN; k++) {
            kickIdx = (kickIdx + 1) % MAX_WLAN;
            if (cfg.wSsid[kickIdx].length()) {
                logLine("[WiFi] Retry: " + cfg.wSsid[kickIdx]);
                WiFi.begin(cfg.wSsid[kickIdx].c_str(), cfg.wPass[kickIdx].c_str());
                break;
            }
        }
    }
    if (conn && ntpDirty) {
        ntpDirty = false;
        configTzTime(cfg.tz.c_str(), cfg.ntp1.c_str(), cfg.ntp2.length() ? cfg.ntp2.c_str() : nullptr);
        logLine("[NTP] Time sync started, server " + cfg.ntp1);
    }
}

// ------------------------------------------------------------------ Web: Bausteine
const char CSS[] PROGMEM = R"X(
:root{--bg:#10151a;--panel:#1a2129;--panel-border:#2a333c;--text:#e8edf2;--muted:#8f9ba7;--accent:#f5a623;--accent-dim:#7a530f;--ok:#3ddc84;--bad:#ff5c5c;--sans:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;--mono:ui-monospace,"SFMono-Regular",Menlo,Consolas,monospace;}
body{font-family:Arial,Helvetica,sans-serif;text-align:center;margin:0;background:var(--bg);color:var(--text);}
main{padding:0 16px 40px;}
input,select,button{margin:10px;padding:10px;width:80%;box-sizing:border-box;background:#0d1216;color:var(--text);border:1px solid var(--panel-border);border-radius:6px;}
input[type=checkbox],input[type=radio]{width:auto;}
button,button[type=submit],input[type=submit]{background:var(--accent);color:#1a1200;font-weight:bold;border:none;cursor:pointer;}
button:hover,input[type=submit]:hover{background:#ffb84d;}
h1,h2,h3{color:var(--text);}
hr{border:0;height:1px;background-color:var(--panel-border);margin:20px 0;}
table{margin:auto;border-collapse:collapse;}
th,td{padding:8px;text-align:center;border:1px solid var(--panel-border);}
a{color:var(--accent);}
small{color:var(--muted);}
.topbar{display:flex;flex-wrap:wrap;align-items:center;gap:.6rem 1.2rem;padding:.9rem 1rem;border-bottom:1px solid var(--panel-border);position:sticky;top:0;background:var(--bg);z-index:5;}
.brand{display:flex;align-items:baseline;gap:.5rem;margin-right:auto;}
.brand-mark{font-family:var(--mono);color:var(--accent);font-size:.8rem;letter-spacing:.05em;}
.topbar h1{font-size:1.15rem;margin:0;letter-spacing:.02em;}
h1 a.host-link{color:inherit;text-decoration:none;border-bottom:1px dashed var(--muted);}
h1 a.host-link:hover{color:var(--accent);border-bottom-color:var(--accent);}
.ip-hint{font-family:var(--mono);font-size:.7rem;color:var(--muted);}
.ip-hint a{color:inherit;font-size:inherit;text-decoration:none;border-bottom:1px dashed var(--muted);}
.ip-hint a:hover{color:var(--accent);border-bottom-color:var(--accent);}
.status-strip{display:flex;gap:.9rem;flex-wrap:wrap;}
.status{display:flex;align-items:center;gap:.4rem;font-size:.8rem;color:var(--muted);}
.status[hidden]{display:none;}
.statval{font-family:var(--mono);color:var(--text);}
.dot{width:.55rem;height:.55rem;border-radius:50%;background:var(--bad);box-shadow:0 0 0 3px rgba(255,92,92,.15);}
.dot.ok{background:var(--ok);box-shadow:0 0 0 3px rgba(61,220,132,.18);}
.dot.na{background:var(--muted);box-shadow:0 0 0 3px rgba(143,155,167,.18);}
.dot.syncing{background:var(--accent);box-shadow:0 0 0 3px rgba(245,166,35,.18);animation:dotBlink 1s ease-in-out infinite;}
@keyframes dotBlink{0%,100%{opacity:1;}50%{opacity:.25;}}
@media (prefers-reduced-motion:reduce){.dot.syncing{animation:none;opacity:.6;}}
.datetime{font-family:var(--mono);font-size:.8rem;color:var(--muted);}
.offline-hint{display:none;color:var(--bad);font-size:.75rem;margin-left:.3rem;}
.offline-hint.show{display:inline;}
.offline-banner{display:none;background:#f8d7da;color:#721c24;border:1px solid #f5c6cb;border-radius:6px;padding:10px 14px;margin:12px auto 0;max-width:700px;font-weight:bold;}
.offline-banner.show{display:block;}
body.offline .big,body.offline .statval{opacity:.3;}
.refresh-btn{display:inline-flex;align-items:center;justify-content:center;text-decoration:none;background:transparent;border:1px solid var(--panel-border);color:var(--text);border-radius:.4rem;width:2rem;height:2rem;padding:0;margin:0;font-size:1rem;line-height:1;cursor:pointer;}
.refresh-btn:hover{background:transparent;border-color:var(--accent);color:var(--accent);}
.reset-btn{background:transparent;border:1px solid var(--panel-border);color:var(--bad);border-radius:.4rem;width:2rem;height:2rem;padding:0;margin:0;font-size:1rem;line-height:1;cursor:pointer;}
.reset-btn:hover{border-color:var(--bad);background:rgba(255,92,92,.12);}
.danger{background:var(--bad)!important;color:#fff!important;}
.tabctrl{display:none;}
.tabnav{margin:20px auto;max-width:900px;display:flex;flex-wrap:wrap;justify-content:center;gap:4px;}
.tabnav label{background:var(--panel);border:1px solid var(--panel-border);color:var(--muted);padding:8px 16px;border-radius:8px 8px 0 0;cursor:pointer;font-weight:bold;}
.tabpanel{display:none;}
.card{background:var(--panel);border:1px solid var(--panel-border);border-radius:10px;max-width:700px;margin:15px auto;padding:12px 16px;text-align:left;}
.card h3{margin:.2em 0 .6em;}
.grid{display:grid;grid-template-columns:minmax(120px,220px) 1fr;gap:8px 12px;align-items:center;}
.grid input,.grid select{width:100%;margin:0;}
.grid input[type=checkbox]{width:auto;}
.big{font-family:var(--mono);font-size:3rem;color:var(--accent);margin:.2em 0;}
.badge{background:var(--accent-dim);color:var(--text);border-radius:4px;padding:1px 6px;font-size:.7rem;margin-left:6px;}
.okbox{background:#d4edda;color:#155724;border:1px solid #c3e6cb;border-radius:6px;padding:8px 12px;margin:10px auto;max-width:500px;}
.errbox{background:#f8d7da;color:#721c24;border:1px solid #f5c6cb;border-radius:6px;padding:8px 12px;margin:10px auto;max-width:500px;}
pre.mono{background:var(--panel);border:1px solid var(--panel-border);border-radius:10px;max-width:900px;margin:15px auto;padding:12px 16px;text-align:left;white-space:pre-wrap;word-break:break-word;font-family:monospace;font-size:.85rem;}
td.last{font-family:var(--mono);font-size:.8rem;color:var(--muted);max-width:160px;overflow:hidden;text-overflow:ellipsis;}
.tabrow input[type=text]{width:100%;margin:0;}
)X";

void out(const String& s) {
    pg += s;
    if (pg.length() > 1200) { server.sendContent(pg); pg = ""; }
}
void outFlush() { if (pg.length()) { server.sendContent(pg); pg = ""; } }

void rowText(const String& label, const char* name, const String& val, const char* type = "text", const char* extra = "") {
    out("<label>" + label + "</label><input type='" + type + "' name='" + name + "' value='" + esc(val) + "' " + extra + ">");
}

void rowCheck(const char* label, const char* name, bool on) {
    out("<label>" + String(label) + "</label><span><input type='checkbox' name='" + name + "' value='1'" + (on ? " checked" : "") + "></span>");
}

void formOpen(const char* tab, const char* sect) {
    out("<form method='POST' action='/save'><input type='hidden' name='tab' value='" + String(tab) + "'><input type='hidden' name='sect' value='" + sect + "'>");
}
void formClose() { out("<button type='submit'>" + String(T("Save", "Сохранить")) + "</button></form>"); }

void statusSpan(const char* key, const char* label, const String& st, bool present) {
    out("<span class='status' id='status-" + String(key) + "'" + (present ? "" : " hidden") + "><i id='dot-" + key + "' class='dot " + (st == "ok" ? "ok" : st == "syncing" ? "syncing" : st == "na" ? "na" : "") +
        "' role='img' title='" + (String(key) == "hx" ? hxTitleText(label, st) : dotText(label, st)) + "' aria-label='" + (String(key) == "hx" ? hxTitleText(label, st) : dotText(label, st)) + "'></i>" + label + "</span>");
}

void topbar() {
    out("<header class='topbar'><div class='brand'><span class='brand-mark'>" + String(T("SCALE", "ВЕСЫ")) + "</span><h1><a class='host-link' href='http://" + esc(cfg.host) + ".local/'>" + esc(cfg.host) +
        "</a></h1><span class='ip-hint'><a href='http://" + ipText() + "/'>" + ipText() + "</a></span></div><div class='status-strip'>");
    // Reihenfolge: Messwert, Hardware/Verbindungen, Systemzeit zuletzt / order: reading, hardware/links, system time last
    out("<span class='status' id='status-weight'" + String(hxConfirmed ? "" : " hidden") + ">" + String(T("Weight: ", "Вес: ")) + "<span id='value-weight' class='statval'>" + esc(weightText()) + "</span></span>");
    statusSpan("hx", "HX711", hxState(), true);
    if (cfg.mqHost.length()) statusSpan("mq", "MQTT", mqState(), mqEver);
    statusSpan("time", T("Time", "Время"), timeState(), true);
    out("</div><div id='topbar-datetime' class='datetime'>" + dateTimeText() + "</div><span id='topbar-offline-hint' class='offline-hint'>&#9888; " + String(T("Connection lost", "Связь потеряна")) + "</span>");
    out("<a class='refresh-btn' href='/export' title='" + String(T("Export settings", "Экспорт настроек")) + "'>&#11123;</a>");
    out("<label class='refresh-btn' title='" + String(T("Import settings", "Импорт настроек")) + "' style='cursor:pointer'>&#11121;<input type='file' accept='.txt,text/plain' style='display:none' onchange='importSettings(this)'></label>");
    out("<button type='button' class='reset-btn' onclick=\"if(confirm('" + String(T("Restart the scale now?", "Перезапустить весы сейчас?")) + "')){fetch('/restart',{method:'POST'});setTimeout(function(){location.reload();},5000);}\" title='" + String(T("Restart", "Перезапуск")) + "'>&#9211;</button>");
    out("</header><div id='offline-banner' class='offline-banner'>&#9888; " + String(T("Scale not reachable (offline) - showing last known values.", "Весы недоступны (офлайн) — показаны последние известные значения.")) + "</div>");
}

const char TOPJS[] PROGMEM = R"X(<script>
(function(){
function dot(id,s,t){var e=document.getElementById(id);if(!e)return;e.classList.toggle('ok',s==='ok');e.classList.toggle('syncing',s==='syncing');e.classList.toggle('na',s==='na');if(t){e.title=t;e.setAttribute('aria-label',t);}}
function pres(id,p){var e=document.getElementById(id);if(e)e.hidden=!p;}
function val(id,t){var e=document.getElementById(id);if(e)e.textContent=t;}
var title0=document.title;
function online(ok){var h=document.getElementById('topbar-offline-hint');if(h)h.classList.toggle('show',!ok);var b=document.getElementById('offline-banner');if(b)b.classList.toggle('show',!ok);document.body.classList.toggle('offline',!ok);document.title=ok?title0:'[offline] '+title0;}
var fails=0;
window.waageFail=function(){fails++;if(fails>=2)online(false);};
window.waageOk=function(){fails=0;online(true);};
window.importSettings=function(inp){
 var f=inp.files[0];if(!f)return;
 if(!confirm((window.I18N&&window.I18N.importConfirm?window.I18N.importConfirm:'Import settings from "')+f.name+(window.I18N&&window.I18N.importConfirm2?window.I18N.importConfirm2:'"?\nExisting settings will be overwritten, passwords will remain unchanged.'))){inp.value='';return;}
 var r=new FileReader();
 r.onload=function(){
  fetch('/import',{method:'POST',headers:{'Content-Type':'text/plain'},body:r.result}).then(function(x){return x.text();}).then(function(t){
   alert(t.indexOf('OK|')===0?t.substring(3):t.indexOf('FAIL|')===0?t.substring(5):t);location.reload();
  }).catch(function(){alert(window.I18N&&window.I18N.importFailed?window.I18N.importFailed:'Import failed');});
  inp.value='';
 };
 r.readAsText(f);
};
function poll(){fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(4000)}).then(function(r){return r.json();}).then(function(s){
fails=0;online(true);
dot('dot-hx',s.hx,s.hxTitle);pres('status-hx',true);
dot('dot-mq',s.mq,s.mqTitle);pres('status-mq',s.mqPresent);
dot('dot-time',s.time,s.timeTitle);
pres('status-weight',s.weightPresent);val('value-weight',s.weightText);
val('topbar-datetime',s.datetime);
}).catch(function(){fails++;if(fails>=2)online(false);});}
var t=null;
function start(){if(t)return;poll();t=setInterval(poll,5000);}
function stop(){if(!t)return;clearInterval(t);t=null;}
document.addEventListener('visibilitychange',function(){if(document.hidden)stop();else start();});
if(!document.hidden)start();
})();
</script>)X";

// ------------------------------------------------------------------ Web: Tabs
struct TabDef { const char* key; const char* en; const char* ru; };
const TabDef TABS[] = {
    {"waage", "Scale", "Весы"}, {"messung", "Measurement", "Измерение"},
    {"mqtt", "MQTT send", "MQTT отправка"}, {"empfang", "MQTT receive", "MQTT приём"},
    {"wlan", "WiFi", "WiFi"}, {"system", "System", "Система"},
    {"status", "Status", "Статус"}, {"log", "Log", "Лог"},
    {"info", "Info", "Инфо"}, {"doku", "Docs", "Справка"}
};
const int NTABS = 10;
inline const char* tabLabel(int i) { return (cfg.lang == LANG_RU) ? TABS[i].ru : TABS[i].en; }

void panelWaage() {
    out("<div class='tabpanel panel-waage'><div class='card' style='text-align:center'><div id='bigW' class='big'>" + esc(weightText()) + "</div>"
        "<div><i id='stDot' class='dot " + String(isStable() ? "ok" : "syncing") + "' style='display:inline-block'></i> <span id='stTxt'>" + (isStable() ? T("stable", "стабильно") : T("unstable", "нестабильно")) + "</span></div>"
        "<div id='hxHint' class='errbox' style='display:" + String(hxState() == "ok" ? "none" : "block") + "'>" + hxHintText() + "</div>"
        "<p><small>" + String(T("Raw (avg): ", "Сырое (среднее): ")) + "<span id='rawV'>" + fmtNum(avgRaw, 0) + "</span> &middot; " + String(T("Offset: ", "Смещение: ")) + "<span id='offV'>" + fmtNum(cfg.offset, 0) +
        "</span> &middot; " + String(T("Factor: ", "Коэфф.: ")) + "<span id='scaleV'>" + fmtNum(cfg.scale, 4) + "</span></small></p>"
        "<button type='button' onclick='act(\"/api/tare\",\"\",I18N.tareConfirm)'>" + String(T("Tare (zero)", "Тара (ноль)")) + "</button></div>");
    out("<div class='card'><h3>" + String(T("Calibration", "Калибровка")) + "</h3><p><small>" + String(T("1. Empty the scale and run tare. 2. Place a known weight, enter its value, press Calibrate. The factor is saved permanently.", "1. Опустошите весы и выполните тару. 2. Положите известный груз, введите его значение и нажмите «Калибровать». Коэффициент сохранится навсегда.")) + "</small></p>"
        "<div class='grid'><label>" + String(T("Known weight (", "Известный вес (")) + esc(cfg.unit) + ")</label><input type='text' id='calW' inputmode='decimal' placeholder='" + String(T("e.g. 5.0", "напр. 5.0")) + "'></div>"
        "<div style='text-align:center'><button type='button' data-unit='" + esc(cfg.unit) + "' onclick='calib(this)'>" + String(T("Calibrate", "Калибровать")) + "</button></div>"
        "<div id='calRes'></div></div></div>");
}

void panelMessung() {
    out("<div class='tabpanel panel-messung'><div class='card'><h3>" + String(T("HX711 / Load cell", "HX711 / Тензодатчик")) + "</h3>");
    formOpen("messung", "messung");
    out("<div class='grid'>");
    rowText("DOUT (DT) GPIO", "dout", String(cfg.dout), "number", "min='0' max='21'");
    rowText("SCK GPIO", "sck", String(cfg.sck), "number", "min='0' max='21'");
    out("<label>" + String(T("Gain", "Усиление (Gain)")) + "</label><select name='gain'>");
    const int gs[3] = {128, 64, 32};
    for (int i = 0; i < 3; i++) out("<option value='" + String(gs[i]) + "'" + (cfg.gain == gs[i] ? " selected" : "") + ">" + String(gs[i]) + (gs[i] == 32 ? String(T(" (channel B)", " (канал B)")) : String(T(" (channel A)", " (канал A)"))) + "</option>");
    out("</select>");
    rowText(String(T("Averaging (1-", "Усреднение (1-")) + String(MAX_RING) + ")", "navg", String(cfg.navg), "number", ("min='1' max='" + String(MAX_RING) + "'").c_str());
    rowText(T("Unit", "Единица"), "unit", cfg.unit, "text", "maxlength='8'");
    rowText(T("Decimals (0-4)", "Знаков после запятой (0-4)"), "dec", String(cfg.dec), "number", "min='0' max='4'");
    rowText(T("Factor (counts per unit)", "Коэффициент (отсчётов на ед.)"), "scale", fmtNum(cfg.scale, 6));
    rowText(T("Offset (counts)", "Смещение (отсчёты)"), "offset", fmtNum(cfg.offset, 0));

    // Ursprungswerte merken: Faktor und Offset werden nur uebernommen, wenn sie hier wirklich geaendert wurden
    // (Tara/Kalibrierung laufen ohne Seitenwechsel; sonst wuerde ein altes Formular sie ueberschreiben)
    // Remember the original values: scale and offset are only taken over if really edited here
    // (tare/calibration run without a page reload; otherwise an old form would overwrite them)

    out("<input type='hidden' name='scale_o' value='" + fmtNum(cfg.scale, 6) + "'><input type='hidden' name='offset_o' value='" + fmtNum(cfg.offset, 0) + "'>");
    rowText(T("Stability band (unit)", "Полоса стабильности (ед.)"), "band", fmtNum(cfg.band, 2));
    rowText(T("Plausible from (unit)", "Допустимо от (ед.)"), "minw", fmtNum(cfg.minw, 2));
    rowText(T("Plausible to (unit)", "Допустимо до (ед.)"), "maxw", fmtNum(cfg.maxw, 2));
    out("</div><small>" + String(T("Plausibility range: if weight is outside, it is not sent via MQTT. From = To (e.g. 0/0) disables the check. The stability band defines how much averaged readings may vary to be reported as \"stable\" (0 = always stable). Pin or gain changes take effect immediately.", "Диапазон допустимости: если вес вне диапазона, он не отправляется по MQTT. От = До (напр. 0/0) отключает проверку. Полоса стабильности определяет, насколько могут колебаться усреднённые значения, чтобы считаться «стабильными» (0 = всегда стабильно). Изменения пинов или усиления применяются сразу.")) + "</small>");
    formClose();
    out("</div></div>");
}

void panelMqtt() {
    out("<div class='tabpanel panel-mqtt'><div class='card' style='max-width:900px'><h3>" + String(T("Broker", "Брокер")) + "</h3>");
    formOpen("mqtt", "mqtt");
    out("<div class='grid'>");
    rowText(T("Broker (empty = MQTT off)", "Брокер (пусто = MQTT выкл)"), "mqhost", cfg.mqHost);
    rowText(T("Port", "Порт"), "mqport", String(cfg.mqPort), "number", "min='1' max='65535'");
    rowText(T("User", "Пользователь"), "mquser", cfg.mqUser);
    out("<label>" + String(T("Password", "Пароль")) + "</label><input type='password' name='mqpass' value='' autocomplete='new-password' placeholder='" + String(cfg.mqPass.length() ? T("(set)", "(задан)") : "") + "'>");
    rowText(T("Client ID (empty = hostname)", "Client ID (пусто = hostname)"), "mqid", cfg.mqId);
    rowCheck(T("Send retained", "Отправлять retained"), "retain", cfg.retain);
    rowText(T("Publish measurements every (s, 0 = on change only)", "Публиковать измерения каждые (с, 0 = только при изменении)"), "pubint", String(cfg.pubInt), "number", "min='0' max='65535'");
    rowText(T("Also publish on change of at least", "Также публиковать при изменении от"), "thr", fmtNum(cfg.thr, 2));
    rowText(T("Info topics every (s, 0 = off)", "Info-топики каждые (с, 0 = выкл)"), "infoint", String(cfg.infoInt), "number", "min='0' max='65535'");
    out("</div><small>" + String(T("Password is not shown. Leave empty to keep the current one.", "Пароль не отображается. Оставьте пустым, чтобы не менять.")) + "</small>");
    out("<h3>" + String(T("Published topics", "Топики публикации")) + "</h3><table class='tabrow'><tr><th>" + String(T("Send", "Отпр.")) + "</th><th>" + String(T("Content", "Содержимое")) + "</th><th>Topic</th><th>" + String(T("Last value", "Последнее значение")) + "</th></tr>");
    for (int i = 0; i < NPUB; i++) {
        out("<tr><td><input type='checkbox' name='pe" + String(i) + "' value='1'" + (cfg.pEn[i] ? " checked" : "") + "></td><td>" + pubLabel(i) +
            "</td><td><input type='text' name='pt" + String(i) + "' value='" + esc(cfg.pTopic[i]) + "'></td><td class='last' title='" + esc(pLast[i]) + "'>" + esc(pLast[i]) + "</td></tr>");
    }
    out("</table><small>" + String(T("Empty topic = default ", "Пустой topic = по умолчанию ")) + "<code>home/" + esc(cfg.host) + "/&hellip;</code>.</small>");
    formClose();
    out("</div></div>");
}

void panelEmpfang() {
    out("<div class='tabpanel panel-empfang'><div class='card' style='max-width:900px'><h3>" + String(T("Subscribed topics (commands)", "Топики команд (приём)")) + "</h3>");
    formOpen("empfang", "empfang");
    out("<table class='tabrow'><tr><th>" + String(T("Active", "Активно")) + "</th><th>" + String(T("Command", "Команда")) + "</th><th>Topic</th><th>" + String(T("Last value", "Последнее значение")) + "</th></tr>");
    for (int i = 0; i < NSUB; i++) {
        out("<tr><td><input type='checkbox' name='ce" + String(i) + "' value='1'" + (cfg.cEn[i] ? " checked" : "") + "></td><td>" + subLabel(i) +
            "</td><td><input type='text' name='ct" + String(i) + "' value='" + esc(cfg.cTopic[i]) + "'></td><td class='last' title='" + esc(cLast[i]) + "'>" + esc(cLast[i]) + "</td></tr>");
    }
    out("</table><small>" + String(T("Tare and restart react to any message. Calibrate expects the placed weight as a number (e.g. 500).", "Тара и перезапуск реагируют на любое сообщение. Калибровка ожидает вес груза числом (напр. 500).")) + "</small>");
    formClose();
    out("</div></div>");
}

void panelWlan() {
    out("<div class='tabpanel panel-wlan'><div class='card'><h3>" + String(T("WiFi and hostname", "WiFi и имя хоста")) + "</h3>");
    formOpen("wlan", "wlan");
    out("<div class='grid'>");
    rowText(T("Hostname", "Имя хоста"), "host", cfg.host, "text", "maxlength='31'");
    out("</div><small>" + String(T("Network name (http://hostname.local/, OTA, default MQTT topics). Allowed: a-z, 0-9, hyphen. Takes effect after restart.", "Имя в сети (http://hostname.local/, OTA, MQTT-топики по умолчанию). Разрешено: a-z, 0-9, дефис. Применяется после перезапуска.")) + "</small><hr><h3>" + String(T("Saved networks", "Сохранённые сети")) + "</h3>");
    String cur = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("");
    for (int i = 0; i < MAX_WLAN; i++) {
        bool filled = cfg.wSsid[i].length() > 0;
        out("<div style='display:flex;gap:6px;align-items:center;flex-wrap:wrap;justify-content:center;'>");
        out("<select class='ssidsel' onchange=\"document.getElementById('ws" + String(i) + "').value=this.value\" style='max-width:180px;width:180px;margin:4px'></select>");
        out("<input name='ws" + String(i) + "' id='ws" + String(i) + "' placeholder='SSID' value='" + esc(cfg.wSsid[i]) + "' style='width:140px;margin:4px'>");
        out("<input name='wp" + String(i) + "' type='password' placeholder='" + String(T("Password", "Пароль")) + "' value='' autocomplete='new-password' style='width:140px;margin:4px'>");
        if (filled && cfg.wSsid[i] == cur) out("<span class='badge'>" + String(T("connected", "подключено")) + "</span>");
        out("</div>");
        if (!filled) break;
    }
    out("<p><small>" + String(T("Password is not shown. Leave empty to keep the current one. Clear SSID to delete an entry. Order is free; on boot the strongest known network is preferred.", "Пароль не отображается. Оставьте пустым, чтобы не менять. Очистите SSID, чтобы удалить запись. Порядок произвольный; при старте выбирается самая сильная из известных сетей.")) + "</small></p>");
    out("<p><button type='button' onclick='scanNow()' style='width:auto'>" + String(T("Scan networks", "Сканировать сети")) + "</button> <small id='scanInfo'></small></p>");
    formClose();
    out("</div></div>");
}

void panelSystem() {
    struct TzOpt { const char* val; const char* en; const char* ru; };
    const TzOpt tzv[] = {
        {"CET-1CEST,M3.5.0,M10.5.0/3", "Central Europe (DST automatic)", "Центральная Европа (DST авто)"},
        {"CEST-2", "Central Europe (fixed summer)", "Центральная Европа (лето фикс.)"},
        {"CET-1", "Central Europe (fixed winter)", "Центральная Европа (зима фикс.)"},
        {"GMT0BST,M3.5.0/1,M10.5.0", "United Kingdom (DST automatic)", "Великобритания (DST авто)"},
        {"EET-2EEST,M3.5.0/3,M10.5.0/4", "Eastern Europe (DST automatic)", "Восточная Европа (DST авто)"},
        {"MSK-3", "Moscow (UTC+3)", "Москва (UTC+3)"},
        {"UTC0", "UTC", "UTC"}
    };
    out("<div class='tabpanel panel-system'><div class='card'><h3>" + String(T("Device & time", "Устройство и время")) + "</h3>");
    formOpen("system", "system");
    out("<div class='grid'>");
    rowText(T("NTP server 1", "NTP-сервер 1"), "ntp1", cfg.ntp1);
    rowText(T("NTP server 2", "NTP-сервер 2"), "ntp2", cfg.ntp2);
    out("<label>" + String(T("Time zone (preset)", "Часовой пояс (шаблон)")) + "</label><select onchange=\"document.getElementById('tzin').value=this.value\">");
    for (int i = 0; i < 7; i++) out("<option value='" + String(tzv[i].val) + "'" + (cfg.tz == tzv[i].val ? " selected" : "") + ">" + (cfg.lang == LANG_RU ? tzv[i].ru : tzv[i].en) + "</option>");
    out("</select>");
    out("<label>" + String(T("Time zone (POSIX)", "Часовой пояс (POSIX)")) + "</label><input type='text' id='tzin' name='tz' value='" + esc(cfg.tz) + "'>");
    out("<label>" + String(T("Language / Язык", "Language / Язык")) + "</label><select name='lang'>"
        "<option value='en'" + String(cfg.lang == LANG_EN ? " selected" : "") + ">English</option>"
        "<option value='ru'" + String(cfg.lang == LANG_RU ? " selected" : "") + ">Русский</option>"
        "</select>");
    out("</div>");
    formClose();
    out("<hr><form method='POST' action='/factory' onsubmit=\"return confirm('" + String(T("DELETE ALL settings?", "УДАЛИТЬ ВСЕ настройки?")) + "') && confirm('" + String(T("Really sure? This cannot be undone.", "Точно уверены? Это нельзя отменить.")) + "');\">"
        "<button type='submit' class='danger'>" + String(T("Factory reset", "Сброс к заводским")) + "</button></form>");
    out("</div></div>");
}

void stLine(const String& k, const String& v) { out(esc(k) + ": " + esc(v) + "\n"); }

void panelStatus() {
    out("<div class='tabpanel panel-status'><pre class='mono'>");
    stLine(T("HX711 Status", "Статус HX711"), hxState() + (hxConfirmed ? "" : T(" (not confirmed)", " (не подтверждён)")));
    stLine("HX711 Reads", String(hxReads));
    stLine("HX711 Errors", String(hxErrors));
    stLine("HX711 Stuck-Low Count", String(hxStuck));
    stLine("HX711 Chip Reads", String(hxChipReads));
    stLine("HX711 Saturated Reads", String(hxSatReads));
    stLine(T("HX711 Detail", "Детали HX711"), hxDetail());
    stLine(T("HX711 DOUT Level", "Уровень HX711 DOUT"), digitalRead(cfg.dout) ? T("HIGH (idle or not connected)", "HIGH (ожидание или не подключён)") : T("LOW (data ready or stuck low)", "LOW (данные готовы или залипание)"));
    stLine("HX711 Last Raw", String(lastRaw));
    stLine("HX711 Average Raw", fmtNum(avgRaw, 1));
    stLine("HX711 Window Min/Max", String(winMin) + " / " + String(winMax));
    stLine("Calibration Offset", fmtNum(cfg.offset, 1));
    stLine("Calibration Scale", fmtNum(cfg.scale, 6));
    stLine(T("Weight", "Вес"), weightText());
    stLine(T("Stable", "Стабильно"), isStable() ? T("yes", "да") : T("no", "нет"));
    stLine(T("WiFi Status", "Статус WiFi"), WiFi.status() == WL_CONNECTED ? T("connected", "подключено") : (apMode ? T("access point", "точка доступа") : T("disconnected", "отключено")));
    stLine("WiFi SSID", WiFi.SSID());
    stLine("WiFi RSSI", String(WiFi.RSSI()) + " dBm");
    stLine("WiFi IP", ipText());
    stLine(T("MQTT Status", "Статус MQTT"), cfg.mqHost.length() ? (mq.connected() ? T("connected", "подключено") : String(T("disconnected (rc=", "отключено (rc=")) + String(mq.state()) + ")") : T("not configured", "не настроен"));
    stLine(T("Time Status", "Статус времени"), timeValid() ? dateTimeText() : T("not synced", "не синхронизировано"));
    stLine("Uptime", String(millis() / 1000) + " s");
    stLine("Free Heap", String(ESP.getFreeHeap()) + " bytes");
    stLine("Min Free Heap", String(ESP.getMinFreeHeap()) + " bytes");
    out("</pre></div>");
}

void panelLog() {
    out("<div class='tabpanel panel-log'><div style='display:flex;align-items:center;gap:14px;flex-wrap:wrap;justify-content:center'>"
        "<label style='display:flex;align-items:center;gap:6px;white-space:nowrap;cursor:pointer;'><input type='checkbox' id='logAuto' style='width:auto;margin:0;'>" + String(T("Auto-refresh (10 s)", "Автообновление (10 с)")) + "</label>"
        "<button type='button' id='logNow' style='background:var(--panel);border:1px solid var(--panel-border);color:var(--text);border-radius:.4rem;padding:4px 12px;font-size:.8rem;width:auto;margin:0'>" + String(T("Refresh now", "Обновить сейчас")) + "</button>"
        "<span id='logErr' class='offline-hint'>&#9888; " + String(T("Refresh failed", "Ошибка обновления")) + "</span></div>"
        "<pre id='logContent' class='mono' style='height:400px;overflow-y:auto;'>" + String(T("Loading&hellip;", "Загрузка&hellip;")) + "</pre></div>");
}

void panelInfo() {
    out("<div class='tabpanel panel-info'><pre class='mono'>");
    stLine("Chip Model", String(ESP.getChipModel()));
    stLine("Chip Revision", String(ESP.getChipRevision()));
    stLine("Chip Cores", String(ESP.getChipCores()));
    stLine("CPU Frequency", String(ESP.getCpuFreqMHz()) + " MHz");
    stLine("Flash Size", String(ESP.getFlashChipSize() / 1024) + " KB");
    stLine("SRAM Size", String(ESP.getHeapSize() / 1024) + " KB");
    stLine("PSRAM Size", String(ESP.getPsramSize() / 1024) + " KB");
    stLine("MAC Address", WiFi.macAddress());
    stLine("mDNS", cfg.host + ".local");
    stLine("SDK Version", String(ESP.getSdkVersion()));
    stLine("Sketch Size", String(ESP.getSketchSize() / 1024) + " KB");
    stLine("Firmware Version", String(FW_VERSION));
    stLine("Firmware Build", fwVersion());
    stLine(T("License", "Лицензия"), T("GPL-3.0-only (details in the Docs tab)", "GPL-3.0-only (подробности на вкладке «Справка»)"));
    stLine("Compiled", String(__DATE__) + " " + __TIME__);
    stLine("Reset Reason", String((int)esp_reset_reason()));
    stLine("OTA", "ArduinoOTA, host " + cfg.host + ", no password");
    stLine("HX711 DOUT GPIO", String(cfg.dout));
    stLine("HX711 SCK GPIO", String(cfg.sck));
    out("</pre></div>");
}

void panelDoku() {
    out("<div class='tabpanel panel-doku'><div class='card'>"
        "<h3>" + String(T("Scale", "Весы")) + "</h3><p>" + String(T("Live weight, tare and calibration. Tare sets the current value to 0. To calibrate, place a known weight and enter its value.", "Живой вес, тара и калибровка. Тара обнуляет текущее значение. Для калибровки положите известный груз и введите его вес.")) + "</p>"
        "<h3>" + String(T("Measurement", "Измерение")) + "</h3><p>" + String(T("Pins, gain, averaging, unit, decimals, factor/offset (manually adjustable), stability band and plausibility range.", "Пины, усиление, усреднение, единицы, знаки после запятой, коэффициент/смещение (можно менять вручную), полоса стабильности и диапазон допустимости.")) + "</p>"
        "<h3>" + String(T("MQTT send", "MQTT отправка")) + "</h3><p>" + String(T("Broker settings, publish interval, send-on-change and all topics. Each topic can be disabled and renamed; the \"Last value\" column shows what was sent last. The broker can also be set via API without the form: ", "Настройки брокера, интервал публикации, отправка при изменении и все топики. Каждый топик можно отключить и переименовать; колонка «Последнее значение» показывает, что было отправлено. Брокер можно задать и через API без формы: ")) + "<code>curl -d \"broker=192.168.1.10&amp;port=1883\" http://&lt;IP&gt;/api/mqtt</code>" + String(T(" (GET returns broker, port and connection status).", " (GET возвращает брокер, порт и статус подключения).")) + "</p>"
        "<h3>" + String(T("MQTT receive", "MQTT приём")) + "</h3><p>" + String(T("Command topics for tare, calibration and restart.", "Командные топики для тары, калибровки и перезапуска.")) + "</p>"
        "<h3>WiFi</h3><p>" + String(T("Hostname and up to ", "Имя хоста и до ")) + String(MAX_WLAN) + String(T(" networks. Without a connection the device starts access point &ldquo;Scale-xxxxxx&rdquo; (address 192.168.4.1).", " сетей. Без подключения устройство поднимет точку доступа &ldquo;Scale-xxxxxx&rdquo; (адрес 192.168.4.1).")) + "</p>"
        "<h3>" + String(T("System", "Система")) + "</h3><p>" + String(T("NTP servers, time zone and language. Factory reset erases all settings.", "NTP-серверы, часовой пояс и язык. Сброс к заводским удаляет все настройки.")) + "</p>"
        "<h3>" + String(T("Status / Log / Info", "Статус / Лог / Инфо")) + "</h3><p>" + String(T("Read-only, for diagnostics. The log is in RAM only and is empty after restart. Firmware update via Arduino-OTA (hostname, no password).", "Только чтение, для диагностики. Лог хранится только в ОЗУ и очищается после перезапуска. Обновление прошивки через Arduino-OTA (имя хоста, без пароля).")) + "</p>"
        "<h3>" + String(T("Export / Import", "Экспорт / Импорт")) + "</h3><p>" + String(T("The arrows in the top right save all settings (without passwords) as a text file and load them back. Calibration factor and offset are included.", "Стрелки справа вверху сохраняют все настройки (без паролей) в текстовый файл и загружают их обратно. Коэффициент и смещение калибровки включены.")) + "</p>"
        "</div>");

    // Verkabelungsbild: die GPIO-Nummern im Bild sind die eingestellten Pins.
    // Wiring picture: the GPIO numbers in the picture are the configured pins.

    String svg = FPSTR(WIRING_SVG);
    svg.replace("GPIO 3 (DT)", "GPIO " + String(cfg.dout) + " (DT)");
    svg.replace("GPIO 4 (SCK)", "GPIO " + String(cfg.sck) + " (SCK)");
    out("<div class='card' style='max-width:900px'><h3>" + String(T("Wiring", "Подключение")) + "</h3><p>" + String(T("Connections of ESP32-C3, HX711 and the four load cells. The GPIO numbers in the picture are the pins configured in the Measurement tab.", "Подключение ESP32-C3, HX711 и четырёх тензодатчиков. Номера GPIO на схеме — это пины, заданные на вкладке «Измерение».")) + "</p>");
    out("<div style='background:#fff;border-radius:8px;padding:6px;overflow-x:auto'>" + svg + "</div></div>");

    // License and third-party software (content as THIRD_PARTY_LICENSES.md in the source)

    out("<div class='card' style='max-width:900px'><h3>" + String(T("License", "Лицензия")) + "</h3>"
        "<p>" + String(T("The scale firmware is licensed under the <b>GNU General Public License v3.0</b>. Source code, license text and ready builds are available at ", "Прошивка весов распространяется под лицензией <b>GNU General Public License v3.0</b>. Исходный код, текст лицензии и готовые сборки доступны на ")) +
        "<a href='https://github.com/holgiw/ESP32-Scale' target='_blank' rel='noopener'>github.com/holgiw/ESP32-Scale</a>. " +
        String(T("Modified versions may only be distributed together with the source code and under the same license.", "Модифицированные версии можно распространять только вместе с исходным кодом и под той же лицензией.")) + "</p>"
        "<h3>" + String(T("Third-party software", "Стороннее ПО")) + "</h3><p>" + String(T("The firmware includes parts of the following software. License texts are in <code>THIRD_PARTY_LICENSES.md</code> in the source.", "Прошивка включает части следующего ПО. Тексты лицензий находятся в <code>THIRD_PARTY_LICENSES.md</code> в исходниках.")) + "</p>"
        "<table><tr><th>" + String(T("Software", "ПО")) + "</th><th>" + String(T("License", "Лицензия")) + "</th><th>" + String(T("Use", "Использование")) + "</th></tr>"
        "<tr><td>arduino-esp32 (WiFi, WebServer, ArduinoOTA, Preferences, ESPmDNS)</td><td>LGPL-2.1+</td><td>Arduino core</td></tr>"
        "<tr><td>ESP-IDF (FreeRTOS, lwIP and other components)</td><td>Apache-2.0 / MIT / BSD</td><td>Core foundation</td></tr>"
        "<tr><td>PubSubClient, &copy; Nicholas O'Leary</td><td>MIT</td><td>MQTT client</td></tr></table>"
        "<p><small>" + String(T("Web UI, wiring diagram and HX711 driver are original code without external libraries, fonts or images.", "Веб-интерфейс, схема подключения и драйвер HX711 — собственный код без внешних библиотек, шрифтов или изображений.")) + "</small></p></div></div>");
}

const char TABJS[] PROGMEM = R"X(<script>
(function(){
var m=location.search.match(/[?&]tab=([a-z]+)/);
if(m){var el=document.getElementById('tab-'+m[1]);if(el)el.checked=true;}
var fl=document.getElementById('flash');if(fl)setTimeout(function(){fl.style.display='none';},5000);
// Hinweise ohne Fehler nach 5 s ausblenden, Fehler bleiben stehen
// Hide notes that are no errors after 5 s, errors stay
var noteT=null;
function showNote(ok,text){var b=document.getElementById('calRes');b.innerHTML='<div class="'+(ok?'okbox':'errbox')+'">'+(ok?'&#10004; ':'&#10008; ')+String(text).replace(/&/g,'&amp;').replace(/</g,'&lt;')+'</div>';if(noteT){clearTimeout(noteT);noteT=null;}if(ok)noteT=setTimeout(function(){b.innerHTML='';},5000);}
window.calib=function(btn){
 var v=document.getElementById('calW').value;
 act('/api/calibrate','w='+encodeURIComponent(v),(window.I18N.calConfirm1||'Calibrate with ')+v+' '+btn.getAttribute('data-unit')+(window.I18N.calConfirm2||'?'));
};
window.act=function(url,body,question){
 if(question&&!confirm(question))return;
 fetch(url,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:body}).then(function(r){return r.text();}).then(function(t){
  showNote(t.indexOf('OK')===0,t.replace(/^(OK|FAIL)\|?/,''));

  pollW(true);
 }).catch(function(){});
};
var pending=false;
function pollW(force){
 var tab=document.getElementById('tab-waage');
 if(!force&&(!tab||!tab.checked||document.hidden))return;
 fetch('/api/status',{cache:'no-store',signal:AbortSignal.timeout(4000)}).then(function(r){return r.json();}).then(function(s){
  if(window.waageOk)window.waageOk();
  document.getElementById('bigW').textContent=s.weightText;
  document.getElementById('rawV').textContent=s.raw;
  document.getElementById('offV').textContent=s.offset;
  document.getElementById('scaleV').textContent=s.scale;
  var d=document.getElementById('stDot');d.classList.toggle('ok',s.stable);d.classList.toggle('syncing',!s.stable);
  document.getElementById('stTxt').textContent=s.stable?(window.I18N.stable||'stable'):(window.I18N.unstable||'unstable');
  var hh=document.getElementById('hxHint');hh.style.display=(s.hx==='ok')?'none':'block';if(s.hxHint)hh.innerHTML=s.hxHint;
  if(window._seenMsg===undefined){window._seenMsg=true;window._lastMsg=s.msg;}
  if(s.msg&&s.msg!==window._lastMsg&&(s.msg.indexOf('OK|')===0||s.msg.indexOf('FAIL|')===0)){
    window._lastMsg=s.msg;showNote(s.msg.indexOf('OK')===0,s.msg.replace(/^(OK|FAIL)\|/,''));
  }
 }).catch(function(){if(window.waageFail)window.waageFail();});
}
setInterval(pollW,1000);
// WLAN-Scan / WiFi scan
function fillScan(list){
 document.querySelectorAll('.ssidsel').forEach(function(sel){
  sel.innerHTML='<option value="">'+(window.I18N.chooseNet||'-- Select network --')+'</option>';
  list.forEach(function(n){var o=document.createElement('option');o.value=n.ssid;o.textContent=n.ssid+' ('+n.rssi+' dBm) '+(n.open?'🔓':'🔒');sel.appendChild(o);});
 });
 var i=document.getElementById('scanInfo');if(i)i.textContent=list.length+(window.I18N.netsFound||' networks found');
}
function loadScan(){fetch('/api/scan').then(function(r){return r.json();}).then(function(d){if(d.scanning){setTimeout(loadScan,2000);}else fillScan(d.list);}).catch(function(){});}
window.scanNow=function(){fetch('/api/scan?start=1').then(function(){setTimeout(loadScan,2500);});};
loadScan();
// Log
var cb=document.getElementById('logAuto'),pre=document.getElementById('logContent'),er=document.getElementById('logErr'),btn=document.getElementById('logNow'),tm=null;
var st=null;try{st=localStorage.getItem('waageLogAuto');}catch(e){}
cb.checked=(st==='1');
function rl(){fetch('/log',{cache:'no-store'}).then(function(r){return r.text();}).then(function(t){er.classList.remove('show');pre.textContent=t;pre.scrollTop=pre.scrollHeight;}).catch(function(){er.classList.add('show');});}
function stopT(){if(tm){clearInterval(tm);tm=null;}}
function ap(){stopT();if(cb.checked&&!document.hidden)tm=setInterval(rl,10000);}
btn.addEventListener('click',rl);
cb.addEventListener('change',function(){try{localStorage.setItem('waageLogAuto',cb.checked?'1':'0');}catch(e){}if(cb.checked)rl();ap();});
document.addEventListener('visibilitychange',function(){if(document.hidden)stopT();else{if(cb.checked)rl();ap();}});
rl();ap();
})();
</script>)X";

void handleRoot() {
    server.sendHeader("Cache-Control", "no-store");
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html", "");
    pg = "";
    out("<!DOCTYPE html><html><head><meta charset='utf-8'><meta name='viewport' content='width=device-width,initial-scale=1'><title>" + String(T("Scale ", "Весы ")) + esc(cfg.host) + "</title><style>");
    out(FPSTR(CSS));
    for (int i = 0; i < NTABS; i++) {
        out(String("#tab-") + TABS[i].key + ":checked ~ .tabnav label[for='tab-" + TABS[i].key + "']{background:var(--accent);color:#1a1200;border-color:var(--accent);}");
        out(String("#tab-") + TABS[i].key + ":checked ~ .panel-" + TABS[i].key + "{display:block;}");
    }
    out("</style></head><body>");
    topbar();
    out("<noscript><p class='errbox'>" + String(T("JavaScript is required for parts of this page.", "Для работы части этой страницы нужен JavaScript.")) + "</p></noscript><main>");
    if (server.hasArg("msg")) {
        String m = server.arg("msg");
        String t = m == "saved" ? String(T("Saved", "Сохранено")) : m == "restart" ? String(T("Saved - restart required (hostname)", "Сохранено — требуется перезапуск (имя хоста)")) : "";
        if (t.length()) out("<div id='flash' class='okbox'>&#10004; " + t + "</div>");
    }
    for (int i = 0; i < NTABS; i++) out(String("<input type='radio' name='tabs' id='tab-") + TABS[i].key + "' class='tabctrl'" + (i == 0 ? " checked" : "") + ">");
    out("<div class='tabnav'>");
    for (int i = 0; i < NTABS; i++) out(String("<label for='tab-") + TABS[i].key + "'>" + tabLabel(i) + "</label>");
    out("</div>");
    panelWaage(); panelMessung(); panelMqtt(); panelEmpfang(); panelWlan(); panelSystem();
    panelStatus(); panelLog(); panelInfo(); panelDoku();
    out("</main>");
    out("<script>window.I18N={"
        "stable:'" + String(T("stable","стабильно")) + "',unstable:'" + String(T("unstable","нестабильно")) + "',"
        "tareConfirm:'" + String(T("Run tare now? The scale must be empty.", "Выполнить тару сейчас? Весы должны быть пустыми.")) + "',"
        "calConfirm1:'" + String(T("Calibrate with ", "Калибровать с ")) + "',calConfirm2:'" + String(T("?\\nThe weight must be on the scale now. The previous calibration will be overwritten.", "?\\nГруз должен сейчас лежать на весах. Предыдущая калибровка будет перезаписана.")) + "',"
        "netsFound:'" + String(T(" networks found", " сетей найдено")) + "',chooseNet:'" + String(T("-- Select network --", "-- Выберите сеть --")) + "',"
        "importConfirm:'" + String(T("Import settings from \\\"", "Импортировать настройки из \\\"")) + "',importConfirm2:'" + String(T("\\\"?\\nExisting settings will be overwritten, passwords will remain unchanged.", "\\\"?\\nСуществующие настройки будут перезаписаны, пароли останутся без изменений.")) + "',"
        "importFailed:'" + String(T("Import failed", "Ошибка импорта")) + "'};</script>");
    out(FPSTR(TOPJS));
    out(FPSTR(TABJS));
    out("</body></html>");
    outFlush();
    server.sendContent("");
}

// ------------------------------------------------------------------ Web: API / Aktionen
void handleStatusApi() {
    server.sendHeader("Cache-Control", "no-store");
    String hx = hxState(), mqs = mqState(), tm = timeState();
    String j = "{\"version\":\"" + fwVersion() + "\",\"hx\":\"" + hx + "\",\"weightPresent\":" + (hxConfirmed ? "true" : "false") + ",\"hxTitle\":\"" + hxTitleText("HX711", hx) + "\",\"hxDetail\":\"" + hxDetail() + "\",\"hxHint\":\"" + hxHintText() + "\"";
    j += ",\"mq\":\"" + mqs + "\",\"mqPresent\":" + (mqEver ? "true" : "false") + ",\"mqTitle\":\"" + dotText("MQTT", mqs) + "\"";
    j += ",\"time\":\"" + tm + "\",\"timeTitle\":\"" + dotText("Zeit", tm) + "\"";
    j += ",\"weightText\":\"" + jesc(weightText()) + "\",\"datetime\":\"" + dateTimeText() + "\"";
    j += ",\"raw\":\"" + fmtNum(avgRaw, 0) + "\",\"offset\":\"" + fmtNum(cfg.offset, 0) + "\",\"scale\":\"" + fmtNum(cfg.scale, 4) + "\"";
    j += ",\"stable\":" + String(isStable() ? "true" : "false") + ",\"msg\":\"" + jesc(actionMsg) + "\"}";
    server.send(200, "application/json", j);
}

void handleScanApi() {
    server.sendHeader("Cache-Control", "no-store");
    if (server.hasArg("start")) { wifiScanStart(); server.send(200, "application/json", "{\"scanning\":true}"); return; }
    int n = WiFi.scanComplete();
    if (n == WIFI_SCAN_RUNNING) { server.send(200, "application/json", "{\"scanning\":true}"); return; }
    if (n < 0) { wifiScanStart(); server.send(200, "application/json", "{\"scanning\":true}"); return; }
    String j = "{\"scanning\":false,\"list\":[";
    for (int i = 0; i < n && i < 20; i++) {
        if (i) j += ",";
        j += "{\"ssid\":\"" + jesc(WiFi.SSID(i)) + "\",\"rssi\":" + String(WiFi.RSSI(i)) + ",\"open\":" + (WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "true" : "false") + "}";
    }
    j += "]}";
    server.send(200, "application/json", j);
}

// Schutz gegen fremde Webseiten (CSRF): ein Browser sendet bei POSTs von anderen Seiten einen abweichenden Origin
// Protection against other web pages (CSRF): a browser sends a different Origin with POSTs from other pages

bool originOk() {
    String o = server.header("Origin");
    if (!o.length()) return true;
    String h = server.hostHeader();
    return o == "http://" + h || o == "https://" + h;
}
#define NEED_SAME_ORIGIN() if (!originOk()) { server.send(403, "text/plain", String("FAIL|") + T("Request from foreign origin rejected", "Запрос с чужого сайта отклонён")); return; }

void handleSave() {
    NEED_SAME_ORIGIN()
    String sect = server.arg("sect"), tab = server.arg("tab");
    bool hostChanged = false;
    if (sect == "messung") {
        if (server.hasArg("dout") && server.hasArg("sck")) {
            int d = server.arg("dout").toInt(), s = server.arg("sck").toInt();
            if (validPin(d) && validPin(s) && d != s) { cfg.dout = d; cfg.sck = s; }
        }
        int g = server.arg("gain").toInt(); cfg.gain = (g == 32 || g == 64) ? g : 128;
        cfg.navg = constrain((int)server.arg("navg").toInt(), 1, MAX_RING);
        String u = server.arg("unit"); u.trim(); cfg.unit = u.length() ? u : "kg";
        cfg.dec = constrain((int)server.arg("dec").toInt(), 0, 4);
        if (server.arg("scale") != server.arg("scale_o")) { double sc = parseNum(server.arg("scale"), cfg.scale); cfg.scale = (sc == 0) ? 1.0 : sc; }
        if (server.arg("offset") != server.arg("offset_o")) cfg.offset = parseNum(server.arg("offset"), cfg.offset);
        cfg.band = (float)parseNum(server.arg("band"), cfg.band);
        cfg.minw = (float)parseNum(server.arg("minw"), cfg.minw);
        cfg.maxw = (float)parseNum(server.arg("maxw"), cfg.maxw);
        hxBegin();
    } else if (sect == "mqtt") {
        cfg.mqHost = server.arg("mqhost"); cfg.mqHost.trim();
        int p = server.arg("mqport").toInt(); cfg.mqPort = (p > 0 && p < 65536) ? p : 1883;
        cfg.mqUser = server.arg("mquser");
        if (server.arg("mqpass").length()) cfg.mqPass = server.arg("mqpass");
        cfg.mqId = server.arg("mqid");
        cfg.retain = server.hasArg("retain");
        cfg.pubInt = constrain((int)server.arg("pubint").toInt(), 0, 65535);
        cfg.thr = (float)parseNum(server.arg("thr"), 0);
        cfg.infoInt = constrain((int)server.arg("infoint").toInt(), 0, 65535);
        for (int i = 0; i < NPUB; i++) { cfg.pEn[i] = server.hasArg("pe" + String(i)); cfg.pTopic[i] = server.arg("pt" + String(i)); }
        fixTopics();
        mqttReconnect();
    } else if (sect == "empfang") {
        for (int i = 0; i < NSUB; i++) { cfg.cEn[i] = server.hasArg("ce" + String(i)); cfg.cTopic[i] = server.arg("ct" + String(i)); }
        fixTopics();
        mqttReconnect();
    } else if (sect == "wlan") {
        String ns[MAX_WLAN], np[MAX_WLAN]; int c = 0;
        for (int i = 0; i < MAX_WLAN; i++) {
            String s = server.arg("ws" + String(i)); s.trim();
            if (!s.length()) continue;
            String p = server.arg("wp" + String(i));
            if (!p.length() && s == cfg.wSsid[i]) p = cfg.wPass[i];
            ns[c] = s; np[c] = p; c++;
        }
        for (int i = 0; i < MAX_WLAN; i++) { cfg.wSsid[i] = i < c ? ns[i] : ""; cfg.wPass[i] = i < c ? np[i] : ""; }

        // Hostname nur uebernehmen, wenn das Feld mitgesendet wurde (eine alte, noch offene Seite hat es nicht)
        // Take the host name only if the field was sent (an old page that is still open does not have it)

        if (server.hasArg("host")) {
            String h = cleanHost(server.arg("host"));
            hostChanged = (h != cfg.host);
            cfg.host = h;
        }
    } else if (sect == "system") {
        cfg.ntp1 = server.arg("ntp1"); cfg.ntp1.trim(); if (!cfg.ntp1.length()) cfg.ntp1 = "pool.ntp.org";
        cfg.ntp2 = server.arg("ntp2"); cfg.ntp2.trim();
        cfg.tz = server.arg("tz"); cfg.tz.trim(); if (!cfg.tz.length()) cfg.tz = "UTC0";
        String lg = server.arg("lang"); lg.trim();
        if (lg == "ru") cfg.lang = LANG_RU; else if (lg == "en") cfg.lang = LANG_EN;
        ntpDirty = true;
    }
    saveConfig();
    logLine("[CFG] Saved section '" + sect + "'");
    if (!tab.length()) tab = "waage";
    server.sendHeader("Location", "/?tab=" + tab + "&msg=" + (hostChanged ? "restart" : "saved"));
    server.send(303);
}

void handleExport() {
    String t = "# Scale settings export (passwords omitted)\n";
    t += "host=" + cfg.host + "\n";
    for (int i = 0; i < MAX_WLAN; i++) if (cfg.wSsid[i].length()) t += "wlan" + String(i) + "_ssid=" + cfg.wSsid[i] + "\n";
    t += "mqtt_host=" + cfg.mqHost + "\nmqtt_port=" + String(cfg.mqPort) + "\nmqtt_user=" + cfg.mqUser + "\nmqtt_clientid=" + cfg.mqId + "\n";
    t += "mqtt_retain=" + String(cfg.retain) + "\npublish_interval_s=" + String(cfg.pubInt) + "\npublish_threshold=" + String(cfg.thr) + "\ninfo_interval_s=" + String(cfg.infoInt) + "\n";
    for (int i = 0; i < NPUB; i++) t += String("pub_") + PUB[i].key + "=" + (cfg.pEn[i] ? "on " : "off ") + cfg.pTopic[i] + "\n";
    for (int i = 0; i < NSUB; i++) t += String("sub_") + SUB[i].key + "=" + (cfg.cEn[i] ? "on " : "off ") + cfg.cTopic[i] + "\n";
    t += "hx711_dout=" + String(cfg.dout) + "\nhx711_sck=" + String(cfg.sck) + "\nhx711_gain=" + String(cfg.gain) + "\naverage=" + String(cfg.navg) + "\n";
    t += "unit=" + cfg.unit + "\ndecimals=" + String(cfg.dec) + "\nscale=" + fmtNum(cfg.scale, 6) + "\noffset=" + fmtNum(cfg.offset, 1) + "\n";
    t += "stable_band=" + String(cfg.band) + "\nrange_min=" + String(cfg.minw) + "\nrange_max=" + String(cfg.maxw) + "\n";
    t += "ntp1=" + cfg.ntp1 + "\nntp2=" + cfg.ntp2 + "\ntimezone=" + cfg.tz + "\n";
    server.sendHeader("Content-Disposition", "attachment; filename=\"waage-settings.txt\"");
    server.send(200, "text/plain", t);
}

// Einstellungen aus einer Exportdatei einlesen (key=value je Zeile). Passwoerter bleiben unveraendert,
// WLAN-Passwoerter nur bei gleicher SSID. Hostname gilt nach einem Neustart.
// Read settings from an export file (key=value per line). Passwords stay unchanged, WiFi passwords only
// for the same SSID. The host name applies after a restart.

void handleImport() {
    NEED_SAME_ORIGIN()
    String body = server.arg("plain");
    if (body.indexOf("settings export") < 0) { server.send(200, "text/plain", String("FAIL|") + T("This is not a scale export file.", "Это не файл экспорта настроек весов.")); return; }
    int n = 0;
    bool hostChanged = false, wlanSeen = false;
    String newSsid[MAX_WLAN]; int nw = 0;
    int impDout = cfg.dout, impSck = cfg.sck;
    bool haveDout = false, haveSck = false;
    int pos = 0;
    while (pos < (int)body.length()) {
        int e = body.indexOf('\n', pos);
        if (e < 0) e = body.length();
        String line = body.substring(pos, e);
        pos = e + 1;
        line.trim();
        if (!line.length() || line[0] == '#') continue;
        int eq = line.indexOf('=');
        if (eq < 1) continue;
        String k = line.substring(0, eq), v = line.substring(eq + 1);
        k.trim(); v.trim();
        bool ok = true;
        if (k == "host") { String h = cleanHost(v); hostChanged = (h != cfg.host); cfg.host = h; }
        else if (k.startsWith("wlan") && k.endsWith("_ssid")) { wlanSeen = true; if (nw < MAX_WLAN && v.length()) newSsid[nw++] = v; }
        else if (k == "mqtt_host") cfg.mqHost = v;
        else if (k == "mqtt_port") { int p = v.toInt(); cfg.mqPort = (p > 0 && p < 65536) ? p : 1883; }
        else if (k == "mqtt_user") cfg.mqUser = v;
        else if (k == "mqtt_clientid") cfg.mqId = v;
        else if (k == "mqtt_retain") cfg.retain = (v == "1");
        else if (k == "publish_interval_s") cfg.pubInt = constrain((int)v.toInt(), 0, 65535);
        else if (k == "publish_threshold") cfg.thr = (float)parseNum(v, 0);
        else if (k == "info_interval_s") cfg.infoInt = constrain((int)v.toInt(), 0, 65535);
        else if (k.startsWith("pub_") || k.startsWith("sub_")) {
            bool pub = k.startsWith("pub_");
            String key = k.substring(4);
            int sp = v.indexOf(' ');
            bool en = v.startsWith("on");
            String topic = sp >= 0 ? v.substring(sp + 1) : String("");
            topic.trim();
            ok = false;
            if (pub) { for (int i = 0; i < NPUB; i++) if (key == PUB[i].key) { cfg.pEn[i] = en; cfg.pTopic[i] = topic; ok = true; } }
            else { for (int i = 0; i < NSUB; i++) if (key == SUB[i].key) { cfg.cEn[i] = en; cfg.cTopic[i] = topic; ok = true; } }
        }
        else if (k == "hx711_dout") { impDout = v.toInt(); haveDout = true; }
        else if (k == "hx711_sck") { impSck = v.toInt(); haveSck = true; }
        else if (k == "hx711_gain") { int g = v.toInt(); cfg.gain = (g == 32 || g == 64) ? g : 128; }
        else if (k == "average") cfg.navg = constrain((int)v.toInt(), 1, MAX_RING);
        else if (k == "unit") cfg.unit = v.length() ? v : String("kg");
        else if (k == "decimals") cfg.dec = constrain((int)v.toInt(), 0, 4);
        else if (k == "scale") { double sc = parseNum(v, 1.0); cfg.scale = (sc == 0) ? 1.0 : sc; }
        else if (k == "offset") cfg.offset = parseNum(v, 0);
        else if (k == "stable_band") cfg.band = (float)parseNum(v, cfg.band);
        else if (k == "range_min") cfg.minw = (float)parseNum(v, cfg.minw);
        else if (k == "range_max") cfg.maxw = (float)parseNum(v, cfg.maxw);
        else if (k == "ntp1") cfg.ntp1 = v.length() ? v : String("pool.ntp.org");
        else if (k == "ntp2") cfg.ntp2 = v;
        else if (k == "timezone") cfg.tz = v.length() ? v : String("UTC0");
        else ok = false;
        if (ok) n++;
    }

    // Beide Pins gemeinsam pruefen, damit auch ein Tausch von DT und SCK moeglich ist
    // Check both pins together so swapping DT and SCK is possible

    if ((haveDout || haveSck) && validPin(impDout) && validPin(impSck) && impDout != impSck) { cfg.dout = impDout; cfg.sck = impSck; }
    if (wlanSeen) {
        String oldS[MAX_WLAN], oldP[MAX_WLAN];
        for (int i = 0; i < MAX_WLAN; i++) { oldS[i] = cfg.wSsid[i]; oldP[i] = cfg.wPass[i]; cfg.wSsid[i] = ""; cfg.wPass[i] = ""; }
        for (int i = 0; i < nw; i++) {
            cfg.wSsid[i] = newSsid[i];
            for (int j = 0; j < MAX_WLAN; j++) if (oldS[j] == newSsid[i]) cfg.wPass[i] = oldP[j];
        }
    }
    fixTopics();
    saveConfig();
    hxBegin();
    mqttReconnect();
    ntpDirty = true;
    logLine("[CFG] Imported " + String(n) + " settings");
    server.send(200, "text/plain", "OK|" + String(n) + T(" values imported.", " значений импортировано.") + (hostChanged ? T(" The hostname takes effect after restart.", " Имя хоста вступит в силу после перезапуска.") : ""));
}

// HTTP-API: MQTT-Broker und Port von aussen lesen und setzen, ohne das ganze Einstellungsformular zu senden.
//   GET  /api/mqtt                           -> {"broker":"...","port":1883,"connected":true}
//   POST /api/mqtt  broker=<host> [port=<n>]  -> setzt nur die genannten Werte, Antwort wie GET
// HTTP API: read and set the MQTT broker and port from outside without sending the whole settings form.

String apiMqttJson() {
    return "{\"broker\":\"" + jesc(cfg.mqHost) + "\",\"port\":" + String(cfg.mqPort) + ",\"connected\":" + (mq.connected() ? "true" : "false") + "}";
}

void handleApiMqtt() {
    server.sendHeader("Cache-Control", "no-store");
    if (server.method() == HTTP_POST) {
        NEED_SAME_ORIGIN()
        bool setB = server.hasArg("broker"), setP = server.hasArg("port");
        String b = server.arg("broker"); b.trim();
        String ps = server.arg("port"); ps.trim();
        if (setB && (!b.length() || b.length() > 63)) { server.send(400, "application/json", "{\"error\":\"broker invalid\"}"); return; }
        long p = ps.toInt();
        bool digits = ps.length() > 0;
        for (size_t i = 0; i < ps.length(); i++) if (ps[i] < '0' || ps[i] > '9') digits = false;
        if (setP && (!digits || p < 1 || p > 65535)) { server.send(400, "application/json", "{\"error\":\"port invalid\"}"); return; }
        if (setB) cfg.mqHost = b;
        if (setP) cfg.mqPort = (uint16_t)p;
        if (setB || setP) {

            // Nur diese beiden Schluessel schreiben, gleiche Schluessel und Typen wie das Formular
            // Write only these two keys, same keys and types as the form

            prefs.begin("waage", false);
            prefs.putString("mqhost", cfg.mqHost);
            prefs.putUShort("mqport", cfg.mqPort);
            prefs.end();
            logLine("[MQTT] Broker set via API: " + cfg.mqHost + ":" + String(cfg.mqPort));
            if (!apMode) mqttReconnect();
        }
    }
    server.send(200, "application/json", apiMqttJson());
}

void setupRoutes() {
    static const char* hdrKeys[] = { "Origin" };
    server.collectHeaders(hdrKeys, 1);
    server.on("/api/mqtt", handleApiMqtt);
    server.on("/import", HTTP_POST, handleImport);
    server.on("/", HTTP_GET, handleRoot);
    server.on("/save", HTTP_POST, handleSave);
    server.on("/api/status", HTTP_GET, handleStatusApi);
    server.on("/api/topbarStatus", HTTP_GET, handleStatusApi);
    server.on("/api/scan", HTTP_GET, handleScanApi);
    server.on("/api/tare", HTTP_POST, []() { NEED_SAME_ORIGIN() doTare(); server.send(200, "text/plain", String("OK|") + T("Tare started", "Тарирование запущено")); });
    server.on("/api/calibrate", HTTP_POST, []() {
        NEED_SAME_ORIGIN()
        double w = parseNum(server.arg("w"), 0);
        if (w <= 0) { server.send(200, "text/plain", String("FAIL|") + T("Please enter a weight greater than 0", "Введите вес больше 0")); return; }
        doCal(w); server.send(200, "text/plain", String("OK|") + T("Calibration started", "Калибровка запущена"));
    });
    server.on("/log", HTTP_GET, []() { server.sendHeader("Cache-Control", "no-store"); server.send(200, "text/plain; charset=utf-8", logBuf); });
    server.on("/export", HTTP_GET, handleExport);
    server.on("/restart", HTTP_POST, []() { NEED_SAME_ORIGIN() server.send(200, "text/plain", "OK"); restartAt = millis() + 500; });
    server.on("/factory", HTTP_POST, []() {
        NEED_SAME_ORIGIN()
        prefs.begin("waage", false); prefs.clear(); prefs.end();
        server.send(200, "text/html", "<html><body style='background:#10151a;color:#e8edf2;font-family:sans-serif;text-align:center'><h2>" + String(T("Reset - restarting ...", "Сброс — перезапуск ...")) + "</h2><script>setTimeout(function(){location.href='/';},6000)</script></body></html>");
        restartAt = millis() + 800;
    });
    server.on("/favicon.ico", HTTP_GET, []() {
        server.sendHeader("Cache-Control", "public, max-age=86400");
        server.send(200, "image/svg+xml",
            "<svg xmlns='http://www.w3.org/2000/svg' viewBox='0 0 32 32'><circle cx='16' cy='16' r='14' fill='#10151a' stroke='#f5a623' stroke-width='2.5'/>"
            "<line x1='16' y1='16' x2='16' y2='7' stroke='#f5a623' stroke-width='2.5' stroke-linecap='round'/><line x1='16' y1='16' x2='21' y2='16' stroke='#f5a623' stroke-width='2.5' stroke-linecap='round'/></svg>");
    });
    server.onNotFound([]() { server.sendHeader("Location", "/"); server.send(302); });
}

// ------------------------------------------------------------------ OTA
void setupOta() {
    ArduinoOTA.setHostname(cfg.host.c_str());
    ArduinoOTA.onStart([]() { otaInProgress = true; otaStartMillis = millis(); logLine("[OTA] Start"); });
    ArduinoOTA.onEnd([]() { otaInProgress = false; logLine("[OTA] End"); });
    ArduinoOTA.onProgress([](unsigned int p, unsigned int t) { esp_task_wdt_reset(); });
    ArduinoOTA.onError([](ota_error_t e) { otaInProgress = false; logLine("[OTA] Error " + String((int)e)); });
    ArduinoOTA.begin();
}

// ------------------------------------------------------------------ USB-Einrichtung
// Befehle von flashESP.bat ueber USB: WAAGE INFO | WAAGE WIFI <ssid-hex> <pass-hex> | WAAGE RESTART
// Commands from flashESP.bat via USB: WAAGE INFO | WAAGE WIFI <ssid-hex> <pass-hex> | WAAGE RESTART

String hexDecode(const String& h) {
    String o;
    for (size_t i = 0; i + 1 < h.length(); i += 2) o += (char)strtol(h.substring(i, i + 2).c_str(), nullptr, 16);
    return o;
}

void handleSerialLine(String line) {
    line.trim();
    if (!line.startsWith("WAAGE ")) return;
    if (line == "WAAGE INFO") {
        Serial.println("WAAGE OK INFO " + cfg.host);
    } else if (line.startsWith("WAAGE WIFI ")) {
        int sp = line.indexOf(' ', 11);
        String ssid = hexDecode(sp < 0 ? line.substring(11) : line.substring(11, sp));
        String pass = sp < 0 ? String("") : hexDecode(line.substring(sp + 1));
        if (!ssid.length() || ssid.length() > 32 || pass.length() > 63) { Serial.println("WAAGE ERROR WIFI"); return; }

        // Netz an Position 0, gleiche SSID wird ersetzt
        // network goes to slot 0, same SSID is replaced

        String ns[MAX_WLAN], np[MAX_WLAN]; int c = 1;
        ns[0] = ssid; np[0] = pass;
        for (int i = 0; i < MAX_WLAN && c < MAX_WLAN; i++) {
            if (cfg.wSsid[i].length() && cfg.wSsid[i] != ssid) { ns[c] = cfg.wSsid[i]; np[c] = cfg.wPass[i]; c++; }
        }
        for (int i = 0; i < MAX_WLAN; i++) { cfg.wSsid[i] = ns[i]; cfg.wPass[i] = np[i]; }
        saveConfig();
        logLine("[CFG] WiFi '" + ssid + "' set via USB");
        Serial.println("WAAGE OK WIFI");
    } else if (line == "WAAGE RESTART") {
        Serial.println("WAAGE OK RESTART");
        restartAt = millis() + 1000;
    } else {
        Serial.println("WAAGE ERROR UNKNOWN");
    }
}

void serialLoop() {
    static String buf;
    while (Serial.available()) {
        char ch = (char)Serial.read();
        if (ch == '\n') { handleSerialLine(buf); buf = ""; }
        else if (buf.length() < 300) buf += ch;
        else buf = "";
    }
}

// ------------------------------------------------------------------ Arduino
void setup() {

    // Takt 80 MHz reicht fuer WLAN, HX711 und Web-UI und spart Strom (unabhaengig von der Board-Einstellung)
    // 80 MHz is enough for WiFi, HX711 and web UI and saves power (independent of the board setting)

    setCpuFrequencyMhz(80);
    Serial.begin(115200);
    delay(300);
    esp_task_wdt_config_t twdt = { .timeout_ms = 20000, .idle_core_mask = 0, .trigger_panic = true };
    esp_task_wdt_reconfigure(&twdt);
    esp_task_wdt_add(NULL);

    loadConfig();
    logLine("[BOOT] Scale " + String(FW_VERSION) + " host " + cfg.host);
    hxBegin();

    WiFi.persistent(false);
    WiFi.setHostname(cfg.host.c_str());
    WiFi.mode(WIFI_STA);
    wifiScanStart();
    for (int i = 0; i < 100 && WiFi.scanComplete() == WIFI_SCAN_RUNNING; i++) { esp_task_wdt_reset(); delay(100); }
    int n = WiFi.scanComplete();
    logLine("[WiFi] found " + String(n < 0 ? 0 : n) + " WiFi networks");
    wifiConnectBest();
    if (WiFi.status() != WL_CONNECTED) startAP();

    wifiClient.setConnectionTimeout(1500);
    mq.setBufferSize(512);
    mq.setSocketTimeout(3);
    mq.setCallback(mqttCallback);

    setupRoutes();
    server.begin();
    setupOta();
    logLine("[HTTP] Web server started");
}

void loop() {
    esp_task_wdt_reset();
    ArduinoOTA.handle();
    if (otaInProgress) {
        if (millis() - otaStartMillis > OTA_TIMEOUT_MS) ESP.restart();
        return;
    }
    server.handleClient();
    serialLoop();
    hxLoop();
    hxPendingTimeout();
    wifiLoop();
    mqttLoop();
    if (restartAt && millis() > restartAt) { delay(100); ESP.restart(); }
    delay(2);
}
