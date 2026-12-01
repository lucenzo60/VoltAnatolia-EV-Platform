/*
 * VoltAnatolia - Özgün 4-Köşe Bağımsız Air Süspansiyon ECU (ESP32 Slave Brain)
 * ----------------------------------------------------------------------------
 * Donanım Mimarisi (Vibe-Guard Güvenli Pin Ataması - 0 Çakışma / Non-Strapping):
 * - 4x Rotatif/Hall Yükseklik Sensörü (ADC1, 10kΩ/20kΩ Bölücülü):
 *     GPIO 32 (FL), GPIO 33 (FR), GPIO 34 (RL), GPIO 35 (RR)
 * - 1x Hava Tankı Basınç Sensörü G1/4" 0-10 Bar (ADC1, 10kΩ/20kΩ Bölücülü):
 *     GPIO 36 (VP) [0.5V - 4.5V sensör -> 0.33V - 3.0V ESP32 ADC]
 * - 8x Solenoid Valf Rölesi (4x Inflate + 4x Deflate, Active-LOW):
 *     FL_IN: 16, FL_EX: 17 | FR_IN: 18, FR_EX: 19 | RL_IN: 21, RL_EX: 22 | RR_IN: 23, RR_EX: 25
 * - 1x Ana Kompresör Kontaktör Rölesi: GPIO 26
 * - Haberleşme:
 *     1) Raspberry Pi 5 Ana Kokpit ile UART/JSON (115200 baud)
 *     2) Harici ESP32-C3 El Kumandası ile Şifreli/İmzalı ESP-NOW (0xA1 Magic + XOR Checksum)
 */

#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include <WiFi.h>
#include <esp_idf_version.h>
#include <esp_now.h>
#include <esp_task_wdt.h>
#include <string.h>
#include <stdlib.h>

// ======================== ADC1 GÜVENLİ SENSÖR PİNLERİ ========================
#define PIN_HEIGHT_FL   32
#define PIN_HEIGHT_FR   33
#define PIN_HEIGHT_RL   34
#define PIN_HEIGHT_RR   35
#define PIN_TANK_PRESS  36

// ======================== 8-KANAL VALF & KOMPRESÖR PİNLERİ ===================
#define PIN_VALVE_FL_IN 16
#define PIN_VALVE_FL_EX 17
#define PIN_VALVE_FR_IN 18
#define PIN_VALVE_FR_EX 19
#define PIN_VALVE_RL_IN 21
#define PIN_VALVE_RL_EX 22
#define PIN_VALVE_RR_IN 23
#define PIN_VALVE_RR_EX 25
#define PIN_COMPRESSOR  26

// Röle kartı Active-LOW ise LOW=Açık, HIGH=Kapalı (Boot glitch önleme için önce digitalWrite!)
#define RELAY_ON  LOW
#define RELAY_OFF HIGH

// ======================== GÜVENLİK VE KORUMA LİMİTLERİ =======================
#define SPEED_LOCK_KMH         10.0f
#define COMPRESSOR_MAX_RUN_MS  90000UL
#define COMPRESSOR_LOCKOUT_MS  180000UL
#define VALVE_MAX_OPEN_MS      3500UL
#define VALVE_COOLDOWN_MS      5000UL

// İsteğe bağlı pit MAC kilidi (1 yapıldığında sadece ALLOWED_REMOTE_MAC kabul edilir)
#define LOCK_REMOTE_MAC 0
const uint8_t ALLOWED_REMOTE_MAC[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};

#define REMOTE_MAGIC   0xA1
#define REMOTE_VERSION 0x01

// ======================== ESP-NOW PAKET YAPILARI =============================
typedef struct __attribute__((packed)) {
  uint8_t magic;         // 0xA1
  uint8_t version;       // 0x01
  uint8_t seq;           // Paket sayacı
  uint8_t cmd_type;      // 1: PRESET, 2: CORNER_ADJ, 3: AXLE_ADJ, 4: AUTO_TOGGLE
  uint8_t target_id;     // Preset ID (0..5), Köşe ID (0..3) veya Aks ID (0:Ön, 1:Arka)
  int8_t  delta_mm;      // Manuel +/- mm değişim
  uint8_t checksum;      // İlk 6 baytın XOR toplamı
} AirRemoteCmdPacket;

typedef struct __attribute__((packed)) {
  uint8_t active_preset;
  uint8_t heights_mm[4]; // FL, FR, RL, RR
  uint8_t targets_mm[4];
  uint8_t tank_bar_x10;  // Örn: 84 -> 8.4 Bar
  uint8_t compressor_on;
  uint8_t valve_mask;    // Bitmask: aktif valfler
} AirTelemetryPacket;

// ======================== DURUM DEĞİŞKENLERİ =================================
static portMUX_TYPE airMux = portMUX_INITIALIZER_UNLOCKED;

float curHeightMM[4]    = {125.0f, 125.0f, 140.0f, 140.0f};
float targetHeightMM[4] = {125.0f, 125.0f, 140.0f, 140.0f};
bool  heightSensorFault[4] = {false, false, false, false};

float tankBar           = 8.4f;
bool  tankSensorFault   = false;
float vehicleSpeedKmh   = 0.0f;
float imuLatG           = 0.0f;
float imuRollDeg        = 0.0f;
unsigned long lastImuRxMs = 0;

bool  compressorActive  = false;
bool  compressorLockout = false;
unsigned long compOnSinceMs       = 0;
unsigned long compLockoutUntilMs  = 0;

unsigned long valveOpenSinceMs[4]     = {0, 0, 0, 0};
unsigned long valveCooldownUntilMs[4] = {0, 0, 0, 0};

bool  autoAeroEnabled   = true;
bool  autoAeroLoweredToRace = false;
uint8_t currentPreset   = 2; // 0:SLAMMED, 1:RACE, 2:STREET, 3:LIFT, 4:SQUAT, 5:AERO_LOW
uint8_t activeValveMask = 0;
uint8_t lastRemoteMac[6] = {0};
bool    hasRemotePeer    = false;

// 2-Noktali Kose Kalibrasyonu + Kalici NVS Hafizasi
Preferences airPrefs;
float calMinV[4]         = {0.5f, 0.5f, 0.5f, 0.5f};
float calMaxV[4]         = {4.5f, 4.5f, 4.5f, 4.5f};
float lastRawSensorV[4]  = {2.5f, 2.5f, 2.5f, 2.5f};
bool  calActive          = false;
uint8_t nvsSavedPreset   = 2;
bool  nvsSavedAuto       = true;
unsigned long presetDirtySinceMs = 0;

WiFiServer airOtaServer(8082);
bool  airOtaActive       = false;
unsigned long airOtaStartMs = 0;
#ifndef AIR_OTA_TOKEN_STR
#define AIR_OTA_TOKEN_STR "CHANGE_ME_OTA_TOKEN"
#endif
const char* AIR_OTA_TOKEN = AIR_OTA_TOKEN_STR;

const int PIN_IN[4] = {PIN_VALVE_FL_IN, PIN_VALVE_FR_IN, PIN_VALVE_RL_IN, PIN_VALVE_RR_IN};
const int PIN_EX[4] = {PIN_VALVE_FL_EX, PIN_VALVE_FR_EX, PIN_VALVE_RL_EX, PIN_VALVE_RR_EX};
const int PIN_ADC[4]= {PIN_HEIGHT_FL,   PIN_HEIGHT_FR,   PIN_HEIGHT_RL,   PIN_HEIGHT_RR};

// infotainment/air_suspension.py ile 1:1 senkron 6 hazır yükseklik profili
const float PRESET_TABLE[6][4] = {
  { 45.0f,  45.0f,  50.0f,  50.0f}, // 0: SLAMMED (PARK)
  { 85.0f,  85.0f, 115.0f, 115.0f}, // 1: RACE (AERO RAKE)
  {125.0f, 125.0f, 140.0f, 140.0f}, // 2: STREET (STANDART)
  {165.0f, 165.0f, 170.0f, 170.0f}, // 3: LIFT (KASİS)
  {120.0f, 120.0f, 105.0f, 105.0f}, // 4: SQUAT (LAUNCH >= 100mm Yasal Sınır)
  {102.0f, 102.0f, 108.0f, 108.0f}  // 5: AERO_LOW (NOS 10.2cm Aero)
};

static uint8_t calcPacketChecksum(const AirRemoteCmdPacket &pkt) {
  const uint8_t *raw = (const uint8_t *)&pkt;
  uint8_t x = 0;
  for (int i = 0; i < 6; i++) {
    x ^= raw[i];
  }
  return x;
}

void applyPreset(uint8_t p) {
  if (p >= 6) return;
  if (currentPreset != p) {
    presetDirtySinceMs = millis();
  }
  currentPreset = p;
  for (int i = 0; i < 4; i++) {
    targetHeightMM[i] = PRESET_TABLE[p][i];
  }
}

void loadAirNvs() {
  if (!airPrefs.begin("volt_air", false)) return;
  bool anyCustom = false;
  for (int i = 0; i < 4; i++) {
    char kMin[12], kMax[12];
    snprintf(kMin, sizeof(kMin), "cmin%d", i);
    snprintf(kMax, sizeof(kMax), "cmax%d", i);
    float mn = airPrefs.getFloat(kMin, 0.5f);
    float mx = airPrefs.getFloat(kMax, 4.5f);
    if (mn >= 0.25f && mx <= 4.85f && (mx - mn) >= 0.5f) {
      calMinV[i] = mn;
      calMaxV[i] = mx;
      if (fabsf(mn - 0.5f) > 0.02f || fabsf(mx - 4.5f) > 0.02f) anyCustom = true;
    }
  }
  calActive = airPrefs.getBool("cal_ok", anyCustom);
  uint8_t savedPre = airPrefs.getUChar("last_pre", 2);
  bool savedAuto = airPrefs.getBool("auto_aero", true);
  if (savedPre >= 6) savedPre = 2;
  nvsSavedPreset = savedPre;
  nvsSavedAuto = savedAuto;
  autoAeroEnabled = savedAuto;
  applyPreset(savedPre);
  presetDirtySinceMs = 0;
  airPrefs.end();
}

void saveAirCalibrationNvs() {
  if (!airPrefs.begin("volt_air", false)) return;
  for (int i = 0; i < 4; i++) {
    char kMin[12], kMax[12];
    snprintf(kMin, sizeof(kMin), "cmin%d", i);
    snprintf(kMax, sizeof(kMax), "cmax%d", i);
    airPrefs.putFloat(kMin, calMinV[i]);
    airPrefs.putFloat(kMax, calMaxV[i]);
  }
  airPrefs.putBool("cal_ok", calActive);
  airPrefs.end();
}

void pollSavePresetNvs() {
  if (presetDirtySinceMs == 0) return;
  if ((millis() - presetDirtySinceMs) < 3000UL) return;
  uint8_t preSnap;
  bool autoSnap;
  portENTER_CRITICAL(&airMux);
  preSnap = currentPreset;
  autoSnap = autoAeroEnabled;
  portEXIT_CRITICAL(&airMux);
  presetDirtySinceMs = 0;
  if (preSnap == nvsSavedPreset && autoSnap == nvsSavedAuto) return;
  if (airPrefs.begin("volt_air", false)) {
    airPrefs.putUChar("last_pre", preSnap);
    airPrefs.putBool("auto_aero", autoSnap);
    airPrefs.end();
    nvsSavedPreset = preSnap;
    nvsSavedAuto = autoSnap;
  }
}

void handleCalibrationCmd(long calCode) {
  float spdSnap;
  portENTER_CRITICAL(&airMux);
  spdSnap = vehicleSpeedKmh;
  portEXIT_CRITICAL(&airMux);
  if (spdSnap >= 0.5f) return; // Sadece arac tamamen dururken kalibrasyon izni

  if (calCode == 1) { // CAL_MIN
    bool updated = false;
    for (int i = 0; i < 4; i++) {
      if (!heightSensorFault[i] && lastRawSensorV[i] >= 0.25f && lastRawSensorV[i] <= 4.2f) {
        calMinV[i] = lastRawSensorV[i];
        if (calMaxV[i] < calMinV[i] + 0.5f) calMaxV[i] = min(4.85f, calMinV[i] + 0.5f);
        updated = true;
      }
    }
    if (updated) {
      calActive = true;
      saveAirCalibrationNvs();
    }
  } else if (calCode == 2) { // CAL_MAX
    bool updated = false;
    for (int i = 0; i < 4; i++) {
      if (!heightSensorFault[i] && lastRawSensorV[i] > (calMinV[i] + 0.5f) && lastRawSensorV[i] <= 4.85f) {
        calMaxV[i] = lastRawSensorV[i];
        updated = true;
      }
    }
    if (updated) {
      calActive = true;
      saveAirCalibrationNvs();
    }
  } else if (calCode == 3) { // CAL_RESET
    for (int i = 0; i < 4; i++) {
      calMinV[i] = 0.5f;
      calMaxV[i] = 4.5f;
    }
    calActive = false;
    saveAirCalibrationNvs();
  }
}

void stopAirOta() {
  if (!airOtaActive) return;
  airOtaServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_STA);
  airOtaActive = false;
}

void handleAirOtaCmd(long otaCode) {
  if (otaCode == 0) {
    stopAirOta();
    return;
  }
  float spdSnap;
  bool compSnap;
  uint8_t maskSnap;
  portENTER_CRITICAL(&airMux);
  spdSnap = vehicleSpeedKmh;
  compSnap = compressorActive;
  maskSnap = activeValveMask;
  portEXIT_CRITICAL(&airMux);
  if (spdSnap >= 0.5f || compSnap || maskSnap != 0 || airOtaActive) return;
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP("VoltAnatolia-AIR-OTA", "CHANGE_ME_WIFI_PASS");
  airOtaServer.begin();
  airOtaStartMs = millis();
  airOtaActive = true;
}

void pollAirOta() {
  if (!airOtaActive) return;
  if (vehicleSpeedKmh >= 0.5f || (millis() - airOtaStartMs) >= 300000UL) {
    stopAirOta();
    return;
  }
  WiFiClient client = airOtaServer.available();
  if (!client) return;

  bool isPost = false;
  bool tokOk = false;
  size_t cLen = 0;
  char hBuf[140];
  unsigned long dl = millis() + 800UL;
  int li = 0;
  while (client.connected() && millis() < dl && li < 24) {
    esp_task_wdt_reset();
    if (!client.available()) { delay(1); continue; }
    size_t n = client.readBytesUntil('\n', hBuf, sizeof(hBuf) - 1);
    hBuf[n] = '\0';
    while (n > 0 && (hBuf[n - 1] == '\r' || hBuf[n - 1] == ' ')) hBuf[--n] = '\0';
    if (n == 0) break;
    if (li == 0) isPost = (strncmp(hBuf, "POST /ota", 9) == 0);
    else if (strncasecmp(hBuf, "X-OTA-Token:", 12) == 0) {
      const char* v = hBuf + 12;
      while (*v == ' ') v++;
      tokOk = (strcmp(v, AIR_OTA_TOKEN) == 0);
    } else if (strncasecmp(hBuf, "Content-Length:", 15) == 0) {
      cLen = (size_t)atol(hBuf + 15);
    }
    li++;
  }
  if (!isPost || cLen == 0) {
    client.print("HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\nBad Request\n");
    client.stop();
    return;
  }
  if (!tokOk) {
    client.print("HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\nForbidden\n");
    client.stop();
    return;
  }
  if (!Update.begin(cLen)) {
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nUpdate.begin failed\n");
    client.stop();
    return;
  }
  uint8_t chunk[512];
  size_t written = 0;
  unsigned long lastRx = millis();
  while (written < cLen && (millis() - lastRx) < 10000UL) {
    esp_task_wdt_reset();
    int avail = client.available();
    if (avail > 0) {
      size_t want = min((size_t)avail, min(sizeof(chunk), cLen - written));
      size_t got = client.readBytes(chunk, want);
      if (got > 0) {
        if (Update.write(chunk, got) != got) break;
        written += got;
        lastRx = millis();
      }
    } else {
      if (!client.connected()) break;
      delay(1);
    }
  }
  if (written == cLen && Update.end(true)) {
    client.print("HTTP/1.1 200 OK\r\nConnection: close\r\n\r\nOTA OK\n");
    client.flush();
    client.stop();
    delay(250);
    ESP.restart();
  } else {
    Update.abort();
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nOTA Failed\n");
    client.stop();
  }
}

void closeAllValves() {
  for (int i = 0; i < 4; i++) {
    digitalWrite(PIN_IN[i], RELAY_OFF);
    digitalWrite(PIN_EX[i], RELAY_OFF);
    valveOpenSinceMs[i] = 0;
  }
}

// ESP-NOW Kumandadan Komut Geldiğinde Tetiklenen Callback (IDF 4.x & 5.x uyumlu)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
void onRemoteDataRecv(const esp_now_recv_info_t *info, const uint8_t *incomingData, int len) {
  const uint8_t *srcMac = info ? info->src_addr : nullptr;
#else
void onRemoteDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len) {
  const uint8_t *srcMac = mac_addr;
#endif
  if (len < (int)sizeof(AirRemoteCmdPacket)) return;

#if LOCK_REMOTE_MAC
  if (!srcMac || memcmp(srcMac, ALLOWED_REMOTE_MAC, 6) != 0) return;
#else
  (void)srcMac;
#endif

  AirRemoteCmdPacket pkt;
  memcpy(&pkt, incomingData, sizeof(pkt));

  if (pkt.magic != REMOTE_MAGIC || pkt.version != REMOTE_VERSION) return;
  if (calcPacketChecksum(pkt) != pkt.checksum) return;

  portENTER_CRITICAL(&airMux);
  if (srcMac != nullptr) {
    memcpy(lastRemoteMac, srcMac, 6);
    hasRemotePeer = true;
  }
  bool speedLocked = (vehicleSpeedKmh > SPEED_LOCK_KMH);

  if (pkt.cmd_type == 1) { // PRESET
    // Hız > 10 km/s iken park (SLAMMED=0) ve aşırı kaldırma (LIFT=3) kilitli
    if (!(speedLocked && (pkt.target_id == 0 || pkt.target_id == 3))) {
      applyPreset(pkt.target_id);
      autoAeroLoweredToRace = false;
    }
  } else if (pkt.cmd_type == 2 && pkt.target_id < 4) { // CORNER_ADJ
    if (!(speedLocked && pkt.delta_mm < 0)) {
      targetHeightMM[pkt.target_id] = constrain(targetHeightMM[pkt.target_id] + pkt.delta_mm, 35.0f, 175.0f);
      autoAeroEnabled = false;
      autoAeroLoweredToRace = false;
    }
  } else if (pkt.cmd_type == 3) { // AXLE_ADJ (0: Ön, 1: Arka)
    if (!(speedLocked && pkt.delta_mm < 0)) {
      int start = (pkt.target_id == 0) ? 0 : 2;
      for (int i = start; i < start + 2; i++) {
        targetHeightMM[i] = constrain(targetHeightMM[i] + pkt.delta_mm, 35.0f, 175.0f);
      }
      autoAeroEnabled = false;
      autoAeroLoweredToRace = false;
    }
  } else if (pkt.cmd_type == 4) { // AUTO_TOGGLE
    autoAeroEnabled = !autoAeroEnabled;
    if (!autoAeroEnabled) autoAeroLoweredToRace = false;
  }
  portEXIT_CRITICAL(&airMux);
}

static bool extractJsonFloat(const char *buf, const char *key, float *outVal) {
  const char *k = strstr(buf, key);
  if (!k) return false;
  const char *colon = strchr(k, ':');
  if (!colon) return false;
  char *endPtr = nullptr;
  float v = strtof(colon + 1, &endPtr);
  if (endPtr == colon + 1) return false;
  *outVal = v;
  return true;
}

static bool extractJsonLong(const char *buf, const char *key, long *outVal) {
  const char *k = strstr(buf, key);
  if (!k) return false;
  const char *colon = strchr(k, ':');
  if (!colon) return false;
  char *endPtr = nullptr;
  long v = strtol(colon + 1, &endPtr, 10);
  if (endPtr == colon + 1) return false;
  *outVal = v;
  return true;
}

// RPi 5 Kokpitten gelen UART satırlarını bloklamadan okur
void pollCockpitUart() {
  static char rxBuf[160];
  static size_t rxLen = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (rxLen > 0) {
        rxBuf[rxLen] = '\0';

        float parsedSpd = 0.0f;
        if (extractJsonFloat(rxBuf, "\"speed\"", &parsedSpd)) {
          portENTER_CRITICAL(&airMux);
          vehicleSpeedKmh = constrain(parsedSpd, 0.0f, 150.0f);
          portEXIT_CRITICAL(&airMux);
        }

        float parsedLatG = 0.0f;
        if (extractJsonFloat(rxBuf, "\"lat_g\"", &parsedLatG)) {
          portENTER_CRITICAL(&airMux);
          imuLatG = constrain(parsedLatG, -2.0f, 2.0f);
          lastImuRxMs = millis();
          portEXIT_CRITICAL(&airMux);
        }

        float parsedRoll = 0.0f;
        if (extractJsonFloat(rxBuf, "\"roll\"", &parsedRoll)) {
          portENTER_CRITICAL(&airMux);
          imuRollDeg = constrain(parsedRoll, -45.0f, 45.0f);
          lastImuRxMs = millis();
          portEXIT_CRITICAL(&airMux);
        }

        long parsedPre = -1;
        if (extractJsonLong(rxBuf, "\"preset\"", &parsedPre) && parsedPre >= 0 && parsedPre < 6) {
          portENTER_CRITICAL(&airMux);
          bool speedLocked = (vehicleSpeedKmh > SPEED_LOCK_KMH);
          if (!(speedLocked && (parsedPre == 0 || parsedPre == 3))) {
            applyPreset((uint8_t)parsedPre);
            autoAeroLoweredToRace = false;
          }
          portEXIT_CRITICAL(&airMux);
        }

        long parsedCorner = -1;
        long parsedDelta = 0;
        if (extractJsonLong(rxBuf, "\"corner\"", &parsedCorner) && parsedCorner >= 0 && parsedCorner < 4 &&
            extractJsonLong(rxBuf, "\"delta\"", &parsedDelta)) {
          portENTER_CRITICAL(&airMux);
          bool speedLocked = (vehicleSpeedKmh > SPEED_LOCK_KMH);
          if (!(speedLocked && parsedDelta < 0)) {
            targetHeightMM[parsedCorner] = constrain(targetHeightMM[parsedCorner] + (float)parsedDelta, 35.0f, 175.0f);
            autoAeroEnabled = false;
            autoAeroLoweredToRace = false;
          }
          portEXIT_CRITICAL(&airMux);
        }

        long parsedAxle = -1;
        if (extractJsonLong(rxBuf, "\"axle\"", &parsedAxle) && (parsedAxle == 0 || parsedAxle == 1) &&
            extractJsonLong(rxBuf, "\"delta\"", &parsedDelta)) {
          portENTER_CRITICAL(&airMux);
          bool speedLocked = (vehicleSpeedKmh > SPEED_LOCK_KMH);
          if (!(speedLocked && parsedDelta < 0)) {
            int start = (parsedAxle == 0) ? 0 : 2;
            for (int i = start; i < start + 2; i++) {
              targetHeightMM[i] = constrain(targetHeightMM[i] + (float)parsedDelta, 35.0f, 175.0f);
            }
            autoAeroEnabled = false;
            autoAeroLoweredToRace = false;
          }
          portEXIT_CRITICAL(&airMux);
        }

        long parsedAuto = -1;
        if (extractJsonLong(rxBuf, "\"auto_aero\"", &parsedAuto) && (parsedAuto == 0 || parsedAuto == 1)) {
          portENTER_CRITICAL(&airMux);
          autoAeroEnabled = (parsedAuto == 1);
          if (!autoAeroEnabled) autoAeroLoweredToRace = false;
          presetDirtySinceMs = millis();
          portEXIT_CRITICAL(&airMux);
        }

        long parsedCal = -1;
        if (extractJsonLong(rxBuf, "\"cal\"", &parsedCal) && parsedCal >= 1 && parsedCal <= 3) {
          handleCalibrationCmd(parsedCal);
        }

        long parsedOta = -1;
        if (extractJsonLong(rxBuf, "\"ota\"", &parsedOta) && (parsedOta == 0 || parsedOta == 1)) {
          handleAirOtaCmd(parsedOta);
        }

        rxLen = 0;
      }
    } else if (rxLen < sizeof(rxBuf) - 1) {
      rxBuf[rxLen++] = c;
    }
  }
}

void readSensors() {
  // 10kΩ / 20kΩ gerilim bölücü (V_adc = V_sensor * 2/3 -> V_sensor = V_adc * 1.5)
  for (int i = 0; i < 4; i++) {
    int raw = analogRead(PIN_ADC[i]); // 0..4095 (12-bit ADC)
    float v_adc = (raw / 4095.0f) * 3.3f;
    float v_h = v_adc * 1.5f;
    if (v_h < 0.25f || v_h > 4.85f) {
      heightSensorFault[i] = true;
    } else {
      heightSensorFault[i] = false;
      lastRawSensorV[i] = v_h;
      float span = max(0.5f, calMaxV[i] - calMinV[i]);
      float measured = constrain(((v_h - calMinV[i]) / span) * 180.0f, 0.0f, 180.0f);
      // Alçak geçiren filtre (Low-Pass EMA) ile sensör gürültüsü sönümleme
      curHeightMM[i] = (curHeightMM[i] * 0.80f) + (measured * 0.20f);
    }
  }

  int rawTank = analogRead(PIN_TANK_PRESS);
  float v_tank_adc = (rawTank / 4095.0f) * 3.3f;
  float v_sensor = v_tank_adc * 1.5f;
  tankSensorFault = (v_sensor < 0.25f || v_sensor > 4.85f);
  // G1/4" 0-10 Bar Transdüser: 0.5V = 0 Bar, 4.5V = 10 Bar
  tankBar = tankSensorFault ? 0.0f : constrain(((v_sensor - 0.5f) / 4.0f) * 10.0f, 0.0f, 10.0f);
}

void runPidValveControl() {
  const float DEADBAND_MM = 1.5f; // +/- 1.5 mm ölü bant (valf ömrünü korur)
  unsigned long now = millis();

  float snapTargets[4];
  float aeroOffsetMm = 0.0f;
  portENTER_CRITICAL(&airMux);
  if (autoAeroEnabled) {
    if (vehicleSpeedKmh > 55.0f && currentPreset != 1) {
      applyPreset(1); // RACE (Aero Rake)
      autoAeroLoweredToRace = true;
    } else if (vehicleSpeedKmh > 25.0f && (currentPreset == 0 || currentPreset == 3)) {
      applyPreset(2); // STREET (SLAMMED/LIFT yuksek hizda guvenli suruse alinir)
      autoAeroLoweredToRace = false;
    } else if (vehicleSpeedKmh < 40.0f && autoAeroLoweredToRace && currentPreset == 1) {
      applyPreset(2); // STREET
      autoAeroLoweredToRace = false;
    }
    if (vehicleSpeedKmh > 35.0f && vehicleSpeedKmh <= 55.0f && currentPreset == 2) {
      aeroOffsetMm = -10.0f; // Kademeli aero alcaltma (>35 km/h)
    }
  }
  bool imuFresh = (lastImuRxMs > 0 && (now - lastImuRxMs) < 1500UL);
  float snapLatG = imuLatG;
  float snapRoll = imuRollDeg;
  float snapSpd = vehicleSpeedKmh;
  for (int i = 0; i < 4; i++) {
    snapTargets[i] = constrain(targetHeightMM[i] + aeroOffsetMm, 45.0f, 175.0f);
  }
  portEXIT_CRITICAL(&airMux);

  // Kapalı çevrim aktif anti-roll: virajda yük binen dış köşelere +6..+14 mm ön-yükleme
  if (autoAeroEnabled && snapSpd > 20.0f && imuFresh && (fabs(snapLatG) > 0.25f || fabs(snapRoll) > 3.5f)) {
    float antiRollMm = constrain(fabs(snapLatG) * 16.0f + fabs(snapRoll) * 0.6f, 6.0f, 14.0f);
    if (snapLatG > 0.15f || snapRoll < -2.0f) {
      snapTargets[0] = constrain(snapTargets[0] + antiRollMm, 45.0f, 175.0f); // FL
      snapTargets[2] = constrain(snapTargets[2] + antiRollMm, 45.0f, 175.0f); // RL
    } else {
      snapTargets[1] = constrain(snapTargets[1] + antiRollMm, 45.0f, 175.0f); // FR
      snapTargets[3] = constrain(snapTargets[3] + antiRollMm, 45.0f, 175.0f); // RR
    }
  }

  uint8_t valveMask = 0;
  for (int i = 0; i < 4; i++) {
    if (heightSensorFault[i] || now < valveCooldownUntilMs[i]) {
      digitalWrite(PIN_IN[i], RELAY_OFF);
      digitalWrite(PIN_EX[i], RELAY_OFF);
      valveOpenSinceMs[i] = 0;
      continue;
    }

    float err = snapTargets[i] - curHeightMM[i];
    bool wantInflate = (err > DEADBAND_MM && !tankSensorFault && tankBar > 3.2f);
    bool wantDeflate = (err < -DEADBAND_MM);

    if (wantInflate || wantDeflate) {
      // İnce yaklaşmada (<= 8 mm) mikro-darbeli PWM: 45 ms açık / 90 ms kapalı (overshoot önleme)
      bool fineZone = (fabs(err) <= 8.0f);
      bool pulseAllow = (!fineZone) || ((now % 135UL) < 45UL);

      if (!pulseAllow) {
        digitalWrite(PIN_IN[i], RELAY_OFF);
        digitalWrite(PIN_EX[i], RELAY_OFF);
      } else {
        if (valveOpenSinceMs[i] == 0) {
          valveOpenSinceMs[i] = now;
        }
        if ((now - valveOpenSinceMs[i]) >= VALVE_MAX_OPEN_MS) {
          // Valf timeout koruması: bobin ısınmasını önlemek için zorunlu soğuma
          digitalWrite(PIN_IN[i], RELAY_OFF);
          digitalWrite(PIN_EX[i], RELAY_OFF);
          valveCooldownUntilMs[i] = now + VALVE_COOLDOWN_MS;
          valveOpenSinceMs[i] = 0;
        } else if (wantInflate) {
          digitalWrite(PIN_EX[i], RELAY_OFF);
          digitalWrite(PIN_IN[i], RELAY_ON);
          valveMask |= (uint8_t)(1U << (i * 2));
        } else {
          digitalWrite(PIN_IN[i], RELAY_OFF);
          digitalWrite(PIN_EX[i], RELAY_ON);
          valveMask |= (uint8_t)(1U << (i * 2 + 1));
        }
      }
    } else {
      digitalWrite(PIN_IN[i], RELAY_OFF);
      digitalWrite(PIN_EX[i], RELAY_OFF);
      valveOpenSinceMs[i] = 0;
    }
  }
  activeValveMask = valveMask;

  // Kompresör Lockout sıfırlama ve Watchdog kontrolü
  if (compressorLockout && now >= compLockoutUntilMs) {
    compressorLockout = false;
  }

  if (tankSensorFault || compressorLockout) {
    compressorActive = false;
    compOnSinceMs = 0;
  } else {
    // Kompresör Histerezis Kontrolü (7.2 Bar altında aç, 8.6 Bar üstünde kapat)
    if (tankBar < 7.2f && !compressorActive) {
      compressorActive = true;
      compOnSinceMs = now;
    } else if (tankBar >= 8.6f) {
      compressorActive = false;
      compOnSinceMs = 0;
    }

    if (compressorActive && compOnSinceMs > 0 && (now - compOnSinceMs) >= COMPRESSOR_MAX_RUN_MS) {
      // 90 sn sürekli çalışma limiti aşıldı -> kompresör yanma / hortum patlama koruması
      compressorActive = false;
      compressorLockout = true;
      compLockoutUntilMs = now + COMPRESSOR_LOCKOUT_MS;
      compOnSinceMs = 0;
    }
  }

  digitalWrite(PIN_COMPRESSOR, compressorActive ? RELAY_ON : RELAY_OFF);
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);
  analogReadResolution(12);

  // KRİTİK BOOT KORUMASI: Active-LOW rölelerde pinMode(OUTPUT) öncesi RELAY_OFF yaz!
  for (int i = 0; i < 4; i++) {
    digitalWrite(PIN_IN[i], RELAY_OFF);
    digitalWrite(PIN_EX[i], RELAY_OFF);
    pinMode(PIN_IN[i], OUTPUT);
    pinMode(PIN_EX[i], OUTPUT);
  }
  digitalWrite(PIN_COMPRESSOR, RELAY_OFF);
  pinMode(PIN_COMPRESSOR, OUTPUT);

  // ESP-NOW Başlat
  WiFi.mode(WIFI_STA);
  loadAirNvs();
  if (esp_now_init() == ESP_OK) {
    esp_now_register_recv_cb(onRemoteDataRecv);
  }

  // 3 sn Donanım Task Watchdog (IDF 4.x & 5.x uyumlu)
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0)
  esp_task_wdt_config_t wdt_cfg = {
    .timeout_ms = 3000,
    .idle_core_mask = 0,
    .trigger_panic = true
  };
  if (esp_task_wdt_reconfigure(&wdt_cfg) == ESP_ERR_INVALID_STATE) {
    esp_task_wdt_init(&wdt_cfg);
  }
#else
  esp_task_wdt_init(3, true);
#endif
  esp_task_wdt_add(xTaskGetCurrentTaskHandle());
}

unsigned long lastTick = 0;
unsigned long lastEspNowTx = 0;

void sendEspNowTelemetry() {
  uint8_t peerMac[6];
  bool doSend = false;
  AirTelemetryPacket tpkt = {};

  portENTER_CRITICAL(&airMux);
  if (hasRemotePeer) {
    memcpy(peerMac, lastRemoteMac, 6);
    doSend = true;
  }
  tpkt.active_preset = currentPreset;
  for (int i = 0; i < 4; i++) {
    tpkt.heights_mm[i] = (uint8_t)constrain((int)roundf(curHeightMM[i]), 0, 255);
    tpkt.targets_mm[i] = (uint8_t)constrain((int)roundf(targetHeightMM[i]), 0, 255);
  }
  tpkt.tank_bar_x10 = (uint8_t)constrain((int)roundf(tankBar * 10.0f), 0, 255);
  tpkt.compressor_on = compressorActive ? 1 : 0;
  tpkt.valve_mask = activeValveMask;
  portEXIT_CRITICAL(&airMux);

  if (!doSend) return;
  if (!esp_now_is_peer_exist(peerMac)) {
    esp_now_peer_info_t pi = {};
    memcpy(pi.peer_addr, peerMac, 6);
    pi.channel = 0;
    pi.encrypt = false;
    if (esp_now_add_peer(&pi) != ESP_OK) return;
  }
  esp_now_send(peerMac, (const uint8_t *)&tpkt, sizeof(tpkt));
}

void loop() {
  esp_task_wdt_reset();
  pollCockpitUart();
  pollSavePresetNvs();
  pollAirOta();

  if (millis() - lastTick >= 50) { // 20 Hz PID kontrol döngüsü
    lastTick = millis();
    readSensors();
    runPidValveControl();

    uint8_t snapPreset;
    float snapSpd;
    bool snapAuto;
    bool snapCalOk;
    portENTER_CRITICAL(&airMux);
    snapPreset = currentPreset;
    snapSpd = vehicleSpeedKmh;
    snapAuto = autoAeroEnabled;
    snapCalOk = calActive;
    portEXIT_CRITICAL(&airMux);

    uint8_t hFaultMask = (heightSensorFault[0] ? 1 : 0)
                       | (heightSensorFault[1] ? 2 : 0)
                       | (heightSensorFault[2] ? 4 : 0)
                       | (heightSensorFault[3] ? 8 : 0);

    // Kokpit Raspberry Pi 5'e JSON Telemetri Gönder
    Serial.printf(
      "{\"air_preset\":%d,\"fl\":%.1f,\"fr\":%.1f,\"rl\":%.1f,\"rr\":%.1f,\"tank\":%.2f,\"comp\":%d,\"tank_fault\":%d,\"comp_lockout\":%d,\"h_fault\":%d,\"auto_aero\":%d,\"cal_ok\":%d,\"ota\":%d,\"speed\":%.1f}\n",
      snapPreset, curHeightMM[0], curHeightMM[1], curHeightMM[2], curHeightMM[3],
      tankBar, compressorActive ? 1 : 0, tankSensorFault ? 1 : 0,
      compressorLockout ? 1 : 0, hFaultMask, snapAuto ? 1 : 0, snapCalOk ? 1 : 0, airOtaActive ? 1 : 0, snapSpd
    );
  }

  if (millis() - lastEspNowTx >= 200) { // 5 Hz ESP-NOW C3 El Kumandası Geri Beslemesi
    lastEspNowTx = millis();
    sendEspNowTelemetry();
  }
}
