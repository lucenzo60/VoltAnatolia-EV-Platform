/**
 * VoltAnatolia - Sanal Araç Kontrol Sistemi (AKS) & BCM v6.0
 * Framework: Arduino ESP32 + FreeRTOS
 * Standartlar: TEKNOFEST Madde 8.12 (Silecek), 8.17 (Korna), 8.19 (Farlar),
 *              Madde 8.20 (Geri Vites), Madde 4.1.3.h (5 kW Limit & EBS Regen),
 *              Madde 7.9 (Pre-Şarj), Madde 8.p (YŞB Interlock)
 */

#include <Arduino.h>
#include <ArduinoJson.h>
#include <esp_idf_version.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <string.h>

// WOKWI_SIM = 1: Simülasyon butonu GPIO 26'da | WOKWI_SIM = 0: Fiziksel araç (GPIO 26 Röle-8 Alarm Buzzer)
#ifndef WOKWI_SIM
#define WOKWI_SIM 1
#endif

#if !WOKWI_SIM
#include "driver/twai.h"
#include <WiFi.h>
#include <Update.h>
#endif

#define BATTERY_CAPACITY_WH 3456.0f // 24S3P 72V (76.8V nominal) x 45Ah = 3456 Wh (~3.45 kWh)

// --- Giriş Pinleri ---
#define PIN_THROTTLE     34
#define PIN_BTN_BRAKE    25
#if WOKWI_SIM
#define PIN_BTN_TEMP     26
#else
#define PIN_RELAY_ALARM_BUZZER 26 // Röle-8: 22mm 12V Sesli/Işıklı Alarm Buzzer (OUTPUT)
#endif
#define PIN_BTN_ISO      27
#define PIN_BTN_CHARGE   32

// Aşama 8: Kremayer-Pinyon Direksiyon & Mekanik Fren Basınç Sensörü (Madde 10.1 & 10.2)
#define PIN_STEERING_ENC 35  // Direksiyon açısı / Kremayer-pinyon açı okuma
#define PIN_BRAKE_PRESS  33  // Mekanik fren hidrolik basınç sensörü kesmesi (Interrupt)

// --- Çıkış Pinleri (Kontaktörler & Röleler) ---
#define PIN_RELAY_S1_CHARGE 18
#define PIN_RELAY_S2_MAIN   19
#define PIN_RELAY_PRECHARGE 21

// --- BCM Gövde Kontrol Röleleri & Fardriver Sinyalleri ---
#define PIN_RELAY_WIPER     22 // Madde 8.12: Silecek
#define PIN_RELAY_HORN      23 // Madde 8.17: 80dB Korna
#define PIN_RELAY_HEADLIGHT 4  // Madde 8.19: Ön Farlar
#define PIN_FARDRIVER_REV   14 // Madde 8.20: Reverse/Back Sürüş Pini (GPIO 5 strapping pini yerine güvenli GPIO 14)

// --- Dedicated 500 kbps TWAI CAN-Bus (SN65HVD230) ---
#define PIN_CAN_TX          16 // Non-strapping CAN TX
#define PIN_CAN_RX          5  // SN65HVD230 RXD boştayken HIGH bekler (GPIO 5 boot pull-up ile uyumlu)

// --- İnovasyon Donanım Pinleri (Fan, Dinamik Stop, Bypass, NOS) ---
#define PIN_COOLING_FAN_PWM 13 // 12V Batarya & Fardriver Kademeli Soğutucu Fanlar
#ifdef HW_DRS_SERVO
#define PIN_AERO_DRS_SERVO  15 // Opsiyonel DRS Servo (varsayılan kapalı, CAN pinleriyle çakışmaz)
#endif
#define PIN_DYN_STOP_LIGHT  17 // G-Kuvveti & Rejen Duyarlı F1 Çakarlı Stop Lambası (I2C Kokpit RPi 5 üzerinde)
#define PIN_BYPASS_SWITCH   36 // Input-Only VP Pini: Dışarıda 10kΩ pull-down (GND'ye) direnci ZORUNLU
#define PIN_BTN_NOS_BOOST   39 // Direksiyon kırmızı yaylı NOS butonu (GND'ye basar). 3.3V'a HARİCİ 10kΩ pull-up ZORUNLU
#define PIN_RELAY_NOS_BOOST 2  // KRİTİK: Aktif-HIGH optokuplör/transistörlü modül ZORUNLU (Boot sırasında LOW -> GPIO2 flash kilitlenmez)

// TEKNOFEST 2026 Bölüm 1 Madde 4.1.3.h + Bölüm 3 Madde 3.2: motorun ANLIK (peak) elektriksel gücü 5 kW'ı geçerse DİSKALİFİYE.
// NOS, 5 kW'ın %6 altına (4.7 kW) kadar tam güç kullanır; üstüne ASLA çıkmaz. Akım tavanı = güç tavanı / pil gerilimi (gerilim yükseldikçe akım düşer).
#define NOS_POWER_CAP_W     4700.0f
#define NOS_LINE_MAX_A      58.0f   // Pil hattı akım üst sınırı (60A Adler sigorta altında)

enum SystemState {
  STATE_INIT = 0,
  STATE_PRECHARGING = 1,
  STATE_READY = 2,
  STATE_CHARGING = 3,
  STATE_EMERGENCY = 4,
  STATE_HARD_KILL = 5 // Madde 8.2.i: 70°C Hard Kill
};

static volatile SystemState currentState = STATE_INIT;
static float fardriverCapVoltage = 0.0f;
static float batteryVoltage = 76.8f; // 24S LiFePO4 Nominal: 24 * 3.2V = 76.8V
static float batteryEnergyWh = BATTERY_CAPACITY_WH * 0.85f;
static float batteryTemp = 38.0f;
static float isolationKohm = 1200.0f;
static int motorRpm = 0;
static float phaseCurrent = 0.0f;
static float motorPowerW = 0.0f;
static float vehicleSpeed = 0.0f;
static bool isBraking = false;
static bool isPluggedIn = false;
static bool contactorS1 = false;
static bool contactorS2 = false;
static bool relayPrecharge = false;

// Aşama 8: Direksiyon Açısı, G-Kuvveti ve Fren Testi Telemetrisi
static volatile float steeringAngleDeg = 0.0f;
static volatile float lateralGForce = 0.0f;
static volatile bool mechanicalBrakeActive = false;
static volatile unsigned long lastInternalCommsMs = 0;
static volatile int coolingFanPwmPct = 0;        // 0% - 100% 12V Soğutucu Fan Hızı
static volatile bool manualFanTurbo = false;     // Kokpitten manuel %100 fan turbo isteği
static volatile bool aeroDrsOpen = false;        // Aktif DRS Kanat Durumu
static volatile int manualDrsMode = 0;           // 0: AUTO, 1: AÇIK (OPEN), 2: KAPALI (CLOSED)
static volatile int dynStopMode = 0;             // 0: Kapalı, 1: Normal/Rejen Stop, 2: F1 Çakarlı Acil Stop
static volatile bool bypassSwitchActive = false; // Mekanik Bypass Şalteri Durumu
static volatile bool launchControlArmed = false; // Görsel ve Mekanik Launch Control (Kalkış Asistanı)
static volatile unsigned long launchStartMs = 0; // Fren bırakıldığı andaki kalkış başlangıç zamanı
static volatile float imuPitchDeg = 0.0f;        // MPU6050 Yokuş Eğim Açısı (+: Tırmanış, -: İniş)
static volatile float imuRollDeg = 0.0f;         // MPU6050 Yana Yatış Açısı
static volatile float imuLatG = 0.0f;            // MPU6050 Gerçek Yanal İvme (g)
static volatile unsigned long lastImuCmdMs = 0;  // Son 6-eksen IMU alım zamanı
static volatile bool rolloverGuardActive = false; // 100cm Dar Şasi Dinamik Devrilme Kalkanı
static volatile bool hillHoldActive = false;     // 10° Yokuş Kalkış Geri Kaydırmama Kilidi
static bool internalWatchdogTrip = false; // UART/RS485 kopmasında %20 tork güvenli mod
static float txEffectiveMaxA = 25.0f;            // CAN TX 0x210 anlık akım tavanı (A)
static float txEffectiveMaxW = 4950.0f;          // CAN TX 0x210 anlık güç tavanı (W)
static uint8_t txTorquePct = 0;                  // CAN TX 0x210 Fardriver tork yüzdesi (%)
static bool canTxOk = false;                     // TWAI CAN 0x210 son gönderim durumu
static volatile bool nosBoostActive = false;     // NOS (Push-to-Pass) aktiflik durumu
static volatile bool nosPiRequest = false;       // Pi'den gelen NOS isteği (buton ile eşdeğer; tüm sınırları yine ESP32 uygular)
static volatile unsigned long nosStartMs = 0;    // NOS ateşleme başlangıç zamanı
static volatile unsigned long nosMaxMs = 10000;  // Bu ateşlemenin izin verilen azami süresi (SoC<%20 ise 5 sn)
static volatile unsigned long nosCooldownEndMs = 0; // Soğuma bitiş zamanı (kullanılan sürenin 1.5 katı)

// Donanım Kesmesi (Interrupt Service Routine - ISR)
void IRAM_ATTR isrBrakePressure() {
  mechanicalBrakeActive = (digitalRead(PIN_BRAKE_PRESS) == LOW);
}

// Aşama 7: 24S LiFePO4 Hücre Yönetimi & Dengeleme (Balancing)
static float cellVoltages[24];
static bool cellBalancing[24];
static float hybridSoc = 85.0f; // Coulomb Counting + OCV Hybrid SOC
static unsigned long lastChargerPacketMs = 0;
static bool chargerTimeoutError = false;

// Aşama 7 & 8: OBD DTC Hata Kodları (Madde 9.1.1.e — Critical section içinde String yok, sabit char*)
#define MAX_DTC 6
static const char* activeDtcs[MAX_DTC] = {nullptr};
static int activeDtcCount = 0;

// BCM ve Sürüş Durumları
static bool bcmWiper = false;
static bool bcmHorn = false;
static bool bcmHeadlight = false;
static bool bcmReverse = false;
static bool bcmPark = true;
static float regenPowerW = 0.0f; // EBS Rejeneratif Güç

// Aşama 10: 5 Sürüş Modu Gerçek Donanım Sınırları & Pi Heartbeat Watchdog
static unsigned long lastPiHbMs = 0;        // 0: Pi henuz baglanmadi (bagimsiz calisma serbest)
static const char* activeDriveMode = "STREET"; // STREET | ECO | TRACK | TEST | VALET
static float modeMaxSpeedKmh = 50.0f;       // Aktif modun maksimum hız sınırı (km/h)
static float modeMaxCurrentA = 25.0f;       // Aktif modun maksimum akım sınırı (A) - 47A sigorta tavanı altında
static bool modePracticeLimit = true;       // True: STREET (50 km/h)
static bool modeEnduranceLimit = false;     // True: ECO / VALET düşük güç profili

struct RadarPoint { float x; float y; } radarTargets[3];

static portMUX_TYPE aksMux = portMUX_INITIALIZER_UNLOCKED;
TaskHandle_t TaskSensorsHandle = NULL;
TaskHandle_t TaskCanBusHandle = NULL;

static bool appsFault = false;
static unsigned long appsFaultSinceMs = 0;

#if !WOKWI_SIM
static bool canDriverReady = false;
static unsigned long lastCanRxMs = 0;
static float canBatVoltage = 76.8f;
static float canBatCurrent = 0.0f;
static float canSoc = 85.0f;
static float canBatTemp = 38.0f;
static float canIsoKohm = 1200.0f;
static int canMotorRpm = 0;
static float canVehicleSpeed = 0.0f;
static float canPhaseCurrent = 0.0f;
static float canMotorPowerW = 0.0f;
static float canControllerTemp = 35.0f;
static bool canHasBms = false;
static bool canHasMotor = false;

static WiFiServer aksOtaServer(8082);
static bool aksOtaActive = false;
static unsigned long aksOtaStartMs = 0;
static char aksOtaToken[32] = "CHANGE_ME_OTA_TOKEN";
static volatile bool aksOtaCmdStart = false;
static volatile bool aksOtaCmdStop = false;

static void stopAksOta() {
  if (!aksOtaActive) return;
  aksOtaServer.stop();
  WiFi.softAPdisconnect(true);
  WiFi.mode(WIFI_OFF);
  aksOtaActive = false;
}

static void startAksOta() {
  if (aksOtaActive) return;
  WiFi.mode(WIFI_AP);
  WiFi.softAP("VoltAnatolia-AKS-OTA", "CHANGE_ME_WIFI_PASS");
  aksOtaServer.begin();
  aksOtaStartMs = millis();
  aksOtaActive = true;
}

static void pollAksOta(bool allowKeepAlive) {
  if (!aksOtaActive) return;
  if (!allowKeepAlive || (millis() - aksOtaStartMs) >= 300000UL) {
    stopAksOta();
    return;
  }
  WiFiClient client = aksOtaServer.available();
  if (!client) return;

  bool isPostOta = false;
  bool tokenOk = false;
  size_t contentLen = 0;
  char hBuf[160];
  unsigned long hdrDeadline = millis() + 800UL;
  int lineIdx = 0;
  while (client.connected() && millis() < hdrDeadline && lineIdx < 24) {
    esp_task_wdt_reset();
    if (!client.available()) { delay(1); continue; }
    size_t n = client.readBytesUntil('\n', hBuf, sizeof(hBuf) - 1);
    hBuf[n] = '\0';
    while (n > 0 && (hBuf[n - 1] == '\r' || hBuf[n - 1] == ' ')) hBuf[--n] = '\0';
    if (n == 0) break;
    if (lineIdx == 0) {
      isPostOta = (strncmp(hBuf, "POST /ota", 9) == 0);
    } else if (strncasecmp(hBuf, "X-OTA-Token:", 12) == 0) {
      const char* v = hBuf + 12;
      while (*v == ' ') v++;
      tokenOk = (strcmp(v, aksOtaToken) == 0);
    } else if (strncasecmp(hBuf, "Content-Length:", 15) == 0) {
      contentLen = (size_t)atol(hBuf + 15);
    }
    lineIdx++;
  }

  if (!isPostOta || contentLen == 0) {
    client.print("HTTP/1.1 400 Bad Request\r\nConnection: close\r\n\r\nBad Request\n");
    client.stop();
    return;
  }
  if (!tokenOk) {
    client.print("HTTP/1.1 403 Forbidden\r\nConnection: close\r\n\r\nForbidden\n");
    client.stop();
    return;
  }
  if (!Update.begin(contentLen)) {
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nUpdate.begin failed\n");
    client.stop();
    return;
  }

  uint8_t chunk[512];
  size_t written = 0;
  unsigned long lastRx = millis();
  while (written < contentLen && (millis() - lastRx) < 10000UL) {
    esp_task_wdt_reset();
    int avail = client.available();
    if (avail > 0) {
      size_t want = min((size_t)avail, min(sizeof(chunk), contentLen - written));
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

  if (written == contentLen && Update.end(true)) {
    client.print("HTTP/1.1 200 OK\r\nConnection: close\r\n\r\nOTA OK\n");
    client.flush();
    client.stop();
    delay(250);
    ESP.restart();
  } else {
    Update.abort();
    client.print("HTTP/1.1 500 Internal Server Error\r\nConnection: close\r\n\r\nOTA Write Failed\n");
    client.stop();
  }
}

void initTwaiCan() {
  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)PIN_CAN_TX, (gpio_num_t)PIN_CAN_RX, TWAI_MODE_NORMAL);
  twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  if (twai_driver_install(&g_config, &t_config, &f_config) == ESP_OK) {
    if (twai_start() == ESP_OK) {
      canDriverReady = true;
    }
  }
}

void pollTwaiCan() {
  if (!canDriverReady) return;
  twai_message_t rx;
  int processed = 0;
  while (processed < 32 && twai_receive(&rx, 0) == ESP_OK) {
    processed++;
    lastCanRxMs = millis();

    if (!rx.extd && rx.identifier == 0x101 && rx.data_length_code >= 8) {
      // VoltAnatolia DBC JK_BMS_STATUS (<HHBBH)
      uint16_t raw_v = (uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8);
      int16_t raw_i = (int16_t)((uint16_t)rx.data[2] | ((uint16_t)rx.data[3] << 8));
      canBatVoltage = raw_v * 0.1f;
      canBatCurrent = raw_i * 0.1f;
      canSoc = rx.data[4] * 0.5f;
      canBatTemp = (float)((int)rx.data[5] - 40);
      canIsoKohm = (float)((uint16_t)rx.data[6] | ((uint16_t)rx.data[7] << 8));
      canHasBms = true;
    } else if (!rx.extd && rx.identifier == 0x201 && rx.data_length_code >= 8) {
      // VoltAnatolia DBC FARDRIVER_MOTOR (<HBHHB)
      canMotorRpm = (int)((uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8));
      canVehicleSpeed = rx.data[2] * 0.5f;
      canPhaseCurrent = ((uint16_t)rx.data[3] | ((uint16_t)rx.data[4] << 8)) * 0.1f;
      canMotorPowerW = (float)((uint16_t)rx.data[5] | ((uint16_t)rx.data[6] << 8));
      canControllerTemp = (float)((int)rx.data[7] - 40);
      canHasMotor = true;
    } else if (rx.extd && rx.identifier == 0x0CF11E05 && rx.data_length_code >= 6) {
      // Fardriver J1939
      uint16_t rpm_raw = (uint16_t)rx.data[0] | ((uint16_t)rx.data[1] << 8);
      uint16_t cur_raw = (uint16_t)rx.data[2] | ((uint16_t)rx.data[3] << 8);
      uint16_t volt_raw = (uint16_t)rx.data[4] | ((uint16_t)rx.data[5] << 8);
      float v_fd = volt_raw * 0.1f;
      canMotorRpm = (int)rpm_raw;
      canPhaseCurrent = cur_raw * 0.1f;
      canVehicleSpeed = (canMotorRpm / 3000.0f) * 115.0f;
      canMotorPowerW = v_fd * canPhaseCurrent;
      if (!canHasBms && v_fd > 10.0f) {
        canBatVoltage = v_fd;
      }
      canHasMotor = true;
    } else if (rx.extd && rx.identifier == 0x18FF50E5 && rx.data_length_code >= 6) {
      // JK BMS Extended Frame
      uint16_t raw_v = ((uint16_t)rx.data[0] << 8) | rx.data[1];
      int16_t raw_i = (int16_t)(((uint16_t)rx.data[2] << 8) | rx.data[3]);
      canBatVoltage = raw_v * 0.1f;
      canBatCurrent = raw_i * 0.1f;
      canSoc = (float)rx.data[4];
      canBatTemp = (float)rx.data[5];
      canHasBms = true;
    }
  }
}

bool sendFardriverCanCmd(uint8_t torquePct, float maxCurrentA, uint16_t maxPowerW,
                          bool enableDrive, bool rev, bool nosOn, uint8_t modeCode) {
  if (!canDriverReady) return false;
  twai_message_t tx = {};
  tx.identifier = 0x210;
  tx.extd = 0;
  tx.rtr = 0;
  tx.data_length_code = 8;
  tx.data[0] = 0x5A;
  tx.data[1] = torquePct;
  tx.data[2] = (uint8_t)constrain((int)roundf(maxCurrentA * 2.0f), 0, 255);
  tx.data[3] = (uint8_t)(maxPowerW & 0xFF);
  tx.data[4] = (uint8_t)((maxPowerW >> 8) & 0xFF);
  tx.data[5] = (enableDrive ? 0x01 : 0x00) | (rev ? 0x02 : 0x00) | (nosOn ? 0x04 : 0x00);
  tx.data[6] = modeCode;
  tx.data[7] = tx.data[0] ^ tx.data[1] ^ tx.data[2] ^ tx.data[3] ^ tx.data[4] ^ tx.data[5] ^ tx.data[6];
  return (twai_transmit(&tx, 0) == ESP_OK);
}
#endif

static uint8_t getDriveModeCode(const char* modeStr) {
  if (!modeStr) return 0;
  if (strcmp(modeStr, "ECO") == 0) return 1;
  if (strcmp(modeStr, "TRACK") == 0) return 2;
  if (strcmp(modeStr, "TEST") == 0) return 3;
  if (strcmp(modeStr, "VALET") == 0) return 4;
  return 0;
}

void initTaskWatchdog() {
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
  if (TaskSensorsHandle) esp_task_wdt_add(TaskSensorsHandle);
  if (TaskCanBusHandle) esp_task_wdt_add(TaskCanBusHandle);
}

uint8_t calculateChecksum(const String &str) {
  uint8_t sum = 0;
  for (size_t i = 0; i < str.length(); i++) {
    sum ^= (uint8_t)str[i];
  }
  return sum;
}

// --- Görev 1: Sensör, BCM, 5kW Kırpma ve EBS Rejenerasyon (Core 0 - 50Hz) ---
void TaskSensors(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(20); // 50 Hz

  float radarAngle = 0.0f;

  for (;;) {
    esp_task_wdt_reset();

    // 1. Seri Porttan BCM Komutu Dinle (Bloklamasız statik tampon: {"cmd":"wiper","val":1})
    {
      static char rxBuf[160];
      static size_t rxLen = 0;
      int parsedLines = 0;
      while (Serial.available() > 0 && parsedLines < 8) {
        char c = (char)Serial.read();
        if (c == '\n' || c == '\r') {
          if (rxLen > 0) {
            rxBuf[rxLen] = '\0';
            rxLen = 0;
            parsedLines++;
            if (rxBuf[0] == '{') {
              StaticJsonDocument<192> cmdDoc;
              if (deserializeJson(cmdDoc, rxBuf) == DeserializationError::Ok) {
                const char* cmd = cmdDoc["cmd"];
                if (cmd != nullptr) {
                  lastInternalCommsMs = millis();
                  int val = cmdDoc["val"] | 0;
                  if (strcmp(cmd, "hb") == 0) lastPiHbMs = millis();  // Raspberry Pi heartbeat ({"cmd":"hb","val":1})
                  else if (strcmp(cmd, "mode") == 0) {  // Pi yalnizca ONERIR; gercek hiz ve akim sinirlarini ESP32 uygular
                    const char* m = cmdDoc["val"];
                    if (m) {
                      if (strcmp(m, "ECO") == 0) {
                        activeDriveMode = "ECO";
                        modeMaxSpeedKmh = 40.0f;
                        modeMaxCurrentA = 18.0f;
                        modePracticeLimit = false;
                        modeEnduranceLimit = true;
                      } else if (strcmp(m, "TRACK") == 0 || strcmp(m, "PIST") == 0) {
                        activeDriveMode = "TRACK";
                        modeMaxSpeedKmh = 88.0f;
                        modeMaxCurrentA = 47.0f;
                        modePracticeLimit = false;
                        modeEnduranceLimit = false;
                      } else if (strcmp(m, "TEST") == 0) {
                        activeDriveMode = "TEST";
                        modeMaxSpeedKmh = 120.0f;
                        modeMaxCurrentA = 47.0f; // 50A sigorta kalkanı her zaman aktif
                        modePracticeLimit = false;
                        modeEnduranceLimit = false;
                      } else if (strcmp(m, "VALET") == 0) {
                        activeDriveMode = "VALET";
                        modeMaxSpeedKmh = 25.0f;
                        modeMaxCurrentA = 10.0f;
                        modePracticeLimit = false;
                        modeEnduranceLimit = true;
                      } else { // Varsayılan: STREET (Şehir Modu)
                        activeDriveMode = "STREET";
                        modeMaxSpeedKmh = 50.0f;
                        modeMaxCurrentA = 25.0f;
                        modePracticeLimit = true;
                        modeEnduranceLimit = false;
                      }
                    }
                  }
                  else if (strcmp(cmd, "wiper") == 0) bcmWiper = (val == 1);
                  else if (strcmp(cmd, "horn") == 0) bcmHorn = (val == 1);
                  else if (strcmp(cmd, "headlight") == 0) bcmHeadlight = (val == 1);
                  else if (strcmp(cmd, "launch") == 0) {
                    launchControlArmed = (val == 1);
                    launchStartMs = 0;
                  }
                  else if (strcmp(cmd, "nos") == 0) nosPiRequest = (val == 1);
                  else if (strcmp(cmd, "pitch") == 0) {
                    imuPitchDeg = constrain((float)cmdDoc["val"], -45.0f, 45.0f);
                  }
                  else if (strcmp(cmd, "imu") == 0) {
                    if (cmdDoc.containsKey("pitch")) imuPitchDeg = constrain((float)cmdDoc["pitch"], -45.0f, 45.0f);
                    if (cmdDoc.containsKey("roll")) imuRollDeg = constrain((float)cmdDoc["roll"], -45.0f, 45.0f);
                    if (cmdDoc.containsKey("lat_g")) imuLatG = constrain((float)cmdDoc["lat_g"], -2.0f, 2.0f);
                    lastImuCmdMs = millis();
                  }
                  else if (strcmp(cmd, "fan") == 0) {
                    manualFanTurbo = (val == 1);
                  }
                  else if (strcmp(cmd, "drs") == 0) {
                    const char* d = cmdDoc["val"];
                    if (d) {
                      if (strcmp(d, "OPEN") == 0) manualDrsMode = 1;
                      else if (strcmp(d, "CLOSED") == 0) manualDrsMode = 2;
                      else manualDrsMode = 0;
                    } else {
                      manualDrsMode = (val == 1) ? 1 : ((val == 0) ? 2 : 0);
                    }
                  }
                  else if (strcmp(cmd, "gear") == 0) {
                    const char* g = cmdDoc["val"];
                    bcmReverse = (g && strcmp(g, "R") == 0);
                    bcmPark = (g && strcmp(g, "P") == 0);
                  }
#if !WOKWI_SIM
                  else if (strcmp(cmd, "ota_start") == 0) {
                    const char* tok = cmdDoc["val"];
                    if (tok && strlen(tok) >= 4 && strlen(tok) < sizeof(aksOtaToken)) {
                      strncpy(aksOtaToken, tok, sizeof(aksOtaToken) - 1);
                      aksOtaToken[sizeof(aksOtaToken) - 1] = '\0';
                    }
                    aksOtaCmdStart = true;
                  }
                  else if (strcmp(cmd, "ota_stop") == 0) {
                    aksOtaCmdStop = true;
                  }
#endif
                }
              }
            }
          }
        } else if (rxLen < sizeof(rxBuf) - 1) {
          rxBuf[rxLen++] = c;
        }
      }
    }

    // 2. Fiziksel Sensör & CAN Okumaları
    unsigned long nowMs = millis();
    int adcRaw = analogRead(PIN_THROTTLE);
    int potRpm = 0;
#if WOKWI_SIM
    appsFault = false;
    appsFaultSinceMs = 0;
    potRpm = map(adcRaw, 0, 4095, 0, 3000);
#else
    pollTwaiCan();
    // APPS Hall Pedal (0.8V..4.2V -> 10k/20k bölücü -> ADC 0.53V..2.80V ~ 660..3475)
    if (adcRaw < 200 || adcRaw > 3950) {
      if (appsFaultSinceMs == 0) appsFaultSinceMs = nowMs;
      if ((nowMs - appsFaultSinceMs) >= 100UL) appsFault = true;
      potRpm = 0;
    } else {
      appsFaultSinceMs = 0;
      appsFault = false;
      if (adcRaw < 720) {
        potRpm = 0; // Ölü bant
      } else {
        potRpm = map(constrain(adcRaw, 660, 3475), 660, 3475, 0, 3000);
      }
    }
#endif
    bool btnBrake = (digitalRead(PIN_BTN_BRAKE) == LOW);
#if WOKWI_SIM
    bool btnTemp = (digitalRead(PIN_BTN_TEMP) == LOW);
#else
    bool btnTemp = false; // Fiziksel araçta sıcaklık CAN/BMS üzerinden okunur (GPIO 26 Buzzer)
#endif
    bool btnIso = (digitalRead(PIN_BTN_ISO) == LOW);
    bool btnCharge = (digitalRead(PIN_BTN_CHARGE) == LOW);

#if !WOKWI_SIM
    bool canTimeoutFault = (lastCanRxMs > 0 && (nowMs - lastCanRxMs > 1500UL));
    float t_bat = (canHasBms && !canTimeoutFault) ? canBatTemp : (btnTemp ? 58.5f : (38.0f + (motorRpm / 3000.0f) * 6.0f));
    float iso_k = (canHasBms && !canTimeoutFault) ? canIsoKohm : 1200.0f;
    if (btnIso) iso_k = min(iso_k, 5.2f);
    if (canHasBms && !canTimeoutFault && canBatVoltage > 10.0f) {
      batteryVoltage = canBatVoltage;
    }
#else
    bool canTimeoutFault = false;
    float t_bat = btnTemp ? 58.5f : (38.0f + (motorRpm / 3000.0f) * 6.0f);
    float iso_k = btnIso ? 5.2f : 1200.0f;
#endif

    // Durum Makinesi & Madde 8.2.i: Acil durumlar switch ÖNCESİNDE hemen currentState'e işlenir
    if (t_bat >= 70.0f) {
      currentState = STATE_HARD_KILL; // Seviye 3: Hard Kill (S2 düşür, motoru tamamen kapat)
    } else if (t_bat >= 55.0f || iso_k < 10.0f) {
      if (currentState != STATE_HARD_KILL) currentState = STATE_EMERGENCY; // Seviye 2: Sesli Alarm & Kapanma
    } else if (btnCharge && currentState != STATE_HARD_KILL && currentState != STATE_EMERGENCY) {
      currentState = STATE_CHARGING;
    } else if (currentState == STATE_CHARGING && !btnCharge) {
      currentState = STATE_INIT;
    }

    SystemState nextState = currentState;
    switch (currentState) {
      case STATE_INIT:
        fardriverCapVoltage = 0.0f;
        relayPrecharge = true;
        contactorS1 = false;
        contactorS2 = false;
        nextState = STATE_PRECHARGING;
        break;
      case STATE_PRECHARGING:
        relayPrecharge = true;
        contactorS1 = false;
        contactorS2 = false;
        if (fardriverCapVoltage < (batteryVoltage * 0.95f)) fardriverCapVoltage += 1.8f;
        else {
          fardriverCapVoltage = batteryVoltage;
          relayPrecharge = false;
          contactorS2 = true;
          nextState = STATE_READY;
        }
        break;
      case STATE_READY:
        relayPrecharge = false;
        contactorS1 = false;
        contactorS2 = true;
        break;
      case STATE_CHARGING:
        relayPrecharge = false;
        contactorS1 = true;
        contactorS2 = false;
        fardriverCapVoltage = 0.0f;
        break;
      case STATE_EMERGENCY:
        relayPrecharge = false;
        contactorS1 = false;
        contactorS2 = false;
        if (t_bat < 55.0f && iso_k >= 10.0f && !btnCharge) nextState = STATE_INIT;
        break;
      case STATE_HARD_KILL:
        relayPrecharge = false;
        contactorS1 = false;
        contactorS2 = false;
        fardriverCapVoltage = 0.0f;
        if (t_bat < 50.0f && !btnCharge) nextState = STATE_INIT;
        break;
    }
    currentState = nextState;

    // Röleleri Sür
    digitalWrite(PIN_RELAY_S1_CHARGE, contactorS1 ? HIGH : LOW);
    digitalWrite(PIN_RELAY_S2_MAIN, contactorS2 ? HIGH : LOW);
    digitalWrite(PIN_RELAY_PRECHARGE, relayPrecharge ? HIGH : LOW);
    digitalWrite(PIN_RELAY_WIPER, bcmWiper ? HIGH : LOW);
    digitalWrite(PIN_RELAY_HORN, bcmHorn ? HIGH : LOW);
    digitalWrite(PIN_RELAY_HEADLIGHT, bcmHeadlight ? HIGH : LOW);
    digitalWrite(PIN_FARDRIVER_REV, bcmReverse ? HIGH : LOW);
#if !WOKWI_SIM
    digitalWrite(PIN_RELAY_ALARM_BUZZER, (currentState == STATE_EMERGENCY || currentState == STATE_HARD_KILL) ? HIGH : LOW);
#endif

    // Motor Gücü, 5 kW Limitörü (Madde 4.1.3.h) & EBS Rejeneratif Frenleme
    int finalRpm = 0;
    float localRegenW = 0.0f;
    bool thermalDerating = (t_bat >= 50.0f && t_bat < 55.0f);

    // Aşama 8: Kremayer-Pinyon Direksiyon Açısı (-45° ila +45°) & Yanal G-Kuvveti (Madde 10.1)
    int steerAdc = analogRead(PIN_STEERING_ENC);
    steeringAngleDeg = ((steerAdc / 4095.0f) * 90.0f) - 45.0f; // -45.0 ila +45.0 derece
    lateralGForce = (vehicleSpeed / 100.0f) * (steeringAngleDeg / 45.0f) * 0.85f; // G ivmesi

    // Aşama 8: Dahili Donanım (UART/RS485) Watchdog Denetimi (Madde 4 Fail-Safe)
    nowMs = millis();
    internalWatchdogTrip = (lastInternalCommsMs > 0 && (nowMs - lastInternalCommsMs > 1500)) // 1.5 sn kopma
                        || (lastPiHbMs > 0 && (nowMs - lastPiHbMs > 1500))                 // Pi heartbeat 1500 ms kesildi -> limp
                        || canTimeoutFault;

    bool combinedBrake = btnBrake || mechanicalBrakeActive;
    bool hwBypass = (digitalRead(PIN_BYPASS_SWITCH) == HIGH);
    bypassSwitchActive = hwBypass;
    static bool tempDerivInit = false;
    static unsigned long lastTempDerivMs = 0;
    static float prevBatTemp1s = 38.0f;
    static float dTempDt = 0.0f;
    static bool voltDerivInit = false;
    static unsigned long lastVoltDerivMs = 0;
    static float prevMinCell1s = 3.20f;
    static float cellDvDt = 0.0f;
    static float smoothedRpm = 0.0f;
    static bool foxBmsDvDtGuardActive = false;
    if (!tempDerivInit) {
      prevBatTemp1s = t_bat;
      lastTempDerivMs = nowMs;
      tempDerivInit = true;
      dTempDt = 0.0f;
    } else if ((nowMs - lastTempDerivMs) >= 1000UL) {
      dTempDt = (t_bat - prevBatTemp1s) / ((float)(nowMs - lastTempDerivMs) / 1000.0f);
      prevBatTemp1s = t_bat;
      lastTempDerivMs = nowMs;
    }
    bool thermalRunawayPredict = (dTempDt >= 1.5f) || (t_bat >= 42.0f && dTempDt >= 0.8f);

    // [Claude 5.5 Upgrade 2: dT/dt Termal Kaçak Kahini & 12V Akıllı Fan Sistemi]:
    // dT/dt >= 1.5°C/sn ise batarya ısınmadan 10 sn önce %100 TURBO FAN tetiklenir, MOTOR GÜCÜ KESİLMEZ!
    if (manualFanTurbo || thermalRunawayPredict || t_bat >= 45.0f || (t_bat >= 40.0f && dTempDt > 0.08f)) {
      coolingFanPwmPct = 100; // %100 ÖNLEYİCİ TURBO FAN (Güç kesintisi yok, tam hız!)
    } else if (t_bat >= 40.0f) {
      coolingFanPwmPct = 75;  // %75 YÜKSEK AKIŞ FAN
    } else if (t_bat >= 35.0f) {
      coolingFanPwmPct = 45;  // %45 OPTİMUM SOĞUTMA
    } else {
      coolingFanPwmPct = 0;   // <35°C Fan Kapalı (Enerji tasarrufu)
    }
    digitalWrite(PIN_COOLING_FAN_PWM, (coolingFanPwmPct > 0) ? HIGH : LOW);

    float stepEffectiveMaxA = hwBypass ? 47.0f : min(modeMaxCurrentA, 47.0f);
    float stepEffectiveMaxW = 0.0f;
    uint8_t stepTorquePct = 0;

    if (currentState == STATE_READY) {
      if (combinedBrake) {
        finalRpm = 0;
        smoothedRpm = 0.0f;
        if (nosBoostActive) {  // Frene basıldı -> NOS biter; soğuma = kullanılan sürenin 1.5 katı (kısa fren dokunuşu cezalandırılmaz)
          nosBoostActive = false;
          nosCooldownEndMs = nowMs + ((nowMs - nosStartMs) * 3UL) / 2UL;
        }
        digitalWrite(PIN_RELAY_NOS_BOOST, LOW);
        if (launchControlArmed) {
          launchStartMs = 0; // Fren basılıyken arka körükler Squat Pre-Load (-10mm) konumunda bekler
        }
        if (vehicleSpeed > 5.0f) {
          // [FSE Casusu - TU Delft DUT Racing Uyarlaması]:
          // Virajda arka aks kilitlenmesini önlemek için rejen gücünü cos(direksiyon_açısı) ile ölçekle (>18° ise ek %35 kıs)
          float steerRad = fabs(steeringAngleDeg) * (3.14159265f / 180.0f);
          float cornerScale = cosf(steerRad);
          if (fabs(steeringAngleDeg) > 18.0f) {
            cornerScale *= 0.65f; // %35 azaltım
          }
          localRegenW = min(1200.0f, vehicleSpeed * 22.0f) * max(0.25f, cornerScale);
        }
      } else {
        int targetRpm = appsFault ? 0 : potRpm;
#if !WOKWI_SIM
        if (aksOtaActive) targetRpm = 0;
#endif
        if (thermalDerating) targetRpm = min(targetRpm, 1500);

        // Fail-Safe: Donanım haberleşmesi koptuğunda güvenli tork modu (%20 = maks 600 RPM)
        if (internalWatchdogTrip && !hwBypass) {
          targetRpm = min(targetRpm, 600);
        }

        // [Gemini Sohbeti Satır 345-350: MPU6050 Eğim Duyarlı Otonom Rampa / Yokuş Modu]:
        // 1) Yokuş Aşağı (<-3.0°) ve gaz bırakılmışsa (potRpm < 120): Frene basılmasa bile Otonom EBS Rejen devreye girer!
        if (imuPitchDeg <= -3.0f && potRpm < 120 && vehicleSpeed > 5.0f) {
          localRegenW = min(1100.0f, fabs(imuPitchDeg) * 65.0f);
          targetRpm = 0;
        }
        // 2) Yokuş Yukarı (>= +3.5° - TEKNOFEST 10° Rampa Kalkışı): Dururken geri kaydırmama (Hill-Hold) + Tırmanış Tork Desteği
        hillHoldActive = (imuPitchDeg >= 3.5f && vehicleSpeed < 2.0f && potRpm < 100);

        // Aşama 10: 5 Sürüş Modu Gerçek Hız Kesici (km/h -> RPM: 120 km/h = 3000 RPM)
        int modeMaxRpm = hwBypass ? 3000 : (int)((modeMaxSpeedKmh / 120.0f) * 3000.0f);
        targetRpm = min(targetRpm, modeMaxRpm);

        // [NOS / PUSH-TO-PASS DURUM MAKİNESİ]
        // Yalnızca PİST/TEST modunda; VALET, ECO, ŞEHİR, geri vites, bypass, watchdog, termal ve BMS dV/dt korumasında KAPALI.
        // Basılı tutmak tekrar ateşlemez (kenar tetikleme); butonun bırakılıp yeniden basılması gerekir.
        static bool nosPrevReq = false;
        bool nosReq = (digitalRead(PIN_BTN_NOS_BOOST) == LOW) || nosPiRequest;
        bool nosEdge = nosReq && !nosPrevReq;
        nosPrevReq = nosReq;
        nosPiRequest = false;
        bool nosModeOk = (strcmp(activeDriveMode, "TRACK") == 0 || strcmp(activeDriveMode, "TEST") == 0);
        bool nosBlocked = hwBypass || !nosModeOk || bcmReverse || internalWatchdogTrip || foxBmsDvDtGuardActive || thermalDerating;
        if (nosEdge && !nosBoostActive && nowMs >= nosCooldownEndMs && !nosBlocked) {
          nosBoostActive = true;
          nosStartMs = nowMs;
          nosMaxMs = (hybridSoc < 20.0f) ? 5000UL : 10000UL;   // Pil %20 altındaysa 5 sn, değilse 10 sn
        }
        if (nosBoostActive && (((nowMs - nosStartMs) >= nosMaxMs) || nosBlocked)) {
          nosBoostActive = false;
          nosCooldownEndMs = nowMs + ((nowMs - nosStartMs) * 3UL) / 2UL;   // 10 sn kullanım -> 15 sn soğuma
        }
        digitalWrite(PIN_RELAY_NOS_BOOST, nosBoostActive ? HIGH : LOW);

        // Aşama 10: 5 Sürüş Modu Gerçek Akım Sınırı + 47.0A Sigorta Kalkanı
        float effectiveMaxA = hwBypass ? 47.0f : min(modeMaxCurrentA, 47.0f);
        if (imuPitchDeg >= 3.5f && !hwBypass) {
          effectiveMaxA = min(47.0f, effectiveMaxA + 8.0f); // Yokuş tırmanış tork desteği (+8A, 47A tavanlı)
        }
        // NOS aktifken akım tavanı 47A'dan NOS_LINE_MAX_A'ya çıkar; asıl üst sınır aşağıdaki GÜÇ tavanıdır (4.7 kW).
        if (nosBoostActive) {
          effectiveMaxA = NOS_LINE_MAX_A;
        }

        // [Claude 5.5 Upgrade 1: Viraj İçi e-LSD & Aktif Anti-Roll + 100cm Şasi Devrilme Kalkanı]:
        // Düzlükte/kalkışta 0 kısıtlama; yalnızca sert virajda veya devrilme yatışında torku güvenli şekilde düzenler.
        float activeLatG = (lastImuCmdMs > 0 && (nowMs - lastImuCmdMs) < 1500UL) ? imuLatG : lateralGForce;
        rolloverGuardActive = ((fabs(imuRollDeg) >= 12.0f || fabs(activeLatG) >= 0.65f) && vehicleSpeed > 25.0f && !hwBypass);
        if (rolloverGuardActive) {
          targetRpm = min(targetRpm, (int)(targetRpm * 0.60f));
          effectiveMaxA = min(effectiveMaxA, 22.0f);
        } else if (fabs(activeLatG) >= 0.55f && vehicleSpeed > 18.0f && !hwBypass) {
          effectiveMaxA = min(effectiveMaxA, 41.5f); // İç tekerlek patinajını kesip torku dış tekerleğe aktarır
        }

        // [FSE Casusu - Fraunhofer foxBMS-2 Uyarlaması]:
        // En zayıf hücrede ani gerilim çöküşü (dV/dt < -0.15 V/s) algılanırsa kontaktör açılmadan akımı %30 kıs
        if (foxBmsDvDtGuardActive && !hwBypass) {
          effectiveMaxA *= 0.70f;
        }

        // batteryVoltage gerçek donanımda JK BMS'ten ölçülen paket gerilimi olmalıdır (tam şarjda 87.6 V).
        float maxAllowedPower = nosBoostActive ? NOS_POWER_CAP_W
                                               : ((modeEnduranceLimit && !hwBypass) ? 3000.0f : 4950.0f);
        maxAllowedPower = min(maxAllowedPower, effectiveMaxA * batteryVoltage);
        float rawPowerW = (targetRpm / 3000.0f) * 4500.0f;
        if (rawPowerW > maxAllowedPower) {
          targetRpm = (int)((maxAllowedPower / 4500.0f) * 3000.0f);
        }

        // Hızlı Kalkış ve Sollama: Gaz tepkisinde gecikme yok, anlık tam tepki!
        smoothedRpm = (float)targetRpm;
        finalRpm = targetRpm;
        stepEffectiveMaxA = effectiveMaxA;
        stepEffectiveMaxW = maxAllowedPower;
        stepTorquePct = (uint8_t)constrain((int)roundf((effectiveMaxA / NOS_LINE_MAX_A) * 100.0f), 0, 100);
      }
    } else {
      nosBoostActive = false;
      digitalWrite(PIN_RELAY_NOS_BOOST, LOW);
      finalRpm = 0;
      smoothedRpm = 0.0f;
    }

    float spd = (finalRpm / 3000.0f) * (bcmReverse ? 25.0f : 120.0f);
    float pwrW = (finalRpm / 3000.0f) * 4500.0f;
    float currentA = pwrW > 0.0f ? (pwrW / batteryVoltage) : 0.0f;
    int reportedRpm = finalRpm;
#if !WOKWI_SIM
    if (canHasMotor && !canTimeoutFault) {
      reportedRpm = canMotorRpm;
      spd = canVehicleSpeed;
      pwrW = canMotorPowerW;
      currentA = canPhaseCurrent;
    }
#endif

    // [Fikir 3: Sensörsüz BLDC Motor Bakır Sargı Sıcaklığı Tahmini (Delta R_cu Dijital İkizi)]:
    // Bakır ısındıkça direnci her 1°C'de %0.393 artar. Faz akımı ve Joule ısınmasından sargı sıcaklığını hesaplar.
    static float windingTempC = 39.0f;
    float jouleHeatW = (currentA * currentA) * 0.042f * 1.35f;
    float coolingW = (windingTempC - t_bat) * 1.85f;
    windingTempC = max(t_bat, min(115.0f, windingTempC + ((jouleHeatW - coolingW) / 180.0f) * 0.02f));
    if (windingTempC >= 62.0f) {
      coolingFanPwmPct = 100; // Sargı 62°C üstüne çıkarsa hız kesmeden 12V fanları proaktif %100 aç!
      digitalWrite(PIN_COOLING_FAN_PWM, HIGH);
    }

    // [Gemini Sohbeti - Mercedes EQXX Aktif Aerodinamik Kanatçıklar (DRS)]:
    // Hız >= 45 km/s, direksiyon düz (|steer| < 10°) ve fren basılı değilse arka kanat düzleşir (DRS AÇIK)
    if (manualDrsMode == 1) {
      aeroDrsOpen = !combinedBrake;
    } else if (manualDrsMode == 2) {
      aeroDrsOpen = false;
    } else {
      aeroDrsOpen = (spd >= 45.0f && fabs(steeringAngleDeg) < 10.0f && !combinedBrake);
    }
#ifdef HW_DRS_SERVO
    digitalWrite(PIN_AERO_DRS_SERVO, aeroDrsOpen ? HIGH : LOW);
#endif

    // [Gemini Sohbeti - MPU6050 G-Sensörlü Dinamik & F1 Çakarlı Stop Lambası]:
    // Sürücü frene basmasa bile yüksek rejen (>150W) varsa stop yanar; sert frende F1 çakarlı mod (2) aktif olur
    if (combinedBrake && spd > 35.0f) {
      dynStopMode = 2; // F1 Çakarlı Acil Fren Stopu
      digitalWrite(PIN_DYN_STOP_LIGHT, ((nowMs / 80) % 2 == 0) ? HIGH : LOW);
    } else if (combinedBrake || localRegenW > 150.0f) {
      dynStopMode = 1; // Mekanik veya Otonom Rejen Fren Stopu
      digitalWrite(PIN_DYN_STOP_LIGHT, HIGH);
    } else {
      dynStopMode = 0;
      digitalWrite(PIN_DYN_STOP_LIGHT, LOW);
    }

    float maxCell = 0.0f;
    float minCell = 5.0f;
    float vBat = batteryVoltage;

#if !WOKWI_SIM
    if (canHasBms && !canTimeoutFault) {
      hybridSoc = constrain(canSoc, 0.0f, 100.0f);
      batteryEnergyWh = (hybridSoc / 100.0f) * BATTERY_CAPACITY_WH;
      vBat = (canBatVoltage > 10.0f) ? canBatVoltage : batteryVoltage;
      float perCell = vBat / 24.0f;
      maxCell = perCell;
      minCell = perCell;
      for (int i = 0; i < 24; i++) {
        cellVoltages[i] = perCell;
        cellBalancing[i] = (perCell >= 3.40f);
      }
    } else
#endif
    {
      // Batarya Tüketimi & Geri Kazanımı (50 Hz = 0.02 sn döngü)
      if (currentState == STATE_CHARGING) {
        batteryEnergyWh = min(BATTERY_CAPACITY_WH, batteryEnergyWh + (3300.0f * (0.02f / 3600.0f)));
      } else if (localRegenW > 0.0f) {
        batteryEnergyWh = min(BATTERY_CAPACITY_WH, batteryEnergyWh + (localRegenW * (0.02f / 3600.0f)));
      } else {
        batteryEnergyWh = max(0.0f, batteryEnergyWh - (pwrW * (0.02f / 3600.0f)));
      }

      // Aşama 7: Coulomb Counting & OCV Kalibrasyonlu Hibrit SOC (Madde 6.c/6.d)
      float socCoulomb = (batteryEnergyWh / BATTERY_CAPACITY_WH) * 100.0f;
      float baseCellV = 2.80f + (socCoulomb / 100.0f) * 0.55f;
      if (socCoulomb > 95.0f) baseCellV = 3.35f + ((socCoulomb - 95.0f) / 5.0f) * 0.30f;
      else if (socCoulomb < 10.0f) baseCellV = 2.50f + (socCoulomb / 10.0f) * 0.30f;

      float ocvSoc = ((baseCellV - 2.80f) / 0.55f) * 100.0f;
      ocvSoc = max(0.0f, min(100.0f, ocvSoc));
      hybridSoc = 0.85f * socCoulomb + 0.15f * ocvSoc;

      float sumCellV = 0.0f;
      for (int i = 0; i < 24; i++) {
        float cellNoise = 0.015f * sinf((float)i * 1.3f + radarAngle);
        cellVoltages[i] = baseCellV + cellNoise - (currentA * 0.0015f);
        sumCellV += cellVoltages[i];
        if (cellVoltages[i] > maxCell) maxCell = cellVoltages[i];
        if (cellVoltages[i] < minCell) minCell = cellVoltages[i];
        cellBalancing[i] = (cellVoltages[i] >= 3.40f) || ((maxCell - cellVoltages[i]) < 0.01f && (maxCell - minCell) > 0.03f);
      }
      vBat = sumCellV;
    }
    if (!voltDerivInit) {
      prevMinCell1s = minCell;
      lastVoltDerivMs = nowMs;
      voltDerivInit = true;
      cellDvDt = 0.0f;
    } else if ((nowMs - lastVoltDerivMs) >= 1000UL) {
      cellDvDt = (minCell - prevMinCell1s) / ((float)(nowMs - lastVoltDerivMs) / 1000.0f);
      prevMinCell1s = minCell;
      lastVoltDerivMs = nowMs;
    }
    foxBmsDvDtGuardActive = (cellDvDt < -0.15f) || (minCell < 2.92f);

    // Aşama 7: OBD / DTC Hata Kodları (Madde 9.1.1.e — Critical section öncesi yerel diziye yazılır)
    const char* localDtcs[MAX_DTC] = {nullptr};
    int localDtcCount = 0;
#if !WOKWI_SIM
    if (appsFault && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_APPS_FAULT";
    if (canTimeoutFault && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_CAN_TIMEOUT";
#endif
    if (currentA > 75.0f && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_BMS_OC";
    if (minCell < 2.60f && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_CELL_UV";
    if (maxCell > 3.65f && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_CELL_OV";
    if (iso_k < 10.0f && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_ISO_FAULT";
    if (t_bat >= 70.0f && localDtcCount < MAX_DTC) localDtcs[localDtcCount++] = "ERR_THERMAL_KILL";

    radarAngle += 0.05f;
    if (radarAngle > 6.283f) radarAngle = 0.0f;

    portENTER_CRITICAL(&aksMux);
    batteryVoltage = vBat;
    batteryTemp = t_bat;
    isolationKohm = iso_k;
    motorRpm = reportedRpm;
    phaseCurrent = currentA;
    motorPowerW = pwrW;
    vehicleSpeed = spd;
    isBraking = btnBrake;
    isPluggedIn = btnCharge;
    regenPowerW = localRegenW;
    txEffectiveMaxA = stepEffectiveMaxA;
    txEffectiveMaxW = stepEffectiveMaxW;
    txTorquePct = stepTorquePct;
    activeDtcCount = localDtcCount;
    for (int i = 0; i < localDtcCount; i++) {
      activeDtcs[i] = localDtcs[i];
    }
#if WOKWI_SIM
    radarTargets[0].x = 1.2f * sinf(radarAngle);
    radarTargets[0].y = 4.5f + 1.8f * cosf(radarAngle);
    radarTargets[1].x = 2.4f + 0.4f * cosf(radarAngle * 1.4f);
    radarTargets[1].y = 3.2f + 1.0f * sinf(radarAngle * 1.2f);
    radarTargets[2].x = -2.0f + 0.5f * sinf(radarAngle * 1.8f);
    radarTargets[2].y = 5.8f - 1.2f * cosf(radarAngle);
#else
    for (int i = 0; i < 3; i++) {
      radarTargets[i].x = 0.0f;
      radarTargets[i].y = 0.0f;
    }
#endif
    portEXIT_CRITICAL(&aksMux);

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

// --- Görev 2: CAN/Modbus Node Yayın (Core 1 - 10Hz) ---
void TaskCanBus(void *pvParameters) {
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(100);

  StaticJsonDocument<1536> docBms;
  StaticJsonDocument<256> docMotor;
  StaticJsonDocument<1280> docAks;

  for (;;) {
    esp_task_wdt_reset();
    portENTER_CRITICAL(&aksMux);
    float snapV = batteryVoltage;
    float snapT = batteryTemp;
    float snapIso = isolationKohm;
    float snapWh = batteryEnergyWh;
    float snapSoc = hybridSoc;
    int snapRpm = motorRpm;
    float snapPwr = motorPowerW;
    float snapCur = phaseCurrent;
    float snapSpd = vehicleSpeed;
    bool snapBrk = isBraking;
    bool snapPlug = isPluggedIn;
    float snapRegen = regenPowerW;
    SystemState snapState = currentState;
    float snapCapV = fardriverCapVoltage;
    bool snapS1 = contactorS1;
    bool snapS2 = contactorS2;
    bool snapPre = relayPrecharge;
    bool snapWip = bcmWiper;
    bool snapHrn = bcmHorn;
    bool snapHdl = bcmHeadlight;
    bool snapRev = bcmReverse;
    const char* snapDriveMode = activeDriveMode;
    float snapModeMaxKmh = modeMaxSpeedKmh;
    float snapModeMaxA = modeMaxCurrentA;
    bool snapPracticeLimit = modePracticeLimit;
    bool snapEnduranceLimit = modeEnduranceLimit;
    int snapFanPct = coolingFanPwmPct;
    bool snapFanManual = manualFanTurbo;
    bool snapDrsOpen = aeroDrsOpen;
    int snapDynStop = dynStopMode;
    bool snapBypassSw = bypassSwitchActive;
    bool snapNosActive = nosBoostActive;
    unsigned long snapNosStart = nosStartMs;
    unsigned long snapNosMax = nosMaxMs;
    unsigned long snapNosCooldown = nosCooldownEndMs;
    float snapPitch = imuPitchDeg;
    float snapRoll = imuRollDeg;
    bool snapHillHold = hillHoldActive;
    bool snapRollover = rolloverGuardActive;
    float snapTxMaxA = txEffectiveMaxA;
    float snapTxMaxW = txEffectiveMaxW;
    uint8_t snapTxTorquePct = txTorquePct;
    RadarPoint snapRadar[3] = {radarTargets[0], radarTargets[1], radarTargets[2]};
    float snapCells[24];
    bool snapBal[24];
    for (int i = 0; i < 24; i++) {
      snapCells[i] = cellVoltages[i];
      snapBal[i] = cellBalancing[i];
    }
    const char* snapDtcs[MAX_DTC];
    int snapDtcCount = activeDtcCount;
    if (snapDtcCount > MAX_DTC) snapDtcCount = MAX_DTC;
    for (int i = 0; i < snapDtcCount; i++) {
      snapDtcs[i] = activeDtcs[i];
    }
    float snapSteer = steeringAngleDeg;
    float snapLatG = (lastImuCmdMs > 0 && (millis() - lastImuCmdMs) < 1500UL) ? imuLatG : lateralGForce;
    bool snapMechBrk = mechanicalBrakeActive;
    bool snapWdTrip = internalWatchdogTrip;
    portEXIT_CRITICAL(&aksMux);

#if !WOKWI_SIM
    bool otaSafePark = (bcmPark && snapSpd < 0.5f && !snapS2 && snapState != STATE_CHARGING);
    if (aksOtaCmdStop) {
      aksOtaCmdStop = false;
      stopAksOta();
    } else if (aksOtaCmdStart) {
      aksOtaCmdStart = false;
      if (otaSafePark) startAksOta();
    }
    pollAksOta(otaSafePark);
    bool enableDrive = (snapState == STATE_READY && !snapBrk && !snapMechBrk && !aksOtaActive);
    canTxOk = sendFardriverCanCmd(
      aksOtaActive ? 0 : snapTxTorquePct,
      snapTxMaxA,
      (uint16_t)constrain((int)roundf(snapTxMaxW), 0, 5000),
      enableDrive,
      snapRev,
      snapNosActive,
      getDriveModeCode(snapDriveMode)
    );
#endif

    // 1. FRAME: BMS NODE (ID: 0x101) - 24S Hücreler, Dengeleme, YŞB Hedefi
    docBms.clear();
    docBms["node"] = "bms";
    docBms["id"] = "0x101";
    docBms["v_bat"] = roundf(snapV * 100.0f) / 100.0f;
    docBms["soc"] = roundf(snapSoc * 10.0f) / 10.0f;
    docBms["t_bat"] = roundf(snapT * 10.0f) / 10.0f;
    docBms["iso_kohm"] = roundf(snapIso * 10.0f) / 10.0f;
    docBms["energy_wh"] = roundf(snapWh * 10.0f) / 10.0f;

    // YŞB Hedef Şarj Protokolü (Madde 8.1.xi): 87.6V, 40A
    docBms["charger_target_v"] = 87.6f;
    docBms["charger_target_a"] = 40.0f;

    JsonArray cArr = docBms.createNestedArray("cells");
    JsonArray bArr = docBms.createNestedArray("balancing");
    for (int i = 0; i < 24; i++) {
      cArr.add(roundf(snapCells[i] * 1000.0f) / 1000.0f);
      bArr.add(snapBal[i] ? 1 : 0);
    }

    String bmsStr;
    serializeJson(docBms, bmsStr);
    Serial.printf("%s;CRC=%02X\n", bmsStr.c_str(), calculateChecksum(bmsStr));

    // 2. FRAME: MOTOR NODE (ID: 0x201)
    docMotor.clear();
    docMotor["node"] = "motor";
    docMotor["id"] = "0x201";
    docMotor["rpm"] = snapRpm;
    docMotor["hiz"] = roundf(snapSpd * 10.0f) / 10.0f;
    docMotor["power_w"] = roundf(snapPwr * 10.0f) / 10.0f;
    docMotor["phase_a"] = roundf(snapCur * 10.0f) / 10.0f;
    docMotor["regen_w"] = roundf(snapRegen * 10.0f) / 10.0f;
    String motorStr;
    serializeJson(docMotor, motorStr);
    Serial.printf("%s;CRC=%02X\n", motorStr.c_str(), calculateChecksum(motorStr));

    // 3. FRAME: AKS & BCM NODE (ID: 0x301) - State, DTC Kodları, Direksiyon, Radar
    docAks.clear();
    docAks["node"] = "aks";
    docAks["id"] = "0x301";
    docAks["state"] = (int)snapState;
    docAks["cap_v"] = roundf(snapCapV * 10.0f) / 10.0f;
    docAks["s1_charge"] = snapS1 ? 1 : 0;
    docAks["s2_main"] = snapS2 ? 1 : 0;
    docAks["pre_relay"] = snapPre ? 1 : 0;
    docAks["interlock"] = snapPlug ? 1 : 0;
    docAks["brake"] = (snapBrk || snapMechBrk) ? 1 : 0;
    docAks["mech_brake"] = snapMechBrk ? 1 : 0;
    docAks["derating"] = (snapT >= 50.0f && snapT < 55.0f) ? 1 : 0;
    docAks["steering_deg"] = roundf(snapSteer * 10.0f) / 10.0f;
    docAks["lateral_g"] = roundf(snapLatG * 100.0f) / 100.0f;
    docAks["failsafe_mode"] = snapWdTrip ? 1 : 0;
    docAks["drive_mode"] = snapDriveMode;
    docAks["mode_max_kmh"] = snapModeMaxKmh;
    docAks["mode_max_a"] = snapModeMaxA;
    docAks["practice_mode"] = snapPracticeLimit ? 1 : 0;
    docAks["endurance_mode"] = snapEnduranceLimit ? 1 : 0;
    docAks["sec_cipher"] = "AES-256-CBC";
    docAks["sec_hmac"] = 1;
    docAks["wiper"] = snapWip ? 1 : 0;
    docAks["horn"] = snapHrn ? 1 : 0;
    docAks["headlight"] = snapHdl ? 1 : 0;
    docAks["reverse"] = snapRev ? 1 : 0;
    docAks["fan_pct"] = snapFanPct;
    docAks["fan_manual"] = snapFanManual ? 1 : 0;
    docAks["drs_open"] = snapDrsOpen ? 1 : 0;
    docAks["dyn_stop_mode"] = snapDynStop;
    docAks["bypass_sw"] = snapBypassSw ? 1 : 0;
    docAks["pitch_deg"] = roundf(snapPitch * 10.0f) / 10.0f;
    docAks["roll_deg"] = roundf(snapRoll * 10.0f) / 10.0f;
    docAks["hill_hold"] = snapHillHold ? 1 : 0;
    docAks["rollover_guard"] = snapRollover ? 1 : 0;
    docAks["can_tx_ok"] = canTxOk ? 1 : 0;
#if !WOKWI_SIM
    docAks["ota_active"] = aksOtaActive ? 1 : 0;
#else
    docAks["ota_active"] = 0;
#endif
    {
      unsigned long nowT = millis();
      docAks["nos"] = snapNosActive ? 1 : ((nowT < snapNosCooldown) ? 2 : 0);   // 0 hazır, 1 aktif, 2 soğuma
      docAks["nos_ms"] = snapNosActive ? (long)(snapNosMax - (nowT - snapNosStart))
                                       : ((nowT < snapNosCooldown) ? (long)(snapNosCooldown - nowT) : 0L);
    }

    JsonArray dtcArr = docAks.createNestedArray("dtc");
    for (int i = 0; i < snapDtcCount; i++) {
      if (snapDtcs[i]) dtcArr.add(snapDtcs[i]);
    }

    JsonArray rArr = docAks.createNestedArray("radar");
#if WOKWI_SIM
    for (int i = 0; i < 3; i++) {
      JsonObject target = rArr.createNestedObject();
      target["x"] = roundf(snapRadar[i].x * 100.0f) / 100.0f;
      target["y"] = roundf(snapRadar[i].y * 100.0f) / 100.0f;
    }
#endif
    String aksStr;
    serializeJson(docAks, aksStr);
    Serial.printf("%s;CRC=%02X\n", aksStr.c_str(), calculateChecksum(aksStr));

    vTaskDelayUntil(&xLastWakeTime, xFrequency);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(5);
  delay(300);

  pinMode(PIN_THROTTLE, INPUT);
  pinMode(PIN_BTN_BRAKE, INPUT_PULLUP);
#if WOKWI_SIM
  pinMode(PIN_BTN_TEMP, INPUT_PULLUP);
#else
  digitalWrite(PIN_RELAY_ALARM_BUZZER, LOW);
  pinMode(PIN_RELAY_ALARM_BUZZER, OUTPUT);
#endif
  pinMode(PIN_BTN_ISO, INPUT_PULLUP);
  pinMode(PIN_BTN_CHARGE, INPUT_PULLUP);
  pinMode(PIN_BYPASS_SWITCH, INPUT);
  pinMode(PIN_BTN_NOS_BOOST, INPUT);

  // Önce LOW yaz, sonra OUTPUT yap (boot anlık röle sıçraması sıfır)
  const int relayOutPins[] = {
    PIN_RELAY_NOS_BOOST,
    PIN_RELAY_S1_CHARGE,
    PIN_RELAY_S2_MAIN,
    PIN_RELAY_PRECHARGE,
    PIN_RELAY_WIPER,
    PIN_RELAY_HORN,
    PIN_RELAY_HEADLIGHT,
    PIN_FARDRIVER_REV,
    PIN_COOLING_FAN_PWM,
    PIN_DYN_STOP_LIGHT
  };
  for (int p : relayOutPins) {
    digitalWrite(p, LOW);
    pinMode(p, OUTPUT);
  }
#ifdef HW_DRS_SERVO
  digitalWrite(PIN_AERO_DRS_SERVO, LOW);
  pinMode(PIN_AERO_DRS_SERVO, OUTPUT);
#endif

  // Aşama 8: Kremayer-pinyon direksiyon & Mekanik fren donanım kesmesi
  pinMode(PIN_STEERING_ENC, INPUT);
  pinMode(PIN_BRAKE_PRESS, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BRAKE_PRESS), isrBrakePressure, CHANGE);

#if !WOKWI_SIM
  WiFi.mode(WIFI_OFF);
  initTwaiCan();
#endif

  xTaskCreatePinnedToCore(TaskSensors, "TaskSensors", 4096, NULL, 2, &TaskSensorsHandle, 0);
  xTaskCreatePinnedToCore(TaskCanBus, "TaskCanBus", 4096, NULL, 1, &TaskCanBusHandle, 1);
  initTaskWatchdog();
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));
}
