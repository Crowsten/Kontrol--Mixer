/*
  Sistem Kontrol Kecepatan Motor DC dengan PID Berbasis ESP32 dan FreeRTOS
  Konfigurasi: tombol + 7-segment, UART, WiFi (web + WebSocket), disimpan di flash (NVS)

  Hardware:
    ESP32 DevKit V1 (30 pin), L298N, motor JGA25-370 12V dengan encoder Hall,
    display 7-segment 4 digit 12 pin (multiplexing langsung ke GPIO), 3 tombol (+1 opsional arah).

  Library tambahan (PlatformIO lib_deps / Arduino Library Manager):
    "WebSockets" oleh Markus Sattler (WebSocketsServer.h)

  Perintah UART (115200 baud, akhiri dengan Enter). Perintah yang sama bisa dikirim dari web.
    HELP, GET, SET SP|KP|KI|KD|MAXPWM|CPR <nilai>, SAVE, DEFAULT,
    SSID <nama>, PASS <password>, WIFICLEAR, RESTART, ENC, ENCZERO, STATS,
    BTNMON, OPEN <0..1023>|OFF, VAR [1..4], DIR [FWD|REV]

  Putar arah: tombol "Arah" di web, perintah DIR (membalik) / DIR FWD / DIR REV, atau tombol fisik
  di GPIO36 (VP) dengan pull-up 10k ke 3V3 (matikan lewat ENABLE_DIR_BUTTON 0 kalau tidak dipasang).
  Motor dimatikan dan ditunggu berhenti dulu sebelum arah dibalik. Arah tidak disimpan ke flash
  (setelah restart selalu maju).

  Variasi demo (Kp/Ki/Kd siap pakai untuk video), tiga cara memilih:
    1. Web: tombol "Variasi demo" 1..4 di kartu Setpoint
    2. UART/web: perintah VAR 1 .. VAR 4 (VAR saja = daftar variasi)
    3. Tombol fisik: saat mode RUN (bukan mode edit), UP = variasi berikutnya, DOWN = sebelumnya
  Nilai tiap variasi bisa diubah di tabel PID_VARIANTS di bawah. Setpoint tidak ikut berubah.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <WebSocketsServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#if __has_include("esp_arduino_version.h")
  #include "esp_arduino_version.h"
#endif
#include "soc/gpio_reg.h"

// ===================== Definisi Pin =====================
#define PIN_MOTOR_ENA      2    // L298N ENA (PWM), jumper ENA dilepas
#define PIN_MOTOR_IN1      26   // L298N IN1
#define PIN_MOTOR_IN2      27   // L298N IN2
#define PIN_ENCODER_A      18   // Encoder kanal A (kuning)
#define PIN_ENCODER_B      19   // Encoder kanal B (hijau)
#define PIN_BUTTON_MODE    34   // Input-only, wajib pull-up 10k ke 3V3
#define PIN_BUTTON_UP      35   // Input-only, wajib pull-up 10k ke 3V3
#define PIN_BUTTON_DOWN    39   // (VN) Input-only, wajib pull-up 10k ke 3V3
#define ENABLE_DIR_BUTTON  1    // 1 = tombol putar arah terpasang di GPIO36 (VP), 0 = tidak ada
#define PIN_BUTTON_DIR     36   // (VP) Tombol putar arah, wajib pull-up 10k ke 3V3

//                               A   B   C   D   E   F   G   DP
static const uint8_t SEGMENT_PINS[8] = {22, 5, 14, 4, 15, 21, 32, 13};
//                               DIG1 DIG2 DIG3 DIG4
static const uint8_t DIGIT_PINS[4]   = {23, 17, 16, 33};

#if ENABLE_DIR_BUTTON
  #define BUTTON_COUNT 4
  static const uint8_t BUTTON_PINS[BUTTON_COUNT] = {
    PIN_BUTTON_MODE, PIN_BUTTON_UP, PIN_BUTTON_DOWN, PIN_BUTTON_DIR
  };
#else
  #define BUTTON_COUNT 3
  static const uint8_t BUTTON_PINS[BUTTON_COUNT] = {
    PIN_BUTTON_MODE, PIN_BUTTON_UP, PIN_BUTTON_DOWN
  };
#endif

// Display: common cathode, pin digit langsung ke GPIO (tanpa transistor)
#define DISPLAY_COMMON_ANODE    0   // 0 = common cathode, 1 = common anode
#define DISPLAY_USE_TRANSISTOR  0   // 0 = pin digit langsung ke display, 1 = lewat transistor

#if DISPLAY_COMMON_ANODE
  #define SEGMENT_ON  LOW
  #define SEGMENT_OFF HIGH
#else
  #define SEGMENT_ON  HIGH
  #define SEGMENT_OFF LOW
#endif

// Tanpa transistor: common cathode -> digit aktif LOW, common anode -> digit aktif HIGH.
// Dengan transistor (NPN untuk CC, PNP untuk CA): CC -> HIGH, CA -> LOW.
#if (DISPLAY_COMMON_ANODE && DISPLAY_USE_TRANSISTOR) || (!DISPLAY_COMMON_ANODE && !DISPLAY_USE_TRANSISTOR)
  #define DIGIT_ON  LOW
  #define DIGIT_OFF HIGH
#else
  #define DIGIT_ON  HIGH
  #define DIGIT_OFF LOW
#endif

// ===================== Parameter Sistem =====================
#define PWM_FREQUENCY_HZ           5000
#define PWM_RESOLUTION_BITS        10
#define PWM_MAX_DUTY               1023
#define PID_LOOP_PERIOD_MS         20
#define DISPLAY_REFRESH_PERIOD_MS  2
#define RPM_FILTER_ALPHA           0.3f    // Koefisien filter low-pass RPM (0..1)
#define CONFIG_SAVE_DELAY_MS       2000    // Simpan ke flash 2 s setelah perubahan terakhir
#define WIFI_CONNECT_TIMEOUT_MS    15000
#define WIFI_AP_SSID               "MotorPID-Setup"
#define WIFI_AP_PASSWORD           "motorpid123"
#define CONFIG_VERSION             1
#define DIR_CHANGE_MIN_STOP_MS     400     // Motor dimatikan minimal selama ini sebelum arah dibalik
#define DIR_CHANGE_MAX_STOP_MS     3000    // Batas tunggu jika RPM tidak turun
#define BUTTON_DEBOUNCE_MS         30
#define BUTTON_LONG_PRESS_MS       1500
#define BUTTON_REPEAT_DELAY_MS     500
#define BUTTON_REPEAT_INTERVAL_MS  80
#define UI_EDIT_TIMEOUT_MS         15000
#define UI_LABEL_DURATION_MS       800

// ===================== Konfigurasi Persisten (NVS) =====================
struct SystemConfig {
  uint16_t version;
  float    setpointRpm;       // Setpoint RPM poros output
  float    kp;
  float    ki;
  float    kd;
  uint16_t maxPwmDuty;        // Batas duty PWM (0..1023)
  uint16_t encoderCpr;        // Hitungan encoder per putaran poros output (mode x4)
  char     wifiSsid[33];
  char     wifiPassword[65];
  uint32_t crc32;
};

SystemConfig      systemConfig;
SemaphoreHandle_t configMutex;
volatile bool     isConfigDirty        = false;
volatile uint32_t configChangedAtMs    = 0;
volatile uint32_t scheduledRestartAtMs = 0;
Preferences       nvsPreferences;

// ===================== Status Bersama =====================
struct MotorStatus {
  float currentRpm;
  float setpointRpm;
  int   pwmDuty;
};

MotorStatus  motorStatus     = {0.0f, 0.0f, 0};
portMUX_TYPE statusSpinlock  = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE encoderSpinlock = portMUX_INITIALIZER_UNLOCKED;

volatile int32_t  encoderDeltaTicks = 0;
volatile int32_t  encoderTotalTicks = 0;
volatile uint8_t  encoderPrevState  = 0;
volatile uint32_t pidMaxJitterUs    = 0;
volatile uint32_t pidLastPeriodUs   = 0;

TaskHandle_t pidTaskHandle     = NULL;
TaskHandle_t buttonTaskHandle  = NULL;
TaskHandle_t displayTaskHandle = NULL;
TaskHandle_t uartTaskHandle    = NULL;
TaskHandle_t webTaskHandle     = NULL;
TaskHandle_t configTaskHandle  = NULL;

volatile bool isAccessPointMode      = false;
volatile bool isButtonMonitorEnabled = false;   // Tampilkan status mentah tombol di Serial (BTNMON)
volatile int  openLoopPwmDuty        = -1;      // >= 0: PWM tetap tanpa PID (OPEN), -1: PID aktif

volatile bool     isDirectionReverse        = false;  // Arah aktif: false = maju, true = mundur
volatile bool     requestedDirectionReverse = false;  // Arah yang diminta (dieksekusi aman oleh pidControlTask)
volatile uint32_t dirLabelUntilMs           = 0;      // Display menampilkan "d   F/r" sampai waktu ini

WebServer        httpServer(80);
WebSocketsServer webSocketServer(81);

// ===================== UI (Tombol + Display) =====================
enum UiMode : uint8_t {
  UI_MODE_RUN  = 0,
  UI_MODE_EDIT = 1
};

volatile uint8_t  currentUiMode      = UI_MODE_RUN;
volatile uint8_t  selectedParamIndex = 0;       // 0=SP, 1=KP, 2=KI, 3=KD
volatile uint32_t paramLabelUntilMs  = 0;
volatile uint32_t lastUiActivityMs   = 0;

static const char* PARAM_KEYS[4]  = {"SP", "KP", "KI", "KD"};
static const float PARAM_STEPS[4] = {1.0f, 0.1f, 0.5f, 0.01f};

// ===================== Variasi Demo PID =====================
// Ubah angka di tabel ini sesuai hasil tuning motor.
#define PID_VARIANT_COUNT 4

struct PidVariant {
  const char* name;
  float kp;
  float ki;
  float kd;
};

static const PidVariant PID_VARIANTS[PID_VARIANT_COUNT] = {
  {"P saja",      4.0f,  0.0f, 0.00f},   // Galat keadaan tunak terlihat
  {"PI",          4.0f, 15.0f, 0.00f},   // Galat tunak hilang
  {"Gain besar", 20.0f, 60.0f, 0.00f},   // Overshoot / osilasi
  {"PID + D",    20.0f, 60.0f, 0.05f},   // D meredam osilasi
};

volatile uint8_t  activeVariantIndex  = 0;      // 0 = tidak ada variasi aktif, 1..4 = variasi aktif
volatile uint32_t variantLabelUntilMs = 0;      // Display menampilkan "A   n" sampai waktu ini

// Font 7-segment: bit0..6 = A..G, bit7 = DP
static const uint8_t SEVEN_SEG_DIGITS[10] = {
  0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static const uint8_t SEVEN_SEG_PARAM_LABELS[4][4] = {
  {0x6D, 0x73, 0x00, 0x00},   // "SP"
  {0x73, 0x00, 0x00, 0x00},   // "P"
  {0x30, 0x00, 0x00, 0x00},   // "I"
  {0x5E, 0x00, 0x00, 0x00},   // "d"
};

// ===================== Utilitas Konfigurasi & Status =====================
uint32_t calculateCrc32(const uint8_t* data, size_t length) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; bit++) {
      crc = (crc >> 1) ^ (0xEDB88320 & (uint32_t)(-(int32_t)(crc & 1)));
    }
  }
  return ~crc;
}

void loadDefaultConfig(SystemConfig& config, bool preserveWifi) {
  char savedSsid[33];
  char savedPassword[65];
  if (preserveWifi) {
    memcpy(savedSsid, config.wifiSsid, sizeof(savedSsid));
    memcpy(savedPassword, config.wifiPassword, sizeof(savedPassword));
  }
  memset(&config, 0, sizeof(config));
  config.version     = CONFIG_VERSION;
  config.setpointRpm = 0.0f;    // Setpoint awal 0 supaya motor tidak langsung berputar
  config.kp          = 4.0f;
  config.ki          = 15.0f;
  config.kd          = 0.0f;
  config.maxPwmDuty  = PWM_MAX_DUTY;
  config.encoderCpr  = 1980;    // 11 pulsa x 4 (quadrature) x rasio gear ~45. Kalibrasi dengan ENC.
  if (preserveWifi) {
    memcpy(config.wifiSsid, savedSsid, sizeof(savedSsid));
    memcpy(config.wifiPassword, savedPassword, sizeof(savedPassword));
  }
}

SystemConfig getConfigCopy() {
  SystemConfig snapshot;
  xSemaphoreTake(configMutex, portMAX_DELAY);
  snapshot = systemConfig;
  xSemaphoreGive(configMutex);
  return snapshot;
}

void markConfigDirty() {
  isConfigDirty     = true;
  configChangedAtMs = millis();
}

void loadConfigFromFlash() {
  SystemConfig loadedConfig;
  bool isValid = false;
  if (nvsPreferences.begin("motorpid", true)) {
    if (nvsPreferences.getBytesLength("cfg") == sizeof(SystemConfig)) {
      nvsPreferences.getBytes("cfg", &loadedConfig, sizeof(loadedConfig));
      uint32_t expectedCrc = calculateCrc32(
        (const uint8_t*)&loadedConfig, offsetof(SystemConfig, crc32)
      );
      isValid = (loadedConfig.version == CONFIG_VERSION && expectedCrc == loadedConfig.crc32);
    }
    nvsPreferences.end();
  }

  if (isValid) {
    systemConfig = loadedConfig;
    systemConfig.wifiSsid[32]     = 0;
    systemConfig.wifiPassword[64] = 0;
    Serial.println("Konfigurasi dimuat dari flash.");
  } else {
    loadDefaultConfig(systemConfig, false);
    Serial.println("Konfigurasi di flash kosong/tidak valid, memakai nilai default.");
  }
}

void saveConfigToFlash() {
  SystemConfig configToSave = getConfigCopy();
  configToSave.crc32 = calculateCrc32(
    (const uint8_t*)&configToSave, offsetof(SystemConfig, crc32)
  );
  if (nvsPreferences.begin("motorpid", false)) {
    nvsPreferences.putBytes("cfg", &configToSave, sizeof(configToSave));
    nvsPreferences.end();
  }
  isConfigDirty = false;
  Serial.println("Konfigurasi disimpan ke flash.");
}

bool setConfigParameter(String key, float value, String& responseMessage) {
  key.toUpperCase();
  float minVal = 0.0f;
  float maxVal = 0.0f;

  if      (key == "SP")     { minVal = 0; maxVal = 300; }
  else if (key == "KP")     { minVal = 0; maxVal = 100; }
  else if (key == "KI")     { minVal = 0; maxVal = 500; }
  else if (key == "KD")     { minVal = 0; maxVal = 10; }
  else if (key == "MAXPWM") { minVal = 0; maxVal = PWM_MAX_DUTY; }
  else if (key == "CPR")    { minVal = 1; maxVal = 60000; }
  else {
    responseMessage = "ERR parameter tidak dikenal";
    return false;
  }

  if (isnan(value) || value < minVal || value > maxVal) {
    responseMessage = "ERR " + key + " harus " + String(minVal, 2) + " .. " + String(maxVal, 2);
    return false;
  }

  xSemaphoreTake(configMutex, portMAX_DELAY);
  if      (key == "SP")     systemConfig.setpointRpm = value;
  else if (key == "KP")     systemConfig.kp          = value;
  else if (key == "KI")     systemConfig.ki          = value;
  else if (key == "KD")     systemConfig.kd          = value;
  else if (key == "MAXPWM") systemConfig.maxPwmDuty  = (uint16_t)value;
  else if (key == "CPR")    systemConfig.encoderCpr  = (uint16_t)value;
  xSemaphoreGive(configMutex);

  if (key == "KP" || key == "KI" || key == "KD") {
    activeVariantIndex = 0;   // Gain diubah manual: tidak ada variasi aktif
  }
  markConfigDirty();
  responseMessage = "OK " + key + "=" + String(value, 3);
  return true;
}

float getEditableParamValue(uint8_t paramIndex) {
  SystemConfig config = getConfigCopy();
  switch (paramIndex) {
    case 0:  return config.setpointRpm;
    case 1:  return config.kp;
    case 2:  return config.ki;
    default: return config.kd;
  }
}

// Terapkan variasi 1..PID_VARIANT_COUNT. Hanya Kp/Ki/Kd yang berubah, setpoint tetap.
// Tidak otomatis disimpan ke flash (ketik SAVE kalau mau disimpan).
bool applyPidVariant(uint8_t variantNumber) {
  if (variantNumber < 1 || variantNumber > PID_VARIANT_COUNT) return false;
  const PidVariant& variant = PID_VARIANTS[variantNumber - 1];
  xSemaphoreTake(configMutex, portMAX_DELAY);
  systemConfig.kp = variant.kp;
  systemConfig.ki = variant.ki;
  systemConfig.kd = variant.kd;
  xSemaphoreGive(configMutex);

  activeVariantIndex  = variantNumber;
  variantLabelUntilMs = millis() + UI_LABEL_DURATION_MS;
  return true;
}

void cyclePidVariant(int stepDirection) {
  int nextVariant;
  if (activeVariantIndex == 0) {
    nextVariant = (stepDirection > 0) ? 1 : PID_VARIANT_COUNT;
  } else {
    nextVariant = ((activeVariantIndex - 1 + stepDirection + PID_VARIANT_COUNT) % PID_VARIANT_COUNT) + 1;
  }
  applyPidVariant((uint8_t)nextVariant);
}

// Membalik pin IN1/IN2. Hanya dipanggil dari pidControlTask saat output PWM sedang 0.
void applyMotorDirectionPins(bool reverse) {
  digitalWrite(PIN_MOTOR_IN1, reverse ? LOW : HIGH);
  digitalWrite(PIN_MOTOR_IN2, reverse ? HIGH : LOW);
  isDirectionReverse = reverse;
}

void toggleMotorDirection() {
  requestedDirectionReverse = !requestedDirectionReverse;
}

void updateMotorStatus(float currentRpm, float setpointRpm, int pwmDuty) {
  portENTER_CRITICAL(&statusSpinlock);
  motorStatus.currentRpm  = currentRpm;
  motorStatus.setpointRpm = setpointRpm;
  motorStatus.pwmDuty     = pwmDuty;
  portEXIT_CRITICAL(&statusSpinlock);
}

MotorStatus getMotorStatusCopy() {
  MotorStatus snapshot;
  portENTER_CRITICAL(&statusSpinlock);
  snapshot = motorStatus;
  portEXIT_CRITICAL(&statusSpinlock);
  return snapshot;
}

void initMotorPwm() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_ENA, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
#else
  ledcSetup(0, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(PIN_MOTOR_ENA, 0);
#endif
}

void writeMotorPwm(uint32_t dutyCycle) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR_ENA, dutyCycle);
#else
  ledcWrite(0, dutyCycle);
#endif
}

// ===================== ISR =====================
// Tabel dekoder quadrature x4: indeks = (state_lama << 2) | state_baru
static const int8_t DRAM_ATTR QUADRATURE_DECODE_TABLE[16] = {
  0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0
};

void IRAM_ATTR encoderIsr() {
  uint32_t gpioLevels   = REG_READ(GPIO_IN_REG);
  uint8_t  currentState = (((gpioLevels >> PIN_ENCODER_A) & 1) << 1) | ((gpioLevels >> PIN_ENCODER_B) & 1);
  portENTER_CRITICAL_ISR(&encoderSpinlock);
  int8_t tickDelta = QUADRATURE_DECODE_TABLE[(encoderPrevState << 2) | currentState];
  encoderPrevState   = currentState;
  encoderDeltaTicks += tickDelta;
  encoderTotalTicks += tickDelta;
  portEXIT_CRITICAL_ISR(&encoderSpinlock);
}

// ISR tombol hanya membangunkan task tombol. Keadaan tombol dibaca ulang oleh task,
// jadi interrupt palsu (GPIO36/39 saat WiFi aktif) tidak menyebabkan masalah.
void IRAM_ATTR buttonIsr() {
  if (buttonTaskHandle == NULL) return;
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(buttonTaskHandle, &higherPriorityTaskWoken);
  if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
}

// ===================== Task PID =====================
void pidControlTask(void*) {
  TickType_t   lastWakeTick   = xTaskGetTickCount();
  uint32_t     lastCycleUs    = micros();
  float        integralTerm   = 0.0f;
  float        filteredRpm    = 0.0f;
  float        prevFilteredRpm = 0.0f;
  SystemConfig activeConfig   = getConfigCopy();

  const uint32_t targetPeriodUs = PID_LOOP_PERIOD_MS * 1000UL;
  bool           isWaitingStop  = false;
  uint32_t       dirStopStartMs = 0;

  for (;;) {
    vTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(PID_LOOP_PERIOD_MS));

    uint32_t nowUs    = micros();
    uint32_t periodUs = nowUs - lastCycleUs;
    lastCycleUs = nowUs;
    uint32_t jitterUs = (periodUs > targetPeriodUs) ? (periodUs - targetPeriodUs) : (targetPeriodUs - periodUs);
    if (jitterUs > pidMaxJitterUs) pidMaxJitterUs = jitterUs;
    pidLastPeriodUs = periodUs;

    int32_t deltaTicks;
    portENTER_CRITICAL(&encoderSpinlock);
    deltaTicks        = encoderDeltaTicks;
    encoderDeltaTicks = 0;
    portEXIT_CRITICAL(&encoderSpinlock);

    // Ambil konfigurasi terbaru tanpa menunggu; kalau mutex sedang dipakai, pakai salinan lama
    if (xSemaphoreTake(configMutex, 0) == pdTRUE) {
      activeConfig = systemConfig;
      xSemaphoreGive(configMutex);
    }

    float dtSeconds = periodUs / 1e6f;
    if (dtSeconds <= 0.0f) dtSeconds = PID_LOOP_PERIOD_MS / 1000.0f;

    // Nilai absolut: arah putar ditangani terpisah oleh IN1/IN2, sehingga polaritas kabel encoder tidak berpengaruh
    float rawRpm = fabsf((float)deltaTicks) / (float)activeConfig.encoderCpr * 60.0f / dtSeconds;
    filteredRpm += RPM_FILTER_ALPHA * (rawRpm - filteredRpm);

    // Ganti arah: PWM dimatikan sampai motor berhenti, baru IN1/IN2 dibalik, lalu PID jalan lagi
    bool isChangingDirection = (requestedDirectionReverse != isDirectionReverse);
    if (isChangingDirection) {
      if (!isWaitingStop) {
        isWaitingStop  = true;
        dirStopStartMs = millis();
      }
      uint32_t stopElapsedMs = millis() - dirStopStartMs;
      if (stopElapsedMs >= DIR_CHANGE_MIN_STOP_MS &&
          (filteredRpm < 3.0f || stopElapsedMs >= DIR_CHANGE_MAX_STOP_MS)) {
        applyMotorDirectionPins(requestedDirectionReverse);
        dirLabelUntilMs     = millis() + UI_LABEL_DURATION_MS;
        isWaitingStop       = false;
        isChangingDirection = false;
      }
    } else {
      isWaitingStop = false;
    }

    float controlOutput = 0.0f;
    if (isChangingDirection) {
      integralTerm = 0.0f;   // PWM tetap 0 selama menunggu berhenti
    } else if (openLoopPwmDuty >= 0) {
      integralTerm  = 0.0f;  // Mode uji open-loop tanpa PID
      int manualPwm = openLoopPwmDuty;
      controlOutput = (float)(manualPwm > PWM_MAX_DUTY ? PWM_MAX_DUTY : manualPwm);
    } else if (activeConfig.setpointRpm < 0.5f) {
      integralTerm = 0.0f;
    } else {
      float errorRpm        = activeConfig.setpointRpm - filteredRpm;
      float proportionalOut = activeConfig.kp * errorRpm;
      float derivativeOut   = -activeConfig.kd * (filteredRpm - prevFilteredRpm) / dtSeconds;  // Derivative on measurement
      float nextIntegral    = integralTerm + activeConfig.ki * errorRpm * dtSeconds;
      float unclampedOutput = proportionalOut + nextIntegral + derivativeOut;

      // Anti-windup: integral tidak ditambah jika output sudah jenuh ke arah yang sama
      bool isSaturatedHigh = (unclampedOutput > activeConfig.maxPwmDuty) && (errorRpm > 0.0f);
      bool isSaturatedLow  = (unclampedOutput < 0.0f) && (errorRpm < 0.0f);
      if (!isSaturatedHigh && !isSaturatedLow) {
        integralTerm = nextIntegral;
      }
      integralTerm  = constrain(integralTerm, -(float)activeConfig.maxPwmDuty, (float)activeConfig.maxPwmDuty);
      controlOutput = constrain(proportionalOut + integralTerm + derivativeOut, 0.0f, (float)activeConfig.maxPwmDuty);
    }
    prevFilteredRpm = filteredRpm;

    int pwmDuty = (int)(controlOutput + 0.5f);
    writeMotorPwm(pwmDuty);
    updateMotorStatus(filteredRpm, activeConfig.setpointRpm, pwmDuty);
  }
}

// ===================== Task Tombol =====================
void adjustSelectedParameter(int stepDirection) {
  uint8_t paramIndex = selectedParamIndex;
  float   stepSize   = PARAM_STEPS[paramIndex];
  float   newValue   = getEditableParamValue(paramIndex) + stepDirection * stepSize;
  newValue = roundf(newValue / stepSize) * stepSize;
  if (newValue < 0.0f) newValue = 0.0f;

  String unusedMessage;
  setConfigParameter(PARAM_KEYS[paramIndex], newValue, unusedMessage);
  paramLabelUntilMs = 0;
}

struct ButtonState {
  bool     rawPressed       = false;
  bool     stablePressed    = false;
  bool     longPressHandled = false;
  uint32_t lastChangeMs     = 0;
  uint32_t pressedAtMs      = 0;
  uint32_t lastRepeatMs     = 0;
};

void buttonInputTask(void*) {
  ButtonState buttons[BUTTON_COUNT];

  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));   // Bangun karena interrupt atau tiap 10 ms
    uint32_t nowMs = millis();

    for (int i = 0; i < BUTTON_COUNT; i++) {
      bool isRawPressed = (digitalRead(BUTTON_PINS[i]) == LOW);
      if (isRawPressed != buttons[i].rawPressed) {
        buttons[i].rawPressed   = isRawPressed;
        buttons[i].lastChangeMs = nowMs;
      }

      if (nowMs - buttons[i].lastChangeMs >= BUTTON_DEBOUNCE_MS &&
          buttons[i].stablePressed != isRawPressed) {
        buttons[i].stablePressed = isRawPressed;
        lastUiActivityMs = nowMs;

        if (isRawPressed) {                                    // Baru ditekan
          buttons[i].pressedAtMs      = nowMs;
          buttons[i].lastRepeatMs     = nowMs;
          buttons[i].longPressHandled = false;

          if (i == 3) {
            toggleMotorDirection();                            // Tombol putar arah (jika dipasang)
          } else if (i != 0 && currentUiMode == UI_MODE_EDIT) {
            adjustSelectedParameter(i == 1 ? 1 : -1);
          } else if (i != 0 && currentUiMode == UI_MODE_RUN) {
            cyclePidVariant(i == 1 ? 1 : -1);                  // Mode RUN: pilih variasi demo
          }
        } else if (i == 0 && !buttons[i].longPressHandled) {   // MODE dilepas sebelum 1,5 s: tekan singkat
          if (currentUiMode == UI_MODE_RUN) {
            currentUiMode      = UI_MODE_EDIT;
            selectedParamIndex = 0;
          } else {
            selectedParamIndex = (selectedParamIndex + 1) % 4;
          }
          paramLabelUntilMs = nowMs + UI_LABEL_DURATION_MS;
        }
      }

      if (buttons[i].stablePressed) {                          // Sedang ditahan
        if (i == 0 && !buttons[i].longPressHandled &&
            nowMs - buttons[i].pressedAtMs >= BUTTON_LONG_PRESS_MS) {
          buttons[i].longPressHandled = true;
          if (currentUiMode == UI_MODE_EDIT) {
            currentUiMode = UI_MODE_RUN;
            xTaskNotifyGive(configTaskHandle);                 // Keluar dan simpan ke flash
          }
        }
        if ((i == 1 || i == 2) && currentUiMode == UI_MODE_EDIT &&
            nowMs - buttons[i].pressedAtMs > BUTTON_REPEAT_DELAY_MS &&
            nowMs - buttons[i].lastRepeatMs >= BUTTON_REPEAT_INTERVAL_MS) {
          adjustSelectedParameter(i == 1 ? 1 : -1);            // Tahan untuk ulang otomatis
          buttons[i].lastRepeatMs = nowMs;
        }
      }
    }

    if (currentUiMode == UI_MODE_EDIT && nowMs - lastUiActivityMs > UI_EDIT_TIMEOUT_MS) {
      currentUiMode = UI_MODE_RUN;
    }
  }
}

// ===================== Task Display =====================
void encodeIntegerToSegments(int value, uint8_t* segmentBuffer) {
  if (value < 0) value = 0;
  if (value > 9999) value = 9999;
  for (int i = 0; i < 4; i++) segmentBuffer[i] = 0;

  int digitPos = 3;
  do {
    segmentBuffer[digitPos--] = SEVEN_SEG_DIGITS[value % 10];
    value /= 10;
  } while (value > 0 && digitPos >= 0);
}

void encodeFloatToSegments(float value, uint8_t* segmentBuffer) {
  if (value < 0.0f) value = 0.0f;
  if (value < 99.995f) {                                       // 2 desimal: "0.80", "12.50"
    int scaled = (int)lroundf(value * 100.0f);
    segmentBuffer[0] = (scaled >= 1000) ? SEVEN_SEG_DIGITS[scaled / 1000] : 0;
    segmentBuffer[1] = SEVEN_SEG_DIGITS[(scaled / 100) % 10] | 0x80;
    segmentBuffer[2] = SEVEN_SEG_DIGITS[(scaled / 10) % 10];
    segmentBuffer[3] = SEVEN_SEG_DIGITS[scaled % 10];
  } else if (value < 999.95f) {                                // 1 desimal: "150.5"
    int scaled = (int)lroundf(value * 10.0f);
    segmentBuffer[0] = (scaled >= 1000) ? SEVEN_SEG_DIGITS[scaled / 1000] : 0;
    segmentBuffer[1] = SEVEN_SEG_DIGITS[(scaled / 100) % 10];
    segmentBuffer[2] = SEVEN_SEG_DIGITS[(scaled / 10) % 10] | 0x80;
    segmentBuffer[3] = SEVEN_SEG_DIGITS[scaled % 10];
  } else {
    encodeIntegerToSegments((int)lroundf(value), segmentBuffer);
  }
}

void buildDisplayBuffer(uint8_t* segmentBuffer) {
  uint32_t nowMs = millis();
  if (nowMs < variantLabelUntilMs) {                           // Sebentar tampilkan "A   n" saat ganti variasi
    segmentBuffer[0] = 0x77;
    segmentBuffer[1] = 0;
    segmentBuffer[2] = 0;
    segmentBuffer[3] = SEVEN_SEG_DIGITS[activeVariantIndex % 10];
    return;
  }
  if (nowMs < dirLabelUntilMs) {                               // Sebentar tampilkan "d   F" (maju) / "d   r" (mundur)
    segmentBuffer[0] = 0x5E;
    segmentBuffer[1] = 0;
    segmentBuffer[2] = 0;
    segmentBuffer[3] = isDirectionReverse ? 0x50 : 0x71;
    return;
  }
  if (currentUiMode == UI_MODE_EDIT) {
    uint8_t paramIndex = selectedParamIndex;
    if (nowMs < paramLabelUntilMs) {
      memcpy(segmentBuffer, SEVEN_SEG_PARAM_LABELS[paramIndex], 4);
    } else if (paramIndex == 0) {
      encodeIntegerToSegments((int)lroundf(getEditableParamValue(0)), segmentBuffer);
    } else {
      encodeFloatToSegments(getEditableParamValue(paramIndex), segmentBuffer);
    }
  } else {
    MotorStatus statusSnapshot = getMotorStatusCopy();
    encodeIntegerToSegments((int)lroundf(statusSnapshot.currentRpm), segmentBuffer);
  }
}

void displayMultiplexTask(void*) {
  uint8_t    segmentBuffer[4] = {0x40, 0x40, 0x40, 0x40};      // "----"
  uint8_t    activeDigit      = 0;
  uint16_t   refreshCounter   = 0;
  TickType_t lastWakeTick     = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWakeTick, pdMS_TO_TICKS(DISPLAY_REFRESH_PERIOD_MS));
    if (refreshCounter++ % 50 == 0) {
      buildDisplayBuffer(segmentBuffer);                       // Isi diperbarui tiap 100 ms
    }
    for (int d = 0; d < 4; d++) digitalWrite(DIGIT_PINS[d], DIGIT_OFF);
    for (int s = 0; s < 8; s++) {
      digitalWrite(SEGMENT_PINS[s], ((segmentBuffer[activeDigit] >> s) & 1) ? SEGMENT_ON : SEGMENT_OFF);
    }
    digitalWrite(DIGIT_PINS[activeDigit], DIGIT_ON);
    activeDigit = (activeDigit + 1) & 3;
  }
}

// ===================== Perintah (UART dan WebSocket) =====================
String processCommand(String rawInput) {
  rawInput.trim();
  if (rawInput.length() == 0) return "";

  int    spaceIdx = rawInput.indexOf(' ');
  String command  = (spaceIdx < 0) ? rawInput : rawInput.substring(0, spaceIdx);
  String args     = (spaceIdx < 0) ? "" : rawInput.substring(spaceIdx + 1);
  command.toUpperCase();
  args.trim();

  if (command == "HELP") {
    return "Perintah: GET | SET SP|KP|KI|KD|MAXPWM|CPR <nilai> | SAVE | DEFAULT | "
           "SSID <nama> | PASS <password> | WIFICLEAR | RESTART | ENC | ENCZERO | STATS | BTNMON | OPEN <0..1023>|OFF | VAR [1..4] | DIR [FWD|REV]";
  }
  if (command == "GET") {
    SystemConfig config         = getConfigCopy();
    MotorStatus  statusSnapshot = getMotorStatusCopy();
    char         buffer[220];
    snprintf(buffer, sizeof(buffer),
             "SP=%.1f KP=%.3f KI=%.3f KD=%.3f MAXPWM=%u CPR=%u SSID=%s RPM=%.1f PWM=%d",
             config.setpointRpm, config.kp, config.ki, config.kd,
             config.maxPwmDuty, config.encoderCpr,
             config.wifiSsid[0] ? config.wifiSsid : "(kosong)",
             statusSnapshot.currentRpm, statusSnapshot.pwmDuty);
    return String(buffer);
  }
  if (command == "SET") {
    int argSpaceIdx = args.indexOf(' ');
    if (argSpaceIdx < 0) return "ERR format: SET <PARAM> <nilai>";
    String paramKey = args.substring(0, argSpaceIdx);
    String paramVal = args.substring(argSpaceIdx + 1);
    paramVal.trim();
    if (paramVal.length() == 0) return "ERR nilai kosong";
    String responseMessage;
    setConfigParameter(paramKey, paramVal.toFloat(), responseMessage);
    return responseMessage;
  }
  if (command == "SAVE") {
    saveConfigToFlash();
    return "OK disimpan";
  }
  if (command == "DEFAULT") {
    xSemaphoreTake(configMutex, portMAX_DELAY);
    loadDefaultConfig(systemConfig, true);
    xSemaphoreGive(configMutex);
    activeVariantIndex = 0;
    markConfigDirty();
    return "OK nilai default dipakai (WiFi tidak diubah)";
  }
  if (command == "SSID") {
    if (args.length() == 0 || args.length() > 32) return "ERR SSID 1..32 karakter";
    xSemaphoreTake(configMutex, portMAX_DELAY);
    strncpy(systemConfig.wifiSsid, args.c_str(), 32);
    systemConfig.wifiSsid[32] = 0;
    xSemaphoreGive(configMutex);
    markConfigDirty();
    return "OK SSID diubah. Ketik SAVE lalu RESTART.";
  }
  if (command == "PASS") {
    if (args.length() > 64 || (args.length() > 0 && args.length() < 8)) {
      return "ERR password 8..64 karakter (atau kosong untuk jaringan terbuka)";
    }
    xSemaphoreTake(configMutex, portMAX_DELAY);
    strncpy(systemConfig.wifiPassword, args.c_str(), 64);
    systemConfig.wifiPassword[64] = 0;
    xSemaphoreGive(configMutex);
    markConfigDirty();
    return "OK password diubah. Ketik SAVE lalu RESTART.";
  }
  if (command == "WIFICLEAR") {
    xSemaphoreTake(configMutex, portMAX_DELAY);
    systemConfig.wifiSsid[0]     = 0;
    systemConfig.wifiPassword[0] = 0;
    xSemaphoreGive(configMutex);
    saveConfigToFlash();
    scheduledRestartAtMs = millis() + 500;
    return "OK WiFi dihapus, restart ke mode AP...";
  }
  if (command == "OPEN") {
    if (args.length() == 0 || args.equalsIgnoreCase("OFF")) {
      openLoopPwmDuty = -1;
      return "OK mode PID aktif kembali";
    }
    int duty = args.toInt();
    if (duty < 0 || duty > PWM_MAX_DUTY) return "ERR OPEN 0..1023, atau OPEN OFF";
    openLoopPwmDuty = duty;
    return "OK PWM tetap " + String(duty) + " (tanpa PID). Ketik OPEN OFF untuk kembali ke PID.";
  }
  if (command == "DIR") {
    String dirArg = args;
    dirArg.toUpperCase();
    if (dirArg.length() == 0 || dirArg == "TOGGLE")            requestedDirectionReverse = !requestedDirectionReverse;
    else if (dirArg == "FWD" || dirArg == "F" || dirArg == "MAJU")   requestedDirectionReverse = false;
    else if (dirArg == "REV" || dirArg == "R" || dirArg == "MUNDUR") requestedDirectionReverse = true;
    else return "ERR DIR FWD | REV (atau DIR saja untuk membalik)";

    if (requestedDirectionReverse == isDirectionReverse) {
      return String("OK arah tetap ") + (isDirectionReverse ? "MUNDUR" : "MAJU");
    }
    return String("OK arah diminta: ") + (requestedDirectionReverse ? "MUNDUR" : "MAJU") +
           " (motor berhenti sebentar dulu)";
  }
  if (command == "VAR") {
    if (args.length() == 0) {
      String summary = "Variasi: ";
      for (int i = 0; i < PID_VARIANT_COUNT; i++) {
        char entryBuf[90];
        snprintf(entryBuf, sizeof(entryBuf), "%d=%s(KP=%.2f KI=%.2f KD=%.2f) ",
                 i + 1, PID_VARIANTS[i].name,
                 PID_VARIANTS[i].kp, PID_VARIANTS[i].ki, PID_VARIANTS[i].kd);
        summary += entryBuf;
      }
      summary += "| aktif=" + String((int)activeVariantIndex);
      return summary;
    }
    int variantNum = args.toInt();
    if (!applyPidVariant((uint8_t)variantNum)) {
      return "ERR VAR 1.." + String(PID_VARIANT_COUNT);
    }
    char replyBuf[120];
    snprintf(replyBuf, sizeof(replyBuf), "OK VAR %d (%s): KP=%.3f KI=%.3f KD=%.3f",
             variantNum, PID_VARIANTS[variantNum - 1].name,
             PID_VARIANTS[variantNum - 1].kp,
             PID_VARIANTS[variantNum - 1].ki,
             PID_VARIANTS[variantNum - 1].kd);
    return String(replyBuf);
  }
  if (command == "BTNMON") {
    isButtonMonitorEnabled = !isButtonMonitorEnabled;
    return isButtonMonitorEnabled
             ? "Monitor tombol ON (1 = terbaca ditekan). Ketik BTNMON lagi untuk berhenti."
             : "Monitor tombol OFF";
  }
  if (command == "RESTART") {
    scheduledRestartAtMs = millis() + 500;
    return "OK restart...";
  }
  if (command == "ENC") {
    int32_t totalTicks;
    portENTER_CRITICAL(&encoderSpinlock);
    totalTicks = encoderTotalTicks;
    portEXIT_CRITICAL(&encoderSpinlock);
    return "ENC total=" + String(totalTicks);
  }
  if (command == "ENCZERO") {
    portENTER_CRITICAL(&encoderSpinlock);
    encoderTotalTicks = 0;
    portEXIT_CRITICAL(&encoderSpinlock);
    return "OK ENC=0";
  }
  if (command == "STATS") {
    char buffer[400];
    snprintf(buffer, sizeof(buffer),
             "Periode PID terakhir=%lu us, jitter maks=%lu us | Sisa stack (byte): PID=%u BTN=%u DISP=%u UART=%u WEB=%u CFG=%u | "
             "Heap bebas=%u | Uptime=%lu s | WiFi=%s IP=%s",
             (unsigned long)pidLastPeriodUs, (unsigned long)pidMaxJitterUs,
             uxTaskGetStackHighWaterMark(pidTaskHandle),
             uxTaskGetStackHighWaterMark(buttonTaskHandle),
             uxTaskGetStackHighWaterMark(displayTaskHandle),
             uxTaskGetStackHighWaterMark(uartTaskHandle),
             uxTaskGetStackHighWaterMark(webTaskHandle),
             uxTaskGetStackHighWaterMark(configTaskHandle),
             (unsigned)ESP.getFreeHeap(),
             (unsigned long)(millis() / 1000),
             isAccessPointMode ? "AP" : "STA",
             isAccessPointMode ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str());
    pidMaxJitterUs = 0;
    return String(buffer);
  }
  return "ERR perintah tidak dikenal, ketik HELP";
}

void uartCliTask(void*) {
  String   inputLine;
  uint32_t lastMonitorPrintMs = 0;

  for (;;) {
    if (isButtonMonitorEnabled && millis() - lastMonitorPrintMs >= 300) {
      lastMonitorPrintMs = millis();
#if ENABLE_DIR_BUTTON
      Serial.printf("DIR(D36)=%d  ", digitalRead(PIN_BUTTON_DIR) == LOW);
#endif
      Serial.printf("MODE(D34)=%d  UP(D35)=%d  DOWN(D39)=%d\n",
                    digitalRead(PIN_BUTTON_MODE) == LOW,
                    digitalRead(PIN_BUTTON_UP) == LOW,
                    digitalRead(PIN_BUTTON_DOWN) == LOW);
    }

    while (Serial.available()) {
      char rxChar = (char)Serial.read();
      if (rxChar == '\n' || rxChar == '\r') {
        if (inputLine.length()) {
          Serial.println(processCommand(inputLine));
          inputLine = "";
        }
      } else if (inputLine.length() < 120) {
        inputLine += rxChar;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ===================== Task Konfigurasi (Penyimpanan Flash) =====================
void configPersistenceTask(void*) {
  for (;;) {
    bool isForcedSave = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200)) > 0;
    if (isConfigDirty && (isForcedSave || millis() - configChangedAtMs > CONFIG_SAVE_DELAY_MS)) {
      saveConfigToFlash();
    }
    if (scheduledRestartAtMs && (int32_t)(millis() - scheduledRestartAtMs) >= 0) {
      if (isConfigDirty) saveConfigToFlash();
      ESP.restart();
    }
  }
}

// ===================== Web & WebSocket =====================
const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html lang="id"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Motor PID Dashboard</title>
<style>
:root{--bg:#0f172a;--card:#1e293b;--line:#334155;--tx:#e2e8f0;--mu:#94a3b8;--sp:#f59e0b;--rpm:#38bdf8;--ok:#22c55e;--bad:#ef4444;--acc:#6366f1}
body.light{--bg:#f1f5f9;--card:#ffffff;--line:#e2e8f0;--tx:#0f172a;--mu:#64748b;--sp:#d97706;--rpm:#0284c7}
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,-apple-system,Segoe UI,Roboto,sans-serif;background:var(--bg);color:var(--tx)}
header{display:flex;align-items:center;justify-content:space-between;gap:12px;padding:14px 22px;border-bottom:1px solid var(--line);flex-wrap:wrap}
h1{font-size:20px;margin:0;font-weight:600}
h1 small{display:block;font-size:12px;color:var(--mu);font-weight:400;margin-top:2px}
.pill{display:inline-flex;align-items:center;gap:6px;padding:5px 12px;border-radius:999px;background:var(--card);border:1px solid var(--line);font-size:13px}
.dot{width:9px;height:9px;border-radius:50%;background:var(--bad)}
.dot.on{background:var(--ok);box-shadow:0 0 0 3px rgba(34,197,94,.25)}
main{padding:18px 22px;display:grid;gap:16px;grid-template-columns:repeat(12,1fr)}
.card{background:var(--card);border:1px solid var(--line);border-radius:14px;padding:16px}
.c3{grid-column:span 3}.c4{grid-column:span 4}.c8{grid-column:span 8}.c12{grid-column:span 12}
@media(max-width:900px){.c3{grid-column:span 6}.c4,.c8{grid-column:span 12}}
.lbl{font-size:12px;color:var(--mu);text-transform:uppercase;letter-spacing:.06em}
.big{font-size:44px;font-weight:700;line-height:1.1;margin-top:6px;font-variant-numeric:tabular-nums}
.big span{font-size:16px;color:var(--mu);font-weight:500;margin-left:4px}
.sub{font-size:13px;color:var(--mu);margin-top:4px}
.bar{height:8px;background:var(--line);border-radius:4px;margin-top:10px;overflow:hidden}
.bar i{display:block;height:100%;width:0;background:var(--acc);transition:width .2s}
.head{display:flex;justify-content:space-between;align-items:center;margin-bottom:10px;gap:8px;flex-wrap:wrap}
.head b{font-size:15px}
.leg{display:flex;gap:14px;font-size:13px;color:var(--mu)}
.leg i{display:inline-block;width:14px;height:3px;border-radius:2px;margin-right:6px;vertical-align:middle}
canvas{width:100%;height:320px;display:block}
button{font:inherit;font-size:13px;padding:7px 12px;border-radius:8px;border:1px solid var(--line);background:transparent;color:var(--tx);cursor:pointer}
button:hover{border-color:var(--acc)}
button.pri{background:var(--acc);border-color:var(--acc);color:#fff}
.presets{display:flex;gap:6px;flex-wrap:wrap;margin:10px 0}
.presets button{flex:1;min-width:48px}
input[type=range]{width:100%;accent-color:var(--sp)}
input[type=number]{width:100%;font:inherit;padding:7px 9px;border-radius:8px;border:1px solid var(--line);background:transparent;color:var(--tx)}
.grid3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin:10px 0}
.grid3 label{font-size:12px;color:var(--mu)}
.row{display:flex;gap:8px;flex-wrap:wrap}
.kv{display:grid;grid-template-columns:1fr auto;gap:8px 12px;font-size:14px}
.kv div:nth-child(odd){color:var(--mu)}
.kv div:nth-child(even){font-weight:600;font-variant-numeric:tabular-nums;text-align:right}
#log{font-family:ui-monospace,Consolas,monospace;font-size:12px;white-space:pre-wrap;max-height:120px;overflow:auto;color:var(--mu);margin:0}
a{color:var(--rpm)}
</style></head><body>
<header>
 <h1>Kontrol Kecepatan Motor DC dengan PID<small>ESP32 + FreeRTOS &middot; dashboard real-time</small></h1>
 <div class="row">
  <span class="pill"><span class="dot" id="dot"></span><span id="conn">menghubungkan...</span></span>
  <button onclick="document.body.classList.toggle('light')">Tema</button>
 </div>
</header>
<main>
 <div class="card c3"><div class="lbl">Kecepatan aktual</div><div class="big" id="kRpm">0<span>RPM</span></div><div class="sub">terukur dari encoder</div></div>
 <div class="card c3"><div class="lbl">Setpoint</div><div class="big" id="kSp" style="color:var(--sp)">0<span>RPM</span></div><div class="sub">target kecepatan</div></div>
 <div class="card c3"><div class="lbl">Galat</div><div class="big" id="kErr">0<span>RPM</span></div><div class="sub" id="kErrP">0 % dari setpoint</div></div>
 <div class="card c3"><div class="lbl">Output PWM</div><div class="big" id="kPwm">0<span>%</span></div><div class="bar"><i id="pwmBar"></i></div></div>

 <div class="card c8">
  <div class="head"><b>Respons kecepatan</b>
   <div class="leg"><span><i style="background:var(--sp)"></i>Setpoint</span><span><i style="background:var(--rpm)"></i>RPM aktual</span></div>
   <div class="row"><button id="bPause" onclick="paused=!paused;this.textContent=paused?'Lanjut':'Jeda'">Jeda</button><button onclick="hist=[];data=[]">Bersihkan</button><button onclick="csv()">Unduh CSV</button></div>
  </div>
  <canvas id="cv"></canvas>
 </div>

 <div class="card c4">
  <div class="head"><b>Setpoint</b><span class="sub" id="slVal">0 RPM</span></div>
  <input type="range" id="sl" min="0" max="150" step="1" value="0" oninput="slVal.textContent=this.value+' RPM'" onchange="setSp(this.value)">
  <div class="presets">
   <button onclick="setSp(0)">Stop</button><button onclick="setSp(40)">40</button><button onclick="setSp(60)">60</button><button onclick="setSp(80)">80</button><button onclick="setSp(100)">100</button>
  </div>
  <div class="head" style="margin-top:6px"><b>Arah putar</b><button id="bDir" onclick="cmd('DIR')">Arah: Maju</button></div>
  <div class="head" style="margin-top:16px"><b>Parameter PID</b></div>
  <div class="grid3">
   <div><label>Kp</label><input type="number" id="KP" step="0.1"></div>
   <div><label>Ki</label><input type="number" id="KI" step="0.1"></div>
   <div><label>Kd</label><input type="number" id="KD" step="0.01"></div>
  </div>
  <div class="row"><button class="pri" onclick="kirim()">Terapkan</button><button onclick="cmd('SAVE')">Simpan ke flash</button></div>
  <div class="head" style="margin-top:16px"><b>Variasi demo</b><span class="sub">pilih satu, Kp/Ki/Kd langsung berubah</span></div>
  <div class="presets" id="vars">
   <button onclick="setVar(1)">1: P</button><button onclick="setVar(2)">2: PI</button><button onclick="setVar(3)">3: Besar</button><button onclick="setVar(4)">4: PID+D</button>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>Respons step terakhir</b><span class="sub" id="stState">belum ada</span></div>
  <div class="kv">
   <div>Perubahan setpoint</div><div id="sStep">-</div>
   <div>Waktu naik (ke 90%)</div><div id="sRise">-</div>
   <div>Overshoot</div><div id="sOs">-</div>
   <div>Waktu penyesuaian (&plusmn;5%)</div><div id="sSet">-</div>
   <div>Galat keadaan tunak</div><div id="sSs">-</div>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>FreeRTOS</b><button onclick="cmd('STATS')">Statistik lengkap</button></div>
  <div class="kv">
   <div>Periode loop PID</div><div id="rPer">-</div>
   <div>Jitter maksimum</div><div id="rJit">-</div>
   <div>Mode WiFi</div><div id="rNet">-</div>
   <div>Uptime</div><div id="rUp">-</div>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>Log perintah</b><a href="/wifi">Pengaturan WiFi</a></div>
  <pre id="log"></pre>
 </div>
</main>
<script>
var ws,data=[],hist=[],paused=false,init=false,WIN=30000,lastSp=null,step=null,syncUntil=0;
function $(i){return document.getElementById(i)}
function log(t){var l=$('log');l.textContent+=t+'\n';l.scrollTop=1e9}
function connect(){
 ws=new WebSocket('ws://'+location.hostname+':81/');
 ws.onopen=function(){$('dot').className='dot on';$('conn').textContent='terhubung'};
 ws.onclose=function(){$('dot').className='dot';$('conn').textContent='terputus';setTimeout(connect,1000)};
 ws.onmessage=function(e){if(e.data.charAt(0)=='{')upd(JSON.parse(e.data));else log(e.data)};
}
function cmd(c){if(ws&&ws.readyState==1){ws.send(c);log('> '+c)}}
function setSp(v){$('sl').value=v;$('slVal').textContent=v+' RPM';cmd('SET SP '+v)}
function setVar(n){syncUntil=Date.now()+800;cmd('VAR '+n)}
function kirim(){['KP','KI','KD'].forEach(function(k){var v=$(k).value;if(v!=='')cmd('SET '+k+' '+v)})}
function fmtT(ms){return ms==null?'-':(ms/1000).toFixed(2)+' s'}
function upd(d){
 var err=d.sp-d.rpm,pct=d.pwm/10.23;
 $('kRpm').innerHTML=d.rpm.toFixed(1)+'<span>RPM</span>';
 $('kSp').innerHTML=d.sp.toFixed(0)+'<span>RPM</span>';
 $('kErr').innerHTML=err.toFixed(1)+'<span>RPM</span>';
 $('kErrP').textContent=(d.sp>0?(Math.abs(err)/d.sp*100).toFixed(1):'0')+' % dari setpoint';
 $('kPwm').innerHTML=pct.toFixed(0)+'<span>%</span>';$('pwmBar').style.width=pct+'%';
 $('rPer').textContent=(d.per/1000).toFixed(2)+' ms';$('rJit').textContent=d.jit+' µs';
 $('rNet').textContent=d.net;$('rUp').textContent=Math.floor(d.t/60000)+' m '+Math.floor(d.t/1000%60)+' s';
 if(!init||Date.now()<syncUntil){init=true;$('KP').value=d.kp;$('KI').value=d.ki;$('KD').value=d.kd}
 var vb=$('vars').children;for(var i=0;i<vb.length;i++)vb[i].className=(d.v==i+1)?'pri':'';
 $('bDir').textContent='Arah: '+(d.d?'Mundur':'Maju')+(d.d!=d.q?' (berpindah...)':'');
 if(document.activeElement!==$('sl')&&+$('sl').value!==d.sp){$('sl').value=d.sp;$('slVal').textContent=d.sp.toFixed(0)+' RPM'}
 stepTrack(d);
 hist.push(d);if(hist.length>3000)hist.shift();
 if(!paused){data.push(d);while(data.length&&d.t-data[0].t>WIN)data.shift();draw()}
}
function stepTrack(d){
 if(lastSp!==null&&d.sp!==lastSp&&d.sp>0){step={t0:d.t,sp:d.sp,y0:d.rpm,peak:d.rpm,rise:null,lastOut:d.t,done:false,ss:[]};
  $('sStep').textContent=lastSp.toFixed(0)+' → '+d.sp.toFixed(0)+' RPM';$('stState').textContent='mengukur...';
  ['sRise','sOs','sSet','sSs'].forEach(function(i){$(i).textContent='-'})}
 lastSp=d.sp;
 if(!step||step.done)return;
 var s=step,dir=s.sp>=s.y0?1:-1,y=d.rpm,span=Math.abs(s.sp-s.y0)||1,band=Math.max(0.05*s.sp,1);
 if(dir*(y-s.peak)>0)s.peak=y;
 if(s.rise==null&&dir*(y-(s.y0+0.9*(s.sp-s.y0)))>=0){s.rise=d.t-s.t0;$('sRise').textContent=fmtT(s.rise)}
 if(Math.abs(s.sp-y)>band){s.lastOut=d.t;s.ss=[]}else s.ss.push(Math.abs(s.sp-y));
 var os=Math.max(0,dir*(s.peak-s.sp))/span*100;$('sOs').textContent=os.toFixed(1)+' %';
 if(d.t-s.lastOut>=2000&&s.ss.length>5){
  s.done=true;$('sSet').textContent=fmtT(s.lastOut-s.t0);
  var m=s.ss.reduce(function(a,b){return a+b},0)/s.ss.length;
  $('sSs').textContent=m.toFixed(2)+' RPM ('+(m/s.sp*100).toFixed(1)+' %)';$('stState').textContent='selesai';
 }else if(d.t-s.t0>20000){s.done=true;$('stState').textContent='tidak stabil dalam 20 s'}
}
function draw(){
 var c=$('cv'),r=window.devicePixelRatio||1,W=c.clientWidth,H=c.clientHeight;
 if(c.width!==W*r||c.height!==H*r){c.width=W*r;c.height=H*r}
 var g=c.getContext('2d');g.setTransform(r,0,0,r,0,0);g.clearRect(0,0,W,H);
 var cs=getComputedStyle(document.body),cl=cs.getPropertyValue('--line'),cm=cs.getPropertyValue('--mu'),
     csp=cs.getPropertyValue('--sp'),crp=cs.getPropertyValue('--rpm');
 var L=42,R=10,T=10,B=24,pw=W-L-R,ph=H-T-B,m=20;
 data.forEach(function(p){m=Math.max(m,p.sp,p.rpm)});m=Math.ceil(m*1.15/10)*10;
 var tEnd=data.length?data[data.length-1].t:0,tStart=tEnd-WIN;
 function X(t){return L+(t-tStart)/WIN*pw}function Y(v){return T+ph-v/m*ph}
 g.font='12px system-ui,sans-serif';g.lineWidth=1;g.fillStyle=cm;g.strokeStyle=cl;
 for(var i=0;i<=5;i++){var v=m*i/5,y=Y(v);g.beginPath();g.moveTo(L,y);g.lineTo(W-R,y);g.stroke();g.textAlign='right';g.fillText(v.toFixed(0),L-6,y+4)}
 g.textAlign='center';for(var s=0;s<=30;s+=5){g.fillText(s==30?'0 s':'-'+(30-s)+' s',X(tStart+s*1000),H-6)}
 if(data.length<2)return;
 g.beginPath();data.forEach(function(p,i){var x=X(p.t),y=Y(p.rpm);i?g.lineTo(x,y):g.moveTo(x,y)});
 g.lineTo(X(tEnd),Y(0));g.lineTo(X(data[0].t),Y(0));g.closePath();g.globalAlpha=.12;g.fillStyle=crp;g.fill();g.globalAlpha=1;
 g.setLineDash([6,4]);g.lineWidth=2;g.strokeStyle=csp;g.beginPath();
 data.forEach(function(p,i){var x=X(p.t),y=Y(p.sp);i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();g.setLineDash([]);
 g.lineWidth=2.5;g.strokeStyle=crp;g.beginPath();
 data.forEach(function(p,i){var x=X(p.t),y=Y(p.rpm);i?g.lineTo(x,y):g.moveTo(x,y)});g.stroke();
}
function csv(){
 var s='t_ms,setpoint_rpm,rpm,pwm,kp,ki,kd\n';hist.forEach(function(p){s+=[p.t,p.sp,p.rpm,p.pwm,p.kp,p.ki,p.kd].join(',')+'\n'});
 var a=document.createElement('a');a.href=URL.createObjectURL(new Blob([s],{type:'text/csv'}));a.download='data_motor_pid.csv';a.click();
}
window.addEventListener('resize',draw);
connect();
</script></body></html>
)rawliteral";

const char WIFI_HTML[] = R"rawliteral(
<!DOCTYPE html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WiFi</title><style>body{font-family:sans-serif;margin:16px;max-width:420px}input{width:100%;margin:4px 0 12px;padding:6px}</style>
</head><body><h2>Pengaturan WiFi</h2>
<form method="POST" action="/wifi">
SSID<input name="ssid" maxlength="32" required>
Password (kosongkan jika jaringan terbuka)<input name="pass" type="password" maxlength="64">
<button type="submit">Simpan dan restart</button></form>
<p><a href="/">Kembali ke dashboard</a></p></body></html>
)rawliteral";

void handleWifiConfigPost() {
  String ssidInput     = httpServer.arg("ssid");
  String passwordInput = httpServer.arg("pass");
  ssidInput.trim();

  if (ssidInput.length() == 0 || ssidInput.length() > 32 ||
      passwordInput.length() > 64 || (passwordInput.length() > 0 && passwordInput.length() < 8)) {
    httpServer.send(400, "text/html",
                    "<p>SSID 1..32 karakter, password kosong atau 8..64 karakter.</p><a href='/wifi'>Kembali</a>");
    return;
  }

  xSemaphoreTake(configMutex, portMAX_DELAY);
  strncpy(systemConfig.wifiSsid, ssidInput.c_str(), 32);
  systemConfig.wifiSsid[32] = 0;
  strncpy(systemConfig.wifiPassword, passwordInput.c_str(), 64);
  systemConfig.wifiPassword[64] = 0;
  xSemaphoreGive(configMutex);

  saveConfigToFlash();
  httpServer.send(200, "text/html",
                  "<p>Tersimpan. ESP32 restart dan mencoba terhubung ke jaringan tersebut.</p>");
  scheduledRestartAtMs = millis() + 1500;
}

void handleWebSocketEvent(uint8_t clientNum, WStype_t eventType, uint8_t* payload, size_t length) {
  if (eventType == WStype_TEXT) {
    String commandText;
    commandText.reserve(length);
    for (size_t i = 0; i < length; i++) commandText += (char)payload[i];
    String response = processCommand(commandText);
    if (response.length()) webSocketServer.sendTXT(clientNum, response);
  }
}

void webServerTask(void*) {
  SystemConfig config      = getConfigCopy();
  bool         isConnected = false;

  if (config.wifiSsid[0]) {
    Serial.printf("Menghubungkan ke WiFi \"%s\"...\n", config.wifiSsid);
    WiFi.mode(WIFI_STA);
    WiFi.begin(config.wifiSsid, config.wifiPassword);
    uint32_t connectStartMs = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - connectStartMs < WIFI_CONNECT_TIMEOUT_MS) {
      vTaskDelay(pdMS_TO_TICKS(250));
    }
    isConnected = (WiFi.status() == WL_CONNECTED);
  }

  if (isConnected) {
    isAccessPointMode = false;
    WiFi.setAutoReconnect(true);
    MDNS.begin("motorpid");
    Serial.printf("WiFi terhubung. Buka http://%s atau http://motorpid.local\n",
                  WiFi.localIP().toString().c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
    isAccessPointMode = true;
    Serial.printf("Mode Access Point. SSID: %s, password: %s, buka http://%s\n",
                  WIFI_AP_SSID, WIFI_AP_PASSWORD, WiFi.softAPIP().toString().c_str());
  }

  httpServer.on("/", HTTP_GET, []() { httpServer.send(200, "text/html", INDEX_HTML); });
  httpServer.on("/wifi", HTTP_GET, []() { httpServer.send(200, "text/html", WIFI_HTML); });
  httpServer.on("/wifi", HTTP_POST, handleWifiConfigPost);
  httpServer.onNotFound([]() {
    httpServer.sendHeader("Location", "/");
    httpServer.send(302, "text/plain", "");
  });
  httpServer.begin();

  webSocketServer.begin();
  webSocketServer.onEvent(handleWebSocketEvent);

  uint32_t lastTelemetryMs = 0;
  for (;;) {
    httpServer.handleClient();
    webSocketServer.loop();
    if (millis() - lastTelemetryMs >= 200) {
      lastTelemetryMs = millis();
      MotorStatus  statusSnapshot = getMotorStatusCopy();
      SystemConfig configSnapshot = getConfigCopy();
      char         jsonPayload[280];
      snprintf(jsonPayload, sizeof(jsonPayload),
               "{\"t\":%lu,\"sp\":%.1f,\"rpm\":%.2f,\"pwm\":%d,\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,"
               "\"per\":%lu,\"jit\":%lu,\"net\":\"%s\",\"v\":%u,\"d\":%u,\"q\":%u}",
               (unsigned long)millis(),
               statusSnapshot.setpointRpm, statusSnapshot.currentRpm, statusSnapshot.pwmDuty,
               configSnapshot.kp, configSnapshot.ki, configSnapshot.kd,
               (unsigned long)pidLastPeriodUs, (unsigned long)pidMaxJitterUs,
               isAccessPointMode ? "AP" : "STA",
               (unsigned)activeVariantIndex,
               (unsigned)isDirectionReverse,
               (unsigned)requestedDirectionReverse);
      webSocketServer.broadcastTXT(jsonPayload);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ===================== Setup & Loop =====================
void setup() {
  // Matikan display dan motor sedini mungkin
  for (int i = 0; i < 8; i++) {
    pinMode(SEGMENT_PINS[i], OUTPUT);
    digitalWrite(SEGMENT_PINS[i], SEGMENT_OFF);
  }
  for (int i = 0; i < 4; i++) {
    pinMode(DIGIT_PINS[i], OUTPUT);
    digitalWrite(DIGIT_PINS[i], DIGIT_OFF);
  }

  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  digitalWrite(PIN_MOTOR_IN1, HIGH);   // Arah maju; tukar jika motor berputar terbalik
  digitalWrite(PIN_MOTOR_IN2, LOW);
  initMotorPwm();
  writeMotorPwm(0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Motor PID ESP32 + FreeRTOS ===");

  configMutex = xSemaphoreCreateMutex();

  // Tombol: GPIO34/35/36/39 tidak punya pull-up internal (wajib pull-up 10k eksternal),
  // GPIO di bawah 34 memakai pull-up internal
  for (int i = 0; i < BUTTON_COUNT; i++) {
    pinMode(BUTTON_PINS[i], BUTTON_PINS[i] < 34 ? INPUT_PULLUP : INPUT);
    attachInterrupt(BUTTON_PINS[i], buttonIsr, CHANGE);
  }

  // Encoder
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  encoderPrevState = (digitalRead(PIN_ENCODER_A) << 1) | digitalRead(PIN_ENCODER_B);
  attachInterrupt(PIN_ENCODER_A, encoderIsr, CHANGE);
  attachInterrupt(PIN_ENCODER_B, encoderIsr, CHANGE);

  loadConfigFromFlash();

  // Tahan MODE saat menyalakan/reset untuk menghapus WiFi dan masuk mode AP
  if (digitalRead(PIN_BUTTON_MODE) == LOW) {
    systemConfig.wifiSsid[0]     = 0;
    systemConfig.wifiPassword[0] = 0;
    saveConfigToFlash();
    Serial.println("Tombol MODE ditahan saat boot: kredensial WiFi dihapus.");
  }

  xTaskCreatePinnedToCore(pidControlTask,        "PID",  4096, NULL, 5, &pidTaskHandle,     1);
  xTaskCreatePinnedToCore(buttonInputTask,       "BTN",  3072, NULL, 4, &buttonTaskHandle,  1);
  xTaskCreatePinnedToCore(displayMultiplexTask,  "DISP", 3072, NULL, 3, &displayTaskHandle, 1);
  xTaskCreatePinnedToCore(uartCliTask,           "UART", 4096, NULL, 2, &uartTaskHandle,    1);
  xTaskCreatePinnedToCore(configPersistenceTask, "CFG",  4096, NULL, 1, &configTaskHandle,  1);
  xTaskCreatePinnedToCore(webServerTask,         "WEB",  8192, NULL, 1, &webTaskHandle,     0);

  Serial.println("Ketik HELP untuk daftar perintah.");
}

void loop() {
  vTaskDelete(NULL);   // Semua pekerjaan dilakukan di task FreeRTOS
}
