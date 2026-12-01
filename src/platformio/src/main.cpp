/*
  ESP32 + FreeRTOS DC Motor PID Speed Controller
  Interfaces: Physical buttons + 4-digit 7-segment display, UART CLI,
              WiFi Web Dashboard (HTTP + WebSockets), and NVS persistence.

  Hardware:
    ESP32 DevKit V1 (30-pin), L298N motor driver, JGA25-370 12V DC gearmotor
    with Hall quadrature encoder, 4-digit 12-pin 7-segment display (direct GPIO
    multiplexing), and 3 push buttons (+1 optional direction button).

  External Library (PlatformIO lib_deps / Arduino Library Manager):
    "WebSockets" by Markus Sattler (WebSocketsServer.h)

  UART / WebSocket Commands (115200 baud, terminate with Enter):
    HELP, GET, SET SP|KP|KI|KD|MAXPWM|CPR <value>, SAVE, DEFAULT,
    SSID <name>, PASS <password>, WIFICLEAR, RESTART, ENC, ENCZERO, STATS,
    BTNMON, OPEN <0..1023>|OFF, VAR [1..4], DIR [FWD|REV]

  Direction Reversal:
    Triggered via the Web Dashboard button, the DIR CLI command, or an optional
    physical button on GPIO36 (VP) with an external 10 kOhm pull-up to 3V3
    (set ENABLE_DIR_BUTTON to 0 if not installed). PWM is set to 0 and the motor
    is allowed to stop before IN1/IN2 are toggled. Direction resets to Forward
    on reboot and is not persisted to flash.

  PID Profiles (preset Kp/Ki/Kd tuning sets), selectable via:
    1. Web Dashboard: "PID Profiles" buttons (1..4) in the control panel
    2. UART / WebSocket: VAR 1 .. VAR 4 (VAR with no argument lists profiles)
    3. Physical buttons: in RUN mode, UP = next profile, DOWN = previous profile
  Profile gains can be customized in PID_PROFILES below. Setpoint is preserved.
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

// ===================== Pin Definitions =====================
#define PIN_MOTOR_ENA      2    // L298N ENA (PWM); remove ENA jumper
#define PIN_MOTOR_IN1      26   // L298N IN1
#define PIN_MOTOR_IN2      27   // L298N IN2
#define PIN_ENCODER_A      18   // Encoder channel A (yellow)
#define PIN_ENCODER_B      19   // Encoder channel B (green)
#define PIN_BUTTON_MODE    34   // Input-only; requires external 10 kOhm pull-up to 3V3
#define PIN_BUTTON_UP      35   // Input-only; requires external 10 kOhm pull-up to 3V3
#define PIN_BUTTON_DOWN    39   // (VN) Input-only; requires external 10 kOhm pull-up to 3V3
#define ENABLE_DIR_BUTTON  1    // 1 = direction button installed on GPIO36 (VP), 0 = disabled
#define PIN_BUTTON_DIR     36   // (VP) Input-only; requires external 10 kOhm pull-up to 3V3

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

// Display configuration: common cathode, digit pins driven directly by GPIO
#define DISPLAY_COMMON_ANODE    0   // 0 = common cathode, 1 = common anode
#define DISPLAY_USE_TRANSISTOR  0   // 0 = direct GPIO, 1 = transistor driver

#if DISPLAY_COMMON_ANODE
  #define SEGMENT_ON  LOW
  #define SEGMENT_OFF HIGH
#else
  #define SEGMENT_ON  HIGH
  #define SEGMENT_OFF LOW
#endif

// Direct GPIO: common cathode -> active LOW digit, common anode -> active HIGH digit.
// Transistor driver (NPN for CC, PNP for CA): CC -> HIGH, CA -> LOW.
#if (DISPLAY_COMMON_ANODE && DISPLAY_USE_TRANSISTOR) || (!DISPLAY_COMMON_ANODE && !DISPLAY_USE_TRANSISTOR)
  #define DIGIT_ON  LOW
  #define DIGIT_OFF HIGH
#else
  #define DIGIT_ON  HIGH
  #define DIGIT_OFF LOW
#endif

// ===================== System Parameters =====================
#define PWM_FREQUENCY_HZ           5000
#define PWM_RESOLUTION_BITS        10
#define PWM_MAX_DUTY               1023
#define PID_LOOP_PERIOD_MS         20
#define DISPLAY_REFRESH_PERIOD_MS  2
#define RPM_FILTER_ALPHA           0.3f    // Exponential low-pass filter factor (0..1)
#define CONFIG_SAVE_DELAY_MS       2000    // Debounced flash write delay after last edit
#define WIFI_CONNECT_TIMEOUT_MS    15000
#define WIFI_AP_SSID               "MotorPID-Setup"
#define WIFI_AP_PASSWORD           "motorpid123"
#define CONFIG_VERSION             1
#define DIR_CHANGE_MIN_STOP_MS     400     // Minimum coast-down time before reversing
#define DIR_CHANGE_MAX_STOP_MS     3000    // Maximum stop wait timeout if RPM remains nonzero
#define BUTTON_DEBOUNCE_MS         30
#define BUTTON_LONG_PRESS_MS       1500
#define BUTTON_REPEAT_DELAY_MS     500
#define BUTTON_REPEAT_INTERVAL_MS  80
#define UI_EDIT_TIMEOUT_MS         15000
#define UI_LABEL_DURATION_MS       800

// ===================== Persistent Configuration (NVS) =====================
struct SystemConfig {
  uint16_t version;
  float    setpointRpm;       // Output shaft target speed (RPM)
  float    kp;
  float    ki;
  float    kd;
  uint16_t maxPwmDuty;        // PWM duty limit (0..1023)
  uint16_t encoderCpr;        // Quadrature (4x) ticks per output shaft revolution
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

// ===================== Shared Runtime State =====================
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
volatile bool isButtonMonitorEnabled = false;   // Periodic raw button logging on Serial (BTNMON)
volatile int  openLoopPwmDuty        = -1;      // >= 0: fixed open-loop PWM (OPEN), -1: PID active

volatile bool     isDirectionReverse        = false;  // Active direction: false = Forward, true = Reverse
volatile bool     requestedDirectionReverse = false;  // Requested direction (executed safely in pidControlTask)
volatile uint32_t dirLabelUntilMs           = 0;      // Display shows "d   F" or "d   r" until this timestamp

WebServer        httpServer(80);
WebSocketsServer webSocketServer(81);

// ===================== Local UI (Buttons + 7-Segment) =====================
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

// ===================== PID Profiles =====================
// Customize these gains to match your motor tuning characteristics.
#define PID_PROFILE_COUNT 4

struct PidProfile {
  const char* name;
  float kp;
  float ki;
  float kd;
};

static const PidProfile PID_PROFILES[PID_PROFILE_COUNT] = {
  {"P-Only",       4.0f,  0.0f, 0.00f},   // Proportional only: steady-state error visible
  {"PI-Tuned",     4.0f, 15.0f, 0.00f},   // Tuned PI: eliminates steady-state error
  {"PI-HighGain", 20.0f, 60.0f, 0.00f},   // High-gain PI: underdamped overshoot / oscillation
  {"PID-Damped",  20.0f, 60.0f, 0.05f},   // Full PID: derivative action damps oscillation
};

volatile uint8_t  activeProfileIndex  = 0;      // 0 = custom gains, 1..4 = active profile
volatile uint32_t profileLabelUntilMs = 0;      // Display shows "A   n" until this timestamp

// 7-segment font encoding: bit0..6 = A..G, bit7 = DP
static const uint8_t SEVEN_SEG_DIGITS[10] = {
  0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F
};

static const uint8_t SEVEN_SEG_PARAM_LABELS[4][4] = {
  {0x6D, 0x73, 0x00, 0x00},   // "SP"
  {0x73, 0x00, 0x00, 0x00},   // "P"
  {0x30, 0x00, 0x00, 0x00},   // "I"
  {0x5E, 0x00, 0x00, 0x00},   // "d"
};

// ===================== Configuration & Status Helpers =====================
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
  config.setpointRpm = 0.0f;    // Default setpoint is 0 to prevent unexpected startup rotation
  config.kp          = 4.0f;
  config.ki          = 15.0f;
  config.kd          = 0.0f;
  config.maxPwmDuty  = PWM_MAX_DUTY;
  config.encoderCpr  = 1980;    // 11 PPR x 4 (quadrature) x ~45 gear ratio; calibrate with ENC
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
    Serial.println("Configuration loaded from NVS flash.");
  } else {
    loadDefaultConfig(systemConfig, false);
    Serial.println("NVS configuration empty or invalid; loaded default values.");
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
  Serial.println("Configuration saved to NVS flash.");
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
    responseMessage = "ERR unknown parameter";
    return false;
  }

  if (isnan(value) || value < minVal || value > maxVal) {
    responseMessage = "ERR " + key + " must be in range " + String(minVal, 2) + " .. " + String(maxVal, 2);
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
    activeProfileIndex = 0;   // Manual gain override clears active profile selection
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

// Applies PID profile 1..PID_PROFILE_COUNT. Updates Kp/Ki/Kd while preserving setpoint.
// Does not auto-save to flash; send SAVE to persist.
bool applyPidProfile(uint8_t profileNumber) {
  if (profileNumber < 1 || profileNumber > PID_PROFILE_COUNT) return false;
  const PidProfile& profile = PID_PROFILES[profileNumber - 1];
  xSemaphoreTake(configMutex, portMAX_DELAY);
  systemConfig.kp = profile.kp;
  systemConfig.ki = profile.ki;
  systemConfig.kd = profile.kd;
  xSemaphoreGive(configMutex);

  activeProfileIndex  = profileNumber;
  profileLabelUntilMs = millis() + UI_LABEL_DURATION_MS;
  return true;
}

void cyclePidProfile(int stepDirection) {
  int nextProfile;
  if (activeProfileIndex == 0) {
    nextProfile = (stepDirection > 0) ? 1 : PID_PROFILE_COUNT;
  } else {
    nextProfile = ((activeProfileIndex - 1 + stepDirection + PID_PROFILE_COUNT) % PID_PROFILE_COUNT) + 1;
  }
  applyPidProfile((uint8_t)nextProfile);
}

// Updates L298N IN1/IN2 direction pins. Called exclusively from pidControlTask while PWM is 0.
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

// ===================== Interrupt Service Routines =====================
// 4x quadrature state transition lookup table: index = (prevState << 2) | currentState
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

// Button ISR only notifies buttonInputTask. Pin levels are re-read and debounced
// in the task, preventing spurious interrupts on GPIO36/39 during WiFi activity.
void IRAM_ATTR buttonIsr() {
  if (buttonTaskHandle == NULL) return;
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  vTaskNotifyGiveFromISR(buttonTaskHandle, &higherPriorityTaskWoken);
  if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
}

// ===================== PID Control Task =====================
void pidControlTask(void*) {
  TickType_t   lastWakeTick    = xTaskGetTickCount();
  uint32_t     lastCycleUs     = micros();
  float        integralTerm    = 0.0f;
  float        filteredRpm     = 0.0f;
  float        prevFilteredRpm = 0.0f;
  SystemConfig activeConfig    = getConfigCopy();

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

    // Non-blocking config read; reuse cached copy if mutex is currently held
    if (xSemaphoreTake(configMutex, 0) == pdTRUE) {
      activeConfig = systemConfig;
      xSemaphoreGive(configMutex);
    }

    float dtSeconds = periodUs / 1e6f;
    if (dtSeconds <= 0.0f) dtSeconds = PID_LOOP_PERIOD_MS / 1000.0f;

    // Absolute speed magnitude: rotation direction is controlled via IN1/IN2,
    // making the speed controller invariant to encoder channel wiring polarity.
    float rawRpm = fabsf((float)deltaTicks) / (float)activeConfig.encoderCpr * 60.0f / dtSeconds;
    filteredRpm += RPM_FILTER_ALPHA * (rawRpm - filteredRpm);

    // Safe direction reversal: cut PWM to 0 until motor stops, toggle IN1/IN2, then resume PID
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
      integralTerm = 0.0f;   // Keep PWM at 0 while waiting for motor stop
    } else if (openLoopPwmDuty >= 0) {
      integralTerm  = 0.0f;  // Open-loop test mode (PID bypassed)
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

      // Conditional-integration anti-windup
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

// ===================== Button Input Task =====================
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
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));   // Wake on interrupt or 10 ms poll interval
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

        if (isRawPressed) {                                    // Press edge
          buttons[i].pressedAtMs      = nowMs;
          buttons[i].lastRepeatMs     = nowMs;
          buttons[i].longPressHandled = false;

          if (i == 3) {
            toggleMotorDirection();                            // Optional direction button
          } else if (i != 0 && currentUiMode == UI_MODE_EDIT) {
            adjustSelectedParameter(i == 1 ? 1 : -1);
          } else if (i != 0 && currentUiMode == UI_MODE_RUN) {
            cyclePidProfile(i == 1 ? 1 : -1);                  // RUN mode: cycle PID profiles
          }
        } else if (i == 0 && !buttons[i].longPressHandled) {   // Short press release on MODE
          if (currentUiMode == UI_MODE_RUN) {
            currentUiMode      = UI_MODE_EDIT;
            selectedParamIndex = 0;
          } else {
            selectedParamIndex = (selectedParamIndex + 1) % 4;
          }
          paramLabelUntilMs = nowMs + UI_LABEL_DURATION_MS;
        }
      }

      if (buttons[i].stablePressed) {                          // Held state
        if (i == 0 && !buttons[i].longPressHandled &&
            nowMs - buttons[i].pressedAtMs >= BUTTON_LONG_PRESS_MS) {
          buttons[i].longPressHandled = true;
          if (currentUiMode == UI_MODE_EDIT) {
            currentUiMode = UI_MODE_RUN;
            xTaskNotifyGive(configTaskHandle);                 // Exit EDIT mode and flush to flash
          }
        }
        if ((i == 1 || i == 2) && currentUiMode == UI_MODE_EDIT &&
            nowMs - buttons[i].pressedAtMs > BUTTON_REPEAT_DELAY_MS &&
            nowMs - buttons[i].lastRepeatMs >= BUTTON_REPEAT_INTERVAL_MS) {
          adjustSelectedParameter(i == 1 ? 1 : -1);            // Auto-repeat while held
          buttons[i].lastRepeatMs = nowMs;
        }
      }
    }

    if (currentUiMode == UI_MODE_EDIT && nowMs - lastUiActivityMs > UI_EDIT_TIMEOUT_MS) {
      currentUiMode = UI_MODE_RUN;
    }
  }
}

// ===================== 7-Segment Display Task =====================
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
  if (value < 99.995f) {                                       // 2 decimals: "0.80", "12.50"
    int scaled = (int)lroundf(value * 100.0f);
    segmentBuffer[0] = (scaled >= 1000) ? SEVEN_SEG_DIGITS[scaled / 1000] : 0;
    segmentBuffer[1] = SEVEN_SEG_DIGITS[(scaled / 100) % 10] | 0x80;
    segmentBuffer[2] = SEVEN_SEG_DIGITS[(scaled / 10) % 10];
    segmentBuffer[3] = SEVEN_SEG_DIGITS[scaled % 10];
  } else if (value < 999.95f) {                                // 1 decimal: "150.5"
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
  if (nowMs < profileLabelUntilMs) {                           // Briefly show "A   n" on profile switch
    segmentBuffer[0] = 0x77;
    segmentBuffer[1] = 0;
    segmentBuffer[2] = 0;
    segmentBuffer[3] = SEVEN_SEG_DIGITS[activeProfileIndex % 10];
    return;
  }
  if (nowMs < dirLabelUntilMs) {                               // Briefly show "d   F" (Fwd) / "d   r" (Rev)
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
      buildDisplayBuffer(segmentBuffer);                       // Refresh display values every 100 ms
    }
    for (int d = 0; d < 4; d++) digitalWrite(DIGIT_PINS[d], DIGIT_OFF);
    for (int s = 0; s < 8; s++) {
      digitalWrite(SEGMENT_PINS[s], ((segmentBuffer[activeDigit] >> s) & 1) ? SEGMENT_ON : SEGMENT_OFF);
    }
    digitalWrite(DIGIT_PINS[activeDigit], DIGIT_ON);
    activeDigit = (activeDigit + 1) & 3;
  }
}

// ===================== Command Processor (UART & WebSocket) =====================
String processCommand(String rawInput) {
  rawInput.trim();
  if (rawInput.length() == 0) return "";

  int    spaceIdx = rawInput.indexOf(' ');
  String command  = (spaceIdx < 0) ? rawInput : rawInput.substring(0, spaceIdx);
  String args     = (spaceIdx < 0) ? "" : rawInput.substring(spaceIdx + 1);
  command.toUpperCase();
  args.trim();

  if (command == "HELP") {
    return "Commands: GET | SET SP|KP|KI|KD|MAXPWM|CPR <value> | SAVE | DEFAULT | "
           "SSID <name> | PASS <password> | WIFICLEAR | RESTART | ENC | ENCZERO | STATS | BTNMON | OPEN <0..1023>|OFF | VAR [1..4] | DIR [FWD|REV]";
  }
  if (command == "GET") {
    SystemConfig config         = getConfigCopy();
    MotorStatus  statusSnapshot = getMotorStatusCopy();
    char         buffer[220];
    snprintf(buffer, sizeof(buffer),
             "SP=%.1f KP=%.3f KI=%.3f KD=%.3f MAXPWM=%u CPR=%u SSID=%s RPM=%.1f PWM=%d",
             config.setpointRpm, config.kp, config.ki, config.kd,
             config.maxPwmDuty, config.encoderCpr,
             config.wifiSsid[0] ? config.wifiSsid : "(none)",
             statusSnapshot.currentRpm, statusSnapshot.pwmDuty);
    return String(buffer);
  }
  if (command == "SET") {
    int argSpaceIdx = args.indexOf(' ');
    if (argSpaceIdx < 0) return "ERR syntax: SET <PARAM> <value>";
    String paramKey = args.substring(0, argSpaceIdx);
    String paramVal = args.substring(argSpaceIdx + 1);
    paramVal.trim();
    if (paramVal.length() == 0) return "ERR missing value";
    String responseMessage;
    setConfigParameter(paramKey, paramVal.toFloat(), responseMessage);
    return responseMessage;
  }
  if (command == "SAVE") {
    saveConfigToFlash();
    return "OK saved to flash";
  }
  if (command == "DEFAULT") {
    xSemaphoreTake(configMutex, portMAX_DELAY);
    loadDefaultConfig(systemConfig, true);
    xSemaphoreGive(configMutex);
    activeProfileIndex = 0;
    markConfigDirty();
    return "OK defaults restored (WiFi credentials preserved)";
  }
  if (command == "SSID") {
    if (args.length() == 0 || args.length() > 32) return "ERR SSID must be 1..32 characters";
    xSemaphoreTake(configMutex, portMAX_DELAY);
    strncpy(systemConfig.wifiSsid, args.c_str(), 32);
    systemConfig.wifiSsid[32] = 0;
    xSemaphoreGive(configMutex);
    markConfigDirty();
    return "OK SSID updated. Send SAVE then RESTART.";
  }
  if (command == "PASS") {
    if (args.length() > 64 || (args.length() > 0 && args.length() < 8)) {
      return "ERR password must be 8..64 characters (or empty for an open network)";
    }
    xSemaphoreTake(configMutex, portMAX_DELAY);
    strncpy(systemConfig.wifiPassword, args.c_str(), 64);
    systemConfig.wifiPassword[64] = 0;
    xSemaphoreGive(configMutex);
    markConfigDirty();
    return "OK password updated. Send SAVE then RESTART.";
  }
  if (command == "WIFICLEAR") {
    xSemaphoreTake(configMutex, portMAX_DELAY);
    systemConfig.wifiSsid[0]     = 0;
    systemConfig.wifiPassword[0] = 0;
    xSemaphoreGive(configMutex);
    saveConfigToFlash();
    scheduledRestartAtMs = millis() + 500;
    return "OK WiFi credentials cleared; restarting into AP mode...";
  }
  if (command == "OPEN") {
    if (args.length() == 0 || args.equalsIgnoreCase("OFF")) {
      openLoopPwmDuty = -1;
      return "OK closed-loop PID resumed";
    }
    int duty = args.toInt();
    if (duty < 0 || duty > PWM_MAX_DUTY) return "ERR OPEN <0..1023> or OPEN OFF";
    openLoopPwmDuty = duty;
    return "OK open-loop PWM=" + String(duty) + " (PID bypassed). Send OPEN OFF to resume PID.";
  }
  if (command == "DIR") {
    String dirArg = args;
    dirArg.toUpperCase();
    if (dirArg.length() == 0 || dirArg == "TOGGLE")                  requestedDirectionReverse = !requestedDirectionReverse;
    else if (dirArg == "FWD" || dirArg == "F" || dirArg == "MAJU")   requestedDirectionReverse = false;
    else if (dirArg == "REV" || dirArg == "R" || dirArg == "MUNDUR") requestedDirectionReverse = true;
    else return "ERR syntax: DIR [FWD|REV]";

    if (requestedDirectionReverse == isDirectionReverse) {
      return String("OK direction unchanged: ") + (isDirectionReverse ? "REVERSE" : "FORWARD");
    }
    return String("OK direction requested: ") + (requestedDirectionReverse ? "REVERSE" : "FORWARD") +
           " (stopping motor before reversing)";
  }
  if (command == "VAR") {
    if (args.length() == 0) {
      String summary = "Profiles: ";
      for (int i = 0; i < PID_PROFILE_COUNT; i++) {
        char entryBuf[90];
        snprintf(entryBuf, sizeof(entryBuf), "%d=%s(KP=%.2f KI=%.2f KD=%.2f) ",
                 i + 1, PID_PROFILES[i].name,
                 PID_PROFILES[i].kp, PID_PROFILES[i].ki, PID_PROFILES[i].kd);
        summary += entryBuf;
      }
      summary += "| active=" + String((int)activeProfileIndex);
      return summary;
    }
    int profileNum = args.toInt();
    if (!applyPidProfile((uint8_t)profileNum)) {
      return "ERR VAR 1.." + String(PID_PROFILE_COUNT);
    }
    char replyBuf[120];
    snprintf(replyBuf, sizeof(replyBuf), "OK VAR %d (%s): KP=%.3f KI=%.3f KD=%.3f",
             profileNum, PID_PROFILES[profileNum - 1].name,
             PID_PROFILES[profileNum - 1].kp,
             PID_PROFILES[profileNum - 1].ki,
             PID_PROFILES[profileNum - 1].kd);
    return String(replyBuf);
  }
  if (command == "BTNMON") {
    isButtonMonitorEnabled = !isButtonMonitorEnabled;
    return isButtonMonitorEnabled
             ? "OK button monitor ON (1 = pressed). Send BTNMON again to stop."
             : "OK button monitor OFF";
  }
  if (command == "RESTART") {
    scheduledRestartAtMs = millis() + 500;
    return "OK restarting...";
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
             "PID period=%lu us, maxJitter=%lu us | Stack HWM (bytes): PID=%u BTN=%u DISP=%u UART=%u WEB=%u CFG=%u | "
             "FreeHeap=%u | Uptime=%lu s | WiFi=%s IP=%s",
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
  return "ERR unknown command; send HELP";
}

void uartCliTask(void*) {
  String   inputLine;
  uint32_t lastMonitorPrintMs = 0;

  for (;;) {
    if (isButtonMonitorEnabled && millis() - lastMonitorPrintMs >= 300) {
      lastMonitorPrintMs = millis();
#if ENABLE_DIR_BUTTON
      Serial.printf("DIR(GPIO36)=%d  ", digitalRead(PIN_BUTTON_DIR) == LOW);
#endif
      Serial.printf("MODE(GPIO34)=%d  UP(GPIO35)=%d  DOWN(GPIO39)=%d\n",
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

// ===================== Configuration Persistence Task =====================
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

// ===================== Web Dashboard & WebSocket Server =====================
const char INDEX_HTML[] = R"rawliteral(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8">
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
#cmdLog{font-family:ui-monospace,Consolas,monospace;font-size:12px;white-space:pre-wrap;max-height:120px;overflow:auto;color:var(--mu);margin:0}
a{color:var(--rpm)}
</style></head><body>
<header>
 <h1>DC Motor PID Speed Controller<small>ESP32 + FreeRTOS &middot; Real-Time Telemetry Dashboard</small></h1>
 <div class="row">
  <span class="pill"><span class="dot" id="connDot"></span><span id="connText">Connecting...</span></span>
  <button onclick="document.body.classList.toggle('light')">Theme</button>
 </div>
</header>
<main>
 <div class="card c3"><div class="lbl">Actual Speed</div><div class="big" id="kpiRpm">0<span>RPM</span></div><div class="sub">Measured from encoder</div></div>
 <div class="card c3"><div class="lbl">Setpoint</div><div class="big" id="kpiSetpoint" style="color:var(--sp)">0<span>RPM</span></div><div class="sub">Target speed</div></div>
 <div class="card c3"><div class="lbl">Tracking Error</div><div class="big" id="kpiError">0<span>RPM</span></div><div class="sub" id="kpiErrorPct">0 % of setpoint</div></div>
 <div class="card c3"><div class="lbl">PWM Output</div><div class="big" id="kpiPwm">0<span>%</span></div><div class="bar"><i id="pwmBar"></i></div></div>

 <div class="card c8">
  <div class="head"><b>Speed Response</b>
   <div class="leg"><span><i style="background:var(--sp)"></i>Setpoint</span><span><i style="background:var(--rpm)"></i>Actual RPM</span></div>
   <div class="row"><button id="pauseBtn" onclick="isPaused=!isPaused;this.textContent=isPaused?'Resume':'Pause'">Pause</button><button onclick="historyLog=[];chartSamples=[]">Clear</button><button onclick="exportCsv()">Export CSV</button></div>
  </div>
  <canvas id="responseChart"></canvas>
 </div>

 <div class="card c4">
  <div class="head"><b>Setpoint</b><span class="sub" id="sliderValue">0 RPM</span></div>
  <input type="range" id="setpointSlider" min="0" max="150" step="1" value="0" oninput="sliderValue.textContent=this.value+' RPM'" onchange="setSetpoint(this.value)">
  <div class="presets">
   <button onclick="setSetpoint(0)">Stop</button><button onclick="setSetpoint(40)">40</button><button onclick="setSetpoint(60)">60</button><button onclick="setSetpoint(80)">80</button><button onclick="setSetpoint(100)">100</button>
  </div>
  <div class="head" style="margin-top:6px"><b>Rotation Direction</b><button id="directionBtn" onclick="sendCommand('DIR')">Direction: Forward</button></div>
  <div class="head" style="margin-top:16px"><b>PID Parameters</b></div>
  <div class="grid3">
   <div><label>Kp</label><input type="number" id="inputKp" step="0.1"></div>
   <div><label>Ki</label><input type="number" id="inputKi" step="0.1"></div>
   <div><label>Kd</label><input type="number" id="inputKd" step="0.01"></div>
  </div>
  <div class="row"><button class="pri" onclick="applyPidGains()">Apply</button><button onclick="sendCommand('SAVE')">Save to Flash</button></div>
  <div class="head" style="margin-top:16px"><b>PID Profiles</b><span class="sub">Instant Kp/Ki/Kd preset selection</span></div>
  <div class="presets" id="profileButtons">
   <button onclick="selectProfile(1)">1: P-Only</button><button onclick="selectProfile(2)">2: PI-Tuned</button><button onclick="selectProfile(3)">3: PI-HighGain</button><button onclick="selectProfile(4)">4: PID-Damped</button>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>Step Response Metrics</b><span class="sub" id="stepState">Idle</span></div>
  <div class="kv">
   <div>Setpoint step</div><div id="stepRange">-</div>
   <div>Rise time (90%)</div><div id="stepRiseTime">-</div>
   <div>Overshoot</div><div id="stepOvershoot">-</div>
   <div>Settling time (&plusmn;5%)</div><div id="stepSettlingTime">-</div>
   <div>Steady-state error</div><div id="stepSteadyError">-</div>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>FreeRTOS Telemetry</b><button onclick="sendCommand('STATS')">Full Stats</button></div>
  <div class="kv">
   <div>PID loop period</div><div id="rtosPeriod">-</div>
   <div>Max jitter</div><div id="rtosJitter">-</div>
   <div>WiFi mode</div><div id="rtosWifiMode">-</div>
   <div>Uptime</div><div id="rtosUptime">-</div>
  </div>
 </div>

 <div class="card c4">
  <div class="head"><b>Command Log</b><a href="/wifi">WiFi Settings</a></div>
  <pre id="cmdLog"></pre>
 </div>
</main>
<script>
var socket,chartSamples=[],historyLog=[],isPaused=false,isInitialized=false;
var CHART_WINDOW_MS=30000,lastSetpoint=null,stepTracker=null,syncInputsUntilMs=0;
function getEl(id){return document.getElementById(id)}
function appendLog(text){var el=getEl('cmdLog');el.textContent+=text+'\n';el.scrollTop=1e9}
function connectWebSocket(){
 socket=new WebSocket('ws://'+location.hostname+':81/');
 socket.onopen=function(){getEl('connDot').className='dot on';getEl('connText').textContent='Connected'};
 socket.onclose=function(){getEl('connDot').className='dot';getEl('connText').textContent='Disconnected';setTimeout(connectWebSocket,1000)};
 socket.onmessage=function(evt){if(evt.data.charAt(0)=='{')updateDashboard(JSON.parse(evt.data));else appendLog(evt.data)};
}
function sendCommand(cmd){if(socket&&socket.readyState==1){socket.send(cmd);appendLog('> '+cmd)}}
function setSetpoint(val){getEl('setpointSlider').value=val;getEl('sliderValue').textContent=val+' RPM';sendCommand('SET SP '+val)}
function selectProfile(num){syncInputsUntilMs=Date.now()+800;sendCommand('VAR '+num)}
function applyPidGains(){
 [['KP','inputKp'],['KI','inputKi'],['KD','inputKd']].forEach(function(pair){
  var val=getEl(pair[1]).value;if(val!=='')sendCommand('SET '+pair[0]+' '+val);
 });
}
function formatDurationMs(ms){return ms==null?'-':(ms/1000).toFixed(2)+' s'}
function updateDashboard(sample){
 var err=sample.sp-sample.rpm,pwmPct=sample.pwm/10.23;
 getEl('kpiRpm').innerHTML=sample.rpm.toFixed(1)+'<span>RPM</span>';
 getEl('kpiSetpoint').innerHTML=sample.sp.toFixed(0)+'<span>RPM</span>';
 getEl('kpiError').innerHTML=err.toFixed(1)+'<span>RPM</span>';
 getEl('kpiErrorPct').textContent=(sample.sp>0?(Math.abs(err)/sample.sp*100).toFixed(1):'0')+' % of setpoint';
 getEl('kpiPwm').innerHTML=pwmPct.toFixed(0)+'<span>%</span>';getEl('pwmBar').style.width=pwmPct+'%';
 getEl('rtosPeriod').textContent=(sample.per/1000).toFixed(2)+' ms';getEl('rtosJitter').textContent=sample.jit+' µs';
 getEl('rtosWifiMode').textContent=sample.net;
 getEl('rtosUptime').textContent=Math.floor(sample.t/60000)+' m '+Math.floor(sample.t/1000%60)+' s';
 if(!isInitialized||Date.now()<syncInputsUntilMs){
  isInitialized=true;getEl('inputKp').value=sample.kp;getEl('inputKi').value=sample.ki;getEl('inputKd').value=sample.kd;
 }
 var buttons=getEl('profileButtons').children;
 for(var i=0;i<buttons.length;i++)buttons[i].className=(sample.v==i+1)?'pri':'';
 getEl('directionBtn').textContent='Direction: '+(sample.d?'Reverse':'Forward')+(sample.d!=sample.q?' (switching...)':'');
 if(document.activeElement!==getEl('setpointSlider')&&+getEl('setpointSlider').value!==sample.sp){
  getEl('setpointSlider').value=sample.sp;getEl('sliderValue').textContent=sample.sp.toFixed(0)+' RPM';
 }
 trackStepResponse(sample);
 historyLog.push(sample);if(historyLog.length>3000)historyLog.shift();
 if(!isPaused){
  chartSamples.push(sample);
  while(chartSamples.length&&sample.t-chartSamples[0].t>CHART_WINDOW_MS)chartSamples.shift();
  renderChart();
 }
}
function trackStepResponse(sample){
 if(lastSetpoint!==null&&sample.sp!==lastSetpoint&&sample.sp>0){
  stepTracker={t0:sample.t,sp:sample.sp,y0:sample.rpm,peak:sample.rpm,riseMs:null,lastOutsideMs:sample.t,done:false,steadyErrors:[]};
  getEl('stepRange').textContent=lastSetpoint.toFixed(0)+' → '+sample.sp.toFixed(0)+' RPM';
  getEl('stepState').textContent='Measuring...';
  ['stepRiseTime','stepOvershoot','stepSettlingTime','stepSteadyError'].forEach(function(id){getEl(id).textContent='-'});
 }
 lastSetpoint=sample.sp;
 if(!stepTracker||stepTracker.done)return;
 var st=stepTracker,sign=st.sp>=st.y0?1:-1,rpm=sample.rpm,span=Math.abs(st.sp-st.y0)||1,band=Math.max(0.05*st.sp,1);
 if(sign*(rpm-st.peak)>0)st.peak=rpm;
 if(st.riseMs==null&&sign*(rpm-(st.y0+0.9*(st.sp-st.y0)))>=0){st.riseMs=sample.t-st.t0;getEl('stepRiseTime').textContent=formatDurationMs(st.riseMs)}
 if(Math.abs(st.sp-rpm)>band){st.lastOutsideMs=sample.t;st.steadyErrors=[]}else st.steadyErrors.push(Math.abs(st.sp-rpm));
 var overshootPct=Math.max(0,sign*(st.peak-st.sp))/span*100;getEl('stepOvershoot').textContent=overshootPct.toFixed(1)+' %';
 if(sample.t-st.lastOutsideMs>=2000&&st.steadyErrors.length>5){
  st.done=true;getEl('stepSettlingTime').textContent=formatDurationMs(st.lastOutsideMs-st.t0);
  var meanErr=st.steadyErrors.reduce(function(a,b){return a+b},0)/st.steadyErrors.length;
  getEl('stepSteadyError').textContent=meanErr.toFixed(2)+' RPM ('+(meanErr/st.sp*100).toFixed(1)+' %)';
  getEl('stepState').textContent='Settled';
 }else if(sample.t-st.t0>20000){st.done=true;getEl('stepState').textContent='Unsettled (>20 s)'}
}
function renderChart(){
 var canvas=getEl('responseChart'),dpr=window.devicePixelRatio||1,width=canvas.clientWidth,height=canvas.clientHeight;
 if(canvas.width!==width*dpr||canvas.height!==height*dpr){canvas.width=width*dpr;canvas.height=height*dpr}
 var ctx=canvas.getContext('2d');ctx.setTransform(dpr,0,0,dpr,0,0);ctx.clearRect(0,0,width,height);
 var styles=getComputedStyle(document.body),lineColor=styles.getPropertyValue('--line'),mutedColor=styles.getPropertyValue('--mu'),
     spColor=styles.getPropertyValue('--sp'),rpmColor=styles.getPropertyValue('--rpm');
 var padL=42,padR=10,padT=10,padB=24,plotW=width-padL-padR,plotH=height-padT-padB,yMax=20;
 chartSamples.forEach(function(p){yMax=Math.max(yMax,p.sp,p.rpm)});yMax=Math.ceil(yMax*1.15/10)*10;
 var tEnd=chartSamples.length?chartSamples[chartSamples.length-1].t:0,tStart=tEnd-CHART_WINDOW_MS;
 function mapX(t){return padL+(t-tStart)/CHART_WINDOW_MS*plotW}
 function mapY(v){return padT+plotH-v/yMax*plotH}
 ctx.font='12px system-ui,sans-serif';ctx.lineWidth=1;ctx.fillStyle=mutedColor;ctx.strokeStyle=lineColor;
 for(var i=0;i<=5;i++){var v=yMax*i/5,y=mapY(v);ctx.beginPath();ctx.moveTo(padL,y);ctx.lineTo(width-padR,y);ctx.stroke();ctx.textAlign='right';ctx.fillText(v.toFixed(0),padL-6,y+4)}
 ctx.textAlign='center';for(var sec=0;sec<=30;sec+=5){ctx.fillText(sec==30?'0 s':'-'+(30-sec)+' s',mapX(tStart+sec*1000),height-6)}
 if(chartSamples.length<2)return;
 ctx.beginPath();chartSamples.forEach(function(p,i){var x=mapX(p.t),y=mapY(p.rpm);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});
 ctx.lineTo(mapX(tEnd),mapY(0));ctx.lineTo(mapX(chartSamples[0].t),mapY(0));ctx.closePath();ctx.globalAlpha=.12;ctx.fillStyle=rpmColor;ctx.fill();ctx.globalAlpha=1;
 ctx.setLineDash([6,4]);ctx.lineWidth=2;ctx.strokeStyle=spColor;ctx.beginPath();
 chartSamples.forEach(function(p,i){var x=mapX(p.t),y=mapY(p.sp);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();ctx.setLineDash([]);
 ctx.lineWidth=2.5;ctx.strokeStyle=rpmColor;ctx.beginPath();
 chartSamples.forEach(function(p,i){var x=mapX(p.t),y=mapY(p.rpm);i?ctx.lineTo(x,y):ctx.moveTo(x,y)});ctx.stroke();
}
function exportCsv(){
 var csvText='t_ms,setpoint_rpm,rpm,pwm,kp,ki,kd\n';
 historyLog.forEach(function(p){csvText+=[p.t,p.sp,p.rpm,p.pwm,p.kp,p.ki,p.kd].join(',')+'\n'});
 var link=document.createElement('a');
 link.href=URL.createObjectURL(new Blob([csvText],{type:'text/csv'}));
 link.download='motor_pid_telemetry.csv';
 link.click();
}
window.addEventListener('resize',renderChart);
connectWebSocket();
</script></body></html>
)rawliteral";

const char WIFI_HTML[] = R"rawliteral(
<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>WiFi Settings</title><style>body{font-family:sans-serif;margin:16px;max-width:420px}input{width:100%;margin:4px 0 12px;padding:6px}</style>
</head><body><h2>WiFi Configuration</h2>
<form method="POST" action="/wifi">
SSID<input name="ssid" maxlength="32" required>
Password (leave blank for open network)<input name="pass" type="password" maxlength="64">
<button type="submit">Save and Restart</button></form>
<p><a href="/">Back to Dashboard</a></p></body></html>
)rawliteral";

void handleWifiConfigPost() {
  String ssidInput     = httpServer.arg("ssid");
  String passwordInput = httpServer.arg("pass");
  ssidInput.trim();

  if (ssidInput.length() == 0 || ssidInput.length() > 32 ||
      passwordInput.length() > 64 || (passwordInput.length() > 0 && passwordInput.length() < 8)) {
    httpServer.send(400, "text/html",
                    "<p>SSID must be 1..32 characters; password must be empty or 8..64 characters.</p><a href='/wifi'>Back</a>");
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
                  "<p>Credentials saved. Restarting ESP32 and connecting to the configured network...</p>");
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
    Serial.printf("Connecting to WiFi \"%s\"...\n", config.wifiSsid);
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
    Serial.printf("WiFi connected. Dashboard: http://%s or http://motorpid.local\n",
                  WiFi.localIP().toString().c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(WIFI_AP_SSID, WIFI_AP_PASSWORD);
    isAccessPointMode = true;
    Serial.printf("Access Point active. SSID: %s, Password: %s, URL: http://%s\n",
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
               (unsigned)activeProfileIndex,
               (unsigned)isDirectionReverse,
               (unsigned)requestedDirectionReverse);
      webSocketServer.broadcastTXT(jsonPayload);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ===================== Setup & Loop =====================
void setup() {
  // Disable display and motor outputs immediately on startup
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
  digitalWrite(PIN_MOTOR_IN1, HIGH);   // Forward direction; swap IN1/IN2 if inverted
  digitalWrite(PIN_MOTOR_IN2, LOW);
  initMotorPwm();
  writeMotorPwm(0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== ESP32 Motor PID Controller + FreeRTOS ===");

  configMutex = xSemaphoreCreateMutex();

  // Buttons: GPIO34/35/36/39 lack internal pull-ups (external 10 kOhm pull-up required);
  // GPIOs below 34 use internal pull-ups.
  for (int i = 0; i < BUTTON_COUNT; i++) {
    pinMode(BUTTON_PINS[i], BUTTON_PINS[i] < 34 ? INPUT_PULLUP : INPUT);
    attachInterrupt(BUTTON_PINS[i], buttonIsr, CHANGE);
  }

  // Quadrature encoder
  pinMode(PIN_ENCODER_A, INPUT_PULLUP);
  pinMode(PIN_ENCODER_B, INPUT_PULLUP);
  encoderPrevState = (digitalRead(PIN_ENCODER_A) << 1) | digitalRead(PIN_ENCODER_B);
  attachInterrupt(PIN_ENCODER_A, encoderIsr, CHANGE);
  attachInterrupt(PIN_ENCODER_B, encoderIsr, CHANGE);

  loadConfigFromFlash();

  // Hold MODE during boot/reset to clear saved WiFi credentials and start AP mode
  if (digitalRead(PIN_BUTTON_MODE) == LOW) {
    systemConfig.wifiSsid[0]     = 0;
    systemConfig.wifiPassword[0] = 0;
    saveConfigToFlash();
    Serial.println("MODE held at boot: WiFi credentials cleared.");
  }

  xTaskCreatePinnedToCore(pidControlTask,        "PID",  4096, NULL, 5, &pidTaskHandle,     1);
  xTaskCreatePinnedToCore(buttonInputTask,       "BTN",  3072, NULL, 4, &buttonTaskHandle,  1);
  xTaskCreatePinnedToCore(displayMultiplexTask,  "DISP", 3072, NULL, 3, &displayTaskHandle, 1);
  xTaskCreatePinnedToCore(uartCliTask,           "UART", 4096, NULL, 2, &uartTaskHandle,    1);
  xTaskCreatePinnedToCore(configPersistenceTask, "CFG",  4096, NULL, 1, &configTaskHandle,  1);
  xTaskCreatePinnedToCore(webServerTask,         "WEB",  8192, NULL, 1, &webTaskHandle,     0);

  Serial.println("Send HELP for a list of commands.");
}

void loop() {
  vTaskDelete(NULL);   // All work is handled by FreeRTOS tasks
}
