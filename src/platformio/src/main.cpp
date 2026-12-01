/*
  Sistem Kontrol Kecepatan Motor DC dengan PID Berbasis ESP32 dan FreeRTOS
  Konfigurasi: tombol + 7-segment, UART, WiFi (web + WebSocket), disimpan di flash (NVS)

  Hardware:
    ESP32 DevKit V1 (30 pin), L298N, motor JGA25-370 12V dengan encoder Hall,
    display 7-segment 4 digit 12 pin (multiplexing langsung ke GPIO), 3 tombol.

  Library tambahan (Library Manager):
    "WebSockets" oleh Markus Sattler (WebSocketsServer.h)

  Perintah UART (115200 baud, akhiri dengan Enter). Perintah yang sama bisa dikirim dari web.
    HELP, GET, SET SP|KP|KI|KD|MAXPWM|CPR <nilai>, SAVE, DEFAULT,
    SSID <nama>, PASS <password>, WIFICLEAR, RESTART, ENC, ENCZERO, STATS,
    BTNMON, OPEN <0..1023>|OFF, VAR [1..4], DIR [FWD|REV]

  Putar arah: tombol "Arah" di web, perintah DIR (membalik) / DIR FWD / DIR REV, atau tombol fisik
  di GPIO36 (VP) dengan pull-up 10k ke 3V3 (matikan lewat USE_DIR_BUTTON 0 kalau tidak dipasang).
  Motor dimatikan dan ditunggu berhenti dulu sebelum arah dibalik. Arah tidak disimpan ke flash
  (setelah restart selalu maju).

  Variasi demo (Kp/Ki/Kd siap pakai untuk video), tiga cara memilih:
    1. Web: tombol "Variasi demo" 1..4 di kartu Setpoint
    2. UART/web: perintah VAR 1 .. VAR 4 (VAR saja = daftar variasi)
    3. Tombol fisik: saat mode RUN (bukan mode edit), UP = variasi berikutnya, DOWN = sebelumnya
  Nilai tiap variasi bisa diubah di tabel VARIANTS di bawah. Setpoint tidak ikut berubah.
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

// ===================== Pin =====================
#define PIN_ENA       2   // L298N ENA (PWM), jumper ENA dilepas
#define PIN_IN1       26   // L298N IN1
#define PIN_IN2       27   // L298N IN2
#define PIN_ENC_A     18   // encoder kuning
#define PIN_ENC_B     19   // encoder hijau
#define PIN_BTN_MODE  34   // + pull-up 10k ke 3V3
#define PIN_BTN_UP    35   // + pull-up 10k ke 3V3
#define PIN_BTN_DOWN  39   // (VN) + pull-up 10k ke 3V3
#define USE_DIR_BUTTON 1   // 1 = ada tombol putar arah di GPIO36 (VP), 0 = tidak ada
#define PIN_BTN_DIR   36   // (VP) tombol putar arah + pull-up 10k ke 3V3 (GPIO36 hanya input)

//                         A   B   C   D   E   F   G   DP
static const uint8_t SEG_PINS[8] = {22, 5, 14, 4, 15, 21, 32, 13};
//                         DIG1 DIG2 DIG3 DIG4
static const uint8_t DIG_PINS[4] = {23, 17, 16, 33};
#if USE_DIR_BUTTON
  #define NUM_BTNS 4
  static const uint8_t BTN_PINS[NUM_BTNS] = {PIN_BTN_MODE, PIN_BTN_UP, PIN_BTN_DOWN, PIN_BTN_DIR};
#else
  #define NUM_BTNS 3
  static const uint8_t BTN_PINS[NUM_BTNS] = {PIN_BTN_MODE, PIN_BTN_UP, PIN_BTN_DOWN};
#endif

// Display: common cathode, pin digit langsung ke GPIO (tanpa transistor)
#define COMMON_ANODE   0   // 0 = common cathode, 1 = common anode
#define USE_TRANSISTOR 0   // 0 = pin digit langsung ke display, 1 = lewat transistor

#if COMMON_ANODE
  #define SEG_ON  LOW
  #define SEG_OFF HIGH
#else
  #define SEG_ON  HIGH
  #define SEG_OFF LOW
#endif

// Tanpa transistor: common cathode -> digit aktif LOW, common anode -> digit aktif HIGH.
// Dengan transistor (NPN untuk CC, PNP untuk CA): CC -> HIGH, CA -> LOW.
#if (COMMON_ANODE && USE_TRANSISTOR) || (!COMMON_ANODE && !USE_TRANSISTOR)
  #define DIG_ON  LOW
  #define DIG_OFF HIGH
#else
  #define DIG_ON  HIGH
  #define DIG_OFF LOW
#endif

// ===================== Parameter sistem =====================
#define PWM_FREQ        5000
#define PWM_BITS        10
#define PWM_MAX_HW      1023
#define PID_PERIOD_MS   20
#define DISP_PERIOD_MS  2
#define RPM_ALPHA       0.3f      // filter low-pass RPM (0..1)
#define SAVE_DELAY_MS   2000      // simpan ke flash 2 s setelah perubahan terakhir
#define WIFI_TIMEOUT_MS 15000
#define AP_SSID         "MotorPID-Setup"
#define AP_PASS         "motorpid123"
#define CFG_VERSION     1
#define DIR_MIN_STOP_MS 400       // motor dimatikan minimal selama ini sebelum arah dibalik
#define DIR_MAX_STOP_MS 3000      // batas tunggu kalau RPM tidak turun

// ===================== Konfigurasi =====================
struct Config {
  uint16_t version;
  float    sp;       // setpoint RPM poros output
  float    kp, ki, kd;
  uint16_t maxPwm;   // batas duty PWM (0..1023)
  uint16_t cpr;      // hitungan encoder per putaran poros output (mode x4)
  char     ssid[33];
  char     pass[65];
  uint32_t crc;
};

Config cfg;
SemaphoreHandle_t cfgMutex;
volatile bool     cfgDirty = false;
volatile uint32_t cfgChangedAt = 0;
volatile uint32_t restartAt = 0;
Preferences prefs;

// ===================== Status bersama =====================
struct Status { float rpm; float sp; int pwm; };
Status status = {0, 0, 0};
portMUX_TYPE statMux = portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE encMux  = portMUX_INITIALIZER_UNLOCKED;

volatile int32_t encDelta = 0;
volatile int32_t encTotal = 0;
volatile uint8_t encPrev  = 0;
volatile uint32_t maxJitterUs = 0;
volatile uint32_t lastPeriodUs = 0;

TaskHandle_t hPID = NULL, hBtn = NULL, hDisp = NULL, hUART = NULL, hWeb = NULL, hCfg = NULL;
volatile bool apMode = false;
volatile bool btnMon = false;    // tampilkan status mentah tombol di Serial (perintah BTNMON)
volatile int  openLoopDuty = -1;  // >= 0: PWM tetap tanpa PID (perintah OPEN), -1: PID aktif

volatile bool     dirRev = false;        // arah yang sedang dipakai: false = maju, true = mundur
volatile bool     dirReq = false;        // arah yang diminta (task PID yang membaliknya dengan aman)
volatile uint32_t dirLabelUntil = 0;     // display menampilkan "d   F/r" sampai waktu ini

WebServer server(80);
WebSocketsServer ws(81);

// ===================== UI (tombol + display) =====================
enum { UI_RUN = 0, UI_EDIT = 1 };
volatile uint8_t  uiMode = UI_RUN;
volatile uint8_t  uiParam = 0;          // 0=SP 1=KP 2=KI 3=KD
volatile uint32_t uiLabelUntil = 0;
volatile uint32_t uiLastAct = 0;
static const char* PARAM_KEYS[4] = {"SP", "KP", "KI", "KD"};
static const float PARAM_STEP[4] = {1.0f, 0.1f, 0.5f, 0.01f};

// ===================== Variasi demo PID =====================
// Ubah angka di tabel ini sesuai hasil tuning motor kamu.
#define NUM_VARIANTS 4
struct Variant { const char* name; float kp, ki, kd; };
static const Variant VARIANTS[NUM_VARIANTS] = {
  {"P saja",      4.0f,  0.0f, 0.00f},   // galat keadaan tunak terlihat
  {"PI",          4.0f, 15.0f, 0.00f},   // galat tunak hilang
  {"Gain besar", 20.0f, 60.0f, 0.00f},   // overshoot / osilasi
  {"PID + D",    20.0f, 60.0f, 0.05f},   // D meredam osilasi
};
volatile uint8_t  curVariant = 0;       // 0 = tidak ada variasi aktif, 1..4 = variasi aktif
volatile uint32_t varLabelUntil = 0;    // display menampilkan "A   n" sampai waktu ini

// Font 7-segment: bit0..6 = A..G, bit7 = DP
static const uint8_t DIGITS[10] = {0x3F, 0x06, 0x5B, 0x4F, 0x66, 0x6D, 0x7D, 0x07, 0x7F, 0x6F};
static const uint8_t LABELS[4][4] = {
  {0x6D, 0x73, 0x00, 0x00},   // "SP"
  {0x73, 0x00, 0x00, 0x00},   // "P"
  {0x30, 0x00, 0x00, 0x00},   // "I"
  {0x5E, 0x00, 0x00, 0x00},   // "d"
};

// ===================== Utilitas =====================
uint32_t crc32calc(const uint8_t* d, size_t n) {
  uint32_t c = 0xFFFFFFFF;
  for (size_t i = 0; i < n; i++) {
    c ^= d[i];
    for (int k = 0; k < 8; k++) c = (c >> 1) ^ (0xEDB88320 & (uint32_t)(-(int32_t)(c & 1)));
  }
  return ~c;
}

void loadDefaults(Config& c, bool keepWifi) {
  char ssid[33], pass[65];
  if (keepWifi) { memcpy(ssid, c.ssid, sizeof ssid); memcpy(pass, c.pass, sizeof pass); }
  memset(&c, 0, sizeof c);
  c.version = CFG_VERSION;
  c.sp = 0;   // setpoint awal 0 supaya motor tidak langsung berputar
  c.kp = 4.0f; c.ki = 15.0f; c.kd = 0.0f;
  c.maxPwm = PWM_MAX_HW;
  c.cpr = 1980;   // 11 pulsa x 4 (quadrature) x rasio gear ~45. Kalibrasi dengan perintah ENC.
  if (keepWifi) { memcpy(c.ssid, ssid, sizeof ssid); memcpy(c.pass, pass, sizeof pass); }
}

Config getCfg() {
  Config c;
  xSemaphoreTake(cfgMutex, portMAX_DELAY);
  c = cfg;
  xSemaphoreGive(cfgMutex);
  return c;
}

void markDirty() { cfgDirty = true; cfgChangedAt = millis(); }

void loadConfig() {
  Config tmp;
  bool ok = false;
  if (prefs.begin("motorpid", true)) {
    if (prefs.getBytesLength("cfg") == sizeof(Config)) {
      prefs.getBytes("cfg", &tmp, sizeof tmp);
      uint32_t crc = crc32calc((const uint8_t*)&tmp, offsetof(Config, crc));
      ok = (tmp.version == CFG_VERSION && crc == tmp.crc);
    }
    prefs.end();
  }
  if (ok) {
    cfg = tmp;
    cfg.ssid[32] = 0; cfg.pass[64] = 0;
    Serial.println("Konfigurasi dimuat dari flash.");
  } else {
    loadDefaults(cfg, false);
    Serial.println("Konfigurasi di flash kosong/tidak valid, memakai nilai default.");
  }
}

void saveConfigNow() {
  Config c = getCfg();
  c.crc = crc32calc((const uint8_t*)&c, offsetof(Config, crc));
  if (prefs.begin("motorpid", false)) {
    prefs.putBytes("cfg", &c, sizeof c);
    prefs.end();
  }
  cfgDirty = false;
  Serial.println("Konfigurasi disimpan ke flash.");
}

bool setParam(String key, float v, String& msg) {
  key.toUpperCase();
  float lo, hi;
  if      (key == "SP")     { lo = 0; hi = 300; }
  else if (key == "KP")     { lo = 0; hi = 100; }
  else if (key == "KI")     { lo = 0; hi = 500; }
  else if (key == "KD")     { lo = 0; hi = 10; }
  else if (key == "MAXPWM") { lo = 0; hi = PWM_MAX_HW; }
  else if (key == "CPR")    { lo = 1; hi = 60000; }
  else { msg = "ERR parameter tidak dikenal"; return false; }
  if (isnan(v) || v < lo || v > hi) {
    msg = "ERR " + key + " harus " + String(lo, 2) + " .. " + String(hi, 2);
    return false;
  }
  xSemaphoreTake(cfgMutex, portMAX_DELAY);
  if      (key == "SP")     cfg.sp = v;
  else if (key == "KP")     cfg.kp = v;
  else if (key == "KI")     cfg.ki = v;
  else if (key == "KD")     cfg.kd = v;
  else if (key == "MAXPWM") cfg.maxPwm = (uint16_t)v;
  else if (key == "CPR")    cfg.cpr = (uint16_t)v;
  xSemaphoreGive(cfgMutex);
  if (key == "KP" || key == "KI" || key == "KD") curVariant = 0;   // gain diubah manual: tidak ada variasi aktif
  markDirty();
  msg = "OK " + key + "=" + String(v, 3);
  return true;
}

float getParamValue(uint8_t i) {
  Config c = getCfg();
  switch (i) { case 0: return c.sp; case 1: return c.kp; case 2: return c.ki; default: return c.kd; }
}

// Terapkan variasi n (1..NUM_VARIANTS). Hanya Kp/Ki/Kd yang berubah, setpoint tetap.
// Tidak otomatis disimpan ke flash (ketik SAVE kalau mau disimpan).
bool setVariant(uint8_t n) {
  if (n < 1 || n > NUM_VARIANTS) return false;
  const Variant& v = VARIANTS[n - 1];
  xSemaphoreTake(cfgMutex, portMAX_DELAY);
  cfg.kp = v.kp; cfg.ki = v.ki; cfg.kd = v.kd;
  xSemaphoreGive(cfgMutex);
  curVariant = n;
  varLabelUntil = millis() + 800;
  return true;
}

void cycleVariant(int dir) {
  int n;
  if (curVariant == 0) n = (dir > 0) ? 1 : NUM_VARIANTS;
  else n = ((curVariant - 1 + dir + NUM_VARIANTS) % NUM_VARIANTS) + 1;
  setVariant((uint8_t)n);
}

// Membalik pin IN1/IN2. Hanya dipanggil dari taskPID saat output PWM sedang 0.
void setDirPins(bool rev) {
  digitalWrite(PIN_IN1, rev ? LOW : HIGH);
  digitalWrite(PIN_IN2, rev ? HIGH : LOW);
  dirRev = rev;
}

void toggleDirection() { dirReq = !dirReq; }

void setStatus(float rpm, float sp, int pwm) {
  portENTER_CRITICAL(&statMux);
  status.rpm = rpm; status.sp = sp; status.pwm = pwm;
  portEXIT_CRITICAL(&statMux);
}

Status getStatus() {
  Status s;
  portENTER_CRITICAL(&statMux);
  s = status;
  portEXIT_CRITICAL(&statMux);
  return s;
}

void pwmInit() {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_ENA, PWM_FREQ, PWM_BITS);
#else
  ledcSetup(0, PWM_FREQ, PWM_BITS);
  ledcAttachPin(PIN_ENA, 0);
#endif
}

void pwmWrite(uint32_t duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_ENA, duty);
#else
  ledcWrite(0, duty);
#endif
}

// ===================== ISR =====================
// Tabel dekoder quadrature x4: indeks = (state_lama << 2) | state_baru
static const int8_t DRAM_ATTR QDEC[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void IRAM_ATTR encISR() {
  uint32_t in = REG_READ(GPIO_IN_REG);
  uint8_t s = (((in >> PIN_ENC_A) & 1) << 1) | ((in >> PIN_ENC_B) & 1);
  portENTER_CRITICAL_ISR(&encMux);
  int8_t d = QDEC[(encPrev << 2) | s];
  encPrev = s;
  encDelta += d;
  encTotal += d;
  portEXIT_CRITICAL_ISR(&encMux);
}

// ISR tombol hanya membangunkan task tombol. Keadaan tombol dibaca ulang oleh task,
// jadi interrupt palsu (GPIO36/39 saat WiFi aktif) tidak menyebabkan masalah.
void IRAM_ATTR btnISR() {
  if (hBtn == NULL) return;
  BaseType_t woken = pdFALSE;
  vTaskNotifyGiveFromISR(hBtn, &woken);
  if (woken) portYIELD_FROM_ISR();
}

// ===================== Task PID =====================
void taskPID(void*) {
  TickType_t lastWake = xTaskGetTickCount();
  uint32_t lastUs = micros();
  float integ = 0, rpmF = 0, prevRpmF = 0;
  Config c = getCfg();
  const uint32_t periodUs = PID_PERIOD_MS * 1000UL;
  bool dirWait = false;
  uint32_t dirT0 = 0;

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(PID_PERIOD_MS));

    uint32_t now = micros();
    uint32_t per = now - lastUs;
    lastUs = now;
    uint32_t jit = per > periodUs ? per - periodUs : periodUs - per;
    if (jit > maxJitterUs) maxJitterUs = jit;
    lastPeriodUs = per;

    int32_t cnt;
    portENTER_CRITICAL(&encMux);
    cnt = encDelta;
    encDelta = 0;
    portEXIT_CRITICAL(&encMux);

    // Ambil konfigurasi terbaru tanpa menunggu; kalau mutex sedang dipakai, pakai salinan lama
    if (xSemaphoreTake(cfgMutex, 0) == pdTRUE) {
      c = cfg;
      xSemaphoreGive(cfgMutex);
    }

    float dt = per / 1e6f;
    if (dt <= 0) dt = PID_PERIOD_MS / 1000.0f;
    // Nilai absolut: motor hanya berputar satu arah, jadi arah kabel encoder tidak berpengaruh
    float rpm = fabsf((float)cnt) / (float)c.cpr * 60.0f / dt;
    rpmF += RPM_ALPHA * (rpm - rpmF);

    // Ganti arah: PWM dimatikan sampai motor berhenti, baru IN1/IN2 dibalik, lalu PID jalan lagi
    bool changing = (dirReq != dirRev);
    if (changing) {
      if (!dirWait) { dirWait = true; dirT0 = millis(); }
      uint32_t el = millis() - dirT0;
      if (el >= DIR_MIN_STOP_MS && (rpmF < 3.0f || el >= DIR_MAX_STOP_MS)) {
        setDirPins(dirReq);
        dirLabelUntil = millis() + 800;
        dirWait = false;
        changing = false;
      }
    } else {
      dirWait = false;
    }

    float out = 0;
    if (changing) {
      integ = 0;                                         // PWM tetap 0 selama menunggu berhenti
    } else if (openLoopDuty >= 0) {                             // mode uji tanpa PID
      integ = 0;
      int od = openLoopDuty;
      out = (float)(od > PWM_MAX_HW ? PWM_MAX_HW : od);
    } else if (c.sp < 0.5f) {
      integ = 0;
    } else {
      float err = c.sp - rpmF;
      float P = c.kp * err;
      float D = -c.kd * (rpmF - prevRpmF) / dt;      // derivative on measurement
      float iNew = integ + c.ki * err * dt;
      float u = P + iNew + D;
      // Anti-windup: integral tidak ditambah jika output sudah jenuh ke arah yang sama
      bool satHigh = (u > c.maxPwm) && (err > 0);
      bool satLow  = (u < 0) && (err < 0);
      if (!satHigh && !satLow) integ = iNew;
      integ = constrain(integ, -(float)c.maxPwm, (float)c.maxPwm);
      out = constrain(P + integ + D, 0.0f, (float)c.maxPwm);
    }
    prevRpmF = rpmF;

    int duty = (int)(out + 0.5f);
    pwmWrite(duty);
    setStatus(rpmF, c.sp, duty);
  }
}

// ===================== Task tombol =====================
void stepParam(int dir) {
  uint8_t p = uiParam;
  float step = PARAM_STEP[p];
  float v = getParamValue(p) + dir * step;
  v = roundf(v / step) * step;
  if (v < 0) v = 0;
  String msg;
  setParam(PARAM_KEYS[p], v, msg);
  uiLabelUntil = 0;
}

struct BtnState {
  bool raw = false, stable = false, longDone = false;
  uint32_t changedAt = 0, pressedAt = 0, lastRepeat = 0;
};

void taskButton(void*) {
  BtnState b[NUM_BTNS];
  const uint32_t DEBOUNCE_MS = 30;
  for (;;) {
    ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(10));        // bangun karena interrupt atau tiap 10 ms
    uint32_t now = millis();
    for (int i = 0; i < NUM_BTNS; i++) {
      bool raw = (digitalRead(BTN_PINS[i]) == LOW);
      if (raw != b[i].raw) { b[i].raw = raw; b[i].changedAt = now; }
      if (now - b[i].changedAt >= DEBOUNCE_MS && b[i].stable != raw) {
        b[i].stable = raw;
        uiLastAct = now;
        if (raw) {                                       // baru ditekan
          b[i].pressedAt = now; b[i].lastRepeat = now; b[i].longDone = false;
          if (i == 3) toggleDirection();                 // tombol putar arah (jika dipasang)
          else if (i != 0 && uiMode == UI_EDIT) stepParam(i == 1 ? 1 : -1);
          else if (i != 0 && uiMode == UI_RUN) cycleVariant(i == 1 ? 1 : -1);   // mode RUN: pilih variasi demo
        } else if (i == 0 && !b[i].longDone) {           // MODE dilepas sebelum 1,5 s: tekan singkat
          if (uiMode == UI_RUN) { uiMode = UI_EDIT; uiParam = 0; }
          else uiParam = (uiParam + 1) % 4;
          uiLabelUntil = now + 800;
        }
      }
      if (b[i].stable) {                                 // sedang ditahan
        if (i == 0 && !b[i].longDone && now - b[i].pressedAt >= 1500) {
          b[i].longDone = true;
          if (uiMode == UI_EDIT) { uiMode = UI_RUN; xTaskNotifyGive(hCfg); }   // keluar dan simpan
        }
        if ((i == 1 || i == 2) && uiMode == UI_EDIT && now - b[i].pressedAt > 500 && now - b[i].lastRepeat >= 80) {
          stepParam(i == 1 ? 1 : -1);                    // tahan untuk ulang otomatis
          b[i].lastRepeat = now;
        }
      }
    }
    if (uiMode == UI_EDIT && now - uiLastAct > 15000) uiMode = UI_RUN;
  }
}

// ===================== Task display =====================
void encodeInt(int v, uint8_t* buf) {
  if (v < 0) v = 0;
  if (v > 9999) v = 9999;
  for (int i = 0; i < 4; i++) buf[i] = 0;
  int i = 3;
  do { buf[i--] = DIGITS[v % 10]; v /= 10; } while (v > 0 && i >= 0);
}

void encodeFloat(float v, uint8_t* buf) {
  if (v < 0) v = 0;
  if (v < 99.995f) {                                     // 2 desimal: "0.80", "12.50"
    int x = (int)lroundf(v * 100);
    buf[0] = (x >= 1000) ? DIGITS[x / 1000] : 0;
    buf[1] = DIGITS[(x / 100) % 10] | 0x80;
    buf[2] = DIGITS[(x / 10) % 10];
    buf[3] = DIGITS[x % 10];
  } else if (v < 999.95f) {                              // 1 desimal: "150.5"
    int x = (int)lroundf(v * 10);
    buf[0] = (x >= 1000) ? DIGITS[x / 1000] : 0;
    buf[1] = DIGITS[(x / 100) % 10];
    buf[2] = DIGITS[(x / 10) % 10] | 0x80;
    buf[3] = DIGITS[x % 10];
  } else {
    encodeInt((int)lroundf(v), buf);
  }
}

void buildDisplay(uint8_t* buf) {
  if (millis() < varLabelUntil) {                        // sebentar tampilkan "A   n" saat ganti variasi
    buf[0] = 0x77; buf[1] = 0; buf[2] = 0; buf[3] = DIGITS[curVariant % 10];
    return;
  }
  if (millis() < dirLabelUntil) {                        // sebentar tampilkan "d   F" (maju) / "d   r" (mundur)
    buf[0] = 0x5E; buf[1] = 0; buf[2] = 0; buf[3] = dirRev ? 0x50 : 0x71;
    return;
  }
  if (uiMode == UI_EDIT) {
    uint8_t p = uiParam;
    if (millis() < uiLabelUntil) memcpy(buf, LABELS[p], 4);
    else if (p == 0) encodeInt((int)lroundf(getParamValue(0)), buf);
    else encodeFloat(getParamValue(p), buf);
  } else {
    Status s = getStatus();
    encodeInt((int)lroundf(s.rpm), buf);
  }
}

void taskDisplay(void*) {
  uint8_t buf[4] = {0x40, 0x40, 0x40, 0x40};             // "----"
  uint8_t cur = 0;
  uint16_t tick = 0;
  TickType_t lastWake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(DISP_PERIOD_MS));
    if (tick++ % 50 == 0) buildDisplay(buf);              // isi diperbarui tiap 100 ms
    for (int d = 0; d < 4; d++) digitalWrite(DIG_PINS[d], DIG_OFF);
    for (int s = 0; s < 8; s++) digitalWrite(SEG_PINS[s], ((buf[cur] >> s) & 1) ? SEG_ON : SEG_OFF);
    digitalWrite(DIG_PINS[cur], DIG_ON);
    cur = (cur + 1) & 3;
  }
}

// ===================== Perintah (UART dan web) =====================
String handleCommand(String in) {
  in.trim();
  if (in.length() == 0) return "";
  int sp = in.indexOf(' ');
  String cmd = (sp < 0) ? in : in.substring(0, sp);
  String rest = (sp < 0) ? "" : in.substring(sp + 1);
  cmd.toUpperCase();
  rest.trim();

  if (cmd == "HELP") {
    return "Perintah: GET | SET SP|KP|KI|KD|MAXPWM|CPR <nilai> | SAVE | DEFAULT | "
           "SSID <nama> | PASS <password> | WIFICLEAR | RESTART | ENC | ENCZERO | STATS | BTNMON | OPEN <0..1023>|OFF | VAR [1..4] | DIR [FWD|REV]";
  }
  if (cmd == "GET") {
    Config c = getCfg();
    Status s = getStatus();
    char b[220];
    snprintf(b, sizeof b, "SP=%.1f KP=%.3f KI=%.3f KD=%.3f MAXPWM=%u CPR=%u SSID=%s RPM=%.1f PWM=%d",
             c.sp, c.kp, c.ki, c.kd, c.maxPwm, c.cpr, c.ssid[0] ? c.ssid : "(kosong)", s.rpm, s.pwm);
    return String(b);
  }
  if (cmd == "SET") {
    int sp2 = rest.indexOf(' ');
    if (sp2 < 0) return "ERR format: SET <PARAM> <nilai>";
    String key = rest.substring(0, sp2);
    String val = rest.substring(sp2 + 1);
    val.trim();
    if (val.length() == 0) return "ERR nilai kosong";
    String msg;
    setParam(key, val.toFloat(), msg);
    return msg;
  }
  if (cmd == "SAVE") { saveConfigNow(); return "OK disimpan"; }
  if (cmd == "DEFAULT") {
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    loadDefaults(cfg, true);
    xSemaphoreGive(cfgMutex);
    curVariant = 0;
    markDirty();
    return "OK nilai default dipakai (WiFi tidak diubah)";
  }
  if (cmd == "SSID") {
    if (rest.length() == 0 || rest.length() > 32) return "ERR SSID 1..32 karakter";
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    strncpy(cfg.ssid, rest.c_str(), 32); cfg.ssid[32] = 0;
    xSemaphoreGive(cfgMutex);
    markDirty();
    return "OK SSID diubah. Ketik SAVE lalu RESTART.";
  }
  if (cmd == "PASS") {
    if (rest.length() > 64 || (rest.length() > 0 && rest.length() < 8))
      return "ERR password 8..64 karakter (atau kosong untuk jaringan terbuka)";
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    strncpy(cfg.pass, rest.c_str(), 64); cfg.pass[64] = 0;
    xSemaphoreGive(cfgMutex);
    markDirty();
    return "OK password diubah. Ketik SAVE lalu RESTART.";
  }
  if (cmd == "WIFICLEAR") {
    xSemaphoreTake(cfgMutex, portMAX_DELAY);
    cfg.ssid[0] = 0; cfg.pass[0] = 0;
    xSemaphoreGive(cfgMutex);
    saveConfigNow();
    restartAt = millis() + 500;
    return "OK WiFi dihapus, restart ke mode AP...";
  }
  if (cmd == "OPEN") {
    if (rest.length() == 0 || rest.equalsIgnoreCase("OFF")) { openLoopDuty = -1; return "OK mode PID aktif kembali"; }
    int d = rest.toInt();
    if (d < 0 || d > PWM_MAX_HW) return "ERR OPEN 0..1023, atau OPEN OFF";
    openLoopDuty = d;
    return "OK PWM tetap " + String(d) + " (tanpa PID). Ketik OPEN OFF untuk kembali ke PID.";
  }
  if (cmd == "DIR") {
    String a = rest;
    a.toUpperCase();
    if (a.length() == 0 || a == "TOGGLE") dirReq = !dirReq;
    else if (a == "FWD" || a == "F" || a == "MAJU") dirReq = false;
    else if (a == "REV" || a == "R" || a == "MUNDUR") dirReq = true;
    else return "ERR DIR FWD | REV (atau DIR saja untuk membalik)";
    if (dirReq == dirRev) return String("OK arah tetap ") + (dirRev ? "MUNDUR" : "MAJU");
    return String("OK arah diminta: ") + (dirReq ? "MUNDUR" : "MAJU") + " (motor berhenti sebentar dulu)";
  }
  if (cmd == "VAR") {
    if (rest.length() == 0) {                            // VAR saja: tampilkan daftar variasi
      String s = "Variasi: ";
      for (int i = 0; i < NUM_VARIANTS; i++) {
        char vb[90];
        snprintf(vb, sizeof vb, "%d=%s(KP=%.2f KI=%.2f KD=%.2f) ", i + 1, VARIANTS[i].name,
                 VARIANTS[i].kp, VARIANTS[i].ki, VARIANTS[i].kd);
        s += vb;
      }
      s += "| aktif=" + String((int)curVariant);
      return s;
    }
    int n = rest.toInt();
    if (!setVariant((uint8_t)n)) return "ERR VAR 1.." + String(NUM_VARIANTS);
    char vb[120];
    snprintf(vb, sizeof vb, "OK VAR %d (%s): KP=%.3f KI=%.3f KD=%.3f", n, VARIANTS[n - 1].name,
             VARIANTS[n - 1].kp, VARIANTS[n - 1].ki, VARIANTS[n - 1].kd);
    return String(vb);
  }
  if (cmd == "BTNMON") {
    btnMon = !btnMon;
    return btnMon ? "Monitor tombol ON (1 = terbaca ditekan). Ketik BTNMON lagi untuk berhenti."
                  : "Monitor tombol OFF";
  }
  if (cmd == "RESTART") { restartAt = millis() + 500; return "OK restart..."; }
  if (cmd == "ENC") {
    int32_t t;
    portENTER_CRITICAL(&encMux); t = encTotal; portEXIT_CRITICAL(&encMux);
    return "ENC total=" + String(t);
  }
  if (cmd == "ENCZERO") {
    portENTER_CRITICAL(&encMux); encTotal = 0; portEXIT_CRITICAL(&encMux);
    return "OK ENC=0";
  }
  if (cmd == "STATS") {
    char b[400];
    snprintf(b, sizeof b,
             "Periode PID terakhir=%lu us, jitter maks=%lu us | Sisa stack (byte): PID=%u BTN=%u DISP=%u UART=%u WEB=%u CFG=%u | "
             "Heap bebas=%u | Uptime=%lu s | WiFi=%s IP=%s",
             (unsigned long)lastPeriodUs, (unsigned long)maxJitterUs,
             uxTaskGetStackHighWaterMark(hPID), uxTaskGetStackHighWaterMark(hBtn),
             uxTaskGetStackHighWaterMark(hDisp), uxTaskGetStackHighWaterMark(hUART),
             uxTaskGetStackHighWaterMark(hWeb), uxTaskGetStackHighWaterMark(hCfg),
             (unsigned)ESP.getFreeHeap(), (unsigned long)(millis() / 1000),
             apMode ? "AP" : "STA",
             apMode ? WiFi.softAPIP().toString().c_str() : WiFi.localIP().toString().c_str());
    maxJitterUs = 0;
    return String(b);
  }
  return "ERR perintah tidak dikenal, ketik HELP";
}

void taskUART(void*) {
  String line;
  uint32_t lastMon = 0;
  for (;;) {
    if (btnMon && millis() - lastMon >= 300) {
      lastMon = millis();
#if USE_DIR_BUTTON
      Serial.printf("DIR(D36)=%d  ", digitalRead(PIN_BTN_DIR) == LOW);
#endif
      Serial.printf("MODE(D34)=%d  UP(D35)=%d  DOWN(D39)=%d\n",
                    digitalRead(PIN_BTN_MODE) == LOW, digitalRead(PIN_BTN_UP) == LOW, digitalRead(PIN_BTN_DOWN) == LOW);
    }
    while (Serial.available()) {
      char ch = (char)Serial.read();
      if (ch == '\n' || ch == '\r') {
        if (line.length()) { Serial.println(handleCommand(line)); line = ""; }
      } else if (line.length() < 120) {
        line += ch;
      }
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// ===================== Task konfigurasi (penyimpanan flash) =====================
void taskConfig(void*) {
  for (;;) {
    bool force = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(200)) > 0;
    if (cfgDirty && (force || millis() - cfgChangedAt > SAVE_DELAY_MS)) saveConfigNow();
    if (restartAt && (int32_t)(millis() - restartAt) >= 0) {
      if (cfgDirty) saveConfigNow();
      ESP.restart();
    }
  }
}

// ===================== Web =====================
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

void handleWifiPost() {
  String s = server.arg("ssid");
  String p = server.arg("pass");
  s.trim();
  if (s.length() == 0 || s.length() > 32 || p.length() > 64 || (p.length() > 0 && p.length() < 8)) {
    server.send(400, "text/html", "<p>SSID 1..32 karakter, password kosong atau 8..64 karakter.</p><a href='/wifi'>Kembali</a>");
    return;
  }
  xSemaphoreTake(cfgMutex, portMAX_DELAY);
  strncpy(cfg.ssid, s.c_str(), 32); cfg.ssid[32] = 0;
  strncpy(cfg.pass, p.c_str(), 64); cfg.pass[64] = 0;
  xSemaphoreGive(cfgMutex);
  saveConfigNow();
  server.send(200, "text/html", "<p>Tersimpan. ESP32 restart dan mencoba terhubung ke jaringan tersebut.</p>");
  restartAt = millis() + 1500;
}

void wsEvent(uint8_t num, WStype_t type, uint8_t* payload, size_t len) {
  if (type == WStype_TEXT) {
    String c;
    c.reserve(len);
    for (size_t i = 0; i < len; i++) c += (char)payload[i];
    String r = handleCommand(c);
    if (r.length()) ws.sendTXT(num, r);
  }
}

void taskWeb(void*) {
  Config c = getCfg();
  bool connected = false;
  if (c.ssid[0]) {
    Serial.printf("Menghubungkan ke WiFi \"%s\"...\n", c.ssid);
    WiFi.mode(WIFI_STA);
    WiFi.begin(c.ssid, c.pass);
    uint32_t t0 = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - t0 < WIFI_TIMEOUT_MS) vTaskDelay(pdMS_TO_TICKS(250));
    connected = (WiFi.status() == WL_CONNECTED);
  }
  if (connected) {
    apMode = false;
    WiFi.setAutoReconnect(true);
    MDNS.begin("motorpid");
    Serial.printf("WiFi terhubung. Buka http://%s atau http://motorpid.local\n", WiFi.localIP().toString().c_str());
  } else {
    WiFi.disconnect(true);
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS);
    apMode = true;
    Serial.printf("Mode Access Point. SSID: %s, password: %s, buka http://%s\n",
                  AP_SSID, AP_PASS, WiFi.softAPIP().toString().c_str());
  }

  server.on("/", HTTP_GET, []() { server.send(200, "text/html", INDEX_HTML); });
  server.on("/wifi", HTTP_GET, []() { server.send(200, "text/html", WIFI_HTML); });
  server.on("/wifi", HTTP_POST, handleWifiPost);
  server.onNotFound([]() { server.sendHeader("Location", "/"); server.send(302, "text/plain", ""); });
  server.begin();
  ws.begin();
  ws.onEvent(wsEvent);

  uint32_t lastPush = 0;
  for (;;) {
    server.handleClient();
    ws.loop();
    if (millis() - lastPush >= 200) {
      lastPush = millis();
      Status s = getStatus();
      Config k = getCfg();
      char b[280];
      snprintf(b, sizeof b,
               "{\"t\":%lu,\"sp\":%.1f,\"rpm\":%.2f,\"pwm\":%d,\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f,"
               "\"per\":%lu,\"jit\":%lu,\"net\":\"%s\",\"v\":%u,\"d\":%u,\"q\":%u}",
               (unsigned long)millis(), s.sp, s.rpm, s.pwm, k.kp, k.ki, k.kd,
               (unsigned long)lastPeriodUs, (unsigned long)maxJitterUs, apMode ? "AP" : "STA",
               (unsigned)curVariant, (unsigned)dirRev, (unsigned)dirReq);
      ws.broadcastTXT(b);
    }
    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// ===================== Setup =====================
void setup() {
  // Matikan display dan motor sedini mungkin
  for (int i = 0; i < 8; i++) { pinMode(SEG_PINS[i], OUTPUT); digitalWrite(SEG_PINS[i], SEG_OFF); }
  for (int i = 0; i < 4; i++) { pinMode(DIG_PINS[i], OUTPUT); digitalWrite(DIG_PINS[i], DIG_OFF); }
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  digitalWrite(PIN_IN1, HIGH);   // arah maju; tukar jika motor berputar terbalik
  digitalWrite(PIN_IN2, LOW);
  pwmInit();
  pwmWrite(0);

  Serial.begin(115200);
  delay(200);
  Serial.println("\n=== Motor PID ESP32 + FreeRTOS ===");

  cfgMutex = xSemaphoreCreateMutex();

  // Tombol: GPIO34/35 tidak punya pull-up internal (wajib pull-up 10k eksternal),
  // GPIO di bawah 34 memakai pull-up internal
  for (int i = 0; i < NUM_BTNS; i++) {
    pinMode(BTN_PINS[i], BTN_PINS[i] < 34 ? INPUT_PULLUP : INPUT);
    attachInterrupt(BTN_PINS[i], btnISR, CHANGE);
  }

  // Encoder
  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrev = (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B);
  attachInterrupt(PIN_ENC_A, encISR, CHANGE);
  attachInterrupt(PIN_ENC_B, encISR, CHANGE);

  loadConfig();

  // Tahan MODE saat menyalakan/reset untuk menghapus WiFi dan masuk mode AP
  if (digitalRead(PIN_BTN_MODE) == LOW) {
    cfg.ssid[0] = 0; cfg.pass[0] = 0;
    saveConfigNow();
    Serial.println("Tombol MODE ditahan saat boot: kredensial WiFi dihapus.");
  }

  xTaskCreatePinnedToCore(taskPID,     "PID",  4096, NULL, 5, &hPID,  1);
  xTaskCreatePinnedToCore(taskButton,  "BTN",  3072, NULL, 4, &hBtn,  1);
  xTaskCreatePinnedToCore(taskDisplay, "DISP", 3072, NULL, 3, &hDisp, 1);
  xTaskCreatePinnedToCore(taskUART,    "UART", 4096, NULL, 2, &hUART, 1);
  xTaskCreatePinnedToCore(taskConfig,  "CFG",  4096, NULL, 1, &hCfg,  1);
  xTaskCreatePinnedToCore(taskWeb,     "WEB",  8192, NULL, 1, &hWeb,  0);

  Serial.println("Ketik HELP untuk daftar perintah.");
}

void loop() {
  vTaskDelete(NULL);   // semua pekerjaan dilakukan di task FreeRTOS
}
