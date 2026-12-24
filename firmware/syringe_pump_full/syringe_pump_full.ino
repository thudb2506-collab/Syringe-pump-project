// =====================================================================
//  SYRINGE PUMP PRO – AUTO-ENGAGE 5mL/10mL/20mL + END-POS + JOG 5mm
//  - TMC2209 standalone STEP/DIR 1/16 microstepping (MS1=HIGH, MS2=HIGH)
//  - Tested smooth-running parameters: START=150 sps | ACCEL=1000 sps2 | JOG=2.5 mm/s
//  - T8x8 lead screw (LEAD_MM = 8.0 mm/rev)
//  - Syringes re-measured with a Mitutoyo caliper:
//      +  5 mL: ID = 11.81 mm (0-5mL=45.64mm, caliper 11.79mm)
//               Syringe start = 33.65 mm (OFF5)  | Full push = 79.03 mm (END5)
//      + 10 mL: ID = 16.04 mm (0-10mL=50.73mm, calibrated)
//               Syringe start = 17.02 mm (OFF10) | Full push = 77.32 mm (END10)
//      + 20 mL: ID = 20.10 mm (0-20mL=63.00mm)
//               Syringe start =  5.49 mm (OFF20) | Skip Full Push function
//  - Single physical button (Active LOW, INPUT_PULLUP): GPIO 10
//  - Core 0: OLED SH1106 (0x3C) + AS5600 (0x36, 50 Hz) on I2C (SDA=2, SCL=1)
//  - Core 1: Stepper DDS 40 kHz + GPIO 10 button + Pastel Web UI (192.168.4.1)
// =====================================================================
#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <U8g2lib.h>
#include <WiFi.h>
#include <WebServer.h>
#include "driver/gpio.h"

#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "Requires esp32 core >= 3.0.0 (Boards Manager > esp32 by Espressif Systems)"
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
#error "Enable Tools > USB CDC On Boot = Enabled"
#endif


//  1. CALIBRATED HARDWARE & MECHANICAL CONFIGURATION

#define OLED_IS_SH1106 1          // 1 = 1.3" SH1106 OLED Display

constexpr char     WIFI_SSID[]      = "SYRINGE PUMP PRO";
constexpr char     WIFI_PASS[]      = "123456789";

constexpr float    MOTOR_FULL_STEPS = 200.0f;   // NEMA17 1.8 deg = 200 steps/rev
constexpr float    LEAD_MM          = 8.0f;     // T8x8 lead screw = 8.0 mm/rev
constexpr uint8_t  DIR_LEVEL_INFUSE = HIGH;
constexpr int      MICROSTEPS       = 16;       // 1/16 microstepping (MS1=HIGH, MS2=HIGH)

// Smooth-running parameters to prevent stalling when reversing
constexpr float    START_SPS   = 150.0f;
constexpr float    ACCEL_SPS2  = 1000.0f;
constexpr float    MAX_SPS     = 6000.0f;
constexpr float    JOG_MM_S    = 2.5f;
constexpr uint32_t TICK_HZ     = 40000;

// I2C GPIO Pins (OLED + AS5600) 
constexpr int     PIN_SDA      = 2;
constexpr int     PIN_SCL      = 1;
constexpr uint8_t AS5600_ADDR  = 0x36;

//  TMC2209 GPIO Pins (Standalone STEP/DIR) 
constexpr int     PIN_STEP     = 18;
constexpr int     PIN_DIR      = 17;
constexpr int     PIN_MS1      = 42;
constexpr int     PIN_MS2      = 41;

//  Single physical button (Active LOW, connected to GND) 
constexpr int     PIN_BTN_MAIN = 10;

// 3-phase Auto-Homing parameters using AS5600
constexpr float    HOME_MM_S       = 2.5f;    // Smooth homing speed (2.5 mm/s)
constexpr float    HOME_MAX_MM     = 120.0f;  // Maximum safe homing travel (mm)
constexpr float    HOME_BACKOFF_MM = 2.0f;    // Back-off distance after hitting end-stop (mm)
constexpr uint32_t HOME_VERIFY_MS  = 500;     // Time to verify shaft is actually rotating
constexpr float    HOME_VERIFY_DEG = 10.0f;   // Minimum angle rotation required during Verify phase
constexpr uint32_t HOME_STALL_MS   = 180;     // Shaft stationary duration to confirm end-stop hit
constexpr float    HOME_STALL_DEG  = 1.5f;    // Angle change threshold to consider shaft stopped


//  2. STEP PULSE GENERATOR (40 kHz DDS) + ACCEL/DECEL — RUNNING ON CORE 1

static uint8_t g_dirInfuse = DIR_LEVEL_INFUSE;

namespace Stp {
  hw_timer_t* timer = nullptr;
  portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

  volatile uint32_t acc = 0, inc = 0, remainingSteps = 0;
  volatile bool     running = false, pulseHigh = false;
  volatile int32_t  pos = 0;
  volatile int8_t   dirSign = 1;
  volatile float    speedSps = 0, cruiseSps = 0;

  uint32_t rateToInc(float sps) {
    if (sps <= 0.0f) return 0;
    if (sps > MAX_SPS) sps = MAX_SPS;
    double v = (double)sps * 4294967296.0 / (double)TICK_HZ;
    uint32_t i = (uint32_t)(v + 0.5);
    return i ? i : 1;
  }

  void IRAM_ATTR onTick() {
    if (pulseHigh) { digitalWrite(PIN_STEP, LOW); pulseHigh = false; }
    if (!running) return;
    if (remainingSteps == 0) { running = false; return; }
    uint32_t prev = acc;
    uint32_t now = prev + inc;
    acc = now;
    if (now < prev) {
      digitalWrite(PIN_STEP, HIGH);
      pulseHigh = true;
      pos = pos + dirSign;
      uint32_t r = remainingSteps - 1;
      remainingSteps = r;
      if (r == 0) running = false;
    }
  }

  void motionTask(void*) {
    uint32_t last = micros();
    for (;;) {
      vTaskDelay(1);
      uint32_t t = micros();
      float dt = (float)(t - last) * 1e-6f;
      last = t;
      if (dt > 0.02f) dt = 0.02f;
      if (!running) continue;

      float v, cSps;
      uint32_t rem;
      portENTER_CRITICAL(&mux);
      v = speedSps; cSps = cruiseSps; rem = remainingSteps;
      portEXIT_CRITICAL(&mux);

      float vAllow = sqrtf(START_SPS * START_SPS + 2.0f * ACCEL_SPS2 * (float)rem);
      float vt = cSps < vAllow ? cSps : vAllow;
      float dv = ACCEL_SPS2 * dt;
      if (v < vt) { v += dv; if (v > vt) v = vt; }
      else        { v -= dv; if (v < vt) v = vt; }
      uint32_t newInc = rateToInc(v);

      portENTER_CRITICAL(&mux);
      if (running) { speedSps = v; inc = newInc; }
      portEXIT_CRITICAL(&mux);
    }
  }

  void begin() {
    pinMode(PIN_STEP, OUTPUT); digitalWrite(PIN_STEP, LOW);
    pinMode(PIN_DIR, OUTPUT);
    timer = timerBegin(1000000);
    timerAttachInterrupt(timer, &onTick);
    timerAlarm(timer, 1000000 / TICK_HZ, true, 0);
    xTaskCreatePinnedToCore(motionTask, "motion_c1", 4096, nullptr, 5, nullptr, 1);
  }

  bool busy()                 { return running; }
  int32_t position()          { return pos; }
  void setPosition(int32_t p) { pos = p; }
  float speed()               { return running ? speedSps : 0.0f; }

  void hardStop() {
    portENTER_CRITICAL(&mux);
    running = false; speedSps = 0; remainingSteps = 0; inc = 0;
    portEXIT_CRITICAL(&mux);
    for (int i = 0; i < 200 && pulseHigh; i++) delayMicroseconds(1);
  }

  bool move(int8_t d, uint32_t steps, float cruise) {
    if (steps == 0 || cruise <= 0.0f) return false;
    hardStop();
    digitalWrite(PIN_DIR, d < 0 ? g_dirInfuse : (g_dirInfuse ? LOW : HIGH));
    delayMicroseconds(20);
    if (cruise > MAX_SPS) cruise = MAX_SPS;
    float v0 = cruise < START_SPS ? cruise : START_SPS;
    uint32_t i0 = rateToInc(v0);
    portENTER_CRITICAL(&mux);
    dirSign = d; remainingSteps = steps; cruiseSps = cruise; speedSps = v0;
    inc = i0; acc = 0u - i0; running = true;
    portEXIT_CRITICAL(&mux);
    return true;
  }

  void softStop() {
    if (!running) return;
    float v = speedSps;
    if (v <= START_SPS) { hardStop(); return; }
    uint32_t stopSteps = (uint32_t)((v * v - START_SPS * START_SPS) / (2.0f * ACCEL_SPS2)) + 1;
    portENTER_CRITICAL(&mux);
    if (remainingSteps > stopSteps) remainingSteps = stopSteps;
    portEXIT_CRITICAL(&mux);
  }
}

//  3. CALIBRATED SYRINGES (5 mL = 11.81 | 10 mL = 16.04 | 20 mL = 20.10)

struct SyringeDef { const char* name; float idMm; float capMl; };
static const SyringeDef SYR[] = {
  {"1 mL",   4.78f,  1.0f},
  {"3 mL",   8.66f,  3.0f},
  {"5 mL",  11.81f,  5.0f},   // Index 2: 0-5mL length 45.64 mm (caliper 11.79 mm)
  {"10 mL", 16.04f, 10.0f},   // Index 3: 0-10mL length 50.73 mm (calibrated)
  {"20 mL", 20.10f, 20.0f},   // Index 4: 0-20mL length 63.00 mm
  {"30 mL", 21.59f, 30.0f},
  {"60 mL", 26.70f, 60.0f},
  {"Custom", 0.0f,   0.0f}
};
static constexpr int N_SYR      = sizeof(SYR) / sizeof(SYR[0]);
static constexpr int SYR_IDX_5  = 2;
static constexpr int SYR_IDX_10 = 3;
static constexpr int SYR_IDX_20 = 4;

static const float RATE_PRESETS[] = {
  0.5f, 1.0f, 2.0f, 5.0f, 10.0f, 20.0f, 50.0f, 60.0f, 100.0f, 120.0f, 200.0f, 300.0f, 600.0f
};
static constexpr int N_RATE_PRE = sizeof(RATE_PRESETS) / sizeof(RATE_PRESETS[0]);

static const float VOL_PRESETS[] = {0.0f, 0.5f, 1.0f, 2.0f, 3.0f, 5.0f, 10.0f, 20.0f};
static constexpr int N_VOL_PRE = sizeof(VOL_PRESETS) / sizeof(VOL_PRESETS[0]);

static const uint8_t SLIP_PRESETS[] = {10, 15, 20, 30, 45, 60};
static constexpr int N_SLIP_PRE = sizeof(SLIP_PRESETS) / sizeof(SLIP_PRESETS[0]);

struct Settings {
  uint32_t magic;
  uint8_t  mode;
  uint8_t  syringe;
  uint8_t  dirRev;
  uint8_t  encGuard;
  uint8_t  slipThrsDeg;
  float    customId, customCap;
  float    rateInf, rateWd;
  float    volume;
  float    cal;
  float    off5Mm;       // Distance from origin -> 5 mL syringe plunger end (mm)
  float    off10Mm;      // Distance from origin -> 10 mL syringe plunger end (mm)
  float    off20Mm;      // Distance from origin -> 20 mL syringe plunger end (mm)
  float    end5Mm;       // Full-push end position of 5 mL syringe from origin (mm)
  float    end10Mm;      // Full-push end position of 10 mL syringe from origin (mm)
};
static constexpr uint32_t MAGIC = 0x50554D56; // Increment MAGIC so ESP32 auto-updates new Mitutoyo measurements
static Settings cfg = {
  MAGIC, 0, SYR_IDX_5, 0, 0, 20,
  11.81f, 5.0f, 60.0f, 60.0f, 2.0f, 1.0f,
  33.65f, 17.02f, 5.49f,
  79.03f, 77.32f
};

static double stepsPerRev()        { return (double)MOTOR_FULL_STEPS * MICROSTEPS; }
static double stepsPerMm()         { return stepsPerRev() / LEAD_MM; }
static double syrId()              { return cfg.syringe == N_SYR - 1 ? cfg.customId : SYR[cfg.syringe].idMm; }
static double syrCapMl()           { return cfg.syringe == N_SYR - 1 ? cfg.customCap : SYR[cfg.syringe].capMl; }
static double uLPerStep()          { double d = syrId(); return (PI * d * d / 4.0) / stepsPerMm() * cfg.cal; }
static double mlToSteps(double ml) { return ml * 1000.0 / uLPerStep(); }
static double stepsToMl(double st) { return st * uLPerStep() / 1000.0; }
static double mlhToSps(double mlh) { return mlh * 1000.0 / 3600.0 / uLPerStep(); }
static double spsToMlh(double sps) { return sps * uLPerStep() * 3.6; }
static float  maxRateMlh()         { return floorf((float)spsToMlh(MAX_SPS) * 100.0f) / 100.0f; }

//  4. SYSTEM STATE, AUTO-ENGAGE & AS5600 SENSOR

enum { ST_IDLE, ST_RUN, ST_PAUSED, ST_JOG, ST_DONE };
static volatile int      state = ST_IDLE;
static volatile bool     powerOn = true;
static volatile bool     zeroSet = false, runIsInfuse = true;
static volatile bool     stopRequested = false, pauseRequested = false, runClipped = false;
static volatile bool     manualJog = false;

enum HomePhase { HOME_IDLE = 0, HOME_VERIFY, HOME_SEEK, HOME_BACKOFF };
static volatile HomePhase homePhase     = HOME_IDLE;
static uint32_t           homeStartMs   = 0;
static uint32_t           homeRefMs     = 0;
static float              homeStartDeg  = 0.0f;
static float              homeRefDeg    = 0.0f;
static bool               homeInfuseDir = false; // Default homing direction toward motor housing

// Syringe loading origin (Back Origin = 0) & selected push position marker
static volatile int32_t  originPos       = 0;
static volatile int32_t  sessionStartPos = 0;
static volatile int32_t  legStartPos     = 0;
static volatile uint32_t accumSteps      = 0;
static volatile uint32_t accumMs         = 0;
static volatile uint32_t legStartMs      = 0;
static volatile uint32_t runTarget       = 0;
static char              jogLabel[24]    = "JOG / RETURN...";

static volatile bool     alertActive     = false;
static char              alertText[40]   = "";
static char              endMsg[28]      = "";
static double            lastMl = 0, lastSec = 0, lastAvg = 0;
static char              toastMsg[28]    = "";
static volatile uint32_t toastUntil = 0;
static uint32_t          lastChangeMs = 0, tPrint = 0, doneAt = 0;
static bool              dirty = false;
static volatile int      cursorIdx = 0;

constexpr uint32_t SPLASH_DURATION_MS = 2800;
static volatile uint32_t splashStartMs = 0;
static volatile uint32_t splashUntil   = 0;

//  AS5600 magnetic angle sensor data (read on Core 0) 
static portMUX_TYPE      encMux                 = portMUX_INITIALIZER_UNLOCKED;
static volatile bool     as5600Present          = false;
static volatile bool     as5600MagnetOK         = false;
static volatile uint8_t  as5600StatusReg        = 0;
static volatile uint16_t as5600RawAngle         = 0;
static volatile float    as5600AngleDeg         = 0.0f;
static volatile float    as5600TotalDeg         = 0.0f;
static volatile int32_t  as5600Turns            = 0;
static volatile float    as5600SlipDeg          = 0.0f;
static volatile int32_t  encLegStartSteps       = 0;
static volatile float    encLegStartDeg         = 0.0f;
static volatile bool     as5600OcclusionTripped = false;
static volatile bool     as5600ResetZeroReq     = false;

static Preferences prefs;
static WebServer server(80);

#if OLED_IS_SH1106
static U8G2_SH1106_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
#else
static U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
#endif

static float& curRate()         { return cfg.mode ? cfg.rateWd : cfg.rateInf; }
static void   applyDir()        { g_dirInfuse = cfg.dirRev ? (DIR_LEVEL_INFUSE ? LOW : HIGH) : DIR_LEVEL_INFUSE; }
static void   markDirty()       { dirty = true; lastChangeMs = millis(); }
static double posFromOriginMm() { return (double)(originPos - Stp::position()) / stepsPerMm(); }

static float getAs5600TotalDeg() {
  float v;
  portENTER_CRITICAL(&encMux);
  v = as5600TotalDeg;
  portEXIT_CRITICAL(&encMux);
  return v;
}

static void resetEncLegReference() {
  portENTER_CRITICAL(&encMux);
  encLegStartSteps       = Stp::position();
  encLegStartDeg         = as5600TotalDeg;
  as5600SlipDeg          = 0.0f;
  as5600OcclusionTripped = false;
  portEXIT_CRITICAL(&encMux);
}

static const char* getAs5600StatusText() {
  if (!as5600Present) return "NO SENSOR";
  uint8_t s = as5600StatusReg;
  if (!(s & 0x20)) return "NO MAGNET";
  if (s & 0x10)    return "MAG WEAK";
  if (s & 0x08)    return "MAG STRONG";
  return "OK";
}

static void triggerAlert(const char* msg) {
  strlcpy(alertText, msg, sizeof alertText);
  alertActive = true;
  Serial.printf("!!! ALERT: %s !!!\n", msg);
}

static void clearAlert() {
  alertActive = false;
  alertText[0] = '\0';
}

static void toast(const char* m) {
  strlcpy(toastMsg, m, sizeof toastMsg);
  toastUntil = millis() + 2200;
  Serial.printf("# %s\n", m);
}

static void loadSettings() {
  Settings t;
  if (prefs.getBytes("cfg", &t, sizeof t) == sizeof t && t.magic == MAGIC) {
    cfg = t;
  } else {
    prefs.putBytes("cfg", &cfg, sizeof cfg);
  }
  if (cfg.syringe >= N_SYR) cfg.syringe = SYR_IDX_5;
  if (!(cfg.cal > 0.5f && cfg.cal < 2.0f)) cfg.cal = 1.0f;
  if (cfg.slipThrsDeg < 10 || cfg.slipThrsDeg > 60) cfg.slipThrsDeg = 20;
  if (!(cfg.off5Mm  >= 0.0f  && cfg.off5Mm  <= 80.0f))  cfg.off5Mm  = 33.65f;
  if (!(cfg.off10Mm >= 0.0f  && cfg.off10Mm <= 80.0f))  cfg.off10Mm = 17.02f;
  if (!(cfg.off20Mm >= 0.0f  && cfg.off20Mm <= 80.0f))  cfg.off20Mm = 5.49f;
  if (!(cfg.end5Mm  >= 10.0f && cfg.end5Mm  <= 120.0f)) cfg.end5Mm  = 79.03f;
  if (!(cfg.end10Mm >= 10.0f && cfg.end10Mm <= 120.0f)) cfg.end10Mm = 77.32f;
  applyDir();
}
static void saveSettings() { prefs.putBytes("cfg", &cfg, sizeof cfg); dirty = false; }

static void clampRates() {
  float mx = maxRateMlh();
  if (cfg.rateInf > mx) cfg.rateInf = mx;
  if (cfg.rateWd > mx)  cfg.rateWd = mx;
}

//  5. MOTOR CONTROL, 5/10/20mL AUTO-ENGAGE, FULL PUSH & AS5600 AUTO-HOMING

static uint32_t currentDeliveredSteps() {
  if (state == ST_RUN)    return accumSteps + (uint32_t)labs(Stp::position() - legStartPos);
  if (state == ST_PAUSED) return accumSteps;
  return (uint32_t)llround(mlToSteps(lastMl));
}

static uint32_t currentElapsedSec() {
  if (state == ST_RUN)    return (accumMs + (millis() - legStartMs) + 500) / 1000;
  if (state == ST_PAUSED) return (accumMs + 500) / 1000;
  return (uint32_t)llround(lastSec);
}

static uint32_t roomSteps(bool infuse) {
  if (!zeroSet) return 0xFFFFFFFFu;
  double p = Stp::position();
  double room = infuse ? p : mlToSteps(syrCapMl()) - p;
  if (syrCapMl() <= 0 && !infuse) room = 4.0e9;
  if (room < 0) room = 0;
  if (room > 4.0e9) room = 4.0e9;
  return (uint32_t)room;
}

static void setOriginHere() {
  if (state == ST_RUN || state == ST_JOG) { toast("Stop pump first!"); return; }
  Stp::setPosition(0);
  originPos          = 0;
  sessionStartPos    = 0;
  zeroSet            = false;
  as5600ResetZeroReq = true;
  clearAlert();
  toast("Origin = 0.00 mm!");
  Serial.println("# ORIGIN SET: Current position set as 0.00 mm origin (against motor housing).");
}

// Auto-select 5mL / 10mL / 20mL syringe and move carriage from origin to plunger position
static bool engageSyringe(int syrIdx) {
  if (!powerOn || state == ST_RUN || state == ST_JOG) {
    toast("Stop pump first!");
    return false;
  }
  if (syrIdx != SYR_IDX_5 && syrIdx != SYR_IDX_10 && syrIdx != SYR_IDX_20) return false;

  cfg.syringe = syrIdx;
  cfg.mode    = 0; // Ready for INFUSE (push) mode
  clampRates();
  markDirty();

  float offMm = (syrIdx == SYR_IDX_5) ? cfg.off5Mm
              : ((syrIdx == SYR_IDX_10) ? cfg.off10Mm : cfg.off20Mm);

  int32_t offsetSteps = (int32_t)llround((double)offMm * stepsPerMm());
  int32_t targetPos   = originPos - offsetSteps; // Push toward syringe => decrease pos
  int32_t cur         = Stp::position();
  int32_t diff        = targetPos - cur;

  zeroSet         = false; // Clear Syringe Empty lock to allow immediate START
  sessionStartPos = targetPos;
  clearAlert();

  if (labs(diff) < 2) {
    char msg[28];
    snprintf(msg, sizeof msg, "%s ready (%.2fmm)", SYR[syrIdx].name, offMm);
    toast(msg);
    return true;
  }

  bool moveInfuse = (diff < 0);
  uint32_t steps  = (uint32_t)labs(diff);
  double sps      = constrain(JOG_MM_S * stepsPerMm(), 50.0, (double)MAX_SPS);

  runIsInfuse    = moveInfuse;
  legStartPos    = cur;
  legStartMs     = millis();
  stopRequested  = false;
  pauseRequested = false;
  manualJog      = false;
  runTarget      = 0;
  snprintf(jogLabel, sizeof jogLabel, "LOAD %s -> %.2fmm", SYR[syrIdx].name, offMm);

  resetEncLegReference();
  Stp::move(moveInfuse ? -1 : +1, steps, (float)sps);
  state = ST_JOG;

  char msg[28];
  snprintf(msg, sizeof msg, "Load %s (%.2fmm)...", SYR[syrIdx].name, offMm);
  toast(msg);
  Serial.printf("ENGAGE %s (ID=%.2fmm): moving %s %.2f mm -> target %.2f mm from origin\n",
                SYR[syrIdx].name, syrId(), moveInfuse ? "PUSH" : "BACK",
                (double)steps / stepsPerMm(), offMm);
  return true;
}

// Move carriage to full-push end position for 5 mL / 10 mL syringe (auto-skip 20 mL)
static bool moveToEndPos() {
  if (!powerOn || state == ST_RUN || state == ST_JOG) {
    toast("Stop pump first!");
    return false;
  }
  if (cfg.syringe == SYR_IDX_20) {
    toast("EndPos: Skip 20mL");
    Serial.println("# END POS: Skipped for 20 mL syringe.");
    return false;
  }
  if (cfg.syringe != SYR_IDX_5 && cfg.syringe != SYR_IDX_10) {
    toast("EndPos: 5/10mL only");
    Serial.println("# END POS: Only supports 5 mL and 10 mL syringes.");
    return false;
  }

  float endMm         = (cfg.syringe == SYR_IDX_5) ? cfg.end5Mm : cfg.end10Mm;
  int32_t endSteps    = (int32_t)llround((double)endMm * stepsPerMm());
  int32_t targetPos   = originPos - endSteps; // Push toward needle tip => decrease pos
  int32_t cur         = Stp::position();
  int32_t diff        = targetPos - cur;

  zeroSet = false;
  clearAlert();

  if (labs(diff) < 2) {
    char msg[28];
    snprintf(msg, sizeof msg, "At end %s (%.2fmm)", SYR[cfg.syringe].name, endMm);
    toast(msg);
    return true;
  }

  bool moveInfuse = (diff < 0);
  uint32_t steps  = (uint32_t)labs(diff);
  double sps      = constrain(JOG_MM_S * stepsPerMm(), 50.0, (double)MAX_SPS);

  runIsInfuse    = moveInfuse;
  legStartPos    = cur;
  legStartMs     = millis();
  stopRequested  = false;
  pauseRequested = false;
  manualJog      = false;
  runTarget      = 0;
  snprintf(jogLabel, sizeof jogLabel, "END %s -> %.2fmm", SYR[cfg.syringe].name, endMm);

  resetEncLegReference();
  Stp::move(moveInfuse ? -1 : +1, steps, (float)sps);
  state = ST_JOG;

  char msg[28];
  snprintf(msg, sizeof msg, "End %s -> %.2fmm", SYR[cfg.syringe].name, endMm);
  toast(msg);
  Serial.printf("END POS %s: moving %s %.2f mm -> end pos %.2f mm\n",
                SYR[cfg.syringe].name, moveInfuse ? "PUSH" : "BACK",
                (double)steps / stepsPerMm(), endMm);
  return true;
}

// Retract carriage back to initial origin (0.00 mm against motor housing) to replace syringe
static bool parkToOrigin() {
  if (!powerOn || state == ST_RUN || state == ST_JOG) {
    toast("Stop pump first!");
    return false;
  }
  int32_t cur  = Stp::position();
  int32_t diff = originPos - cur;
  zeroSet      = false;
  clearAlert();

  if (labs(diff) < 2) {
    toast("Already at origin!");
    return false;
  }

  bool moveInfuse = (diff < 0);
  uint32_t steps  = (uint32_t)labs(diff);
  double sps      = constrain(JOG_MM_S * stepsPerMm(), 50.0, (double)MAX_SPS);

  runIsInfuse    = moveInfuse;
  legStartPos    = cur;
  legStartMs     = millis();
  stopRequested  = false;
  pauseRequested = false;
  manualJog      = false;
  runTarget      = 0;
  strlcpy(jogLabel, "PARK -> ORIGIN 0mm", sizeof jogLabel);

  resetEncLegReference();
  Stp::move(moveInfuse ? -1 : +1, steps, (float)sps);
  state = ST_JOG;
  toast("Parking to 0mm...");
  Serial.printf("PARK ORIGIN: moving %.2f mm to 0.00 mm origin\n", (double)steps / stepsPerMm());
  return true;
}

static bool returnToStart() {
  if (!powerOn || state == ST_RUN || state == ST_JOG) { toast("Stop pump first!"); return false; }
  int32_t cur = Stp::position(), diff = sessionStartPos - cur;
  if (labs(diff) < 2) { toast("Already at Start!"); return false; }
  clearAlert();
  bool moveInfuse = (diff < 0);
  uint32_t steps  = (uint32_t)labs(diff);
  double sps      = constrain(JOG_MM_S * stepsPerMm(), 50.0, (double)MAX_SPS);
  runIsInfuse = moveInfuse; legStartPos = cur; legStartMs = millis();
  stopRequested = pauseRequested = manualJog = false;
  runTarget = 0;
  strlcpy(jogLabel, "RETURN TO START...", sizeof jogLabel);
  resetEncLegReference();
  Stp::move(moveInfuse ? -1 : +1, steps, (float)sps);
  state = ST_JOG;
  toast("Returning to Start...");
  return true;
}

static void cancelHoming() { homePhase = HOME_IDLE; }

// Auto-homing with AS5600 (defaults to retracting against motor housing and setting Origin = 0.00 mm)
static bool startAs5600AutoHome(bool towardEmpty) {
  if (!powerOn || state == ST_RUN || state == ST_JOG) { toast("Stop pump first!"); return false; }
  if (!as5600Present)  { toast("AS5600 NOT FOUND!"); triggerAlert("HOME ERR: AS5600 Not Found!"); return false; }
  if (!as5600MagnetOK) { toast("MOUNT MAGNET FIRST!"); triggerAlert("HOME ERR: No Magnet on AS5600!"); return false; }

  clearAlert();
  homeInfuseDir  = towardEmpty;
  stopRequested  = false;
  pauseRequested = false;
  manualJog      = false;
  runIsInfuse    = towardEmpty;
  legStartPos    = Stp::position();
  legStartMs     = millis();
  homeStartMs    = legStartMs;
  homeRefMs      = legStartMs;
  homeStartDeg   = getAs5600TotalDeg();
  homeRefDeg     = homeStartDeg;
  homePhase      = HOME_VERIFY;
  state          = ST_JOG;

  resetEncLegReference();
  uint32_t maxSteps = (uint32_t)llround(HOME_MAX_MM * stepsPerMm());
  float homeSps     = constrain((float)(HOME_MM_S * stepsPerMm()), 200.0f, (float)MAX_SPS);
  Stp::move(towardEmpty ? -1 : +1, maxSteps, homeSps);

  toast(towardEmpty ? "AutoHome -> Empty..." : "AutoHome -> Origin...");
  return true;
}

static void superviseHome(uint32_t now) {
  as5600OcclusionTripped = false;
  float curDeg = getAs5600TotalDeg();

  if (homePhase == HOME_VERIFY) {
    if (fabsf(curDeg - homeStartDeg) >= HOME_VERIFY_DEG) {
      homePhase  = HOME_SEEK;
      homeRefDeg = curDeg;
      homeRefMs  = now;
      return;
    }
    if ((now - homeStartMs) >= HOME_VERIFY_MS || !Stp::busy()) {
      Stp::hardStop(); cancelHoming(); state = ST_IDLE;
      triggerAlert("HOME ERR: Check Magnet / Wall!");
      return;
    }
  } else if (homePhase == HOME_SEEK) {
    if (fabsf(curDeg - homeRefDeg) >= HOME_STALL_DEG) {
      homeRefDeg = curDeg; homeRefMs = now;
    } else if ((now - homeRefMs) >= HOME_STALL_MS) {
      Stp::hardStop();
      delay(70);
      uint32_t backSteps = (uint32_t)llround(HOME_BACKOFF_MM * stepsPerMm());
      homePhase = HOME_BACKOFF;
      Stp::move(homeInfuseDir ? +1 : -1, backSteps, (float)(HOME_MM_S * stepsPerMm()));
      return;
    }
    if (!Stp::busy()) {
      cancelHoming(); state = ST_IDLE;
      triggerAlert("HOME FAIL: No Wall Found!");
      return;
    }
  } else if (homePhase == HOME_BACKOFF) {
    if (!Stp::busy()) {
      cancelHoming();
      Stp::setPosition(0);
      originPos          = 0;
      sessionStartPos    = 0;
      zeroSet            = homeInfuseDir;
      as5600ResetZeroReq = true;
      state              = ST_IDLE;
      toast(homeInfuseDir ? "HOMED -> ZERO!" : "HOMED -> ORIGIN 0mm!");
    }
  }
}

static bool startRun(bool infuse) {
  if (!powerOn) return false;

  if (state == ST_PAUSED) {
    uint32_t rem = (runTarget > accumSteps) ? (runTarget - accumSteps) : 0;
    if (rem == 0) return false;
    double sps = mlhToSps(runIsInfuse ? cfg.rateInf : cfg.rateWd);
    if (sps > MAX_SPS) sps = MAX_SPS;
    legStartPos = Stp::position(); legStartMs = millis();
    pauseRequested = stopRequested = manualJog = false;
    clearAlert();
    resetEncLegReference();
    Stp::move(runIsInfuse ? -1 : +1, rem, (float)sps);
    state = ST_RUN;
    toast("RESUMED!");
    return true;
  }

  if (state == ST_RUN || state == ST_JOG) return false;
  double sps = mlhToSps(infuse ? cfg.rateInf : cfg.rateWd);
  if (sps > MAX_SPS) { sps = MAX_SPS; toast("Rate clamped"); }
  uint32_t want = cfg.volume > 0 ? (uint32_t)llround(mlToSteps(cfg.volume)) : 0;
  uint32_t room = roomSteps(infuse);
  runClipped = false;
  if (want == 0) {
    if (room == 0xFFFFFFFFu) { toast("Set VOL first!"); return false; }
    want = room; runClipped = true;
  } else if (want > room) { want = room; runClipped = true; }
  if (want == 0) {
    const char* limMsg = infuse ? "LIMIT: Syringe Empty!" : "LIMIT: Syringe Full!";
    toast(limMsg); triggerAlert(limMsg);
    return false;
  }

  clearAlert();
  runIsInfuse = infuse;
  legStartPos = Stp::position();
  accumSteps = accumMs = 0;
  legStartMs = tPrint = millis();
  runTarget = want;
  stopRequested = pauseRequested = manualJog = false;

  resetEncLegReference();
  Stp::move(infuse ? -1 : +1, want, (float)sps);
  state = ST_RUN;
  Serial.printf("START %s: %s (ID=%.2fmm) | rate %.2f mL/h | vol %.3f mL (%lu steps)\n",
                infuse ? "INFUSE" : "WITHDRAW", SYR[cfg.syringe].name, syrId(),
                spsToMlh(sps), stepsToMl(want), (unsigned long)want);
  return true;
}

static void pauseRun() {
  if (state != ST_RUN) return;
  pauseRequested = true;
  Stp::softStop();
}

static void resumeRun() {
  if (state == ST_PAUSED) startRun(runIsInfuse);
}

static void stopRun() {
  cancelHoming();
  if (state == ST_RUN || state == ST_JOG) {
    pauseRequested = false; stopRequested = true; Stp::softStop();
  } else if (state == ST_PAUSED) {
    lastMl  = stepsToMl(accumSteps);
    lastSec = accumMs / 1000.0;
    lastAvg = lastSec > 0.5 ? lastMl / lastSec * 3600.0 : 0.0;
    strlcpy(endMsg, "Stopped", sizeof endMsg);
    triggerAlert("PUMP STOPPED BY USER");
    state = ST_DONE; doneAt = millis();
  }
}

static void startJog(bool infuse) {
  if (!powerOn) return;
  uint32_t room = roomSteps(infuse);
  if (room == 0) {
    const char* limMsg = infuse ? "LIMIT: Syringe Empty!" : "LIMIT: Syringe Full!";
    toast(limMsg); triggerAlert(limMsg);
    return;
  }
  clearAlert();
  runIsInfuse = infuse; legStartPos = Stp::position(); legStartMs = millis();
  stopRequested = pauseRequested = false;
  runTarget = 0; manualJog = true;
  strlcpy(jogLabel, infuse ? "JOG: PUSHING..." : "JOG: PULLING...", sizeof jogLabel);
  resetEncLegReference();
  Stp::move(infuse ? -1 : +1, room, (float)(JOG_MM_S * stepsPerMm()));
  state = ST_JOG;
}

static bool startMoveMm(double mm, double mmps) {
  if (!powerOn || state == ST_RUN || state == ST_JOG) { toast("Pump busy"); return false; }
  bool infuse = mm > 0;
  double steps = fabs(mm) * stepsPerMm();
  if (steps < 1) return false;
  uint32_t n = (uint32_t)llround(steps), room = roomSteps(infuse);
  if (n > room) n = room;
  if (n == 0) {
    const char* limMsg = infuse ? "LIMIT: Syringe Empty!" : "LIMIT: Syringe Full!";
    toast(limMsg); triggerAlert(limMsg);
    return false;
  }
  clearAlert();
  double sps = constrain(mmps * stepsPerMm(), 10.0, (double)MAX_SPS);
  runIsInfuse = infuse; legStartPos = Stp::position(); legStartMs = millis();
  stopRequested = pauseRequested = manualJog = false;
  runTarget = 0;
  snprintf(jogLabel, sizeof jogLabel, "JOG %s%.1f mm...", infuse ? "+" : "-", fabs(mm));
  resetEncLegReference();
  Stp::move(infuse ? -1 : +1, n, (float)sps);
  state = ST_JOG;
  return true;
}

static void finishRun() {
  uint32_t legSteps = (uint32_t)labs(Stp::position() - legStartPos);
  uint32_t legMs    = millis() - legStartMs;

  if (state == ST_RUN) {
    accumSteps += legSteps;
    accumMs    += legMs;
    lastMl      = stepsToMl(accumSteps);
    lastSec     = accumMs / 1000.0;
    lastAvg     = lastSec > 0.5 ? lastMl / lastSec * 3600.0 : 0.0;

    if (pauseRequested && accumSteps < runTarget) {
      state = ST_PAUSED;
      toast("PAUSED! Tap=Resume");
      return;
    }

    if (stopRequested)   { strlcpy(endMsg, "Stopped", sizeof endMsg); triggerAlert("ALERT: Stopped by User"); }
    else if (runClipped) { strlcpy(endMsg, runIsInfuse ? "Limit: Empty!" : "Limit: Full!", sizeof endMsg); triggerAlert(runIsInfuse ? "TRAVEL LIMIT: Syringe Empty!" : "TRAVEL LIMIT: Syringe Full!"); }
    else                 { strlcpy(endMsg, "Completed!", sizeof endMsg); triggerAlert("ALERT: Target Volume Completed!"); }
    state = ST_DONE; doneAt = millis();
    Serial.printf("END (%s): %.4f mL in %.1f s (avg %.2f mL/h)\n", endMsg, lastMl, lastSec, lastAvg);
  } else {
    state = ST_IDLE; manualJog = false;
    lastMl = stepsToMl(legSteps);
    Serial.printf("MOVE done: %.2f mm | Pos from origin: %.2f mm\n",
                  legSteps / stepsPerMm(), posFromOriginMm());
  }
}

static void supervise(uint32_t now) {
  if (homePhase != HOME_IDLE) { superviseHome(now); return; }
  if (state == ST_DONE && now - doneAt > 8000) state = ST_IDLE;
  if (state == ST_RUN || state == ST_JOG) {
    if (as5600OcclusionTripped) {
      as5600OcclusionTripped = false;
      Stp::hardStop();
      stopRequested = true;
      strlcpy(endMsg, "OCCLUSION/SLIP!", sizeof endMsg);
      char msg[40];
      snprintf(msg, sizeof msg, "OCCLUSION / SLIP! (%.0f deg)", as5600SlipDeg);
      triggerAlert(msg);
      state = ST_DONE; doneAt = now;
      return;
    }
    if (!Stp::busy()) { finishRun(); return; }
    if (state == ST_RUN && now - tPrint >= 1000) {
      tPrint = now;
      Serial.printf("t=%6.1fs  V=%.4f/%.4f mL  Q=%.2f mL/h | Pos=%.2fmm | AS5600:%s (slip=%.1f)\n",
                    (double)currentElapsedSec(), stepsToMl(currentDeliveredSteps()),
                    stepsToMl(runTarget), spsToMlh(Stp::speed()),
                    posFromOriginMm(), getAs5600StatusText(), as5600SlipDeg);
    }
  }
}

// =====================================================================
//  6. SINGLE PHYSICAL BUTTON HANDLER GPIO 10 (ACTIVE LOW, INPUT_PULLUP)
// =====================================================================
static bool     btnRaw = false, btnStable = false, longFired = false;
static uint32_t btnChangeT = 0, btnDownT = 0, btnRepeatT = 0;
static bool     evtShortPress = false, evtLongPress = false, evtLongRepeat = false;
static bool     btnDebugEn = true;

static bool     evtPowerToggle = false;
static bool     evtWebUp = false, evtWebDown = false, evtWebLeft = false, evtWebRight = false, evtWebSel = false;

static bool readMainBtn() { return digitalRead(PIN_BTN_MAIN) == LOW; }

static void initButtons() {
  gpio_reset_pin((gpio_num_t)PIN_BTN_MAIN);
  pinMode(PIN_BTN_MAIN, INPUT_PULLUP);
  delay(35);
  btnRaw = btnStable = readMainBtn();
  longFired = evtShortPress = evtLongPress = evtLongRepeat = evtPowerToggle = false;
  Serial.printf("# Button Init: IO%d (Active LOW) = %d\n", PIN_BTN_MAIN, digitalRead(PIN_BTN_MAIN));
}

static void pollButtons(uint32_t now) {
  constexpr uint32_t DEBOUNCE_MS = 25;
  constexpr uint32_t LONG_MS     = 500;
  constexpr uint32_t REP_START   = 1050;
  constexpr uint32_t REP_PERIOD  = 450;

  bool r = readMainBtn();
  if (r != btnRaw) { btnRaw = r; btnChangeT = now; }

  if ((now - btnChangeT) >= DEBOUNCE_MS && r != btnStable) {
    btnStable = r;
    if (btnStable) {
      btnDownT = now; longFired = false;
      if (btnDebugEn) Serial.printf("# BTN IO%d -> PRESSED\n", PIN_BTN_MAIN);
    } else {
      if (!longFired) {
        if (!powerOn) evtPowerToggle = true;
        else          evtShortPress  = true;
      }
      if (btnDebugEn) Serial.printf("# BTN IO%d -> RELEASED\n", PIN_BTN_MAIN);
    }
  }

  if (!powerOn) return;
  if (btnStable && !longFired && (now - btnDownT) >= LONG_MS) {
    longFired = true; evtLongPress = true; btnRepeatT = now + (REP_START - LONG_MS);
  } else if (btnStable && longFired && (int32_t)(now - btnRepeatT) >= 0) {
    evtLongRepeat = true; btnRepeatT = now + REP_PERIOD;
  }
}

// =====================================================================
//  7. MENU LOGIC & POWER ON/OFF (CORE 1)
// =====================================================================
enum {
  IT_START, IT_ENG5, IT_ENG10, IT_ENG20, IT_ENDPOS, IT_PARK,
  IT_MODE, IT_RATE, IT_VOL, IT_SYR, IT_JOG, IT_JOG5,
  IT_SETORG, IT_AHOME, IT_ENCGUARD, IT_SLIPTHRS, IT_DIR, IT_COUNT
};

static void stepRate(int dir) {
  float cur = curRate();
  int idx = 0;
  for (int i = 0; i < N_RATE_PRE; i++) {
    if (fabs(RATE_PRESETS[i] - cur) < 0.05f) { idx = i; break; }
    if (RATE_PRESETS[i] < cur) idx = i;
  }
  idx = (idx + dir + N_RATE_PRE) % N_RATE_PRE;
  curRate() = min(RATE_PRESETS[idx], maxRateMlh());
  markDirty();
}

static void stepVol(int dir) {
  float cur = cfg.volume;
  float cap = syrCapMl() > 0 ? (float)syrCapMl() : 60.0f;
  int idx = 0;
  for (int i = 0; i < N_VOL_PRE; i++) {
    if (fabs(VOL_PRESETS[i] - cur) < 0.05f) { idx = i; break; }
  }
  for (int s = 0; s < N_VOL_PRE; s++) {
    idx = (idx + dir + N_VOL_PRE) % N_VOL_PRE;
    if (VOL_PRESETS[idx] <= cap) break;
  }
  cfg.volume = VOL_PRESETS[idx];
  markDirty();
}

static void stepSlipThrs(int dir) {
  int idx = 0;
  for (int i = 0; i < N_SLIP_PRE; i++) {
    if (SLIP_PRESETS[i] == cfg.slipThrsDeg) { idx = i; break; }
    if (SLIP_PRESETS[i] < cfg.slipThrsDeg) idx = i;
  }
  idx = (idx + dir + N_SLIP_PRE) % N_SLIP_PRE;
  cfg.slipThrsDeg = SLIP_PRESETS[idx];
  markDirty();
}

static void adjustByDir(int it, int dir, bool isPhysicalHold) {
  switch (it) {
    case IT_START:    startRun(cfg.mode == 0); break;
    case IT_ENG5:     engageSyringe(SYR_IDX_5); break;
    case IT_ENG10:    engageSyringe(SYR_IDX_10); break;
    case IT_ENG20:    engageSyringe(SYR_IDX_20); break;
    case IT_ENDPOS:   moveToEndPos(); break;
    case IT_PARK:     parkToOrigin(); break;
    case IT_MODE:     cfg.mode ^= 1; markDirty(); toast(cfg.mode ? "Mode: WITHDRAW" : "Mode: INFUSE"); break;
    case IT_RATE:     stepRate(dir); break;
    case IT_VOL:      stepVol(dir); break;
    case IT_SYR:      cfg.syringe = (cfg.syringe + dir + (N_SYR - 1)) % (N_SYR - 1); clampRates(); markDirty(); break;
    case IT_JOG:
      if (isPhysicalHold) startJog(cfg.mode == 0);
      else startMoveMm(dir > 0 ? 2.0 : -2.0, JOG_MM_S);
      break;
    case IT_JOG5:
      if (isPhysicalHold) startMoveMm(cfg.mode == 0 ? 5.0 : -5.0, JOG_MM_S);
      else startMoveMm(dir > 0 ? 5.0 : -5.0, JOG_MM_S);
      break;
    case IT_SETORG:   setOriginHere(); break;
    case IT_AHOME:    startAs5600AutoHome(false); break; // Home toward motor
    case IT_ENCGUARD:
      cfg.encGuard ^= 1; markDirty();
      toast(cfg.encGuard ? "Occlusion Guard: ON" : "Occlusion Guard: OFF");
      break;
    case IT_SLIPTHRS: stepSlipThrs(dir); break;
    case IT_DIR:
      cfg.dirRev ^= 1; applyDir(); markDirty();
      toast(cfg.dirRev ? "Dir: REVERSED" : "Dir: NORMAL");
      break;
    default: break;
  }
}

static void togglePower() {
  if (powerOn) {
    cancelHoming(); Stp::hardStop(); state = ST_IDLE; manualJog = false; clearAlert();
    if (dirty) saveSettings();
    powerOn = false;
    Serial.println("# POWER OFF (Standby). Press IO10 button or toggle Web switch to turn back on.");
  } else {
    evtShortPress = evtLongPress = evtLongRepeat = false;
    evtWebUp = evtWebDown = evtWebLeft = evtWebRight = evtWebSel = false;
    btnRaw = btnStable = readMainBtn(); longFired = false;
    powerOn = true;
    Serial.println("# POWER ON.");
  }
}

static void handleUI() {
  if (evtPowerToggle) { evtPowerToggle = false; togglePower(); return; }
  if (!powerOn) { evtWebUp = evtWebDown = evtWebLeft = evtWebRight = evtWebSel = false; return; }

  bool sp = evtShortPress; evtShortPress = false;
  bool lp = evtLongPress;  evtLongPress  = false;
  bool lr = evtLongRepeat; evtLongRepeat = false;
  bool wu = evtWebUp;      evtWebUp      = false;
  bool wd = evtWebDown;    evtWebDown    = false;
  bool wl = evtWebLeft;    evtWebLeft    = false;
  bool wr = evtWebRight;   evtWebRight   = false;
  bool ws = evtWebSel;     evtWebSel     = false;
  bool anyWeb = wu || wd || wl || wr || ws;

  if (millis() < splashUntil && (sp || lp || anyWeb)) { splashUntil = 0; return; }

  if (state == ST_RUN) {
    if (sp && !pauseRequested && !stopRequested) pauseRun();
    else if ((lp || anyWeb) && !stopRequested)   stopRun();
    return;
  }
  if (state == ST_PAUSED) {
    if (sp || ws) resumeRun();
    else if (lp)  stopRun();
    return;
  }
  if (state == ST_JOG) {
    if (manualJog) { if (!btnStable && !stopRequested) stopRun(); }
    else if ((sp || lp || anyWeb) && !stopRequested) stopRun();
    return;
  }
  if (state == ST_DONE) {
    if (sp || lp || anyWeb) { clearAlert(); state = ST_IDLE; }
    return;
  }

  if (sp || wd) { cursorIdx = (cursorIdx + 1) % IT_COUNT; return; }
  if (wu)       { cursorIdx = (cursorIdx + IT_COUNT - 1) % IT_COUNT; return; }
  if (wl)       { adjustByDir(cursorIdx, -1, false); return; }
  if (wr)       { adjustByDir(cursorIdx, +1, false); return; }
  if (lp || ws) { adjustByDir(cursorIdx, +1, lp); return; }

  if (lr) {
    switch (cursorIdx) {
      case IT_RATE:     stepRate(+1); break;
      case IT_VOL:      stepVol(+1); break;
      case IT_SYR:      cfg.syringe = (cfg.syringe + 1) % (N_SYR - 1); clampRates(); markDirty(); break;
      case IT_SLIPTHRS: stepSlipThrs(+1); break;
      default: break;
    }
  }
}

static void itemText(int it, char* b, size_t n) {
  switch (it) {
    case IT_START:    snprintf(b, n, ">> START (%s) <<", cfg.mode ? "WDR" : "INF"); break;
    case IT_ENG5:     snprintf(b, n, "Load: 5mL (%.2fmm)", cfg.off5Mm); break;
    case IT_ENG10:    snprintf(b, n, "Load: 10mL (%.2f)", cfg.off10Mm); break;
    case IT_ENG20:    snprintf(b, n, "Load: 20mL (%.2f)", cfg.off20Mm); break;
    case IT_ENDPOS:
      if (cfg.syringe == SYR_IDX_5)       snprintf(b, n, "End : 5mL (%.2f)", cfg.end5Mm);
      else if (cfg.syringe == SYR_IDX_10) snprintf(b, n, "End : 10mL(%.2f)", cfg.end10Mm);
      else                                snprintf(b, n, "End : Skip (20mL)");
      break;
    case IT_PARK:     snprintf(b, n, "Park: Origin (0mm)"); break;
    case IT_MODE:     snprintf(b, n, "Mode: %s", cfg.mode ? "WITHDRAW" : "INFUSE"); break;
    case IT_RATE:     snprintf(b, n, "Rate: %.1f mL/h", curRate()); break;
    case IT_VOL:
      if (cfg.volume > 0) snprintf(b, n, "Vol : %.1f mL", cfg.volume);
      else                snprintf(b, n, "Vol : to limit");
      break;
    case IT_SYR:      snprintf(b, n, "Syr : %s", SYR[cfg.syringe].name); break;
    case IT_JOG:      snprintf(b, n, "Jog2: Hold IO10(%s)", cfg.mode ? "WDR" : "INF"); break;
    case IT_JOG5:     snprintf(b, n, "Jog5: +/-5mm (%s)", cfg.mode ? "WDR" : "INF"); break;
    case IT_SETORG:   snprintf(b, n, "Org : %.1fmm (Hold)", posFromOriginMm()); break;
    case IT_AHOME:    snprintf(b, n, "Home: Auto AS5600"); break;
    case IT_ENCGUARD: snprintf(b, n, "Guard:%s (%.0fdeg)", cfg.encGuard ? "ON" : "OFF", as5600AngleDeg); break;
    case IT_SLIPTHRS: snprintf(b, n, "Slip: Max %u deg", cfg.slipThrsDeg); break;
    case IT_DIR:      snprintf(b, n, "Dir : %s", cfg.dirRev ? "REVERSED" : "NORMAL"); break;
  }
}

static void itemWebValue(int it, char* v, size_t n) {
  switch (it) {
    case IT_START:    snprintf(v, n, "RUN (%s)", cfg.mode ? "WDR" : "INF"); break;
    case IT_ENG5:     snprintf(v, n, "Push %.2f mm", cfg.off5Mm); break;
    case IT_ENG10:    snprintf(v, n, "Push %.2f mm", cfg.off10Mm); break;
    case IT_ENG20:    snprintf(v, n, "Push %.2f mm", cfg.off20Mm); break;
    case IT_ENDPOS:
      if (cfg.syringe == SYR_IDX_5)       snprintf(v, n, "End %.2f mm", cfg.end5Mm);
      else if (cfg.syringe == SYR_IDX_10) snprintf(v, n, "End %.2f mm", cfg.end10Mm);
      else                                snprintf(v, n, "Skip 20mL");
      break;
    case IT_PARK:     snprintf(v, n, "Now %.2f mm", posFromOriginMm()); break;
    case IT_MODE:     snprintf(v, n, "%s", cfg.mode ? "WITHDRAW" : "INFUSE"); break;
    case IT_RATE:     snprintf(v, n, "%.1f mL/h", curRate()); break;
    case IT_VOL:
      if (cfg.volume > 0) snprintf(v, n, "%.1f mL", cfg.volume);
      else                snprintf(v, n, "To Limit");
      break;
    case IT_SYR:      snprintf(v, n, "%s", SYR[cfg.syringe].name); break;
    case IT_JOG:      snprintf(v, n, "Step 2mm (%s)", cfg.mode ? "WDR" : "INF"); break;
    case IT_JOG5:     snprintf(v, n, "Step +/-5mm"); break;
    case IT_SETORG:   snprintf(v, n, "Set 0.00 mm"); break;
    case IT_AHOME:    snprintf(v, n, "AS5600 -> Back"); break;
    case IT_ENCGUARD: snprintf(v, n, "%s (%s)", cfg.encGuard ? "ON" : "OFF", getAs5600StatusText()); break;
    case IT_SLIPTHRS: snprintf(v, n, "%u deg", cfg.slipThrsDeg); break;
    case IT_DIR:      snprintf(v, n, "%s", cfg.dirRev ? "REVERSED" : "NORMAL"); break;
  }
}

static void fmtTime(char* b, size_t n, uint32_t s) {
  snprintf(b, n, "%02lu:%02lu:%02lu", (unsigned long)(s / 3600), (unsigned long)((s / 60) % 60), (unsigned long)(s % 60));
}

// =====================================================================
//  8. DEDICATED CORE 0 TASK: READ AS5600 (50 Hz) + RENDER SH1106 OLED
// =====================================================================
static void pollAS5600Core0() {
  static bool     hasPrevRaw  = false;
  static uint16_t prevRaw     = 0;
  static int32_t  accStepsRaw = 0;

  if (as5600ResetZeroReq && state == ST_IDLE && homePhase == HOME_IDLE) {
    as5600ResetZeroReq = false;
    accStepsRaw = 0;
    portENTER_CRITICAL(&encMux);
    as5600TotalDeg = 0.0f; as5600Turns = 0; as5600SlipDeg = 0.0f;
    portEXIT_CRITICAL(&encMux);
  }

  Wire.beginTransmission(AS5600_ADDR);
  if (Wire.endTransmission(true) != 0) {
    portENTER_CRITICAL(&encMux);
    as5600Present = false; as5600MagnetOK = false;
    portEXIT_CRITICAL(&encMux);
    hasPrevRaw = false;
    return;
  }

  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0B);
  if (Wire.endTransmission(true) != 0 || Wire.requestFrom(AS5600_ADDR, (uint8_t)1) != 1) {
    portENTER_CRITICAL(&encMux);
    as5600Present = false; as5600MagnetOK = false;
    portEXIT_CRITICAL(&encMux);
    return;
  }
  uint8_t stReg = Wire.read();

  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0C);
  if (Wire.endTransmission(true) != 0 || Wire.requestFrom(AS5600_ADDR, (uint8_t)2) != 2) {
    portENTER_CRITICAL(&encMux);
    as5600Present = false; as5600MagnetOK = false;
    portEXIT_CRITICAL(&encMux);
    return;
  }
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  uint16_t raw = ((uint16_t)(hi & 0x0F) << 8) | lo;

  bool magDetected = (stReg & 0x20) != 0;
  float deg = (float)raw * (360.0f / 4096.0f);

  if (magDetected) {
    if (!hasPrevRaw) { prevRaw = raw; hasPrevRaw = true; }
    else {
      int16_t diff = (int16_t)raw - (int16_t)prevRaw;
      if (diff > 2048)       diff -= 4096;
      else if (diff < -2048) diff += 4096;
      accStepsRaw += diff;
      prevRaw = raw;
    }
  } else {
    hasPrevRaw = false;
  }

  float totalDeg = (float)accStepsRaw * (360.0f / 4096.0f);
  int32_t turns  = accStepsRaw / 4096;

  float slip = 0.0f;
  bool activePumpMove = (state == ST_RUN || (state == ST_JOG && homePhase == HOME_IDLE)) && Stp::busy();

  portENTER_CRITICAL(&encMux);
  as5600Present   = true;
  as5600StatusReg = stReg;
  as5600MagnetOK  = magDetected;
  as5600RawAngle  = raw;
  as5600AngleDeg  = deg;
  as5600TotalDeg  = totalDeg;
  as5600Turns     = turns;

  if (activePumpMove && magDetected) {
    int32_t dSteps   = labs(Stp::position() - encLegStartSteps);
    float expectedDg = (float)dSteps * (360.0f / (float)stepsPerRev());
    float actualDg   = fabsf(totalDeg - encLegStartDeg);
    slip = expectedDg - actualDg;
    if (slip < 0.0f) slip = 0.0f;
    as5600SlipDeg = slip;
    if (cfg.encGuard && slip >= (float)cfg.slipThrsDeg) {
      as5600OcclusionTripped = true;
    }
  }
  portEXIT_CRITICAL(&encMux);
}

static void drawIphoneWelcomeCore0(uint32_t now) {
  uint32_t el = now - splashStartMs;
  uint8_t stage = el / 700;

  oled.clearBuffer();
  if (stage == 0) {
    oled.setFont(u8g2_font_helvB18_tr);
    const char* s = "hello";
    oled.drawStr((128 - oled.getStrWidth(s)) / 2, 36, s);
  } else if (stage == 1) {
    oled.setFont(u8g2_font_helvB18_tr);
    const char* s = "xin chao";
    int x = (128 - oled.getStrWidth(s)) / 2;
    oled.drawStr(x, 36, s);
    int ax = x + oled.getStrWidth("xin ch") + 5;
    oled.drawLine(ax - 2, 17, ax + 3, 20);
    oled.drawLine(ax - 2, 18, ax + 3, 21);
  } else if (stage == 2) {
    oled.setFont(u8g2_font_helvB18_tr);
    const char* s = "bonjour";
    oled.drawStr((128 - oled.getStrWidth(s)) / 2, 36, s);
  } else {
    oled.setFont(u8g2_font_9x15B_tf);
    const char* s1 = "Syringe Pro";
    oled.drawStr((128 - oled.getStrWidth(s1)) / 2, 26, s1);
    oled.setFont(u8g2_font_6x12_tf);
    const char* s2 = "Auto-Load 5/10/20mL";
    oled.drawStr((128 - oled.getStrWidth(s2)) / 2, 44, s2);
  }
  int barY = (stage == 3 && (el % 700) > 350) ? 56 : 59;
  oled.drawRBox(41, barY, 46, 3, 1);
  oled.sendBuffer();
}

static void drawUICore0(uint32_t now) {
  if (now < splashUntil) { drawIphoneWelcomeCore0(now); return; }

  char b[40];
  int st = state, cur = cursorIdx;
  oled.clearBuffer();
  oled.setFont(u8g2_font_6x12_tf);

  if (st == ST_RUN || st == ST_PAUSED || st == ST_JOG) {
    if (st == ST_PAUSED) {
      if ((now / 400) % 2 == 0) { oled.drawBox(0, 0, 128, 12); oled.setDrawColor(0); }
      oled.drawStr(2, 10, "PAUSED (HoldVol)");
      oled.setDrawColor(1);
    } else if (homePhase != HOME_IDLE) {
      if (homePhase == HOME_VERIFY)      oled.drawStr(0, 10, "HOME: CHK MAG...");
      else if (homePhase == HOME_SEEK)   oled.drawStr(0, 10, "HOMING (AS5600)");
      else                               oled.drawStr(0, 10, "HOME BACKOFF...");
      snprintf(b, sizeof b, "%3.0f", as5600AngleDeg);
      oled.drawStr(106, 10, b);
    } else {
      oled.drawStr(0, 10, st == ST_JOG ? jogLabel : (runIsInfuse ? "INFUSING" : "WITHDRAWING"));
    }
    oled.drawHLine(0, 13, 128);

    uint32_t delivSteps = (st == ST_JOG) ? (uint32_t)labs(Stp::position() - legStartPos) : currentDeliveredSteps();
    double dMl = stepsToMl(delivSteps);

    oled.setFont(u8g2_font_9x15B_tf);
    if (st == ST_PAUSED)             snprintf(b, sizeof b, "0.00 mL/h");
    else if (homePhase != HOME_IDLE) snprintf(b, sizeof b, "%.1f mm/s", HOME_MM_S);
    else if (st == ST_JOG)           snprintf(b, sizeof b, "%.2f mm", posFromOriginMm());
    else                             snprintf(b, sizeof b, "%.2f mL/h", spsToMlh(Stp::speed()));
    oled.drawStr(0, 31, b);

    oled.setFont(u8g2_font_6x12_tf);
    if ((st == ST_RUN || st == ST_PAUSED) && runTarget > 0) {
      snprintf(b, sizeof b, "%.3f/%.3f mL", dMl, stepsToMl(runTarget));
      oled.drawStr(0, 45, b);
      double done = (double)delivSteps / (double)runTarget;
      if (done > 1.0) done = 1.0;
      oled.drawFrame(0, 49, 128, 6);
      oled.drawBox(0, 49, (int)(128 * done), 6);
    } else {
      snprintf(b, sizeof b, "Pos: %.2f mm (%s)", posFromOriginMm(), SYR[cfg.syringe].name);
      oled.drawStr(0, 45, b);
    }
    uint32_t elSec = (st == ST_JOG) ? ((now - legStartMs) / 1000) : currentElapsedSec();
    fmtTime(b, sizeof b, elSec);
    oled.drawStr(0, 63, b);
    if (st == ST_RUN)          oled.drawStr(54, 63, "Tap=PAUSE");
    else if (st == ST_PAUSED)  oled.drawStr(54, 63, "Tap=RESUME");
    else                       oled.drawStr(54, 63, "Tap=STOP");
  } else if (st == ST_DONE) {
    if ((now / 350) % 2 == 0) { oled.drawBox(0, 0, 128, 12); oled.setDrawColor(0); }
    oled.drawStr(2, 10, runClipped ? "!! LIMIT ALERT !!" : "!! DONE ALERT !!");
    oled.setDrawColor(1);
    oled.drawHLine(0, 13, 128);
    oled.drawStr(0, 26, endMsg);
    snprintf(b, sizeof b, "Vol  %.3f mL", lastMl);       oled.drawStr(0, 38, b);
    fmtTime(b, sizeof b, (uint32_t)llround(lastSec));     oled.drawStr(0, 50, b);
    snprintf(b, sizeof b, "Avg  %.2f mL/h", lastAvg);    oled.drawStr(0, 62, b);
  } else {
    if (now < toastUntil) oled.drawStr(0, 10, toastMsg);
    else oled.drawStr(0, 10, "Tap:Next | Hold:OK");
    oled.drawHLine(0, 13, 128);
    int top = constrain(cur - 1, 0, IT_COUNT - 4);
    for (int i = 0; i < 4; i++) {
      int it = top + i, y = 26 + i * 12;
      itemText(it, b, sizeof b);
      if (it == cur) { oled.drawBox(0, y - 10, 128, 12); oled.setDrawColor(0); }
      oled.drawStr(2, y, b);
      oled.setDrawColor(1);
    }
  }
  oled.sendBuffer();
}

static void uiSensorTaskCore0(void*) {
  Wire.begin(PIN_SDA, PIN_SCL, 400000);
  Wire.setTimeOut(30);
  oled.begin();

  splashStartMs = millis();
  splashUntil   = splashStartMs + SPLASH_DURATION_MS;
  drawIphoneWelcomeCore0(splashStartMs);

  bool lastPwr = true;
  uint32_t lastEncMs = 0, lastOledMs = 0;

  for (;;) {
    uint32_t now = millis();
    bool pwrNow = powerOn;
    if (!pwrNow && lastPwr) {
      oled.clearBuffer();
      oled.setFont(u8g2_font_9x15B_tf);
      oled.drawStr(20, 36, "POWER OFF");
      oled.sendBuffer();
      vTaskDelay(pdMS_TO_TICKS(350));
      oled.clearBuffer(); oled.sendBuffer(); oled.setPowerSave(1);
      lastPwr = false;
    } else if (pwrNow && !lastPwr) {
      oled.setPowerSave(0);
      splashStartMs = millis(); splashUntil = splashStartMs + SPLASH_DURATION_MS;
      drawIphoneWelcomeCore0(splashStartMs);
      lastPwr = true;
    }

    uint32_t encInterval = as5600Present ? 20 : 500;
    if (now - lastEncMs >= encInterval) { lastEncMs = now; pollAS5600Core0(); }
    if (pwrNow && (now - lastOledMs >= 80)) { lastOledMs = now; drawUICore0(now); }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// =====================================================================
//  9. PASTEL PINK & WHITE WEB UI (AUTO-LOAD 5/10/20mL + END + JOG 5mm)
// =====================================================================
static const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1.0,maximum-scale=1.0,user-scalable=no">
<title>Syringe Pump — Sweet Piano Pastel Control</title>
<style>
  :root {
    --bg-top: #fffbfd; --bg-bot: #fde8f2; --card: #ffffff;
    --pink: #ec4d86; --pink-mid: #f686b2; --pink-dark: #c42865;
    --pink-soft: #fde4ef; --pink-light: #fff4f9; --border: #f8cadb;
    --cocoa: #6f493d; --text: #54343f; --muted: #a37d8d;
    --green: #10b981; --red: #f43f5e;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; font-family: 'Segoe UI', 'Quicksand', -apple-system, BlinkMacSystemFont, sans-serif; -webkit-tap-highlight-color: transparent; }
  body { background: linear-gradient(180deg, var(--bg-top) 0%, var(--bg-bot) 100%); color: var(--text); min-height: 100vh; padding: 14px 14px 30px; display: flex; justify-content: center; }
  .app { width: 100%; max-width: 420px; display: flex; flex-direction: column; gap: 15px; }

  /* Alert Banner */
  .alert-banner { display: none; background: linear-gradient(90deg, #ff6b98, #ec4d86); color: #fff; padding: 12px 18px; border-radius: 24px; font-size: 0.84rem; font-weight: 800; box-shadow: 0 8px 20px rgba(236, 77, 134, 0.28); align-items: center; justify-content: space-between; animation: pulseAlert 1s infinite alternate; }
  .alert-banner.show { display: flex; }
  @keyframes pulseAlert { from { transform: scale(1); } to { transform: scale(1.02); } }
  .alert-close { background: rgba(255,255,255,0.28); border: none; color: #fff; padding: 4px 12px; border-radius: 999px; font-size: 0.72rem; font-weight: 800; cursor: pointer; }

  /* Header */
  .header-bar { display: flex; justify-content: space-between; align-items: center; background: var(--card); padding: 13px 18px; border-radius: 26px; border: 1.5px solid var(--border); box-shadow: 0 8px 22px rgba(236, 77, 134, 0.08); }
  .brand-title { font-size: 1.12rem; font-weight: 800; color: var(--cocoa); }
  .status-line { display: flex; align-items: center; gap: 6px; font-size: 0.75rem; font-weight: 700; color: var(--pink); margin-top: 2px; }
  .dot { width: 8px; height: 8px; border-radius: 50%; background: var(--green); box-shadow: 0 0 8px var(--green); }
  .dot.off { background: #cbd5e1; box-shadow: none; }
  .oled-switch { display: flex; align-items: center; gap: 8px; padding: 6px 12px; border-radius: 999px; background: var(--pink-light); border: 1.5px solid var(--border); cursor: pointer; user-select: none; }
  .oled-switch span { font-size: 0.72rem; font-weight: 800; color: var(--pink-dark); }
  .sw-track { width: 38px; height: 21px; border-radius: 999px; background: #e5cfd8; position: relative; transition: 0.25s; }
  .sw-track.on { background: linear-gradient(90deg, #ff85b3, var(--pink)); }
  .sw-thumb { width: 17px; height: 17px; border-radius: 50%; background: #fff; position: absolute; top: 2px; left: 2px; transition: 0.25s; box-shadow: 0 2px 5px rgba(111, 73, 61, 0.18); }
  .sw-track.on .sw-thumb { left: 19px; }

  /* Cards */
  .card { background: var(--card); border-radius: 28px; padding: 17px; border: 1.5px solid var(--border); box-shadow: 0 10px 26px rgba(236, 77, 134, 0.08); }
  .step-title { font-size: 0.72rem; font-weight: 800; text-transform: uppercase; letter-spacing: 0.8px; color: var(--muted); margin-bottom: 11px; display: flex; justify-content: space-between; align-items: center; }

  /* Monitor Stats */
  .monitor-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; }
  .stat-box { background: var(--pink-light); border-radius: 20px; padding: 12px 13px; border: 1.5px solid rgba(248, 202, 219, 0.75); }
  .stat-lbl { font-size: 0.69rem; font-weight: 700; color: var(--muted); text-transform: uppercase; }
  .stat-val { font-size: 1.42rem; font-weight: 800; color: var(--cocoa); margin-top: 2px; }
  .stat-val small { font-size: 0.74rem; font-weight: 600; color: var(--muted); }
  .stat-sub { font-size: 0.72rem; font-weight: 700; color: var(--pink-dark); margin-top: 4px; }
  .enc-bar { margin-top: 8px; padding: 9px 14px; border-radius: 18px; background: #fffbfd; border: 1.5px solid var(--border); display: flex; justify-content: space-between; align-items: center; font-size: 0.75rem; font-weight: 700; }
  .enc-pill { padding: 3px 10px; border-radius: 999px; background: var(--pink-soft); color: var(--pink-dark); font-size: 0.69rem; font-weight: 800; }

  /* KAWAII LOADING FRAME: SWEET PIANO SHEEP + SYRINGE SCALE BAR */
  .load-window {
    margin-top: 13px; padding: 13px 15px 14px; border-radius: 26px;
    background: linear-gradient(180deg, #fff9fc 0%, #ffedf5 100%);
    border: 2px solid #f7c3d7;
    box-shadow: inset 0 2px 0 rgba(255, 255, 255, 0.95), 0 8px 18px rgba(236, 77, 134, 0.1);
    position: relative;
  }
  .load-win-bar { display: flex; justify-content: space-between; align-items: center; margin-bottom: 6px; }
  .win-dots { display: flex; align-items: center; gap: 5px; }
  .win-dots span { width: 8px; height: 8px; border-radius: 50%; display: inline-block; }
  .win-dots span:nth-child(1) { background: #ff9ec4; }
  .win-dots span:nth-child(2) { background: #ffd2e4; }
  .win-dots span:nth-child(3) { background: #b8e8ff; }
  .load-title-wrap { display: flex; align-items: center; gap: 6px; font-size: 0.74rem; font-weight: 800; color: var(--cocoa); letter-spacing: 0.3px; }
  .load-pill { padding: 2px 10px; border-radius: 999px; background: #ffffff; border: 1.5px solid var(--border); color: var(--muted); font-size: 0.66rem; font-weight: 800; transition: 0.25s; }
  .load-window.running .load-pill { background: linear-gradient(90deg, #ff85b5, #ec4d86); border-color: transparent; color: #ffffff; box-shadow: 0 3px 10px rgba(236, 77, 134, 0.3); }

  .sheep-track-stage { position: relative; padding-top: 52px; padding-bottom: 4px; }
  .sheep-rider {
    position: absolute; top: 2px; left: 8%; transform: translateX(-50%);
    width: 58px; height: 52px; display: flex; align-items: flex-end; justify-content: center;
    z-index: 4; pointer-events: none; transition: left 0.35s cubic-bezier(0.22, 1, 0.36, 1);
  }
  .sheep-bob { position: relative; width: 54px; height: 50px; display: flex; align-items: center; justify-content: center; transform-origin: center bottom; filter: drop-shadow(0 3px 5px rgba(111, 73, 61, 0.16)); }
  .sheep-img { width: 54px; height: 50px; object-fit: contain; display: block; user-select: none; }
  .sheep-svg { width: 54px; height: 50px; display: none; }
  .cute-fx { position: absolute; font-size: 0.68rem; color: #ff6fa8; opacity: 0; pointer-events: none; }
  .cute-fx.f1 { left: -9px; bottom: 16px; }
  .cute-fx.f2 { left: -16px; bottom: 29px; font-size: 0.56rem; color: #ff9ec4; }

  .load-window.running .sheep-bob { animation: sheepHop 0.68s cubic-bezier(0.36, 0.07, 0.19, 0.97) infinite; }
  .load-window.running .cute-fx.f1 { animation: floatHeart 1.05s ease-out infinite; }
  .load-window.running .cute-fx.f2 { animation: floatHeart 1.05s ease-out 0.45s infinite; }

  @keyframes sheepHop {
    0%, 100% { transform: translateY(0px) rotate(0deg) scale(1, 1); }
    28%      { transform: translateY(-9px) rotate(-4deg) scale(0.97, 1.04); }
    58%      { transform: translateY(-4px) rotate(3deg) scale(1.01, 0.99); }
    85%      { transform: translateY(1px) rotate(0deg) scale(1.04, 0.96); }
  }
  @keyframes floatHeart {
    0%   { opacity: 0; transform: translate(4px, 4px) scale(0.5); }
    30%  { opacity: 1; transform: translate(-2px, -3px) scale(1); }
    100% { opacity: 0; transform: translate(-12px, -13px) scale(0.7); }
  }

  .syr-pill-track {
    position: relative; width: 100%; height: 30px; border-radius: 999px; background: #ffffff;
    border: 2.3px solid var(--cocoa); padding: 3px;
    box-shadow: inset 0 2px 5px rgba(111, 73, 61, 0.08), 0 4px 10px rgba(236, 77, 134, 0.14);
    overflow: hidden;
  }
  .syr-pill-fill {
    position: relative; height: 100%; width: 0%; min-width: 16px; border-radius: 999px;
    background: linear-gradient(90deg, #ffdce9 0%, #ffa8cc 55%, #ff74ae 100%);
    transition: width 0.35s cubic-bezier(0.22, 1, 0.36, 1); overflow: hidden;
  }
  .syr-pill-fill::before { content: ""; position: absolute; top: 2px; left: 6px; right: 6px; height: 6px; border-radius: 999px; background: rgba(255, 255, 255, 0.55); }
  .syr-pill-fill::after {
    content: ""; position: absolute; inset: 0; border-radius: 999px;
    background: repeating-linear-gradient(-45deg, rgba(255, 255, 255, 0.24) 0px, rgba(255, 255, 255, 0.24) 7px, transparent 7px, transparent 14px);
    background-size: 20px 20px; opacity: 0; transition: opacity 0.25s;
  }
  .load-window.running .syr-pill-fill::after { opacity: 1; animation: candySlide 0.8s linear infinite; }
  @keyframes candySlide { from { background-position: 0 0; } to { background-position: 20px 0; } }

  .syr-ticks { position: absolute; inset: 0; padding: 0 14px; display: flex; justify-content: space-between; align-items: flex-end; pointer-events: none; z-index: 2; }
  .syr-ticks i { display: block; width: 2.2px; height: 7px; margin-bottom: 2px; border-radius: 999px; background: rgba(111, 73, 61, 0.55); box-shadow: 0 0 0 1px rgba(255, 255, 255, 0.55); }
  .syr-ticks i.maj { height: 12px; width: 2.4px; background: rgba(111, 73, 61, 0.78); }
  .syr-scale-nums { display: flex; justify-content: space-between; padding: 5px 10px 0; font-family: 'Consolas', monospace; font-size: 0.64rem; font-weight: 800; color: var(--muted); }
  .load-footer { margin-top: 6px; display: flex; justify-content: space-between; align-items: center; font-size: 0.72rem; font-weight: 800; color: var(--pink-dark); }

  /* Main Action Buttons */
  .main-actions { display: grid; grid-template-columns: 1.2fr 1fr 0.9fr; gap: 8px; margin-top: 13px; }
  .btn-big { padding: 12px 10px; border-radius: 18px; border: none; font-size: 0.82rem; font-weight: 800; cursor: pointer; transition: transform 0.12s; display: flex; align-items: center; justify-content: center; gap: 4px; }
  .btn-big:active { transform: scale(0.95); }
  .btn-start { background: linear-gradient(135deg, #f87cb0, var(--pink)); color: #fff; box-shadow: 0 6px 16px rgba(236, 77, 134, 0.28); }
  .btn-pause { background: #fef4d1; color: #b45309; border: 1.5px solid #fde39c; }
  .btn-stop  { background: #ffe6eb; color: var(--red); border: 1.5px solid #fecdd7; }

  .engage-actions { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 7px; margin-top: 10px; }
  .btn-engage { width: 100%; padding: 10px 5px; border-radius: 16px; border: 1.5px solid var(--pink-mid); background: #fff; color: var(--pink-dark); font-size: 0.72rem; font-weight: 800; cursor: pointer; box-shadow: 0 4px 10px rgba(236, 77, 134, 0.09); line-height: 1.25; }
  .btn-engage:active { background: var(--pink); color: #fff; }
  .btn-engage.active-syr { background: var(--pink-soft); border-color: var(--pink); }

  .sub-actions { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; margin-top: 8px; }
  .return-btn { width: 100%; padding: 9px 8px; border-radius: 18px; border: 1.5px dashed var(--pink-mid); background: var(--pink-light); color: var(--pink-dark); font-size: 0.73rem; font-weight: 800; cursor: pointer; }
  .return-btn:active { background: var(--pink-soft); }
  .return-btn.disabled-btn { opacity: 0.55; border-color: #d8c4cc; color: var(--muted); }
  .jog5-btn { width: 100%; padding: 9px 8px; border-radius: 18px; border: 1.5px solid var(--border); background: #fffbfd; color: var(--cocoa); font-size: 0.74rem; font-weight: 800; cursor: pointer; }
  .jog5-btn:active { background: var(--pink-soft); color: var(--pink-dark); }
  .full-btn { width: 100%; margin-top: 8px; }

  /* MINI OLED DISPLAY */
  .oled-module {
    width: 100%;
    background: linear-gradient(155deg, #ffffff 0%, #ffedf5 60%, #fbdde9 100%);
    border-radius: 24px; padding: 10px 12px 12px; border: 1.5px solid #f4bdd2;
    box-shadow: 0 10px 22px rgba(236, 77, 134, 0.1), inset 0 1.5px 1px rgba(255, 255, 255, 0.95);
    margin-bottom: 14px;
  }
  .oled-bezel-top { display: flex; justify-content: space-between; align-items: center; padding: 0 5px 7px; font-family: 'Consolas', 'Courier New', monospace; font-size: 0.65rem; font-weight: 800; letter-spacing: 0.8px; color: #b56585; }
  .oled-led-group { display: flex; align-items: center; gap: 6px; }
  .oled-led { width: 7px; height: 7px; border-radius: 50%; background: #10b981; box-shadow: 0 0 7px rgba(16, 185, 129, 0.65); transition: 0.25s; }
  .oled-led.running { background: #ec4d86; box-shadow: 0 0 9px rgba(236, 77, 134, 0.75); animation: ledBlink 0.9s infinite alternate; }
  .oled-led.off { background: #cbd5e1; box-shadow: none; animation: none; }
  @keyframes ledBlink { from { opacity: 0.45; } to { opacity: 1; } }

  .oled-glass {
    position: relative; background: linear-gradient(180deg, #ffffff 0%, #fff8fc 58%, #ffeff6 100%);
    border-radius: 17px; padding: 9px 10px 10px; border: 1.5px solid #f5c8da;
    box-shadow: inset 0 2px 8px rgba(236, 77, 134, 0.07), 0 1px 0 rgba(255, 255, 255, 0.9);
    overflow: hidden; min-height: 150px;
  }
  .oled-glass::before { content: ""; position: absolute; inset: 0; background-image: radial-gradient(rgba(236, 77, 134, 0.04) 1px, transparent 1px); background-size: 4px 4px; pointer-events: none; }
  .oled-glass::after { content: ""; position: absolute; inset: 0; background: linear-gradient(125deg, rgba(255, 255, 255, 0.68) 0%, rgba(255, 255, 255, 0.12) 34%, transparent 50%); pointer-events: none; }
  .oled-glass.standby { background: linear-gradient(180deg, #f7f1f4 0%, #eee4e9 100%); }
  .oled-glass.standby .oled-screen-inner { opacity: 0.22; filter: grayscale(0.9); }
  .oled-poweroff-overlay { display: none; position: absolute; inset: 0; align-items: center; justify-content: center; font-family: 'Consolas', monospace; font-size: 0.88rem; font-weight: 800; letter-spacing: 2px; color: #9e7a89; z-index: 3; }
  .oled-glass.standby .oled-poweroff-overlay { display: flex; }

  .oled-statusbar { position: relative; z-index: 1; display: flex; justify-content: space-between; align-items: center; padding-bottom: 5px; margin-bottom: 6px; border-bottom: 1px dashed #f3b5cc; font-family: 'Consolas', 'Courier New', monospace; font-size: 0.67rem; font-weight: 800; color: var(--pink-dark); }
  .oled-badge-mini { background: #ffe3ef; color: var(--pink-dark); padding: 1px 7px; border-radius: 999px; font-size: 0.63rem; }
  .oled-viewport { position: relative; z-index: 1; display: flex; gap: 7px; align-items: stretch; }
  .oled-rows { flex: 1; display: flex; flex-direction: column; gap: 4px; min-width: 0; }
  .oled-row { display: flex; justify-content: space-between; align-items: center; gap: 6px; padding: 4px 9px; border-radius: 10px; font-family: 'Consolas', 'Courier New', monospace; font-size: 0.72rem; font-weight: 700; color: #5c3a48; cursor: pointer; transition: background 0.14s, color 0.14s; user-select: none; }
  .oled-row:hover { background: rgba(246, 134, 178, 0.14); }
  .oled-row.selected { background: linear-gradient(90deg, #ff85b5 0%, #ec4d86 100%); color: #ffffff; font-weight: 800; box-shadow: 0 3px 10px rgba(236, 77, 134, 0.26); }
  .oled-name { white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .oled-val { flex-shrink: 0; font-size: 0.67rem; color: var(--pink-dark); background: #fff0f6; border: 1px solid #f7c7d9; padding: 1px 7px; border-radius: 999px; }
  .oled-row.selected .oled-val { color: #ffffff; background: rgba(255, 255, 255, 0.24); border-color: rgba(255, 255, 255, 0.35); }
  .oled-scrolltrack { width: 4px; border-radius: 999px; background: #f8d7e4; position: relative; overflow: hidden; flex-shrink: 0; }
  .oled-scrollthumb { position: absolute; left: 0; width: 100%; height: 24%; border-radius: 999px; background: linear-gradient(180deg, #ff85b5, #ec4d86); transition: top 0.18s ease; }

  /* Remote D-Pad */
  .dpad-container { display: flex; flex-direction: column; align-items: center; gap: 10px; }
  .dpad-grid { display: grid; grid-template-columns: repeat(3, 92px); grid-template-rows: repeat(3, 46px); gap: 8px; }
  .d-btn { border-radius: 18px; border: 1.5px solid var(--border); background: var(--pink-light); color: var(--cocoa); font-weight: 800; font-size: 0.78rem; cursor: pointer; transition: 0.12s; user-select: none; }
  .d-btn:active { transform: scale(0.94); background: var(--pink-soft); }
  .d-sel { background: linear-gradient(135deg, #f87cb0, var(--pink)); color: #fff; border: none; box-shadow: 0 5px 14px rgba(236, 77, 134, 0.28); }
  .quick-bar { display: grid; grid-template-columns: 1fr 1fr; gap: 8px; width: 100%; margin-top: 2px; }
  .q-btn { padding: 10px; border-radius: 18px; border: 1.5px solid var(--border); background: #fff; color: var(--cocoa); font-size: 0.76rem; font-weight: 700; cursor: pointer; }
  .q-btn:active { background: var(--pink-soft); }
</style>
</head>
<body>
<div class="app">
  <div id="alertBanner" class="alert-banner">
    <span id="alertMsg">ALERT: Target Volume Completed!</span>
    <button class="alert-close" onclick="sendKey('CLR_ALERT')">OK</button>
  </div>

  <div class="header-bar">
    <div>
      <div class="brand-title">Syringe Pump</div>
      <div class="status-line">
        <span id="statusDot" class="dot"></span>
        <span id="stateBadge">READY (STANDBY)</span>
      </div>
    </div>
    <div class="oled-switch" onclick="sendKey('POWER')">
      <span id="pwrTxt">POWER ON</span>
      <div id="pwrTrack" class="sw-track on"><div class="sw-thumb"></div></div>
    </div>
  </div>

  <!-- CARD 1: LIVE MONITOR + KAWAII SHEEP SYRINGE LOADING -->
  <div class="card">
    <div class="step-title">
      <span>1. Live Monitor & Auto-Load</span>
      <span id="syrBadge" style="color:var(--pink-dark);">Syringe: 5 mL</span>
    </div>

    <div class="monitor-grid">
      <div class="stat-box">
        <div class="stat-lbl">Flow Rate</div>
        <div class="stat-val" id="flowVal">60.0 <small>mL/h</small></div>
        <div class="stat-sub" id="modeVal">Mode: INFUSE</div>
      </div>
      <div class="stat-box">
        <div class="stat-lbl">Delivered Volume</div>
        <div class="stat-val" id="volVal">0.000 <small>/ 2.0 mL</small></div>
        <div class="stat-sub" id="posVal">Origin Pos: 33.65 mm</div>
      </div>
    </div>

    <div class="enc-bar">
      <span>AS5600: <strong id="encAngle">142.5 deg</strong> (<span id="encTurns">2</span> rev)</span>
      <span id="encStat" class="enc-pill">OK</span>
    </div>
    <div class="enc-bar">
      <span>Slip Monitor: <strong id="slipVal">0.0 / 20 deg</strong></span>
      <span id="guardStat" class="enc-pill">GUARD OFF</span>
    </div>

    <!-- SWEET PIANO SHEEP LOADING FRAME + SYRINGE SCALE BAR -->
    <div id="loadWin" class="load-window">
      <div class="load-win-bar">
        <div class="win-dots"><span></span><span></span><span></span></div>
        <div class="load-title-wrap">
          <span id="loadStatusTxt">Ready to Pump</span>
        </div>
        <span id="syrRunPill" class="load-pill">STANDBY</span>
      </div>

      <div class="sheep-track-stage">
        <div id="sheepRider" class="sheep-rider">
          <div class="sheep-bob">
            <span class="cute-fx f1">♥</span>
            <span class="cute-fx f2">✦</span>

            <img id="sheepImg" class="sheep-img" src="sheep.png" alt="Sweet Piano"
                 onerror="this.style.display='none';document.getElementById('sheepSvg').style.display='block';">

            <svg id="sheepSvg" class="sheep-svg" viewBox="0 0 120 112" xmlns="http://www.w3.org/2000/svg">
              <path d="M22 68 C13 64 13 51 22 46 C18 36 27 25 38 26 C44 17 76 17 82 26 C93 25 102 36 98 46 C107 51 107 64 98 68 C104 78 96 92 84 91 C78 97 42 97 36 91 C24 92 16 78 22 68 Z"
                    fill="#ffeff5" stroke="#6f493d" stroke-width="4" stroke-linejoin="round"/>
              <path d="M23 64 C13 71 13 84 21 86 C27 87 31 78 30 70" fill="#ffeff5" stroke="#6f493d" stroke-width="3.8" stroke-linecap="round" stroke-linejoin="round"/>
              <path d="M97 64 C107 71 107 84 99 86 C93 87 89 78 90 70" fill="#ffeff5" stroke="#6f493d" stroke-width="3.8" stroke-linecap="round" stroke-linejoin="round"/>
              <path d="M35 76 C35 66 41 64 47 68 C52 62 68 62 73 68 C79 64 85 66 85 76 C85 88 75 93 60 93 C45 93 35 88 35 76 Z"
                    fill="#ffffff" stroke="#6f493d" stroke-width="3.6" stroke-linejoin="round"/>
              <ellipse cx="42" cy="83" rx="5.2" ry="3.1" fill="#ffc4db" opacity="0.85"/>
              <ellipse cx="78" cy="83" rx="5.2" ry="3.1" fill="#ffc4db" opacity="0.85"/>
              <ellipse cx="45" cy="77" rx="4.2" ry="5.4" fill="#6f493d"/>
              <circle cx="43.8" cy="75.2" r="1.5" fill="#ffffff"/>
              <circle cx="46.3" cy="78.4" r="0.8" fill="#ffffff"/>
              <ellipse cx="75" cy="77" rx="4.2" ry="5.4" fill="#6f493d"/>
              <circle cx="73.8" cy="75.2" r="1.5" fill="#ffffff"/>
              <circle cx="76.3" cy="78.4" r="0.8" fill="#ffffff"/>
              <ellipse cx="60" cy="82.5" rx="3.8" ry="2.6" fill="#ffe26a" stroke="#6f493d" stroke-width="2.2"/>
              <ellipse cx="60" cy="88.5" rx="1.4" ry="2" fill="#6f493d"/>
              <g transform="translate(60, 29)">
                <path d="M-4 -2 C-14 -16 -32 -16 -32 -2 C-32 4 -29 6 -27 8 C-30 11 -30 22 -18 22 C-9 22 -4 14 -2 9 Z"
                      fill="#f59dc4" stroke="#6f493d" stroke-width="3.8" stroke-linejoin="round"/>
                <path d="M4 -2 C14 -16 32 -16 32 -2 C32 4 29 6 27 8 C30 11 30 22 18 22 C9 22 4 14 2 9 Z"
                      fill="#f59dc4" stroke="#6f493d" stroke-width="3.8" stroke-linejoin="round"/>
                <circle cx="-21" cy="-3" r="3" fill="#ffffff"/>
                <circle cx="-13" cy="4" r="2.7" fill="#ffffff"/>
                <circle cx="-22" cy="12" r="2.9" fill="#ffffff"/>
                <circle cx="-11" cy="14" r="2.3" fill="#ffffff"/>
                <circle cx="21" cy="-3" r="3" fill="#ffffff"/>
                <circle cx="13" cy="4" r="2.7" fill="#ffffff"/>
                <circle cx="22" cy="12" r="2.9" fill="#ffffff"/>
                <circle cx="11" cy="14" r="2.3" fill="#ffffff"/>
                <ellipse cx="0" cy="5" rx="5.5" ry="7.2" fill="#f59dc4" stroke="#6f493d" stroke-width="3.6"/>
              </g>
            </svg>
          </div>
        </div>

        <div class="syr-pill-track">
          <div id="syrFill" class="syr-pill-fill"></div>
          <div class="syr-ticks">
            <i class="maj"></i><i></i><i class="maj"></i><i></i><i class="maj"></i>
            <i></i><i class="maj"></i><i></i><i class="maj"></i><i></i><i class="maj"></i>
          </div>
        </div>

        <div class="syr-scale-nums">
          <span id="sc0">0</span>
          <span id="sc1">0.5</span>
          <span id="sc2">1.0</span>
          <span id="sc3">1.5</span>
          <span id="sc4">2.0 mL</span>
        </div>
      </div>

      <div class="load-footer">
        <span id="syrPctTxt">Progress: 0.0%</span>
        <span id="syrEtaTxt">0.000 / 2.0 mL</span>
      </div>
    </div>

    <div class="main-actions">
      <button id="btnStartResume" class="btn-big btn-start" onclick="sendKey('START')">▶ START</button>
      <button class="btn-big btn-pause" onclick="sendKey('PAUSE')">⏸ PAUSE</button>
      <button class="btn-big btn-stop" onclick="sendKey('STOP')">■ STOP</button>
    </div>

    <!-- 3 AUTO-LOAD SYRINGE BUTTONS: 5 mL | 10 mL | 20 mL -->
    <div class="engage-actions">
      <button id="btnEng5"  class="btn-engage" onclick="sendKey('ENG5')">💉 5 mL<br>(33.65mm)</button>
      <button id="btnEng10" class="btn-engage" onclick="sendKey('ENG10')">💉 10 mL<br>(17.02mm)</button>
      <button id="btnEng20" class="btn-engage" onclick="sendKey('ENG20')">💉 20 mL<br>(5.49mm)</button>
    </div>

    <!-- PUSH ALL (5/10mL, SKIP 20mL) + PARK TO ORIGIN -->
    <div class="sub-actions">
      <button id="btnEndPos" class="return-btn" onclick="sendKey('ENDPOS')">⇥ PUSH ALL 5mL (79.03mm)</button>
      <button class="return-btn" onclick="sendKey('PARK')">⌂ PARK ORIGIN (0mm)</button>
    </div>

    <!-- QUICK JOG +/- 5mm -->
    <div class="sub-actions">
      <button class="jog5-btn" onclick="sendKey('JOG5M')">◀ JOG −5mm</button>
      <button class="jog5-btn" onclick="sendKey('JOG5P')">JOG +5mm ▶</button>
    </div>

    <button class="return-btn full-btn" onclick="sendKey('SETORG')">◎ ORIGINAL SET HERE (0.00mm)</button>
  </div>

  <!-- CARD 2: BRIGHT MINI OLED + REMOTE PAD -->
  <div class="card dpad-container">
    <div class="step-title" style="width:100%;margin-bottom:4px;">
      <span>2. Mini oled</span>
      <span>▲/▼: Move • ◀/▶: Edit</span>
    </div>

    <div class="oled-module">
      <div class="oled-bezel-top">
        <div class="oled-led-group">
          <span id="oledLed" class="oled-led"></span>
          <span>OLED MIRROR • 1.3"</span>
        </div>
        <span id="oledIdxTxt">01 / 17</span>
      </div>

      <div id="oledGlass" class="oled-glass" onwheel="onOledWheel(event)">
        <div class="oled-poweroff-overlay">POWER OFF</div>
        <div class="oled-screen-inner">
          <div class="oled-statusbar">
            <span id="oledStatusLeft">Tap:Select | ▲▼:Move</span>
            <span id="oledStatusRight" class="oled-badge-mini">5mL • INF</span>
          </div>
          <div class="oled-viewport">
            <div class="oled-rows" id="menuList"></div>
            <div class="oled-scrolltrack">
              <div id="oledScrollThumb" class="oled-scrollthumb"></div>
            </div>
          </div>
        </div>
      </div>
    </div>

    <div class="dpad-grid">
      <div></div><button class="d-btn" onclick="sendKey('UP')">▲ UP</button><div></div>
      <button class="d-btn" onclick="sendKey('LEFT')">◀ −</button>
      <button class="d-btn d-sel" onclick="sendKey('SELECT')">SELECT</button>
      <button class="d-btn" onclick="sendKey('RIGHT')">+ ▶</button>
      <div></div><button class="d-btn" onclick="sendKey('DOWN')">▼ DOWN</button><div></div>
    </div>
    <div class="quick-bar">
      <button class="q-btn" onclick="sendKey('MODE')">⇄ Switch INF / WDR</button>
      <button class="q-btn" onclick="sendKey('AHOME')">⌂ AS5600 Auto Home</button>
    </div>
  </div>
</div>

<script>
const ITEMS = [
  "1. Start / Resume", "2. Load 5mL", "3. Load 10mL", "4. Load 20mL",
  "5. Push to End", "6. Park Origin", "7. Mode", "8. Flow Rate",
  "9. Target Vol", "10. Syringe Size", "11. Jog 2mm", "12. Jog 5mm",
  "13. Set Origin", "14. Auto Home", "15. Occlusion", "16. Slip Thrs",
  "17. Direction"
];

const MOCK_RATES = [10, 20, 50, 60, 100, 120, 200];
const MOCK_VOLS  = [1.0, 2.0, 3.0, 5.0, 10.0, 20.0];
const MOCK_DATA = {
  stateStr: "READY (STANDBY)", powerOn: true,
  alertOn: false, alertTxt: "ALERT: Target Volume Completed!",
  mode: 0, liveRate: 60.0, setRate: 60.0,
  deliveredMl: 0.0, targetVol: 2.0, progress: 0.0,
  syrName: "5 mL", syrIdx: 2, posMm: 33.65,
  off5: 33.65, off10: 17.02, off20: 5.49,
  end5: 79.03, end10: 77.32,
  encDeg: 142.5, encTurns: 2, encStat: "OK",
  slipDeg: 0.0, slipThrs: 20, guardOn: false,
  cursor: 0,
  vals: [
    "RUN (INF)", "Push 33.65 mm", "Push 17.02 mm", "Push 5.49 mm",
    "End 79.03 mm", "Now 33.65 mm", "INFUSE", "60.0 mL/h",
    "2.0 mL", "5 mL", "Step 2mm (INF)", "Step +/-5mm",
    "Set 0.00 mm", "AS5600 -> Back", "OFF (OK)", "20 deg",
    "NORMAL"
  ]
};

const isLocalPreview = () =>
  location.protocol === 'file:' ||
  location.hostname === '' ||
  location.hostname === '127.0.0.1' ||
  location.hostname === 'localhost' ||
  location.hostname === '[::1]';

let currentCursor = 0;

function sendKey(k) {
  if (isLocalPreview()) {
    if (k === 'POWER') MOCK_DATA.powerOn = !MOCK_DATA.powerOn;
    else if (!MOCK_DATA.powerOn) return;
    else if (k === 'UP') MOCK_DATA.cursor = (MOCK_DATA.cursor + ITEMS.length - 1) % ITEMS.length;
    else if (k === 'DOWN') MOCK_DATA.cursor = (MOCK_DATA.cursor + 1) % ITEMS.length;
    else if (k === 'START') { MOCK_DATA.stateStr = MOCK_DATA.mode ? 'WITHDRAW' : 'INFUSING'; }
    else if (k === 'PAUSE') { MOCK_DATA.stateStr = (MOCK_DATA.stateStr === 'PAUSED') ? 'INFUSING' : 'PAUSED'; }
    else if (k === 'STOP')  { MOCK_DATA.stateStr = 'READY (STANDBY)'; }
    else if (k === 'ENG5')  { MOCK_DATA.syrName = '5 mL';  MOCK_DATA.syrIdx = 2; MOCK_DATA.posMm = MOCK_DATA.off5;  MOCK_DATA.vals[4] = 'End 79.03 mm'; MOCK_DATA.vals[9] = '5 mL'; }
    else if (k === 'ENG10') { MOCK_DATA.syrName = '10 mL'; MOCK_DATA.syrIdx = 3; MOCK_DATA.posMm = MOCK_DATA.off10; MOCK_DATA.vals[4] = 'End 77.32 mm'; MOCK_DATA.vals[9] = '10 mL'; }
    else if (k === 'ENG20') { MOCK_DATA.syrName = '20 mL'; MOCK_DATA.syrIdx = 4; MOCK_DATA.posMm = MOCK_DATA.off20; MOCK_DATA.vals[4] = 'Skip 20mL';    MOCK_DATA.vals[9] = '20 mL'; }
    else if (k === 'ENDPOS') {
      if (MOCK_DATA.syrIdx === 2) MOCK_DATA.posMm = MOCK_DATA.end5;
      else if (MOCK_DATA.syrIdx === 3) MOCK_DATA.posMm = MOCK_DATA.end10;
    }
    else if (k === 'JOG5P') { MOCK_DATA.posMm += 5.0; }
    else if (k === 'JOG5M') { MOCK_DATA.posMm -= 5.0; }
    else if (k === 'PARK')  { MOCK_DATA.posMm = 0.0; }
    else if (k === 'MODE')  {
      MOCK_DATA.mode ^= 1;
      MOCK_DATA.vals[6] = MOCK_DATA.mode ? 'WITHDRAW' : 'INFUSE';
      MOCK_DATA.vals[0] = MOCK_DATA.mode ? 'RUN (WDR)' : 'RUN (INF)';
    }
    else if (k === 'LEFT' || k === 'RIGHT') {
      const dir = (k === 'RIGHT') ? 1 : -1;
      if (MOCK_DATA.cursor === 7) {
        let i = MOCK_RATES.indexOf(MOCK_DATA.setRate);
        i = (i < 0 ? 3 : (i + dir + MOCK_RATES.length) % MOCK_RATES.length);
        MOCK_DATA.setRate = MOCK_DATA.liveRate = MOCK_RATES[i];
        MOCK_DATA.vals[7] = MOCK_DATA.setRate.toFixed(1) + ' mL/h';
      } else if (MOCK_DATA.cursor === 8) {
        let i = MOCK_VOLS.indexOf(MOCK_DATA.targetVol);
        i = (i < 0 ? 1 : (i + dir + MOCK_VOLS.length) % MOCK_VOLS.length);
        MOCK_DATA.targetVol = MOCK_VOLS[i];
        MOCK_DATA.vals[8] = MOCK_DATA.targetVol.toFixed(1) + ' mL';
      } else if (MOCK_DATA.cursor === 6) {
        sendKey('MODE'); return;
      } else if (MOCK_DATA.cursor === 11) {
        MOCK_DATA.posMm += dir * 5.0;
      }
    }
    else if (k === 'SELECT') {
      if (MOCK_DATA.cursor === 0) sendKey('START');
      else if (MOCK_DATA.cursor === 1) sendKey('ENG5');
      else if (MOCK_DATA.cursor === 2) sendKey('ENG10');
      else if (MOCK_DATA.cursor === 3) sendKey('ENG20');
      else if (MOCK_DATA.cursor === 4) sendKey('ENDPOS');
      else if (MOCK_DATA.cursor === 6) sendKey('MODE');
    }
    else if (k === 'CLR_ALERT') MOCK_DATA.alertOn = false;
    renderUI(MOCK_DATA);
    return;
  }
  fetch('/api/key?k=' + k).then(poll);
}

function tapRow(idx) {
  if (isLocalPreview()) {
    if (idx === MOCK_DATA.cursor) sendKey('SELECT');
    else { MOCK_DATA.cursor = idx; renderUI(MOCK_DATA); }
    return;
  }
  if (idx === currentCursor) sendKey('SELECT');
  else fetch('/api/row?i=' + idx).then(poll);
}

function onOledWheel(e) {
  e.preventDefault();
  sendKey(e.deltaY > 0 ? 'DOWN' : 'UP');
}

function setTxt(id, txt) { const el = document.getElementById(id); if (el) el.textContent = txt; }
function setHtml(id, html) { const el = document.getElementById(id); if (el) el.innerHTML = html; }

function renderUI(d) {
  currentCursor = d.cursor;
  const isRunning = d.powerOn && (
    d.stateStr === 'INFUSING' ||
    d.stateStr === 'WITHDRAW' ||
    d.stateStr.indexOf('HOMING') === 0 ||
    d.stateStr.indexOf('LOAD') === 0 ||
    d.stateStr.indexOf('END') === 0 ||
    d.stateStr.indexOf('PARK') === 0 ||
    d.stateStr.indexOf('JOG') === 0
  );

  setTxt('stateBadge', d.stateStr);
  setTxt('syrBadge', `Syringe: ${d.syrName}`);
  const dot = document.getElementById('statusDot');
  if (dot) dot.className = d.powerOn ? 'dot' : 'dot off';
  setTxt('btnStartResume', (d.stateStr === 'PAUSED') ? '▶ RESUME' : '▶ START');

  setHtml('btnEng5',  `💉 5 mL<br>(${d.off5.toFixed(2)}mm)`);
  setHtml('btnEng10', `💉 10 mL<br>(${d.off10.toFixed(2)}mm)`);
  setHtml('btnEng20', `💉 20 mL<br>(${d.off20.toFixed(2)}mm)`);

  const b5 = document.getElementById('btnEng5');
  const b10 = document.getElementById('btnEng10');
  const b20 = document.getElementById('btnEng20');
  if (b5)  b5.className  = 'btn-engage' + (d.syrIdx === 2 ? ' active-syr' : '');
  if (b10) b10.className = 'btn-engage' + (d.syrIdx === 3 ? ' active-syr' : '');
  if (b20) b20.className = 'btn-engage' + (d.syrIdx === 4 ? ' active-syr' : '');

  const btnEnd = document.getElementById('btnEndPos');
  if (btnEnd) {
    if (d.syrIdx === 2) {
      btnEnd.textContent = `⇥ PUSH ALL 5mL (${d.end5.toFixed(2)}mm)`;
      btnEnd.className = 'return-btn';
    } else if (d.syrIdx === 3) {
      btnEnd.textContent = `⇥ PUSH ALL 10mL (${d.end10.toFixed(2)}mm)`;
      btnEnd.className = 'return-btn';
    } else {
      btnEnd.textContent = `⇥ PUSH ALL (Skip ${d.syrName})`;
      btnEnd.className = 'return-btn disabled-btn';
    }
  }

  const ab = document.getElementById('alertBanner');
  if (ab) {
    ab.className = d.alertOn ? 'alert-banner show' : 'alert-banner';
    if (d.alertOn) setTxt('alertMsg', d.alertTxt);
  }

  const shownRate = (d.stateStr === 'INFUSING' || d.stateStr === 'WITHDRAW') ? d.liveRate : d.setRate;
  setHtml('flowVal', `${shownRate.toFixed(1)} <small>mL/h</small>`);
  setTxt('modeVal', `Mode: ${d.mode ? 'WITHDRAW (Pull)' : 'INFUSE (Push)'}`);
  const tStr = d.targetVol > 0 ? d.targetVol.toFixed(1) : 'Limit';
  setHtml('volVal', `${d.deliveredMl.toFixed(3)} <small>/ ${tStr} mL</small>`);
  setTxt('posVal', `Origin Pos: ${d.posMm.toFixed(2)} mm`);

  setTxt('encAngle', `${d.encDeg.toFixed(1)} deg`);
  setTxt('encTurns', d.encTurns);
  setTxt('encStat', d.encStat);
  setTxt('slipVal', `${d.slipDeg.toFixed(1)} / ${d.slipThrs} deg`);
  setTxt('guardStat', d.guardOn ? 'GUARD ON' : 'GUARD OFF');

  const pct = Math.max(0, Math.min(100, d.progress));
  const loadWin = document.getElementById('loadWin');
  if (loadWin) loadWin.className = isRunning ? 'load-window running' : 'load-window';

  setTxt('loadStatusTxt', isRunning ? (d.mode ? 'Withdrawing...' : 'Infusing...') : (d.stateStr === 'PAUSED' ? 'Paused...' : 'Ready to Pump'));
  setTxt('syrRunPill', isRunning ? '● RUNNING' : (d.stateStr === 'PAUSED' ? '⏸ PAUSED' : 'STANDBY'));
  setTxt('syrPctTxt', `Progress: ${pct.toFixed(1)}%`);
  setTxt('syrEtaTxt', `${d.deliveredMl.toFixed(3)} / ${tStr} mL`);

  const fill = document.getElementById('syrFill');
  if (fill) fill.style.width = `${pct.toFixed(1)}%`;

  const rider = document.getElementById('sheepRider');
  if (rider) {
    const clampedLeft = 8 + (pct / 100) * 84;
    rider.style.left = `${clampedLeft.toFixed(1)}%`;
  }

  if (d.targetVol > 0) {
    const v = d.targetVol;
    setTxt('sc0', '0');
    setTxt('sc1', (v * 0.25).toFixed(1));
    setTxt('sc2', (v * 0.50).toFixed(1));
    setTxt('sc3', (v * 0.75).toFixed(1));
    setTxt('sc4', `${v.toFixed(1)} mL`);
  } else {
    setTxt('sc0', '0%'); setTxt('sc1', '25%'); setTxt('sc2', '50%'); setTxt('sc3', '75%'); setTxt('sc4', '100%');
  }

  const trk = document.getElementById('pwrTrack');
  if (trk) trk.className = d.powerOn ? 'sw-track on' : 'sw-track';
  setTxt('pwrTxt', d.powerOn ? 'POWER ON' : 'STANDBY');

  const led = document.getElementById('oledLed');
  if (led) led.className = !d.powerOn ? 'oled-led off' : (isRunning ? 'oled-led running' : 'oled-led');

  const glass = document.getElementById('oledGlass');
  if (glass) glass.className = d.powerOn ? 'oled-glass' : 'oled-glass standby';

  setTxt('oledIdxTxt', `${String(d.cursor + 1).padStart(2, '0')} / ${ITEMS.length}`);
  setTxt('oledStatusLeft', isRunning ? `${d.stateStr} • ${shownRate.toFixed(0)}mL/h` : 'Tap:Select | ▲▼:Move');
  setTxt('oledStatusRight', `${d.syrName.replace(' ', '')} • ${d.mode ? 'WDR' : 'INF'}`);

  const top = Math.max(0, Math.min(d.cursor - 1, ITEMS.length - 4));
  const ml = document.getElementById('menuList');
  if (ml) {
    ml.innerHTML = '';
    for (let i = 0; i < 4; i++) {
      const idx = top + i;
      const div = document.createElement('div');
      div.className = 'oled-row' + (idx === d.cursor ? ' selected' : '');
      div.onclick = () => tapRow(idx);
      div.innerHTML = `<span class="oled-name">${idx === d.cursor ? '▶ ' : '  '}${ITEMS[idx]}</span><span class="oled-val">${d.vals[idx] || ''}</span>`;
      ml.appendChild(div);
    }
  }

  const thumb = document.getElementById('oledScrollThumb');
  if (thumb) {
    const topPct = (top / (ITEMS.length - 4)) * 76;
    thumb.style.top = `${topPct.toFixed(1)}%`;
  }
}

async function poll() {
  if (isLocalPreview()) {
    if (MOCK_DATA.powerOn && (MOCK_DATA.stateStr === 'INFUSING' || MOCK_DATA.stateStr === 'WITHDRAW')) {
      MOCK_DATA.progress = (MOCK_DATA.progress + 1.5) % 100;
      MOCK_DATA.deliveredMl = (MOCK_DATA.targetVol * MOCK_DATA.progress) / 100;
    }
    renderUI(MOCK_DATA);
    return;
  }
  try {
    const r = await fetch('/api/status');
    const d = await r.json();
    renderUI(d);
  } catch (e) {}
}

setInterval(poll, 350);
poll();
</script>
</body>
</html>
)rawliteral";

static void setupWebServer() {
  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  WiFi.softAP(WIFI_SSID, WIFI_PASS);

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });

  server.on("/api/status", HTTP_GET, []() {
    const char* stStr = "READY (STANDBY)";
    if (!powerOn)                    stStr = "POWER OFF (STANDBY)";
    else if (homePhase != HOME_IDLE) stStr = "HOMING (AS5600)";
    else if (state == ST_RUN)        stStr = runIsInfuse ? "INFUSING" : "WITHDRAW";
    else if (state == ST_PAUSED)     stStr = "PAUSED";
    else if (state == ST_JOG)        stStr = jogLabel;
    else if (state == ST_DONE)       stStr = "COMPLETED";

    double dMl = (state == ST_RUN || state == ST_PAUSED)
                   ? stepsToMl(currentDeliveredSteps())
                   : ((state == ST_JOG) ? stepsToMl(labs(Stp::position() - legStartPos)) : lastMl);

    double prog = ((state == ST_RUN || state == ST_PAUSED) && runTarget > 0)
                    ? (100.0 * (double)currentDeliveredSteps() / (double)runTarget)
                    : (state == ST_DONE ? 100.0 : 0.0);

    float encDegSnap, slipSnap;
    int32_t encTurnsSnap;
    portENTER_CRITICAL(&encMux);
    encDegSnap   = as5600AngleDeg;
    encTurnsSnap = as5600Turns;
    slipSnap     = as5600SlipDeg;
    portEXIT_CRITICAL(&encMux);

    char v[IT_COUNT][28];
    for (int i = 0; i < IT_COUNT; i++) itemWebValue(i, v[i], sizeof v[i]);

    char json[2560];
    snprintf(json, sizeof json,
      "{\"stateStr\":\"%s\",\"powerOn\":%s,\"alertOn\":%s,\"alertTxt\":\"%s\","
      "\"mode\":%d,\"liveRate\":%.2f,\"setRate\":%.2f,"
      "\"deliveredMl\":%.3f,\"targetVol\":%.2f,\"progress\":%.1f,"
      "\"syrName\":\"%s\",\"syrIdx\":%d,"
      "\"posMm\":%.2f,\"off5\":%.2f,\"off10\":%.2f,\"off20\":%.2f,"
      "\"end5\":%.2f,\"end10\":%.2f,"
      "\"encDeg\":%.1f,\"encTurns\":%ld,\"encStat\":\"%s\","
      "\"slipDeg\":%.1f,\"slipThrs\":%u,\"guardOn\":%s,"
      "\"cursor\":%d,\"vals\":[\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\",\"%s\"]}",
      stStr, powerOn ? "true" : "false", alertActive ? "true" : "false", alertText,
      cfg.mode, spsToMlh(Stp::speed()), curRate(),
      dMl, cfg.volume, prog,
      SYR[cfg.syringe].name, (int)cfg.syringe,
      posFromOriginMm(), cfg.off5Mm, cfg.off10Mm, cfg.off20Mm,
      cfg.end5Mm, cfg.end10Mm,
      encDegSnap, (long)encTurnsSnap, getAs5600StatusText(),
      slipSnap, cfg.slipThrsDeg, cfg.encGuard ? "true" : "false",
      cursorIdx,
      v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8],
      v[9], v[10], v[11], v[12], v[13], v[14], v[15], v[16]
    );
    server.send(200, "application/json", json);
  });

  server.on("/api/key", HTTP_GET, []() {
    String k = server.arg("k");
    if (k == "POWER" || k == "OLED") evtPowerToggle = true;
    else if (powerOn) {
      if (k == "UP")             evtWebUp = true;
      else if (k == "DOWN")      evtWebDown = true;
      else if (k == "LEFT")      evtWebLeft = true;
      else if (k == "RIGHT")     evtWebRight = true;
      else if (k == "SELECT")    evtWebSel = true;
      else if (k == "START")     startRun(cfg.mode == 0);
      else if (k == "ENG5")      engageSyringe(SYR_IDX_5);
      else if (k == "ENG10")     engageSyringe(SYR_IDX_10);
      else if (k == "ENG20")     engageSyringe(SYR_IDX_20);
      else if (k == "ENDPOS")    moveToEndPos();
      else if (k == "JOG5P")     startMoveMm(5.0, JOG_MM_S);
      else if (k == "JOG5M")     startMoveMm(-5.0, JOG_MM_S);
      else if (k == "PARK")      parkToOrigin();
      else if (k == "SETORG")    setOriginHere();
      else if (k == "AHOME")     startAs5600AutoHome(false);
      else if (k == "PAUSE")     { if (state == ST_RUN) pauseRun(); else if (state == ST_PAUSED) resumeRun(); }
      else if (k == "STOP")      stopRun();
      else if (k == "RETURN")    returnToStart();
      else if (k == "MODE")      { cfg.mode ^= 1; markDirty(); toast(cfg.mode ? "Mode: WITHDRAW" : "Mode: INFUSE"); }
      else if (k == "CLRZERO")   { zeroSet = false; clearAlert(); toast("Zero lock cleared!"); }
      else if (k == "CLR_ALERT") clearAlert();
    }
    server.send(200, "text/plain", "OK");
  });

  server.on("/api/row", HTTP_GET, []() {
    if (powerOn) {
      int idx = server.arg("i").toInt();
      if (idx >= 0 && idx < IT_COUNT) cursorIdx = idx;
    }
    server.send(200, "text/plain", "OK");
  });

  server.begin();
}

// =====================================================================
//  10. SERIAL COMMANDS (USB)
// =====================================================================
static void printStatus() {
  Serial.printf("Config  : STEP/DIR 1/16 | LEAD=%.1fmm | Syr=%s (ID=%.2fmm) | CAL=%.4f\n",
                LEAD_MM, SYR[cfg.syringe].name, syrId(), cfg.cal);
  Serial.printf("Origin  : Pos=%.2f mm | Off5=%.2f | Off10=%.2f | Off20=%.2f mm\n",
                posFromOriginMm(), cfg.off5Mm, cfg.off10Mm, cfg.off20Mm);
  Serial.printf("EndPos  : End5=%.2f mm | End10=%.2f mm (20mL: Skip)\n",
                cfg.end5Mm, cfg.end10Mm);
  Serial.printf("Rate    : INF %.2f | WDR %.2f mL/h | Vol=%.2f mL\n", cfg.rateInf, cfg.rateWd, cfg.volume);
  Serial.printf("AS5600  : %s | Angle=%.1f deg | Guard=%s (SlipThrs=%u deg)\n",
                getAs5600StatusText(), as5600AngleDeg, cfg.encGuard ? "ON" : "OFF", cfg.slipThrsDeg);
  Serial.printf("Button  : IO%d = %d | Web: http://%s\n",
                PIN_BTN_MAIN, digitalRead(PIN_BTN_MAIN), WiFi.softAPIP().toString().c_str());
}

static void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;
  String cmd = line, arg = "";
  int sp = line.indexOf(' ');
  if (sp > 0) { cmd = line.substring(0, sp); arg = line.substring(sp + 1); arg.trim(); }
  cmd.toUpperCase();
  float v = arg.toFloat();
  if (state == ST_DONE) { clearAlert(); state = ST_IDLE; }

  if (cmd == "STATUS" || cmd == "ENC") printStatus();
  else if (cmd == "LOAD5")    engageSyringe(SYR_IDX_5);
  else if (cmd == "LOAD10")   engageSyringe(SYR_IDX_10);
  else if (cmd == "LOAD20")   engageSyringe(SYR_IDX_20);
  else if (cmd == "ENDPOS")   moveToEndPos();
  else if (cmd == "JOG5+" || cmd == "JOG5") startMoveMm(5.0, JOG_MM_S);
  else if (cmd == "JOG5-")    startMoveMm(-5.0, JOG_MM_S);
  else if (cmd == "PARK")     parkToOrigin();
  else if (cmd == "SETORG")   setOriginHere();
  else if (cmd == "SETOFF5")  { cfg.off5Mm  = (float)posFromOriginMm(); saveSettings(); Serial.printf("# Saved Off5 here = %.2f mm\n", cfg.off5Mm); }
  else if (cmd == "SETEND5")  { cfg.end5Mm  = (float)posFromOriginMm(); saveSettings(); Serial.printf("# Saved End5 here = %.2f mm\n", cfg.end5Mm); }
  else if (cmd == "SETOFF10") { cfg.off10Mm = (float)posFromOriginMm(); saveSettings(); Serial.printf("# Saved Off10 here = %.2f mm\n", cfg.off10Mm); }
  else if (cmd == "SETEND10") { cfg.end10Mm = (float)posFromOriginMm(); saveSettings(); Serial.printf("# Saved End10 here = %.2f mm\n", cfg.end10Mm); }
  else if (cmd == "OFF5")     {
    if (v >= 0.0f && v <= 80.0f && arg.length() > 0) { cfg.off5Mm = v; saveSettings(); Serial.printf("# Offset 5mL = %.2f mm\n", cfg.off5Mm); }
    else Serial.printf("# Current 5mL Offset = %.2f mm (usage: OFF5 33.65)\n", cfg.off5Mm);
  }
  else if (cmd == "OFF10")    {
    if (v >= 0.0f && v <= 80.0f && arg.length() > 0) { cfg.off10Mm = v; saveSettings(); Serial.printf("# Offset 10mL = %.2f mm\n", cfg.off10Mm); }
    else Serial.printf("# Current 10mL Offset = %.2f mm (usage: OFF10 17.02)\n", cfg.off10Mm);
  }
  else if (cmd == "OFF20")    {
    if (v >= 0.0f && v <= 80.0f && arg.length() > 0) { cfg.off20Mm = v; saveSettings(); Serial.printf("# Offset 20mL = %.2f mm\n", cfg.off20Mm); }
    else Serial.printf("# Current 20mL Offset = %.2f mm (usage: OFF20 5.49)\n", cfg.off20Mm);
  }
  else if (cmd == "END5")     {
    if (v >= 10.0f && v <= 120.0f && arg.length() > 0) { cfg.end5Mm = v; saveSettings(); Serial.printf("# EndPos 5mL = %.2f mm\n", cfg.end5Mm); }
    else Serial.printf("# Current 5mL EndPos = %.2f mm (usage: END5 79.03)\n", cfg.end5Mm);
  }
  else if (cmd == "END10")    {
    if (v >= 10.0f && v <= 120.0f && arg.length() > 0) { cfg.end10Mm = v; saveSettings(); Serial.printf("# EndPos 10mL = %.2f mm\n", cfg.end10Mm); }
    else Serial.printf("# Current 10mL EndPos = %.2f mm (usage: END10 77.32)\n", cfg.end10Mm);
  }
  else if (cmd == "AHOME")    startAs5600AutoHome(arg.startsWith("E") || arg.startsWith("e"));
  else if (cmd == "ENCGUARD") {
    cfg.encGuard ^= 1; saveSettings();
    Serial.printf("AS5600 Occlusion Guard: %s (MaxSlip=%u deg)\n", cfg.encGuard ? "ON" : "OFF", cfg.slipThrsDeg);
  }
  else if (cmd == "SLIP")     {
    int deg = (int)v;
    if (deg >= 10 && deg <= 60) { cfg.slipThrsDeg = (uint8_t)deg; saveSettings(); Serial.printf("Slip Threshold = %u deg\n", cfg.slipThrsDeg); }
    else Serial.printf("Current Slip = %u deg (usage: SLIP 10..60)\n", cfg.slipThrsDeg);
  }
  else if (cmd == "CAL")      {
    if (v > 0.5f && v < 2.0f) { cfg.cal = v; saveSettings(); Serial.printf("# Saved CAL = %.4f\n", cfg.cal); }
    else Serial.printf("# Current CAL = %.4f (usage: CAL 0.5..2.0)\n", cfg.cal);
  }
  else if (cmd == "CLRZERO")  { zeroSet = false; clearAlert(); toast("Zero lock cleared"); }
  else if (cmd == "BTNDBG")   { btnDebugEn = !btnDebugEn; Serial.printf("Button Log: %s\n", btnDebugEn ? "ON" : "OFF"); }
  else if (cmd == "POWER" || cmd == "OLED") togglePower();
  else if (cmd == "PAUSE")    pauseRun();
  else if (cmd == "RESUME")   resumeRun();
  else if (cmd == "RETURN" || cmd == "HOME") returnToStart();
  else if (cmd == "RATE")     { cfg.rateInf = constrain(v, 0.001f, maxRateMlh()); markDirty(); printStatus(); }
  else if (cmd == "WRATE")    { cfg.rateWd  = constrain(v, 0.001f, maxRateMlh()); markDirty(); printStatus(); }
  else if (cmd == "VOL")      { cfg.volume = v < 0 ? 0 : v; markDirty(); printStatus(); }
  else if (cmd == "SYR")      { int n = (int)v; if (n >= 0 && n < N_SYR) { cfg.syringe = n; clampRates(); markDirty(); printStatus(); } }
  else if (cmd == "INF" || cmd == "WDR") {
    bool inf = (cmd == "INF");
    float a = 0, b = 0;
    int n = sscanf(arg.c_str(), "%f %f", &a, &b);
    if (n >= 1 && a > 0) { (inf ? cfg.rateInf : cfg.rateWd) = constrain(a, 0.001f, maxRateMlh()); markDirty(); }
    if (n >= 2 && b >= 0) { cfg.volume = b; markDirty(); }
    cfg.mode = inf ? 0 : 1;
    startRun(inf);
  }
  else if (cmd == "JOG") {
    float mm = 0, sp = JOG_MM_S;
    if (sscanf(arg.c_str(), "%f %f", &mm, &sp) >= 1) startMoveMm(mm, sp);
  }
  else if (cmd == "REV")  { cfg.dirRev ^= 1; applyDir(); markDirty(); Serial.println("Direction reversed."); }
  else if (cmd == "STOP") stopRun();
  else Serial.println("Cmds: LOAD5/10/20 | ENDPOS | JOG5+ | JOG5- | PARK | SETORG | SETOFF5/END5/OFF10/END10 | OFF5/10/20 x | END5/10 x | CAL x | INF | WDR | STOP | STATUS");
}

static void handleSerial() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') { handleCommand(line); line = ""; }
    else if (line.length() < 64) line += c;
  }
}

// =====================================================================
//  11. SETUP & MAIN LOOP (RUNNING ON CORE 1)
// =====================================================================
void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);

  pinMode(PIN_MS1, OUTPUT); digitalWrite(PIN_MS1, HIGH);
  pinMode(PIN_MS2, OUTPUT); digitalWrite(PIN_MS2, HIGH);

  prefs.begin("pump", false);
  loadSettings();
  Stp::begin();
  clampRates();

  xTaskCreatePinnedToCore(uiSensorTaskCore0, "oled_as5600_c0", 6144, nullptr, 2, nullptr, 0);

  setupWebServer();
  delay(100);
  initButtons();

  Serial.println("=== SYRINGE PUMP AUTO-LOAD 5/10/20mL + END-POS + JOG 5mm READY ===");
  printStatus();
}

void loop() {
  uint32_t now = millis();
  server.handleClient();
  pollButtons(now);
  handleUI();
  handleSerial();
  if (powerOn) {
    supervise(now);
    if (dirty && state != ST_RUN && state != ST_JOG && now - lastChangeMs > 2000) saveSettings();
  }
  delay(2);
}