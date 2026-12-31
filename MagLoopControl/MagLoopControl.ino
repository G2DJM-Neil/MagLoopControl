// =========================================================================
// MagLoopControl.ino - Automated Magnetic Loop Antenna Controller
// Copyright (c) 2026 G2DJM. All rights reserved.
// Hardware: ESP32-2432S028 (CYD) + Leadshine DM422C + NanoVNA V2.2
// =========================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <Update.h>
#include <Preferences.h>
#define LGFX_USE_V1
#include <LovyanGFX.hpp>

#define FW_VERSION "v1.2.0"
#define FW_AUTHOR  "G2DJM"

// Defined at top of file so Arduino's auto-prototype generator sees Rect immediately
struct Rect { int x, y, w, h; };

// =========================================================================
// 1. DEFAULT WIFI AP & HARDWARE CONSTANTS
// =========================================================================
const char* AP_SSID   = "MagLoop-AP";
const char* AP_PASS   = "magloop123"; // Min 8 chars for WPA2
const char* MDNS_NAME = "motorcontrol"; // http://motorcontrol.local
const int   MAX_WIFI_SLOTS = 3;

// 2-USB ESP32-2432S028 + 74HCT32 + Leadshine DM422C Pins
const int PUL_PIN = 26;  // P3 Pin 3 (isolated IO22 pad bridged to GPIO 26)
const int DIR_PIN = 22;  // CN1 IO22
const int ENA_PIN = 27;  // CN1 IO27

// Pulse half-period limits in microseconds (Controls max/min RPM)
const uint32_t MAX_HALF_PERIOD_US = 2500; // 1% speed   (200 Hz)
const uint32_t MIN_HALF_PERIOD_US = 180;  // 100% speed (2.77 kHz)

// =========================================================================
// 2. LOVYANGFX DISPLAY & TOUCH DRIVER (2-USB CYD ST7789 + XPT2046)
// =========================================================================
class LGFX : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Light_PWM     _light_instance;
  lgfx::Touch_XPT2046 _touch_instance;

public:
  LGFX(void) {
    { // Display SPI Bus (HSPI)
      auto cfg = _bus_instance.config();
      cfg.spi_host    = HSPI_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 40000000;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = true;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;
      cfg.pin_sclk    = 14;
      cfg.pin_mosi    = 13;
      cfg.pin_miso    = 12;
      cfg.pin_dc      = 2;
      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }
    { // Display Panel (ST7789 240x320)
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = 15;
      cfg.pin_rst          = -1;
      cfg.pin_busy         = -1;
      cfg.panel_width      = 240;
      cfg.panel_height     = 320;
      cfg.offset_x         = 0;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 0;
      cfg.dummy_read_pixel = 8;
      cfg.dummy_read_bits  = 1;
      cfg.readable         = true;
      cfg.invert           = false;
      cfg.rgb_order        = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = false;
      _panel_instance.config(cfg);
    }
    { // Backlight Control (GPIO 21)
      auto cfg = _light_instance.config();
      cfg.pin_bl      = 21;
      cfg.invert      = false;
      cfg.freq        = 44100;
      cfg.pwm_channel = 7;
      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }
    { // Touch Controller (XPT2046) - X-axis flipped for portrait rotation
      auto cfg = _touch_instance.config();
      cfg.x_min           = 3800;
      cfg.x_max           = 200;
      cfg.y_min           = 200;
      cfg.y_max           = 3800;
      cfg.pin_int         = 36;
      cfg.bus_shared      = false;
      cfg.offset_rotation = 0;
      cfg.spi_host        = VSPI_HOST;
      cfg.freq            = 1000000;
      cfg.pin_sclk        = 25;
      cfg.pin_mosi        = 32;
      cfg.pin_miso        = 39;
      cfg.pin_cs          = 33;
      _touch_instance.config(cfg);
      _panel_instance.setTouch(&_touch_instance);
    }
    setPanel(&_panel_instance);
  }
};

LGFX tft;
WebServer server(80);
Preferences prefs;

// =========================================================================
// 3. SHARED MOTION STATE, CONFIG, PRESETS & WIFI SLOTS
// =========================================================================
enum RunMode { MODE_STOPPED, MODE_CONTINUOUS, MODE_JOG, MODE_ANGLE, MODE_GOTO };

volatile RunMode currentMode          = MODE_STOPPED;
volatile bool    pulseHigh            = false;
volatile long    stepsRemaining       = 0;
volatile long    currentStep          = 0;
volatile int8_t  stepDirSign          = 1;     // +1 = FWD (Freq-), -1 = BWD (Freq+)
volatile bool    motorEnabled         = true;  // true = LOCKED (ENA HIGH with +5V OPTO)
volatile bool    antennaMode          = false; // true = Antenna (Freq-/Freq+, auto power-off)
volatile bool    uiDirty              = true;
volatile bool    posDirtySave         = false;
volatile bool    pendingBacklashFinal = false;
volatile long    backlashTargetStep   = 0;

// Configurable tuning parameters (persisted in Preferences)
long stepsPerRev   = 1600;
long backlashSteps = 40;
bool limitsEnabled = false;
long minStepLimit  = -5000;
long maxStepLimit  = 5000;
bool invertFreqDir = true; // true: -steps = Freq+ (your setup), false: +steps = Freq+
long atPosTol      = 10;   // v1.2.0: AT POS highlight tolerance in steps

// Editable micro-nudge values (defaults: 50 and 200 steps)
long nudgeValA     = 50;
long nudgeValB     = 200;

// Wi-Fi credentials (persisted in Preferences)
String wifiSSID[MAX_WIFI_SLOTS];
String wifiPASS[MAX_WIFI_SLOTS];
bool   isAPMode = false;

// 8 Editable Band Presets (custom name + steps + frequency in MHz)
const int NUM_BANDS = 8;
const char* DEFAULT_NAMES[NUM_BANDS] = { "40m", "30m", "20m", "17m", "15m", "12m", "10m", "6m" };
const float DEFAULT_FREQS[NUM_BANDS] = { 7.074f, 10.136f, 14.074f, 18.100f, 21.074f, 24.915f, 28.074f, 50.313f };
const float DEFAULT_EDGE_LO[NUM_BANDS] = { 7.000f, 10.100f, 14.000f, 18.068f, 21.000f, 24.890f, 28.000f, 50.000f };
const float DEFAULT_EDGE_HI[NUM_BANDS] = { 7.200f, 10.150f, 14.350f, 18.168f, 21.450f, 24.990f, 29.700f, 52.000f };

String presetNames[NUM_BANDS];
bool   presetValid[NUM_BANDS]   = { false };
long   presetSteps[NUM_BANDS]   = { 0 };
float  presetFreqMHz[NUM_BANDS] = { 7.074f, 10.136f, 14.074f, 18.100f, 21.074f, 24.915f, 28.074f, 50.313f };

// v1.2.0: 2-Point Band Tuning Edge Calibration (persisted in Preferences)
float  edgeLoFreq[NUM_BANDS];
long   edgeLoStep[NUM_BANDS] = { 0 };
bool   edgeLoValid[NUM_BANDS] = { false };
float  edgeHiFreq[NUM_BANDS];
long   edgeHiStep[NUM_BANDS] = { 0 };
bool   edgeHiValid[NUM_BANDS] = { false };

// CYD 2-page & confirmation overlay state
int  currentPage    = 0;     // 0 = TUNE/BANDS, 1 = MOTOR/CAL
bool setPickMode    = false; // true = waiting for user to pick a band to save
int  confirmBandIdx = -1;    // >= 0 = showing CONFIRM / CANCEL overlay for this band
bool confirmZero    = false; // true = showing ZERO HOME confirmation overlay

bool contDirFwd     = true;
int  contSpeedPct   = 75;
int  jogSpeedPct    = 50;
int  angleSpeedPct  = 50;
int  gotoSpeedPct   = 80;
int  targetAngleDeg = 90;
String ipText       = "Offline";
String statusToast  = "";
uint32_t toastUntil = 0;

hw_timer_t *stepTimer = NULL;
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

void showToast(const String &msg, uint32_t durationMs = 1500) {
  statusToast = msg;
  toastUntil = millis() + durationMs;
  uiDirty = true;
}

int stepDownValue(int val, int minVal = 1) {
  if (val <= 5) return max(minVal, val - 1);
  return max(5, val - 5);
}

int stepUpValue(int val, int maxVal) {
  if (val < 5) return min(maxVal, val + 1);
  return min(maxVal, val + 5);
}

uint32_t speedPctToHalfPeriodUs(int pct) {
  pct = constrain(pct, 1, 100);
  float norm = (100 - pct) / 99.0f;
  return MIN_HALF_PERIOD_US + (uint32_t)((MAX_HALF_PERIOD_US - MIN_HALF_PERIOD_US) * norm * norm);
}

// =========================================================================
// 4. HARDWARE STEP TIMER ISR (WITH SOFT LIMITS & ANTI-BACKLASH)
// =========================================================================
void IRAM_ATTR onStepTimer() {
  portENTER_CRITICAL_ISR(&timerMux);
  if (currentMode == MODE_STOPPED) {
    digitalWrite(PUL_PIN, LOW);
    pulseHigh = false;
    portEXIT_CRITICAL_ISR(&timerMux);
    return;
  }

  if (limitsEnabled && !pendingBacklashFinal) {
    long nextStep = currentStep + stepDirSign;
    if ((stepDirSign > 0 && nextStep > maxStepLimit) ||
        (stepDirSign < 0 && nextStep < minStepLimit)) {
      currentMode = MODE_STOPPED;
      stepsRemaining = 0;
      digitalWrite(PUL_PIN, LOW);
      pulseHigh = false;
      posDirtySave = true;
      if (antennaMode) {
        motorEnabled = false;
        digitalWrite(ENA_PIN, LOW);
      }
      uiDirty = true;
      portEXIT_CRITICAL_ISR(&timerMux);
      return;
    }
  }

  pulseHigh = !pulseHigh;
  digitalWrite(PUL_PIN, pulseHigh ? HIGH : LOW);

  if (!pulseHigh) {
    currentStep += stepDirSign;

    if (currentMode == MODE_ANGLE || currentMode == MODE_GOTO) {
      if (stepsRemaining > 0) {
        stepsRemaining--;
      }
      if (stepsRemaining <= 0) {
        currentMode = MODE_STOPPED;
        if (pendingBacklashFinal) {
          uiDirty = true;
        } else {
          posDirtySave = true;
          if (antennaMode) {
            motorEnabled = false;
            digitalWrite(ENA_PIN, LOW);
          }
          uiDirty = true;
        }
      }
    }
  }
  portEXIT_CRITICAL_ISR(&timerMux);
}

void applyTimerSpeed(int speedPct) {
  uint32_t halfUs = speedPctToHalfPeriodUs(speedPct);
  timerAlarm(stepTimer, halfUs, true, 0);
}

void saveCurrentStep() {
  long s;
  portENTER_CRITICAL(&timerMux);
  s = currentStep;
  portEXIT_CRITICAL(&timerMux);
  prefs.putLong("curStep", s);
}

void zeroPosition() {
  portENTER_CRITICAL(&timerMux);
  currentStep = 0;
  portEXIT_CRITICAL(&timerMux);
  prefs.putLong("curStep", 0);
  showToast("HOME SET (0)");
}

void saveBandPreset(int idx, float freqMHz = -1.0f, const String &name = "") {
  if (idx < 0 || idx >= NUM_BANDS) return;
  long s;
  portENTER_CRITICAL(&timerMux);
  s = currentStep;
  portEXIT_CRITICAL(&timerMux);
  presetSteps[idx] = s;
  presetValid[idx] = true;
  if (name.length() > 0) {
    String clean = name;
    clean.trim();
    if (clean.length() > 10) clean = clean.substring(0, 10);
    presetNames[idx] = clean;
    prefs.putString((String("bN_") + idx).c_str(), clean);
  }
  if (freqMHz > 0.0f) {
    presetFreqMHz[idx] = freqMHz;
    prefs.putFloat((String("bF_") + idx).c_str(), freqMHz);
  }
  prefs.putLong((String("bS_") + idx).c_str(), s);
  prefs.putBool((String("bV_") + idx).c_str(), true);
  showToast(presetNames[idx] + " SAVED: " + String(s));
}

void applyMotorEnable() {
  portENTER_CRITICAL(&timerMux);
  digitalWrite(ENA_PIN, motorEnabled ? HIGH : LOW);
  if (!motorEnabled) {
    currentMode = MODE_STOPPED;
    stepsRemaining = 0;
    pendingBacklashFinal = false;
    digitalWrite(PUL_PIN, LOW);
    pulseHigh = false;
    posDirtySave = true;
  }
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void setAntennaMode(bool enabled) {
  antennaMode = enabled;
  prefs.putBool("antMode", antennaMode);
  if (antennaMode && currentMode == MODE_STOPPED) {
    motorEnabled = false;
    applyMotorEnable();
  }
  uiDirty = true;
}

void stopMotor() {
  portENTER_CRITICAL(&timerMux);
  currentMode = MODE_STOPPED;
  stepsRemaining = 0;
  pendingBacklashFinal = false;
  digitalWrite(PUL_PIN, LOW);
  pulseHigh = false;
  posDirtySave = true;
  if (antennaMode) {
    motorEnabled = false;
    digitalWrite(ENA_PIN, LOW);
  }
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startContinuous(bool forward) {
  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  contDirFwd = forward;
  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(contSpeedPct);
  portENTER_CRITICAL(&timerMux);
  pendingBacklashFinal = false;
  stepDirSign = forward ? 1 : -1;
  currentMode = MODE_CONTINUOUS;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startJog(bool forward) {
  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(jogSpeedPct);
  portENTER_CRITICAL(&timerMux);
  pendingBacklashFinal = false;
  stepDirSign = forward ? 1 : -1;
  currentMode = MODE_JOG;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void startAngleMove(bool forward) {
  long steps = (long)round((targetAngleDeg / 360.0) * stepsPerRev);
  if (steps <= 0) return;

  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(angleSpeedPct);
  portENTER_CRITICAL(&timerMux);
  pendingBacklashFinal = false;
  stepDirSign = forward ? 1 : -1;
  stepsRemaining = steps;
  currentMode = MODE_ANGLE;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void nudgeSteps(long deltaSteps) {
  if (deltaSteps == 0) return;
  bool forward = (deltaSteps > 0);
  long steps = abs(deltaSteps);

  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }
  digitalWrite(DIR_PIN, forward ? LOW : HIGH);
  applyTimerSpeed(jogSpeedPct);
  portENTER_CRITICAL(&timerMux);
  pendingBacklashFinal = false;
  stepDirSign = forward ? 1 : -1;
  stepsRemaining = steps;
  currentMode = MODE_ANGLE;
  portEXIT_CRITICAL(&timerMux);
  uiDirty = true;
}

void goToStep(long target) {
  if (limitsEnabled) {
    target = constrain(target, minStepLimit, maxStepLimit);
  }
  long cur;
  portENTER_CRITICAL(&timerMux);
  cur = currentStep;
  portEXIT_CRITICAL(&timerMux);

  long delta = target - cur;
  if (delta == 0) {
    showToast("AT TARGET");
    return;
  }

  if (!motorEnabled) {
    motorEnabled = true;
    applyMotorEnable();
  }

  if (delta > 0 || backlashSteps <= 0) {
    bool forward = (delta > 0);
    digitalWrite(DIR_PIN, forward ? LOW : HIGH);
    applyTimerSpeed(gotoSpeedPct);
    portENTER_CRITICAL(&timerMux);
    pendingBacklashFinal = false;
    stepDirSign = forward ? 1 : -1;
    stepsRemaining = abs(delta);
    currentMode = MODE_GOTO;
    portEXIT_CRITICAL(&timerMux);
  } else {
    long overshootSteps = abs(delta) + backlashSteps;
    digitalWrite(DIR_PIN, HIGH);
    applyTimerSpeed(gotoSpeedPct);
    portENTER_CRITICAL(&timerMux);
    pendingBacklashFinal = true;
    backlashTargetStep = target;
    stepDirSign = -1;
    stepsRemaining = overshootSteps;
    currentMode = MODE_GOTO;
    portEXIT_CRITICAL(&timerMux);
  }
  uiDirty = true;
}

void recallBandPreset(int idx) {
  if (idx < 0 || idx >= NUM_BANDS) return;
  if (!presetValid[idx]) {
    showToast(presetNames[idx] + " EMPTY");
    return;
  }
  goToStep(presetSteps[idx]);
}

// =========================================================================
// 5. 2-PAGE COMPACT TOUCHSCREEN UI (240x320 PORTRAIT, 8 BANDS) - (c) G2DJM
// =========================================================================
const Rect BTN_MODE_TOG   = { 134,   2,  46, 20 };
const Rect BTN_TAB_BANDS  = {   4,  26, 114, 24 };
const Rect BTN_TAB_MOTOR  = { 122,  26, 114, 24 };

const Rect BTN_BAND[NUM_BANDS] = {
  {   8,  68, 108, 32 }, { 124,  68, 108, 32 },
  {   8, 104, 108, 32 }, { 124, 104, 108, 32 },
  {   8, 140, 108, 32 }, { 124, 140, 108, 32 },
  {   8, 176, 108, 32 }, { 124, 176, 108, 32 }
};
const Rect BTN_P1_JOG_FWD = {   8, 214, 108, 32 };
const Rect BTN_P1_JOG_BWD = { 124, 214, 108, 32 };
const Rect BTN_NUDGE_M5   = {   8, 252,  52, 26 };
const Rect BTN_NUDGE_M1   = {  64, 252,  52, 26 };
const Rect BTN_NUDGE_P1   = { 124, 252,  52, 26 };
const Rect BTN_NUDGE_P5   = { 180, 252,  52, 26 };
const Rect BTN_SET_BAND   = {   8, 284, 224, 30 };

const Rect BTN_CONF_YES   = {  12, 168, 104, 42 };
const Rect BTN_CONF_NO    = { 124, 168, 104, 42 };

const Rect BTN_CONT_FWD   = {   8,  70,  70, 34 };
const Rect BTN_CONT_BWD   = {  85,  70,  70, 34 };
const Rect BTN_STOP       = { 162,  70,  70, 34 };
const Rect BTN_CONT_DEC   = { 154, 110,  36, 26 };
const Rect BTN_CONT_INC   = { 196, 110,  36, 26 };

const Rect BTN_ANG_DEC    = {   8, 162,  34, 32 };
const Rect BTN_ANG_INC    = { 100, 162,  34, 32 };
const Rect BTN_ANG_FWD    = { 140, 162,  44, 32 };
const Rect BTN_ANG_BWD    = { 188, 162,  44, 32 };

const Rect BTN_JOG_DEC    = { 154, 214,  36, 26 };
const Rect BTN_JOG_INC    = { 196, 214,  36, 26 };

const Rect BTN_ZERO_HOME  = {   8, 264, 108, 42 };
const Rect BTN_ENABLE     = { 124, 264, 108, 42 };

bool hitTest(const Rect &r, int tx, int ty) {
  return (tx >= r.x && tx <= (r.x + r.w) && ty >= r.y && ty <= (r.y + r.h));
}

void drawButton(const Rect &r, const char* label, uint16_t bg, uint16_t fg = TFT_WHITE, uint8_t font = 2) {
  tft.fillRoundRect(r.x, r.y, r.w, r.h, 5, bg);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 5, 0x528A);
  tft.setTextColor(fg, bg);
  tft.setTextDatum(MC_DATUM);
  tft.setTextSize(1);
  tft.drawString(label, r.x + r.w / 2, r.y + r.h / 2, font);
}

void drawBandTile(int idx, long curStepCopy) {
  const Rect &r = BTN_BAND[idx];
  bool isAtPos = presetValid[idx] && (abs(curStepCopy - presetSteps[idx]) <= atPosTol);
  uint16_t bg = setPickMode ? 0xB400 : (isAtPos ? 0x04A0 : (presetValid[idx] ? 0x1C9F : 0x2124));
  uint16_t border = setPickMode ? 0xFFE0 : (isAtPos ? 0x4DE8 : 0x528A);

  tft.fillRoundRect(r.x, r.y, r.w, r.h, 5, bg);
  tft.drawRoundRect(r.x, r.y, r.w, r.h, 5, border);

  tft.setTextDatum(TC_DATUM);
  tft.setTextColor(TFT_WHITE, bg);
  String title = isAtPos ? (presetNames[idx] + " *") : presetNames[idx];
  tft.drawString(title.c_str(), r.x + r.w / 2, r.y + 4, 2);

  tft.setTextDatum(BC_DATUM);
  if (presetValid[idx]) {
    tft.setTextColor(setPickMode ? TFT_WHITE : (isAtPos ? 0xD7FD : 0xFFE0), bg);
    tft.drawString((String(presetFreqMHz[idx], 3) + (isAtPos ? " AT" : " MHz")).c_str(), r.x + r.w / 2, r.y + r.h - 2, 1);
  } else {
    tft.setTextColor(0x9CD3, bg);
    tft.drawString(setPickMode ? "Save here" : "-- not set", r.x + r.w / 2, r.y + r.h - 2, 1);
  }
}

void drawUI() {
  const char* lblFwd      = antennaMode ? "Freq-" : "FWD";
  const char* lblBwd      = antennaMode ? "Freq+" : "BWD";
  const char* lblShortFwd = antennaMode ? "Frq-"  : "FWD";
  const char* lblShortBwd = antennaMode ? "Frq+"  : "BWD";

  long curStepCopy;
  portENTER_CRITICAL(&timerMux);
  curStepCopy = currentStep;
  portEXIT_CRITICAL(&timerMux);

  tft.startWrite();
  tft.fillScreen(0x10A2);

  // Header bar
  tft.fillRect(0, 0, 240, 23, 0x0841);
  tft.setTextDatum(ML_DATUM);
  tft.setTextColor(isAPMode ? 0xFFE0 : 0xAD55, 0x0841);
  tft.drawString(ipText, 6, 11, 1);
  drawButton(BTN_MODE_TOG, antennaMode ? "ANT" : "GEN", antennaMode ? 0xB400 : 0x039B, TFT_WHITE, 1);
  tft.setTextDatum(MR_DATUM);
  tft.setTextColor(motorEnabled ? 0xF800 : 0x07E0, 0x0841);
  tft.drawString(motorEnabled ? "LOCKED" : "FREE", 234, 11, 1);

  drawButton(BTN_TAB_BANDS, "TUNE / BANDS", currentPage == 0 ? 0x039B : 0x2124, TFT_WHITE, 1);
  drawButton(BTN_TAB_MOTOR, "MOTOR / CAL",  currentPage == 1 ? 0x039B : 0x2124, TFT_WHITE, 1);

  if (currentPage == 0) {
    tft.setTextDatum(TL_DATUM);
    if (statusToast.length() > 0 && millis() < toastUntil) {
      tft.setTextColor(0x07E0, 0x10A2);
      tft.drawString(statusToast, 8, 54, 1);
    } else if (setPickMode) {
      tft.setTextColor(0xFFE0, 0x10A2);
      tft.drawString("SELECT BAND TO SAVE POS " + String(curStepCopy), 8, 54, 1);
    } else {
      tft.setTextColor(0xFFE0, 0x10A2);
      tft.drawString("Pos: " + String(curStepCopy) + " st", 8, 54, 1);
    }

    for (int i = 0; i < NUM_BANDS; i++) {
      drawBandTile(i, curStepCopy);
    }

    drawButton(BTN_P1_JOG_FWD, (String(lblFwd) + " (HOLD)").c_str(), (currentMode == MODE_JOG && stepDirSign > 0) ? 0x04BF : 0x2124, TFT_WHITE, 1);
    drawButton(BTN_P1_JOG_BWD, (String(lblBwd) + " (HOLD)").c_str(), (currentMode == MODE_JOG && stepDirSign < 0) ? 0x04BF : 0x2124, TFT_WHITE, 1);

    drawButton(BTN_NUDGE_M5, ("-" + String(nudgeValB) + "st").c_str(), 0x2965, TFT_WHITE, 1);
    drawButton(BTN_NUDGE_M1, ("-" + String(nudgeValA) + "st").c_str(), 0x2965, TFT_WHITE, 1);
    drawButton(BTN_NUDGE_P1, ("+" + String(nudgeValA) + "st").c_str(), 0x2965, TFT_WHITE, 1);
    drawButton(BTN_NUDGE_P5, ("+" + String(nudgeValB) + "st").c_str(), 0x2965, TFT_WHITE, 1);

    if (setPickMode) {
      drawButton(BTN_SET_BAND, "CANCEL SET", 0x9800, TFT_WHITE, 2);
    } else {
      drawButton(BTN_SET_BAND, "SET / SAVE BAND", 0x4208, TFT_WHITE, 2);
    }

    if (confirmBandIdx >= 0) {
      tft.fillRoundRect(6, 98, 228, 122, 8, 0x0841);
      tft.drawRoundRect(6, 98, 228, 122, 8, 0xFFE0);
      tft.setTextDatum(TC_DATUM);
      tft.setTextColor(0xFFE0, 0x0841);
      tft.drawString("CONFIRM SAVE", 120, 108, 2);
      tft.setTextColor(TFT_WHITE, 0x0841);
      tft.drawString((presetNames[confirmBandIdx] + " (" + String(presetFreqMHz[confirmBandIdx], 3) + " MHz)").c_str(), 120, 130, 2);
      tft.setTextColor(0xAD55, 0x0841);
      tft.drawString("New Pos: " + String(curStepCopy) + " steps", 120, 149, 1);
      drawButton(BTN_CONF_YES, "CONFIRM", 0x05E0, TFT_WHITE, 2);
      drawButton(BTN_CONF_NO,  "CANCEL",  0x4208, TFT_WHITE, 2);
    }
  } else {
    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(0xBDF7, 0x10A2);
    tft.drawString(antennaMode ? "CONTINUOUS (ANT)" : "CONTINUOUS", 8, 56, 1);
    tft.setTextDatum(TR_DATUM);
    tft.setTextColor(0xFFE0, 0x10A2);
    tft.drawString("Pos: " + String(curStepCopy), 232, 56, 1);

    drawButton(BTN_CONT_FWD, lblFwd, (currentMode == MODE_CONTINUOUS && contDirFwd)  ? 0x05E0 : 0x2124);
    drawButton(BTN_CONT_BWD, lblBwd, (currentMode == MODE_CONTINUOUS && !contDirFwd) ? 0x04BF : 0x2124);
    drawButton(BTN_STOP,     "STOP", (currentMode == MODE_STOPPED) ? 0x9800 : 0xC800);

    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(TFT_WHITE, 0x10A2);
    tft.drawString("Speed: " + String(contSpeedPct) + "%", 10, 123, 2);
    drawButton(BTN_CONT_DEC, "-", 0x2965);
    drawButton(BTN_CONT_INC, "+", 0x2965);

    tft.drawFastHLine(8, 142, 224, 0x3186);

    tft.setTextDatum(TL_DATUM);
    tft.setTextColor(0xBDF7, 0x10A2);
    tft.drawString("ANGLE MOVE", 8, 148, 1);
    drawButton(BTN_ANG_DEC, "-", 0x2965);
    tft.setTextDatum(MC_DATUM);
    tft.setTextColor(TFT_WHITE, 0x10A2);
    tft.drawString(String(targetAngleDeg) + "d", 71, 178, 2);
    drawButton(BTN_ANG_INC, "+", 0x2965);
    drawButton(BTN_ANG_FWD, lblShortFwd, (currentMode == MODE_ANGLE) ? 0xD4A0 : 0x2124, TFT_WHITE, 1);
    drawButton(BTN_ANG_BWD, lblShortBwd, (currentMode == MODE_ANGLE) ? 0xD4A0 : 0x2124, TFT_WHITE, 1);

    tft.drawFastHLine(8, 200, 224, 0x3186);

    tft.setTextDatum(ML_DATUM);
    tft.setTextColor(TFT_WHITE, 0x10A2);
    tft.drawString("Jog Spd: " + String(jogSpeedPct) + "%", 10, 227, 2);
    drawButton(BTN_JOG_DEC, "-", 0x2965);
    drawButton(BTN_JOG_INC, "+", 0x2965);

    tft.drawFastHLine(8, 248, 224, 0x3186);

    drawButton(BTN_ZERO_HOME, "ZERO HOME", 0x9800, TFT_WHITE, 1);
    drawButton(BTN_ENABLE, motorEnabled ? "RELEASE SHAFT" : "ENGAGE SHAFT", motorEnabled ? 0x9980 : 0x04E0, TFT_WHITE, 1);

    if (confirmZero) {
      tft.fillRoundRect(6, 98, 228, 122, 8, 0x0841);
      tft.drawRoundRect(6, 98, 228, 122, 8, 0xF800);
      tft.setTextDatum(TC_DATUM);
      tft.setTextColor(0xF800, 0x0841);
      tft.drawString("CONFIRM ZERO HOME", 120, 108, 2);
      tft.setTextColor(TFT_WHITE, 0x0841);
      tft.drawString("Set current pos to 0?", 120, 130, 2);
      tft.setTextColor(0xAD55, 0x0841);
      tft.drawString("Current: " + String(curStepCopy) + " steps", 120, 149, 1);
      drawButton(BTN_CONF_YES, "CONFIRM", 0xC800, TFT_WHITE, 2);
      drawButton(BTN_CONF_NO,  "CANCEL",  0x4208, TFT_WHITE, 2);
    }
  }

  tft.endWrite();
  uiDirty = false;
}

void handleTouch() {
  static bool     wasTouched = false;
  static uint32_t lastTapMs  = 0;

  uint16_t tx = 0, ty = 0;
  bool touched = tft.getTouch(&tx, &ty);

  if (touched) {
    if (!wasTouched) {
      if (confirmBandIdx >= 0) {
        if (hitTest(BTN_CONF_YES, tx, ty)) {
          saveBandPreset(confirmBandIdx);
          confirmBandIdx = -1;
          setPickMode = false;
        } else if (hitTest(BTN_CONF_NO, tx, ty)) {
          confirmBandIdx = -1;
          setPickMode = false;
          uiDirty = true;
        }
        wasTouched = true;
        return;
      }

      if (confirmZero) {
        if (hitTest(BTN_CONF_YES, tx, ty)) {
          confirmZero = false;
          zeroPosition();
        } else if (hitTest(BTN_CONF_NO, tx, ty)) {
          confirmZero = false;
          uiDirty = true;
        }
        wasTouched = true;
        return;
      }

      if (currentPage == 0 && !setPickMode) {
        if (hitTest(BTN_P1_JOG_FWD, tx, ty)) { startJog(true);  wasTouched = true; return; }
        if (hitTest(BTN_P1_JOG_BWD, tx, ty)) { startJog(false); wasTouched = true; return; }
      }

      if (millis() - lastTapMs > 160) {
        lastTapMs = millis();

        if (hitTest(BTN_MODE_TOG, tx, ty))       { setAntennaMode(!antennaMode); }
        else if (hitTest(BTN_TAB_BANDS, tx, ty)) { currentPage = 0; setPickMode = false; confirmZero = false; uiDirty = true; }
        else if (hitTest(BTN_TAB_MOTOR, tx, ty)) { currentPage = 1; setPickMode = false; confirmBandIdx = -1; uiDirty = true; }
        else if (currentPage == 0) {
          if (hitTest(BTN_SET_BAND, tx, ty)) {
            setPickMode = !setPickMode;
            uiDirty = true;
          } else if (hitTest(BTN_NUDGE_M5, tx, ty)) nudgeSteps((antennaMode && invertFreqDir) ? nudgeValB : -nudgeValB);
          else if (hitTest(BTN_NUDGE_M1, tx, ty))   nudgeSteps((antennaMode && invertFreqDir) ? nudgeValA : -nudgeValA);
          else if (hitTest(BTN_NUDGE_P1, tx, ty))   nudgeSteps((antennaMode && invertFreqDir) ? -nudgeValA : nudgeValA);
          else if (hitTest(BTN_NUDGE_P5, tx, ty))   nudgeSteps((antennaMode && invertFreqDir) ? -nudgeValB : nudgeValB);
          else {
            for (int i = 0; i < NUM_BANDS; i++) {
              if (hitTest(BTN_BAND[i], tx, ty)) {
                if (setPickMode) {
                  confirmBandIdx = i;
                  uiDirty = true;
                } else {
                  recallBandPreset(i);
                }
                break;
              }
            }
          }
        } else {
          if (hitTest(BTN_CONT_FWD, tx, ty))      startContinuous(true);
          else if (hitTest(BTN_CONT_BWD, tx, ty)) startContinuous(false);
          else if (hitTest(BTN_STOP, tx, ty))     stopMotor();
          else if (hitTest(BTN_CONT_DEC, tx, ty)) {
            contSpeedPct = stepDownValue(contSpeedPct, 1);
            if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
            uiDirty = true;
          } else if (hitTest(BTN_CONT_INC, tx, ty)) {
            contSpeedPct = stepUpValue(contSpeedPct, 100);
            if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
            uiDirty = true;
          } else if (hitTest(BTN_ANG_DEC, tx, ty)) {
            targetAngleDeg = stepDownValue(targetAngleDeg, 1);
            uiDirty = true;
          } else if (hitTest(BTN_ANG_INC, tx, ty)) {
            targetAngleDeg = stepUpValue(targetAngleDeg, 3600);
            uiDirty = true;
          } else if (hitTest(BTN_ANG_FWD, tx, ty)) startAngleMove(true);
          else if (hitTest(BTN_ANG_BWD, tx, ty))   startAngleMove(false);
          else if (hitTest(BTN_JOG_DEC, tx, ty)) {
            jogSpeedPct = stepDownValue(jogSpeedPct, 1);
            uiDirty = true;
          } else if (hitTest(BTN_JOG_INC, tx, ty)) {
            jogSpeedPct = stepUpValue(jogSpeedPct, 100);
            uiDirty = true;
          } else if (hitTest(BTN_ZERO_HOME, tx, ty)) {
            confirmZero = true;
            uiDirty = true;
          } else if (hitTest(BTN_ENABLE, tx, ty)) {
            motorEnabled = !motorEnabled;
            applyMotorEnable();
          }
        }
      }
    }
    wasTouched = true;
  } else {
    if (wasTouched && currentMode == MODE_JOG) {
      stopMotor();
    }
    wasTouched = false;
  }
}

// =========================================================================
// 6. WEB PENDANT INTERFACE - Copyright (c) 2026 G2DJM (v1.2.0)
// =========================================================================
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1,user-scalable=no">
<title>MagLoop Console v1.2.0</title>
<style>
  body{font-family:sans-serif;background:#0b0f17;color:#f1f5f9;margin:0;padding:12px;display:flex;justify-content:center}
  .app-container{width:100%;max-width:440px;display:flex;flex-direction:column;gap:10px;transition:max-width 0.2s ease}
  .app-container.wide{max-width:800px}
  .header{background:#161b26;border-radius:12px;padding:12px;box-shadow:0 4px 10px rgba(0,0,0,.4);border:1px solid #242d3d}
  .h-title{font-size:15px;font-weight:bold;letter-spacing:1px;color:#38bdf8;text-transform:uppercase;margin:0 0 6px 0;display:flex;justify-content:space-between;align-items:center;gap:8px}
  .h-status{font-size:12px;color:#94a3b8;display:flex;justify-content:space-between}
  .w-btn{flex:0 0 auto;padding:4px 9px;font-size:11px;border-radius:6px;background:#242d3d;color:#cbd5e1;border:1px solid #334155;cursor:pointer}
  .tab-bar{display:flex;gap:8px}
  .tab-btn{flex:1;padding:10px;font-size:13px;font-weight:bold;border-radius:10px;background:#161b26;color:#94a3b8;border:1px solid #242d3d;cursor:pointer;text-transform:uppercase;letter-spacing:0.6px}
  .tab-btn.active{background:#0284c7;color:#fff;border-color:#38bdf8}
  .card{background:#161b26;border-radius:12px;padding:12px;box-shadow:0 4px 10px rgba(0,0,0,.4);border:1px solid #242d3d}
  h2{margin:0 0 10px 0;font-size:13px;color:#94a3b8;text-transform:uppercase;letter-spacing:1px;font-weight:bold;text-align:left;display:flex;align-items:center;justify-content:space-between;gap:6px}
  .nh-title{font-size:11px;color:#94a3b8;text-transform:uppercase;letter-spacing:0.6px;font-weight:bold;margin:8px 0 6px 0;text-align:left}
  .row{display:flex;gap:8px;justify-content:center;align-items:center;margin-bottom:8px}
  button{flex:1;padding:11px;font-size:14px;font-weight:bold;border:none;border-radius:8px;color:#fff;background:#242d3d;cursor:pointer;user-select:none;transition:opacity 0.15s}
  button:disabled{background:#1e293b;color:#64748b;cursor:not-allowed}
  button:active{opacity:.8}
  .green{background:#16a34a}.red{background:#dc2626}.blue{background:#2563eb}.amber{background:#d97706}.cyan{background:#0284c7}.muted{background:#475569}
  input[type=range]{width:100%;margin:6px 0}
  input[type=number],input[type=text],input[type=password],textarea,select{width:100%;box-sizing:border-box;padding:8px;font-size:14px;border-radius:6px;border:1px solid #334155;background:#0f172a;color:#fff;margin-bottom:6px}
  .bgrid{display:grid;grid-template-columns:repeat(2,1fr);gap:8px}
  .app-container.wide .bgrid{grid-template-columns:repeat(4,1fr)}
  .bcell{background:#0f172a;padding:8px 10px;border-radius:8px;border:1px solid #242d3d;transition:border-color 0.2s, box-shadow 0.2s}
  .bcell.at-pos{border-color:#22c55e;box-shadow:0 0 10px rgba(34,197,94,0.32);background:#0d1f16}
  .bhead{display:flex;justify-content:space-between;align-items:baseline;margin-bottom:2px;gap:4px}
  .bfreq{color:#fbbf24;font-weight:bold;font-size:12px}
  .at-badge{background:#16a34a;color:#fff;font-size:9px;padding:1px 5px;border-radius:4px;font-weight:bold;letter-spacing:0.4px}
  .bcell small{display:block;color:#94a3b8;margin-bottom:6px;font-size:11px}
  .bt-box{background:#0f172a;border:1px solid #242d3d;border-radius:8px;padding:10px;margin-bottom:8px}
  label{font-size:11px;color:#cbd5e1;display:block;text-align:left;margin-top:4px}
  details{border-top:1px solid #242d3d;padding-top:8px;margin-top:4px}
  details:first-child{border-top:none;padding-top:0;margin-top:0}
  details summary{cursor:pointer;font-size:12px;font-weight:bold;color:#cbd5e1;text-transform:uppercase;letter-spacing:1px;list-style:none;display:flex;justify-content:space-between;align-items:center;padding:4px 0}
  details summary::after{content:'\25be';font-size:14px;color:#94a3b8}
  details[open] summary::after{content:'\25b4'}
  .wbadge{font-size:10px;padding:2px 6px;border-radius:4px;font-weight:bold}
  .wbadge-ok{background:#14532d;color:#4ade80}
  .wbadge-empty{background:#1e293b;color:#64748b}
  .footer{text-align:center;font-size:11px;color:#64748b;padding:4px 0 8px 0}
</style>
</head>
<body>
<div class="app-container" id="appRoot">

  <!-- Header Section -->
  <div class="header">
    <div class="h-title">
      <span>MagLoop Console <small id="fwHead" style="font-size:10px;color:#64748b;font-weight:normal">v1.2.0</small></span>
      <span style="display:flex;align-items:center;gap:8px">
        <span id="st-pos" style="color:#f1f5f9">Pos: -- st</span>
        <button class="w-btn" id="widthBtn" onclick="toggleWidth()">WIDE</button>
      </span>
    </div>
    <div class="h-status">
      <span id="st-net">Connecting...</span>
      <span id="st-mode">--</span>
      <span id="st-en">--</span>
    </div>
  </div>

  <!-- Tab Bar -->
  <div class="tab-bar">
    <button id="tabCtrl" class="tab-btn active" onclick="switchTab('ctrl')">Control</button>
    <button id="tabBand" class="tab-btn" onclick="switchTab('band')">Band Tuning</button>
  </div>

  <!-- CONTROL TAB -->
  <div id="paneCtrl" style="display:flex;flex-direction:column;gap:10px">

    <!-- 1. Jog (Hold) & Micro-Nudge Section -->
    <div class="card">
      <h2>Jog (Hold) &amp; Micro-Nudge <span style="text-transform:none;font-size:11px;color:#fbbf24;font-weight:normal">(Not kHz/MHz)</span></h2>
      <div class="row">
        <button id="jfwd" class="blue" onpointerdown="cmd('/jog?d=1')" onpointerup="cmd('/stop')" onpointerleave="cmd('/stop')">Freq-</button>
        <button id="jbwd" class="blue" onpointerdown="cmd('/jog?d=0')" onpointerup="cmd('/stop')" onpointerleave="cmd('/stop')">Freq+</button>
      </div>
      <div class="nh-title">Micro-Nudge &mdash; Motor Steps <span style="text-transform:none;color:#64748b;font-weight:normal">(Not kHz/MHz)</span></div>
      <div class="row">
        <button id="btnNudgeMB" onclick="nudge(-2)" oncontextmenu="editNudge(2); return false;">-200 st</button>
        <button id="btnNudgeMA" onclick="nudge(-1)" oncontextmenu="editNudge(1); return false;">-50 st</button>
        <button id="btnNudgePA" onclick="nudge(1)"  oncontextmenu="editNudge(1); return false;">+50 st</button>
        <button id="btnNudgePB" onclick="nudge(2)"  oncontextmenu="editNudge(2); return false;">+200 st</button>
      </div>
      <div style="font-size:11px;color:#64748b;margin-bottom:6px;text-align:center">Hold any nudge button to edit both +/- motor step sizes together</div>
      <input type="range" id="js" min="1" max="100" value="50" oninput="spd('jog',this.value)">
      <div class="row" style="margin:0;font-size:12px;color:#cbd5e1;justify-content:space-between">
        <span>Jog Speed</span><span id="jsv">50%</span>
      </div>
    </div>

    <!-- 2. Band Presets Section (8 Editable Slots) -->
    <div class="card">
      <h2>Band Presets <span id="tolLbl" style="font-size:10px;color:#4ade80;text-transform:none;font-weight:normal">AT POS &plusmn;10 st</span></h2>
      <div class="bgrid" id="bgrid"></div>
    </div>

    <!-- 3. Calibration Curve Section (Physics Fit Default) -->
    <div class="card">
      <h2>Calibration Curve &amp; Predictor</h2>
      <div class="row" style="margin-bottom:6px">
        <select id="fitMode" onchange="drawCal()" style="flex:1;margin:0">
          <option value="invf2" selected>Physics Fit (step vs 1/f&sup2;)</option>
          <option value="poly">Polynomial Fit (deg 2-3)</option>
        </select>
        <span id="r2Badge" style="flex:1;font-size:12px;color:#38bdf8;font-weight:bold;text-align:right">Need &ge;2 bands</span>
      </div>
      <svg id="calSvg" viewBox="0 0 360 200" style="width:100%;height:auto;background:#0f172a;border-radius:8px;border:1px solid #242d3d"></svg>
      <div id="resList" style="font-size:10px;color:#94a3b8;text-align:left;margin-top:6px;line-height:1.4"></div>
      <div class="row" style="margin-top:10px">
        <input type="number" step="0.001" id="predFreq" placeholder="Target MHz (e.g. 14.250)" style="flex:2;margin:0" oninput="updatePred()">
        <button class="amber" style="flex:1" onclick="goPred()">GO</button>
      </div>
      <div id="predOut" style="font-size:12px;color:#fbbf24;margin-top:4px;font-weight:bold;text-align:left">Predicted: -- steps</div>
    </div>

    <!-- Collapsible Less-Used Tools & Settings -->
    <div class="card" style="display:flex;flex-direction:column;gap:4px">

      <details>
        <summary>Continuous Run</summary>
        <div style="padding-top:8px">
          <div class="row">
            <button id="cfwd" class="green" onclick="cmd('/fwd')">Freq-</button>
            <button id="cbwd" class="blue" onclick="cmd('/bwd')">Freq+</button>
            <button class="red" onclick="cmd('/stop')">STOP</button>
          </div>
          <input type="range" id="cs" min="1" max="100" value="75" oninput="spd('cont',this.value)">
          <div class="row" style="margin:0;font-size:12px;color:#cbd5e1;justify-content:space-between">
            <span>Continuous Speed</span><span id="csv">75%</span>
          </div>
        </div>
      </details>

      <details>
        <summary>Angle Move &amp; Shaft Lock</summary>
        <div style="padding-top:8px">
          <div class="row" style="margin-bottom:8px">
            <input type="number" id="ang" value="90" min="1" max="3600" style="margin:0;flex:1">
            <button id="afwd" class="amber" style="flex:1" onclick="ang(1)">Freq-</button>
            <button id="abwd" class="amber" style="flex:1" onclick="ang(0)">Freq+</button>
          </div>
          <button id="enBtn" class="red" style="width:100%" onclick="cmd('/toggle_en')">RELEASE SHAFT</button>
        </div>
      </details>

      <details>
        <summary>NanoVNA Auto-Tune (Web Serial)</summary>
        <div style="padding-top:8px">
          <div class="row" style="justify-content:space-between;margin-bottom:6px">
            <span style="font-size:11px;color:#94a3b8">8-Band CW SOL Cal</span>
            <span id="vnaCalBadge" style="font-size:11px;color:#94a3b8;font-weight:bold">No Cal</span>
          </div>
          <div class="row">
            <button id="vnaBtn" class="cyan" onclick="connectVNA()">CONNECT VNA</button>
            <button id="vnaReadBtn" class="green" onclick="readVnaSelected()" disabled>READ S11</button>
          </div>
          <div class="row">
            <button id="vnaCalO" class="amber" style="padding:8px;font-size:12px" onclick="calAllBands('open')" disabled>Cal OPEN</button>
            <button id="vnaCalS" class="amber" style="padding:8px;font-size:12px" onclick="calAllBands('short')" disabled>Cal SHORT</button>
            <button id="vnaCalL" class="amber" style="padding:8px;font-size:12px" onclick="calAllBands('load')" disabled>Cal LOAD</button>
            <button class="muted" style="flex:0.6;padding:8px;font-size:11px" onclick="clearVnaCal()">CLR</button>
          </div>
          <div class="row" style="margin-bottom:4px">
            <div style="flex:1"><label>Start Step</label><input type="number" id="scStart" value="-7000"></div>
            <div style="flex:1"><label>End Step</label><input type="number" id="scEnd" value="-6000"></div>
            <div style="flex:1"><label>Coarse St</label><input type="number" id="scStep" value="25"></div>
          </div>
          <div class="row">
            <div style="flex:1.5"><label>Target Band Slot</label><select id="scSlot" onchange="updateScanRange()" style="margin-bottom:0"></select></div>
            <button id="scanBtn" class="amber" style="margin-top:16px" onclick="startAutoScan()" disabled>AUTO-SCAN</button>
            <button id="abortBtn" class="red" style="flex:0.6;margin-top:16px;display:none" onclick="scanAbort=true">STOP</button>
          </div>
          <div id="vnaStatus" style="font-size:11px;color:#94a3b8;text-align:left;margin-top:4px;line-height:1.4">Chrome/Edge desktop. Enable insecure-origin flag for HTTP.</div>
          <svg id="scanSvg" viewBox="0 0 360 150" style="width:100%;height:auto;background:#0f172a;border-radius:8px;border:1px solid #242d3d;margin-top:8px;display:none"></svg>
        </div>
      </details>

      <details>
        <summary>Tuning, Soft Limits, Mode &amp; Home</summary>
        <div style="padding-top:8px">
          <div class="row">
            <button id="modeBtn" class="cyan" onclick="cmd('/toggle_mode')">Mode: General</button>
            <button class="red" onclick="zeroHomePrompt()">ZERO HOME</button>
            <button class="red" style="background:#7f1d1d" onclick="resetBandsPrompt()">RESET BANDS</button>
          </div>
          <label>Steps per Revolution</label><input type="number" id="spr">
          <label>Anti-Backlash Overshoot (steps)</label><input type="number" id="bl">
          <label>At-Position Highlight Tolerance (&plusmn; steps)</label><input type="number" id="tolIn" value="10" min="0" max="500">
          <label style="display:flex;align-items:center;gap:6px;margin:8px 0">
            <input type="checkbox" id="limEn" style="width:auto;margin:0"> Enable Soft Limits
          </label>
          <label style="display:flex;align-items:center;gap:6px;margin:8px 0">
            <input type="checkbox" id="invDir" style="width:auto;margin:0"> Invert Freq Direction (-steps = Freq+)
          </label>
          <div class="row">
            <div style="flex:1"><label>Min Step</label><input type="number" id="limMin"></div>
            <div style="flex:1"><label>Max Step</label><input type="number" id="limMax"></div>
          </div>
          <button class="green" onclick="saveTuning()" style="width:100%;margin-top:6px">SAVE TUNING</button>
        </div>
      </details>

      <details>
        <summary>Wi-Fi Settings</summary>
        <div style="padding-top:8px">
          <div style="font-size:11px;color:#94a3b8;margin-bottom:8px">Saved SSIDs appear below (passwords are never displayed). Leave password blank to keep existing password.</div>
          <label style="display:flex;justify-content:space-between;align-items:center">
            <span>Network 1 SSID / Password</span><span id="wb0" class="wbadge wbadge-empty">Empty</span>
          </label>
          <div class="row"><input type="text" id="s0" placeholder="SSID 1"><input type="password" id="p0" placeholder="Leave blank to keep"></div>
          <label style="display:flex;justify-content:space-between;align-items:center">
            <span>Network 2 SSID / Password</span><span id="wb1" class="wbadge wbadge-empty">Empty</span>
          </label>
          <div class="row"><input type="text" id="s1" placeholder="SSID 2"><input type="password" id="p1" placeholder="Leave blank to keep"></div>
          <label style="display:flex;justify-content:space-between;align-items:center">
            <span>Network 3 SSID / Password</span><span id="wb2" class="wbadge wbadge-empty">Empty</span>
          </label>
          <div class="row"><input type="text" id="s2" placeholder="SSID 3"><input type="password" id="p2" placeholder="Leave blank to keep"></div>
          <button class="amber" onclick="saveWifi()" style="width:100%;margin-top:6px">SAVE &amp; REBOOT</button>
        </div>
      </details>

      <details>
        <summary>Backup / Restore (JSON)</summary>
        <div style="padding-top:8px">
          <div class="row">
            <button class="blue" onclick="exportJson()">EXPORT</button>
            <button class="green" onclick="importJson()">IMPORT</button>
          </div>
          <textarea id="jbox" rows="4" placeholder='Paste JSON backup here...' style="margin-bottom:0"></textarea>
        </div>
      </details>

      <details>
        <summary>Firmware Update (OTA)</summary>
        <div style="padding-top:8px">
          <div style="font-size:11px;color:#94a3b8;margin-bottom:8px">Installed Version: <b id="fwOta" style="color:#38bdf8">v1.2.0</b></div>
          <form method="POST" action="/update" enctype="multipart/form-data">
            <input type="file" name="update" accept=".bin" required style="margin-bottom:10px;color:#cbd5e1;max-width:100%">
            <button type="submit" class="amber" style="width:100%">UPLOAD .BIN</button>
          </form>
        </div>
      </details>
    </div>

  </div><!-- /paneCtrl -->

  <!-- BAND TUNING TAB (Web-Only 2-Point Interpolation) -->
  <div id="paneBand" style="display:none;flex-direction:column;gap:10px">
    <div class="card">
      <h2>2-Point Band Tuning <span style="font-size:10px;color:#38bdf8;text-transform:none;font-weight:normal">Web-only</span></h2>
      <label>Select Band</label>
      <select id="btBandSel" onchange="renderBandTuning()"></select>

      <div class="bt-box" style="margin-top:6px">
        <div style="font-size:11px;color:#38bdf8;font-weight:bold;margin-bottom:4px">LOW EDGE (Point A)</div>
        <div class="row" style="margin-bottom:4px">
          <div style="flex:1.2"><label>Freq (MHz)</label><input type="number" step="0.001" id="btLoF" oninput="updateBtCalc()"></div>
          <div style="flex:1.2"><label>Steps</label><input type="number" id="btLoS" oninput="updateBtCalc()"></div>
        </div>
        <div class="row" style="margin:0">
          <button class="muted" style="padding:7px;font-size:11px" onclick="captureEdge('lo')">CAPTURE CUR</button>
          <button id="btVnaLoBtn" class="cyan" style="padding:7px;font-size:11px" onclick="vnaTuneEdge('lo')">VNA Tune</button>
          <button class="green" style="padding:7px;font-size:11px" onclick="saveEdge('lo')">SAVE EDGE</button>
        </div>
      </div>

      <div class="bt-box">
        <div style="font-size:11px;color:#fbbf24;font-weight:bold;margin-bottom:4px">HIGH EDGE (Point B)</div>
        <div class="row" style="margin-bottom:4px">
          <div style="flex:1.2"><label>Freq (MHz)</label><input type="number" step="0.001" id="btHiF" oninput="updateBtCalc()"></div>
          <div style="flex:1.2"><label>Steps</label><input type="number" id="btHiS" oninput="updateBtCalc()"></div>
        </div>
        <div class="row" style="margin:0">
          <button class="muted" style="padding:7px;font-size:11px" onclick="captureEdge('hi')">CAPTURE CUR</button>
          <button id="btVnaHiBtn" class="cyan" style="padding:7px;font-size:11px" onclick="vnaTuneEdge('hi')">VNA Tune</button>
          <button class="green" style="padding:7px;font-size:11px" onclick="saveEdge('hi')">SAVE EDGE</button>
        </div>
      </div>

      <div id="btVnaMsg" style="font-size:11px;color:#94a3b8;margin-bottom:6px;min-height:14px"></div>
      <div id="btRateOut" style="font-size:11px;color:#cbd5e1;margin-bottom:6px">Tuning rate: -- st/kHz &middot; -- Hz/step</div>
      <svg id="btSvg" viewBox="0 0 360 56" style="width:100%;height:auto;background:#0f172a;border-radius:8px;border:1px solid #242d3d;margin-bottom:8px"></svg>

      <div class="row" style="margin-bottom:4px">
        <input type="number" step="0.001" id="btTargetF" placeholder="Target MHz (e.g. 7.125)" style="flex:2;margin:0" oninput="updateBtCalc()">
        <button class="amber" style="flex:1.1" onclick="goToBtFreq()">GO TO FREQ</button>
      </div>
      <div id="btTargetOut" style="font-size:12px;color:#4ade80;font-weight:bold">Target: -- steps</div>
    </div>

    <div class="card" style="opacity:0.75">
      <h2>Transceiver CAT Link <span style="font-size:10px;color:#94a3b8;text-transform:none;font-weight:normal">Planned</span></h2>
      <div style="font-size:11px;color:#94a3b8">Future direct rig frequency tracking (CI-V / CAT over Web Serial).</div>
    </div>
  </div><!-- /paneBand -->

  <!-- Copyright Footer -->
  <div class="footer">&copy; 2026 G2DJM &middot; MagLoopControl <span id="fwFoot">v1.2.0</span></div>

</div>

<script>
let BN=['40m','30m','20m','17m','15m','12m','10m','6m'];
let cfgLoaded=false, wifiLoaded=false, editIdx=-1, lastBands=[], lastFreqs=[7.074,10.136,14.074,18.100,21.074,24.915,28.074,50.313], curPos=0;
let edgesLoF=[], edgesLoS=[], edgesLoV=[], edgesHiF=[], edgesHiS=[], edgesHiV=[];
let fitCoefs=null, fitType='invf2', lastPredStep=null, btTargetStep=null;
let nValA=50, nValB=200, isAntMode=false, invFreqDir=true, atPosTol=10;
let suppressNudgeClick=false;
let scanPoints=[];

// NanoVNA V2.2 Web Serial + 8-band SOL Calibration state
const VNA_CAL_KEY = 'nanovna_8band_cal';
let vnaPort=null, vnaReader=null, vnaWriter=null, scanAbort=false, isScanning=false;
let vnaCal = { open: {}, short: {}, load: {} };

const cAdd = (a,b) => [a[0]+b[0], a[1]+b[1]];
const cSub = (a,b) => [a[0]-b[0], a[1]-b[1]];
const cMul = (a,b) => [a[0]*b[0]-a[1]*b[1], a[0]*b[1]+a[1]*b[0]];
const cDiv = (a,b) => {
  const d = b[0]*b[0]+b[1]*b[1];
  return d < 1e-18 ? [0,0] : [(a[0]*b[0]+a[1]*b[1])/d, (a[1]*b[0]-a[0]*b[1])/d];
};
const cMag = (a) => Math.hypot(a[0], a[1]);

function switchTab(t){
  const isCtrl = (t==='ctrl');
  document.getElementById('paneCtrl').style.display = isCtrl ? 'flex' : 'none';
  document.getElementById('paneBand').style.display = isCtrl ? 'none' : 'flex';
  document.getElementById('tabCtrl').className = 'tab-btn' + (isCtrl ? ' active' : '');
  document.getElementById('tabBand').className = 'tab-btn' + (!isCtrl ? ' active' : '');
  if(!isCtrl) renderBandTuning();
}

function setVnaMsg(msg, color='#94a3b8'){
  const el=document.getElementById('vnaStatus');
  if(el){ el.innerText=msg; el.style.color=color; }
}
function loadVnaCal(){
  try {
    const raw = localStorage.getItem(VNA_CAL_KEY);
    if(raw){
      const p = JSON.parse(raw);
      if(p && p.open && p.short && p.load) vnaCal = p;
    }
  } catch(e){}
  updateVnaCalUI();
}
function saveVnaCal(){
  try { localStorage.setItem(VNA_CAL_KEY, JSON.stringify(vnaCal)); } catch(e){}
  updateVnaCalUI();
}
function clearVnaCal(){
  vnaCal = { open: {}, short: {}, load: {} };
  try { localStorage.removeItem(VNA_CAL_KEY); } catch(e){}
  updateVnaCalUI();
  setVnaMsg('Cleared saved 8-band SOL calibration.','#94a3b8');
}
function updateVnaCalUI(){
  const nO=Object.keys(vnaCal.open).length, nS=Object.keys(vnaCal.short).length, nL=Object.keys(vnaCal.load).length;
  const b=document.getElementById('vnaCalBadge');
  if(!b) return;
  if(nO===8 && nS===8 && nL===8){ b.innerText='Cal 8/8 OK'; b.style.color='#4ade80'; }
  else { b.innerText=`O:${nO} S:${nS} L:${nL}`; b.style.color='#fbbf24'; }
}
function refreshSlotSelect(){
  const sel=document.getElementById('scSlot');
  if(sel){
    const prev=sel.value;
    sel.innerHTML=BN.map((n,i)=>`<option value="${i}">${n} (${Number(lastFreqs[i]).toFixed(3)} MHz)</option>`).join('');
    if(prev !== '' && parseInt(prev,10) < BN.length) sel.value=prev;
  }
  const bsel=document.getElementById('btBandSel');
  if(bsel){
    const prev=bsel.value;
    bsel.innerHTML=BN.map((n,i)=>`<option value="${i}">${n}</option>`).join('');
    if(prev !== '' && parseInt(prev,10) < BN.length) bsel.value=prev;
  }
}

async function connectVNA(){
  if(!('serial' in navigator)){
    setVnaMsg('Web Serial unavailable. Use Chrome/Edge & enable insecure-origin flag for HTTP.','#f87171');
    return false;
  }
  try {
    vnaPort = await navigator.serial.requestPort();
    await vnaPort.open({ baudRate: 115200 });
    vnaWriter = vnaPort.writable.getWriter();
    vnaReader = vnaPort.readable.getReader();
    await vnaWriter.write(new Uint8Array([0,0,0,0,0,0,0,0]));
    document.getElementById('vnaBtn').innerText='VNA OK';
    document.getElementById('vnaBtn').className='green';
    ['vnaReadBtn','vnaCalO','vnaCalS','vnaCalL','scanBtn'].forEach(id=>document.getElementById(id).disabled=false);
    setVnaMsg('NanoVNA V2.2 connected @ 115200 baud.','#4ade80');
    return true;
  } catch(e){
    setVnaMsg('Connect failed: '+e.message,'#f87171');
    return false;
  }
}

async function readExact(n){
  const buf=new Uint8Array(n);
  let off=0;
  while(off<n){
    const {value, done}=await vnaReader.read();
    if(done) throw new Error('Port closed');
    const take=Math.min(value.length, n-off);
    buf.set(value.subarray(0, take), off);
    off+=take;
  }
  return buf;
}

async function readRawAtFreq(freqMHz){
  const fHz=BigInt(Math.round(freqMHz*1e6));
  const dv=new DataView(new ArrayBuffer(10));
  dv.setUint8(0,0x23); dv.setUint8(1,0x00);
  dv.setBigUint64(2,fHz,true);
  await vnaWriter.write(new Uint8Array(dv.buffer));
  await vnaWriter.write(new Uint8Array([0x21,0x20,0x01,0x00]));
  await vnaWriter.write(new Uint8Array([0x20,0x30,0x00]));
  await new Promise(r=>setTimeout(r,80));
  await vnaWriter.write(new Uint8Array([0x18,0x30,0x01]));
  const raw=await readExact(32);
  const rv=new DataView(raw.buffer);
  const fwd=[rv.getInt32(0,true), rv.getInt32(4,true)];
  const rev=[rv.getInt32(8,true), rv.getInt32(12,true)];
  return cDiv(rev, fwd);
}

function applySOL(gm, idx){
  const gO=vnaCal.open[idx], gS=vnaCal.short[idx], gL=vnaCal.load[idx];
  if(!gO || !gS || !gL) return null;
  const Ed=gL;
  const go=cSub(gO,Ed), gs=cSub(gS,Ed);
  const Es=cDiv(cAdd(go,gs), cSub(go,gs));
  const Er=cMul(go, cSub([1,0],Es));
  const num=cSub(gm,Ed);
  return cDiv(num, cAdd(Er, cMul(Es,num)));
}

async function readVnaMetricAtFreq(fMHz, calIdx){
  const gm=await readRawAtFreq(fMHz);
  const corr=applySOL(gm, calIdx);
  const active=corr || gm;
  const mag=cMag(active);
  const db=20*Math.log10(Math.max(1e-9, mag));
  const swr=mag<0.999 ? (1+mag)/(1-mag) : 99.9;
  return { fMHz, db, swr, cal: !!corr };
}

async function readVnaMetric(idx){
  return readVnaMetricAtFreq(Number(lastFreqs[idx]), idx);
}

function setVnaBusy(busy){
  isScanning=busy;
  ['vnaReadBtn','vnaCalO','vnaCalS','vnaCalL','scanBtn'].forEach(id=>{
    const el=document.getElementById(id);
    if(el) el.disabled=busy || !vnaPort;
  });
  document.getElementById('abortBtn').style.display=busy?'block':'none';
}

async function calAllBands(std){
  if(!vnaPort) return;
  setVnaBusy(true); scanAbort=false;
  try {
    for(let i=0;i<BN.length;i++){
      if(scanAbort) break;
      const fMHz=Number(lastFreqs[i]);
      setVnaMsg(`Cal ${std.toUpperCase()}: ${BN[i]} (${fMHz.toFixed(3)} MHz)...`,'#fbbf24');
      vnaCal[std][i]=await readRawAtFreq(fMHz);
    }
    saveVnaCal();
    setVnaMsg(`Saved ${std.toUpperCase()} for all 8 bands to browser.`,'#4ade80');
  } catch(e){
    setVnaMsg('Cal error: '+e.message,'#f87171');
  } finally {
    setVnaBusy(false);
  }
}

async function readVnaSelected(){
  if(!vnaPort) return;
  const idx=parseInt(document.getElementById('scSlot').value,10);
  setVnaBusy(true);
  try {
    const m=await readVnaMetric(idx);
    setVnaMsg(`${BN[idx]} (${m.fMHz.toFixed(3)} MHz): ${m.cal?'CAL':'RAW'} |S11| ${m.db.toFixed(2)} dB (VSWR ${m.swr.toFixed(2)})`,'#38bdf8');
  } catch(e){
    setVnaMsg('Read error: '+e.message,'#f87171');
  } finally {
    setVnaBusy(false);
  }
}

async function moveAndWait(step){
  await fetch('/goto?step='+Math.round(step));
  for(let i=0;i<80;i++){
    await new Promise(r=>setTimeout(r,150));
    const s=await (await fetch('/status')).json();
    if(s.mode==='STOPPED') return s.pos;
  }
  return step;
}

function drawScanPlot(pts, start, end, bestStep, bestSwr, freqMHz) {
  const svg = document.getElementById('scanSvg');
  if (!svg || pts.length === 0) return;
  svg.style.display = 'block';

  const padL = 40, padR = 12, padT = 18, padB = 24;
  const W = 360 - padL - padR, H = 150 - padT - padB;

  const sMin = Math.min(start, end);
  const sMax = Math.max(start, end);
  const maxSwr = Math.min(10, Math.max(2.5, Math.ceil(Math.max(...pts.map(p => p.swr)))));
  const minSwr = 1.0;

  const mapX = s => padL + ((s - sMin) / Math.max(1, sMax - sMin)) * W;
  const mapY = v => {
    const clamped = Math.min(maxSwr, Math.max(minSwr, v));
    return padT + H - ((clamped - minSwr) / (maxSwr - minSwr)) * H;
  };

  let out = '';
  out += `<line x1="${padL}" y1="${padT}" x2="${padL}" y2="${padT+H}" stroke="#242d3d"/>`;
  out += `<line x1="${padL}" y1="${padT+H}" x2="${padL+W}" y2="${padT+H}" stroke="#242d3d"/>`;
  out += `<text x="${padL-4}" y="${padT+8}" text-anchor="end" fill="#64748b" font-size="9">${maxSwr.toFixed(1)}</text>`;
  out += `<text x="${padL-4}" y="${padT+H}" text-anchor="end" fill="#64748b" font-size="9">1.0</text>`;
  out += `<text x="${padL}" y="${padT+H+14}" text-anchor="start" fill="#64748b" font-size="9">${sMin}</text>`;
  out += `<text x="${padL+W}" y="${padT+H+14}" text-anchor="end" fill="#64748b" font-size="9">${sMax} st</text>`;
  out += `<text x="${padL+W/2}" y="12" text-anchor="middle" fill="#cbd5e1" font-size="10">SWR vs Step @ ${Number(freqMHz).toFixed(3)} MHz</text>`;

  const y15 = mapY(1.5).toFixed(1);
  out += `<line x1="${padL}" y1="${y15}" x2="${padL+W}" y2="${y15}" stroke="#16a34a" stroke-dasharray="3,3" stroke-width="1" opacity="0.5"/>`;

  const sorted = [...pts].sort((a, b) => a.pos - b.pos);
  let d = '';
  sorted.forEach((p, i) => {
    d += `${i === 0 ? 'M' : 'L'}${mapX(p.pos).toFixed(1)},${mapY(p.swr).toFixed(1)} `;
  });
  out += `<path d="${d}" fill="none" stroke="#38bdf8" stroke-width="1.8"/>`;

  pts.forEach(p => {
    const cx = mapX(p.pos).toFixed(1), cy = mapY(p.swr).toFixed(1);
    const col = p.fine ? '#fbbf24' : '#38bdf8';
    out += `<circle cx="${cx}" cy="${cy}" r="${p.fine ? 2.5 : 2.2}" fill="${col}"/>`;
  });

  if (bestStep !== null) {
    const bx = mapX(bestStep).toFixed(1);
    const by = mapY(bestSwr).toFixed(1);
    out += `<line x1="${bx}" y1="${padT}" x2="${bx}" y2="${padT+H}" stroke="#4ade80" stroke-dasharray="2,2" stroke-width="1"/>`;
    out += `<circle cx="${bx}" cy="${by}" r="4.5" fill="#4ade80" stroke="#0f172a" stroke-width="1"/>`;
  }

  svg.innerHTML = out;
}

function updateScanRange() {
  const sel = document.getElementById('scSlot');
  if (!sel) return;
  const idx = parseInt(sel.value, 10);
  const fMHz = Number(lastFreqs[idx]);

  let center = null;
  if (lastBands[idx] !== null && lastBands[idx] !== undefined) {
    center = Number(lastBands[idx]);
  } else if (fitCoefs) {
    center = Math.round(evalFit(fMHz));
  }

  if (center !== null) {
    let start = center - 500;
    let end   = center + 500;
    if (document.getElementById('limEn').checked) {
      const lMin = parseInt(document.getElementById('limMin').value, 10);
      const lMax = parseInt(document.getElementById('limMax').value, 10);
      start = Math.max(lMin, start);
      end   = Math.min(lMax, end);
    }
    document.getElementById('scStart').value = start;
    document.getElementById('scEnd').value = end;
  }
}

async function startAutoScan(){
  if(!vnaPort) return;
  const idx = parseInt(document.getElementById('scSlot').value, 10);
  const fMHz = Number(lastFreqs[idx]);
  const step = Math.max(5, parseInt(document.getElementById('scStep').value, 10) || 25);

  updateScanRange();
  let start = parseInt(document.getElementById('scStart').value, 10);
  let end   = parseInt(document.getElementById('scEnd').value, 10);
  if (start > end) { const tmp = start; start = end; end = tmp; }

  scanPoints = [];
  setVnaBusy(true); scanAbort = false;
  let bestStep = start, bestDb = 999, bestSwr = 99.9;

  try {
    for (let pos = start; pos <= end; pos += step) {
      if (scanAbort) { setVnaMsg('Scan aborted.', '#fbbf24'); return; }
      await moveAndWait(pos);
      const m = await readVnaMetric(idx);
      scanPoints.push({ pos, swr: m.swr, fine: false });
      if (m.db < bestDb) { bestDb = m.db; bestSwr = m.swr; bestStep = pos; }
      drawScanPlot(scanPoints, start, end, bestStep, bestSwr, fMHz);
      setVnaMsg(`Coarse ${BN[idx]}: pos ${pos} | ${m.db.toFixed(1)} dB (VSWR ${m.swr.toFixed(2)}) | best ${bestSwr.toFixed(2)} @ ${bestStep}`, '#38bdf8');
    }

    const fStart = Math.max(start, bestStep - step);
    const fEnd   = Math.min(end, bestStep + step);
    const fInc   = Math.max(1, Math.round(step / 10));
    for (let pos = fStart; pos <= fEnd; pos += fInc) {
      if (scanAbort) { setVnaMsg('Scan aborted.', '#fbbf24'); return; }
      await moveAndWait(pos);
      const m = await readVnaMetric(idx);
      scanPoints.push({ pos, swr: m.swr, fine: true });
      if (m.db < bestDb) { bestDb = m.db; bestSwr = m.swr; bestStep = pos; }
      drawScanPlot(scanPoints, start, end, bestStep, bestSwr, fMHz);
      setVnaMsg(`Fine ${BN[idx]}: pos ${pos} | ${m.db.toFixed(1)} dB (VSWR ${m.swr.toFixed(2)})`, '#fbbf24');
    }

    await moveAndWait(bestStep);
    await fetch(`/band_save?i=${idx}&f=${encodeURIComponent(fMHz)}&n=${encodeURIComponent(BN[idx])}`);
    setVnaMsg(`Saved ${BN[idx]}: ${bestStep} st (${bestDb.toFixed(1)} dB, VSWR ${bestSwr.toFixed(2)})`, '#4ade80');
    sync();
  } catch (e) {
    setVnaMsg('Scan error: ' + e.message, '#f87171');
  } finally {
    setVnaBusy(false);
  }
}

// =========================================================================
// Band Tuning Tab (2-Point Linear Interpolation + VNA Tune Edge)
// =========================================================================
function renderBandTuning(){
  const idx = parseInt(document.getElementById('btBandSel').value || '0', 10);
  document.getElementById('btLoF').value = (edgesLoF[idx] !== undefined) ? Number(edgesLoF[idx]).toFixed(3) : '';
  document.getElementById('btLoS').value = edgesLoV[idx] ? edgesLoS[idx] : '';
  document.getElementById('btHiF').value = (edgesHiF[idx] !== undefined) ? Number(edgesHiF[idx]).toFixed(3) : '';
  document.getElementById('btHiS').value = edgesHiV[idx] ? edgesHiS[idx] : '';
  updateBtCalc();
}

function captureEdge(which){
  document.getElementById(which==='lo'?'btLoS':'btHiS').value = curPos;
  updateBtCalc();
}

function saveEdge(which){
  const idx = parseInt(document.getElementById('btBandSel').value || '0', 10);
  const f = parseFloat(document.getElementById(which==='lo'?'btLoF':'btHiF').value);
  const s = parseInt(document.getElementById(which==='lo'?'btLoS':'btHiS').value, 10);
  if(isNaN(f) || f<=0 || isNaN(s)){
    document.getElementById('btVnaMsg').innerText = 'Enter valid frequency and step count first.';
    document.getElementById('btVnaMsg').style.color = '#f87171';
    return;
  }
  fetch(`/save_band_edge?i=${idx}&e=${which}&f=${f}&s=${s}`).then(()=>{
    document.getElementById('btVnaMsg').innerText = `Saved ${BN[idx]} ${which==='lo'?'Low':'High'} edge: ${f.toFixed(3)} MHz @ ${s} st`;
    document.getElementById('btVnaMsg').style.color = '#4ade80';
    sync();
  });
}

async function vnaTuneEdge(which){
  const idx = parseInt(document.getElementById('btBandSel').value || '0', 10);
  const fMHz = parseFloat(document.getElementById(which==='lo'?'btLoF':'btHiF').value);
  const msgEl = document.getElementById('btVnaMsg');
  const btn = document.getElementById(which==='lo'?'btVnaLoBtn':'btVnaHiBtn');
  if(isNaN(fMHz) || fMHz<=0){
    msgEl.innerText = 'Enter a valid frequency (MHz) first.';
    msgEl.style.color = '#f87171';
    return;
  }
  if(!vnaPort){
    const ok = await connectVNA();
    if(!ok){ msgEl.innerText = 'Connect NanoVNA first.'; msgEl.style.color = '#f87171'; return; }
  }
  const orig = btn.innerText;
  btn.innerText = 'Scanning...'; btn.className = 'amber'; btn.disabled = true;
  let center = curPos;
  if(lastBands[idx] !== null && lastBands[idx] !== undefined) center = Number(lastBands[idx]);
  else if(fitCoefs) center = Math.round(evalFit(fMHz));
  const step = Math.max(5, parseInt(document.getElementById('scStep').value, 10) || 25);
  let start = center - 400, end = center + 400;
  let bestStep = center, bestDb = 999, bestSwr = 99.9;
  try {
    for(let pos=start; pos<=end; pos+=step){
      await moveAndWait(pos);
      const m = await readVnaMetricAtFreq(fMHz, idx);
      if(m.db < bestDb){ bestDb = m.db; bestSwr = m.swr; bestStep = pos; }
      msgEl.innerText = `VNA ${fMHz.toFixed(3)} MHz: ${pos} st | VSWR ${m.swr.toFixed(2)} (best ${bestSwr.toFixed(2)} @ ${bestStep})`;
      msgEl.style.color = '#fbbf24';
    }
    await moveAndWait(bestStep);
    document.getElementById(which==='lo'?'btLoS':'btHiS').value = bestStep;
    saveEdge(which);
    msgEl.innerText = `Found ${fMHz.toFixed(3)} MHz @ ${bestStep} st (VSWR ${bestSwr.toFixed(2)})`;
    msgEl.style.color = '#4ade80';
  } catch(e){
    msgEl.innerText = 'VNA Tune error: '+e.message;
    msgEl.style.color = '#f87171';
  } finally {
    btn.innerText = orig; btn.className = 'cyan'; btn.disabled = false;
  }
}

function updateBtCalc(){
  const loF = parseFloat(document.getElementById('btLoF').value);
  const loS = parseFloat(document.getElementById('btLoS').value);
  const hiF = parseFloat(document.getElementById('btHiF').value);
  const hiS = parseFloat(document.getElementById('btHiS').value);
  const tF  = parseFloat(document.getElementById('btTargetF').value);
  const rateEl = document.getElementById('btRateOut');
  const outEl  = document.getElementById('btTargetOut');
  const svg    = document.getElementById('btSvg');

  if(isNaN(loF) || isNaN(loS) || isNaN(hiF) || isNaN(hiS) || hiF === loF){
    btTargetStep = null;
    rateEl.innerText = 'Tuning rate: enter both Low & High edges';
    outEl.innerText = 'Target: -- steps';
    svg.innerHTML = '<text x="180" y="32" text-anchor="middle" fill="#64748b" font-size="11">Set Low &amp; High edges to show band bar</text>';
    return;
  }

  const slope = (hiS - loS) / (hiF - loF); // steps per MHz
  const stPerKHz = Math.abs(slope / 1000);
  const hzPerSt  = stPerKHz > 0 ? (1000 / stPerKHz) : 0;
  rateEl.innerText = `Tuning rate: ${stPerKHz.toFixed(2)} st/kHz \u00b7 ${Math.round(hzPerSt)} Hz/step`;

  const padL=18, padR=18, W=360-padL-padR, y=28;
  let s = `<line x1="${padL}" y1="${y}" x2="${padL+W}" y2="${y}" stroke="#334155" stroke-width="4" stroke-linecap="round"/>`;
  s += `<circle cx="${padL}" cy="${y}" r="5" fill="#38bdf8"/><text x="${padL}" y="${y+18}" fill="#94a3b8" font-size="9">${loF.toFixed(3)}</text>`;
  s += `<circle cx="${padL+W}" cy="${y}" r="5" fill="#fbbf24"/><text x="${padL+W}" y="${y+18}" text-anchor="end" fill="#94a3b8" font-size="9">${hiF.toFixed(3)}</text>`;

  const fracCur = Math.max(0, Math.min(1, (curPos - loS) / (hiS - loS || 1)));
  const cx = (padL + fracCur * W).toFixed(1);
  s += `<circle cx="${cx}" cy="${y}" r="5" fill="#22c55e" stroke="#0f172a" stroke-width="1.5"/>`;

  if(!isNaN(tF)){
    btTargetStep = Math.round(loS + slope * (tF - loF));
    outEl.innerText = `Target: ${btTargetStep} steps (@ ${tF.toFixed(3)} MHz)`;
    const fracT = Math.max(0, Math.min(1, (tF - loF) / (hiF - loF)));
    const tx = (padL + fracT * W).toFixed(1);
    s += `<polygon points="${tx},${y-14} ${Number(tx)-5},${y-6} ${Number(tx)+5},${y-6}" fill="#fbbf24"/>`;
  } else {
    btTargetStep = null;
    outEl.innerText = 'Target: -- steps';
  }
  svg.innerHTML = s;
}

function goToBtFreq(){
  if(btTargetStep === null) return;
  cmd('/goto?step=' + btTargetStep);
}

function applyWidth(isWide){
  const root = document.getElementById('appRoot');
  const btn = document.getElementById('widthBtn');
  if(isWide){ root.classList.add('wide'); btn.innerText='440px'; }
  else { root.classList.remove('wide'); btn.innerText='WIDE'; }
}
function toggleWidth(){
  const next = !document.getElementById('appRoot').classList.contains('wide');
  try { localStorage.setItem('magloopWide', next ? '1' : '0'); } catch(e){}
  applyWidth(next);
}
try { applyWidth(localStorage.getItem('magloopWide') === '1'); } catch(e){}

function renderBands(){
  let h='';
  BN.forEach((n,i)=>{
    let v=lastBands[i], f=lastFreqs[i];
    let isAtPos = (v !== null && v !== undefined && Math.abs(curPos - Number(v)) <= atPosTol);
    if(editIdx===i){
      h+=`<div class="bcell" style="border-color:#fbbf24">
        <div class="bhead"><b>EDIT</b><span class="bfreq">@ ${curPos} st</span></div>
        <input type="text" maxlength="10" id="en${i}" value="${n}" placeholder="Name" style="text-align:center;margin-bottom:4px;padding:6px;font-size:13px">
        <input type="number" step="0.001" id="ef${i}" value="${Number(f).toFixed(3)}" placeholder="MHz" style="text-align:center;margin-bottom:6px;padding:6px;font-size:13px">
        <div class="row" style="margin:0">
          <button class="green" style="padding:6px;font-size:12px" onclick="confirmSave(${i})">SAVE</button>
          <button class="muted" style="padding:6px;font-size:12px" onclick="editIdx=-1;renderBands()">X</button>
        </div></div>`;
    } else {
      h+=`<div class="bcell${isAtPos?' at-pos':''}">
        <div class="bhead"><b>${n}${isAtPos?' <span class="at-badge">AT POS</span>':''}</b><span class="bfreq">${v===null?'--':Number(f).toFixed(3)+' MHz'}</span></div>
        <small>${v===null?'not set':v+' steps'}</small>
        <div class="row" style="margin:0">
          <button class="${isAtPos?'green':'blue'}" style="flex:2;padding:8px;font-size:13px" onclick="cmd('/band_go?i=${i}')">${v===null?'--':(isAtPos?'AT POS':'GO')}</button>
          <button class="muted" style="flex:1;padding:8px;font-size:13px" onclick="editIdx=${i};renderBands()">SET</button>
        </div></div>`;
    }
  });
  document.getElementById('bgrid').innerHTML=h;
}

function confirmSave(i){
  let n=document.getElementById('en'+i).value.trim() || BN[i];
  let f=document.getElementById('ef'+i).value;
  editIdx=-1;
  fetch('/band_save?i='+i+'&f='+encodeURIComponent(f)+'&n='+encodeURIComponent(n)).then(sync);
}

function setupNudgeHold(btnId, pairIdx) {
  const btn = document.getElementById(btnId);
  let timer = null;
  btn.addEventListener('pointerdown', () => {
    suppressNudgeClick = false;
    timer = setTimeout(() => {
      suppressNudgeClick = true;
      editNudge(pairIdx);
      timer = null;
    }, 700);
  });
  const clear = () => { if (timer) { clearTimeout(timer); timer = null; } };
  btn.addEventListener('pointerup', clear);
  btn.addEventListener('pointerleave', clear);
  btn.addEventListener('pointercancel', clear);
}

function editNudge(pairIdx) {
  let cur = pairIdx === 1 ? nValA : nValB;
  let res = prompt(`Set BOTH +/- motor step size for Nudge ${pairIdx === 1 ? 'A' : 'B'} (1 - 5000):`, cur);
  if (res !== null) {
    let v = Math.abs(parseInt(res, 10));
    if (!isNaN(v) && v >= 1 && v <= 5000) {
      fetch(`/set_nudge?p=${pairIdx}&v=${v}`).then(sync);
    }
  }
}

function nudge(signMultiplier) {
  if (suppressNudgeClick) {
    suppressNudgeClick = false;
    return;
  }
  let mag = (Math.abs(signMultiplier) === 1) ? nValA : nValB;
  let dir = (isAntMode && invFreqDir) ? -Math.sign(signMultiplier) : Math.sign(signMultiplier);
  cmd('/nudge?d=' + (dir * mag));
}

function zeroHomePrompt() {
  if (!confirm(`Set current position (${curPos} steps) as ZERO HOME?`)) return;
  if (!confirm('Are you sure? Existing band positions will be relative to the new zero.')) return;
  cmd('/zero');
}

function resetBandsPrompt() {
  const ans = prompt('Type ALL to clear all 8 bands, or enter a slot number (1-8) to clear one band:');
  if (ans === null) return;
  const t = ans.trim().toUpperCase();
  if (t === 'ALL') {
    if (!confirm('Really clear ALL 8 saved band positions to null?')) return;
    fetch('/clear_bands?all=1').then(() => { sync(); alert('All bands cleared.'); });
  } else {
    const n = parseInt(t, 10);
    if (!isNaN(n) && n >= 1 && n <= 8) {
      if (!confirm(`Clear Slot ${n} (${BN[n-1]})?`)) return;
      fetch(`/clear_bands?i=${n-1}`).then(() => { sync(); alert(`Slot ${n} cleared.`); });
    } else {
      alert('Cancelled: enter ALL or 1-8.');
    }
  }
}

function solveLinear(A, b) {
  const n = b.length;
  const M = A.map((row, i) => [...row, b[i]]);
  for (let i = 0; i < n; i++) {
    let maxRow = i;
    for (let k = i + 1; k < n; k++) if (Math.abs(M[k][i]) > Math.abs(M[maxRow][i])) maxRow = k;
    [M[i], M[maxRow]] = [M[maxRow], M[i]];
    if (Math.abs(M[i][i]) < 1e-12) return null;
    for (let k = i + 1; k < n; k++) {
      const f = M[k][i] / M[i][i];
      for (let j = i; j <= n; j++) M[k][j] -= f * M[i][j];
    }
  }
  const x = new Array(n).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    let s = M[i][n];
    for (let j = i + 1; j < n; j++) s -= M[i][j] * x[j];
    x[i] = s / M[i][i];
  }
  return x;
}

function fitPoly(xs, ys, deg) {
  const m = deg + 1;
  const A = Array.from({length: m}, () => new Array(m).fill(0));
  const b = new Array(m).fill(0);
  for (let k = 0; k < xs.length; k++) {
    const x = xs[k], y = ys[k];
    for (let i = 0; i < m; i++) {
      b[i] += y * Math.pow(x, i);
      for (let j = 0; j < m; j++) A[i][j] += Math.pow(x, i + j);
    }
  }
  return solveLinear(A, b);
}

function evalFit(f) {
  if (!fitCoefs) return null;
  const x = (fitType === 'invf2') ? 1 / (f * f) : f;
  return fitCoefs.reduce((sum, c, i) => sum + c * Math.pow(x, i), 0);
}

function drawCal() {
  const svg = document.getElementById('calSvg');
  const r2El = document.getElementById('r2Badge');
  const resEl = document.getElementById('resList');
  fitType = document.getElementById('fitMode').value;

  const pts = [];
  lastBands.forEach((st, i) => {
    if (st !== null && lastFreqs[i] > 0) pts.push({ name: BN[i], f: Number(lastFreqs[i]), s: Number(st) });
  });

  if (pts.length < 2) {
    fitCoefs = null;
    r2El.innerText = 'Need >= 2 bands';
    r2El.style.color = '#94a3b8';
    resEl.innerText = '';
    svg.innerHTML = '<text x="180" y="105" text-anchor="middle" fill="#64748b" font-size="13">Save at least 2 band presets to plot</text>';
    updatePred();
    return;
  }

  pts.sort((a, b) => a.f - b.f);
  const xs = pts.map(p => fitType === 'invf2' ? 1 / (p.f * p.f) : p.f);
  const ys = pts.map(p => p.s);
  const deg = (fitType === 'invf2') ? (pts.length >= 3 ? 2 : 1) : Math.min(3, pts.length - 1);
  fitCoefs = fitPoly(xs, ys, deg);

  const yMean = ys.reduce((a, b) => a + b, 0) / ys.length;
  let ssRes = 0, ssTot = 0;
  const resParts = [];
  pts.forEach(p => {
    const pred = evalFit(p.f);
    const err = p.s - pred;
    ssRes += err * err;
    ssTot += (p.s - yMean) * (p.s - yMean);
    resParts.push(`${p.name}: ${(err >= 0 ? '+' : '')}${err.toFixed(0)} st`);
  });
  const r2 = ssTot > 0 ? 1 - ssRes / ssTot : 1;
  r2El.innerText = `R\u00b2 = ${r2.toFixed(4)} (${r2 >= 0.995 ? 'Smooth' : 'Check pts'})`;
  r2El.style.color = r2 >= 0.995 ? '#4ade80' : '#fbbf24';
  resEl.innerText = 'Residuals: ' + resParts.join(' | ');

  const padL = 46, padR = 16, padT = 16, padB = 26;
  const W = 360 - padL - padR, H = 200 - padT - padB;
  const fMin = Math.min(...pts.map(p => p.f)) * 0.95;
  const fMax = Math.max(...pts.map(p => p.f)) * 1.05;
  let sMin = Math.min(...ys, curPos), sMax = Math.max(...ys, curPos);
  const sPad = Math.max(50, (sMax - sMin) * 0.1);
  sMin -= sPad; sMax += sPad;

  const mapX = f => padL + ((f - fMin) / (fMax - fMin)) * W;
  const mapY = s => padT + H - ((s - sMin) / (sMax - sMin)) * H;

  let out = '';
  out += `<line x1="${padL}" y1="${padT}" x2="${padL}" y2="${padT+H}" stroke="#242d3d"/>`;
  out += `<line x1="${padL}" y1="${padT+H}" x2="${padL+W}" y2="${padT+H}" stroke="#242d3d"/>`;
  out += `<text x="${padL-4}" y="${padT+8}" text-anchor="end" fill="#64748b" font-size="9">${Math.round(sMax)}</text>`;
  out += `<text x="${padL-4}" y="${padT+H}" text-anchor="end" fill="#64748b" font-size="9">${Math.round(sMin)}</text>`;
  out += `<text x="${padL}" y="${padT+H+14}" text-anchor="start" fill="#64748b" font-size="9">${fMin.toFixed(1)}</text>`;
  out += `<text x="${padL+W}" y="${padT+H+14}" text-anchor="end" fill="#64748b" font-size="9">${fMax.toFixed(1)} MHz</text>`;

  let d = '';
  for (let i = 0; i <= 60; i++) {
    const f = fMin + (fMax - fMin) * (i / 60);
    const s = evalFit(f);
    if (s !== null) d += `${i === 0 ? 'M' : 'L'}${mapX(f).toFixed(1)},${mapY(s).toFixed(1)} `;
  }
  out += `<path d="${d}" fill="none" stroke="#38bdf8" stroke-width="2"/>`;

  pts.forEach(p => {
    const cx = mapX(p.f).toFixed(1), cy = mapY(p.s).toFixed(1);
    out += `<circle cx="${cx}" cy="${cy}" r="4.5" fill="#fbbf24" stroke="#0f172a" stroke-width="1"/>`;
    out += `<text x="${cx}" y="${Number(cy)-7}" text-anchor="middle" fill="#e2e8f0" font-size="9">${p.name}</text>`;
  });

  const py = mapY(curPos).toFixed(1);
  out += `<line x1="${padL}" y1="${py}" x2="${padL+W}" y2="${py}" stroke="#4ade80" stroke-dasharray="3,3" stroke-width="1"/>`;

  svg.innerHTML = out;
  updatePred();
}

function updatePred() {
  const out = document.getElementById('predOut');
  const f = parseFloat(document.getElementById('predFreq').value);
  if (!fitCoefs || isNaN(f) || f <= 0) {
    lastPredStep = null;
    out.innerText = 'Predicted: -- steps';
    return;
  }
  lastPredStep = Math.round(evalFit(f));
  out.innerText = `Predicted: ${lastPredStep} steps (at ${f.toFixed(3)} MHz)`;
}

function goPred() {
  if (lastPredStep === null) { alert('Enter a valid frequency with at least 2 saved bands.'); return; }
  cmd('/goto?step=' + lastPredStep);
}

function cmd(u){fetch(u).then(sync)}
function spd(t,v){
  document.getElementById(t=='cont'?'csv':'jsv').innerText=v+'%';
  fetch('/spd?t='+t+'&v='+v);
}
function ang(d){
  let a=document.getElementById('ang').value;
  fetch('/ang?d='+d+'&a='+a).then(sync);
}
function saveTuning(){
  let q=`/save_tuning?spr=${spr.value}&bl=${bl.value}&le=${limEn.checked?1:0}&min=${limMin.value}&max=${limMax.value}&inv=${invDir.checked?1:0}&tol=${tolIn.value}`;
  fetch(q).then(()=>{ sync(); alert('Tuning saved!'); });
}
function saveWifi(){
  let q=`/save_wifi?s0=${encodeURIComponent(s0.value)}&p0=${encodeURIComponent(p0.value)}&s1=${encodeURIComponent(s1.value)}&p1=${encodeURIComponent(p1.value)}&s2=${encodeURIComponent(s2.value)}&p2=${encodeURIComponent(p2.value)}`;
  fetch(q).then(()=>alert('Wi-Fi saved! Rebooting to connect...'));
}
function exportJson(){
  fetch('/export').then(r=>r.text()).then(t=>document.getElementById('jbox').value=t);
}
function importJson(){
  let d=document.getElementById('jbox').value;
  fetch('/import',{method:'POST',headers:{'Content-Type':'application/json'},body:d}).then(()=>{cfgLoaded=false;sync();alert('Imported!');});
}

function sync(){
  fetch('/status').then(r=>r.json()).then(s=>{
    curPos=s.pos;
    isAntMode=!!s.ant;
    invFreqDir=(s.inv !== undefined) ? !!s.inv : true;
    atPosTol=(s.tol !== undefined) ? Number(s.tol) : 10;
    document.getElementById('tolLbl').innerText='AT POS \u00b1'+atPosTol+' st';
    document.getElementById('st-pos').innerText='Pos: '+s.pos+' st';
    document.getElementById('st-net').innerText=s.ap?'AP: 192.168.4.1':'Connected';
    document.getElementById('st-mode').innerText=s.ant?'ANTENNA':'GENERAL';
    document.getElementById('st-en').innerText=s.en?'LOCKED':'FREE';
    if(s.fw){
      document.getElementById('fwHead').innerText=s.fw;
      document.getElementById('fwOta').innerText=s.fw;
      document.getElementById('fwFoot').innerText=s.fw;
    }

    let eb=document.getElementById('enBtn');
    eb.innerText=s.en?'RELEASE SHAFT':'ENGAGE SHAFT';
    eb.className=s.en?'red':'green';
    let mb=document.getElementById('modeBtn');
    mb.innerText=s.ant?'Mode: Antenna (Auto Off)':'Mode: General';
    mb.className=s.ant?'amber':'cyan';
    let f=s.ant?'Freq-':'FWD', b=s.ant?'Freq+':'BWD';
    ['cfwd','jfwd','afwd'].forEach(id=>document.getElementById(id).innerText=f);
    ['cbwd','jbwd','abwd'].forEach(id=>document.getElementById(id).innerText=b);

    nValA = s.ndA || 50;
    nValB = s.ndB || 200;
    document.getElementById('btnNudgeMA').innerText = `-${nValA} st`;
    document.getElementById('btnNudgePA').innerText = `+${nValA} st`;
    document.getElementById('btnNudgeMB').innerText = `-${nValB} st`;
    document.getElementById('btnNudgePB').innerText = `+${nValB} st`;

    if (s.names) BN = s.names;
    lastBands=s.bands;
    lastFreqs=s.freqs;
    if (s.eLoF){ edgesLoF=s.eLoF; edgesLoS=s.eLoS; edgesLoV=s.eLoV; edgesHiF=s.eHiF; edgesHiS=s.eHiS; edgesHiV=s.eHiV; }
    if(editIdx===-1) renderBands();
    if(!isScanning) refreshSlotSelect();
    drawCal();
    if(!cfgLoaded){
      spr.value=s.spr; bl.value=s.bl; limEn.checked=s.le; limMin.value=s.lmin; limMax.value=s.lmax;
      invDir.checked=invFreqDir; tolIn.value=atPosTol;
      cfgLoaded=true;
      updateScanRange();
      renderBandTuning();
    }
    if(s.wssids && !wifiLoaded){
      for(let i=0;i<3;i++){
        const ssid = s.wssids[i] || '';
        const inp = document.getElementById('s'+i);
        const badge = document.getElementById('wb'+i);
        if(inp) inp.value = ssid;
        if(badge){
          badge.innerText = ssid ? 'Saved' : 'Empty';
          badge.className = 'wbadge ' + (ssid ? 'wbadge-ok' : 'wbadge-empty');
        }
      }
      wifiLoaded = true;
    }
  }).catch(()=>{});
}

setupNudgeHold('btnNudgeMA', 1);
setupNudgeHold('btnNudgePA', 1);
setupNudgeHold('btnNudgeMB', 2);
setupNudgeHold('btnNudgePB', 2);

loadVnaCal();
refreshSlotSelect();
setInterval(sync, 800);
sync();
</script>
</body>
</html>
)rawliteral";

void setupWebRoutes() {
  server.on("/", []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/fwd", []() { startContinuous(true); server.send(200, "text/plain", "OK"); });
  server.on("/bwd", []() { startContinuous(false); server.send(200, "text/plain", "OK"); });
  server.on("/stop", []() { stopMotor(); server.send(200, "text/plain", "OK"); });
  server.on("/zero", []() { zeroPosition(); server.send(200, "text/plain", "OK"); });
  server.on("/jog", []() { startJog(server.arg("d") == "1"); server.send(200, "text/plain", "OK"); });
  server.on("/nudge", []() { nudgeSteps(server.arg("d").toInt()); server.send(200, "text/plain", "OK"); });
  server.on("/set_nudge", []() {
    int p = server.arg("p").toInt();
    long v = constrain(server.arg("v").toInt(), 1L, 5000L);
    if (p == 1) { nudgeValA = v; prefs.putLong("nd_A2", v); }
    else { nudgeValB = v; prefs.putLong("nd_B2", v); }
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });
  server.on("/spd", []() {
    int v = constrain(server.arg("v").toInt(), 1, 100);
    if (server.arg("t") == "cont") {
      contSpeedPct = v;
      if (currentMode == MODE_CONTINUOUS) applyTimerSpeed(contSpeedPct);
    } else {
      jogSpeedPct = v;
    }
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });
  server.on("/ang", []() {
    targetAngleDeg = constrain(server.arg("a").toInt(), 1, 3600);
    startAngleMove(server.arg("d") == "1");
    server.send(200, "text/plain", "OK");
  });
  server.on("/goto", []() {
    if (server.hasArg("step")) { goToStep(server.arg("step").toInt()); server.send(200, "text/plain", "OK"); }
    else server.send(400, "text/plain", "Missing step");
  });
  server.on("/band_go", []() { recallBandPreset(server.arg("i").toInt()); server.send(200, "text/plain", "OK"); });
  server.on("/band_save", []() {
    float f = server.hasArg("f") ? server.arg("f").toFloat() : -1.0f;
    String n = server.hasArg("n") ? server.arg("n") : "";
    saveBandPreset(server.arg("i").toInt(), f, n);
    server.send(200, "text/plain", "OK");
  });
  // v1.2.0: Save Low/High Band Tuning Edge
  server.on("/save_band_edge", []() {
    int idx = server.arg("i").toInt();
    String edge = server.arg("e");
    float f = server.arg("f").toFloat();
    long s = server.arg("s").toInt();
    if (idx >= 0 && idx < NUM_BANDS && f > 0.0f) {
      if (edge == "lo") {
        edgeLoFreq[idx] = f; edgeLoStep[idx] = s; edgeLoValid[idx] = true;
        prefs.putFloat((String("bLoF_") + idx).c_str(), f);
        prefs.putLong((String("bLoS_") + idx).c_str(), s);
        prefs.putBool((String("bLoV_") + idx).c_str(), true);
      } else {
        edgeHiFreq[idx] = f; edgeHiStep[idx] = s; edgeHiValid[idx] = true;
        prefs.putFloat((String("bHiF_") + idx).c_str(), f);
        prefs.putLong((String("bHiS_") + idx).c_str(), s);
        prefs.putBool((String("bHiV_") + idx).c_str(), true);
      }
      server.send(200, "text/plain", "OK");
    } else {
      server.send(400, "text/plain", "Bad edge args");
    }
  });
  server.on("/clear_bands", []() {
    if (server.hasArg("all")) {
      for (int i = 0; i < NUM_BANDS; i++) {
        presetValid[i] = false;
        presetSteps[i] = 0;
        prefs.putBool((String("bV_") + i).c_str(), false);
        prefs.putLong((String("bS_") + i).c_str(), 0);
      }
      showToast("ALL BANDS CLEARED");
    } else if (server.hasArg("i")) {
      int idx = server.arg("i").toInt();
      if (idx >= 0 && idx < NUM_BANDS) {
        presetValid[idx] = false;
        presetSteps[idx] = 0;
        prefs.putBool((String("bV_") + idx).c_str(), false);
        prefs.putLong((String("bS_") + idx).c_str(), 0);
        showToast(presetNames[idx] + " CLEARED");
      }
    }
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });
  server.on("/toggle_en", []() { motorEnabled = !motorEnabled; applyMotorEnable(); server.send(200, "text/plain", "OK"); });
  server.on("/toggle_mode", []() { setAntennaMode(!antennaMode); server.send(200, "text/plain", "OK"); });

  server.on("/save_tuning", []() {
    stepsPerRev   = max(100L, server.arg("spr").toInt());
    backlashSteps = max(0L,   server.arg("bl").toInt());
    limitsEnabled = (server.arg("le") == "1");
    minStepLimit  = server.arg("min").toInt();
    maxStepLimit  = server.arg("max").toInt();
    invertFreqDir = (server.arg("inv") == "1");
    if (server.hasArg("tol")) {
      atPosTol = constrain(server.arg("tol").toInt(), 0L, 500L);
      prefs.putLong("atTol", atPosTol);
    }
    prefs.putLong("spr", stepsPerRev);
    prefs.putLong("bl", backlashSteps);
    prefs.putBool("limEn", limitsEnabled);
    prefs.putLong("limMin", minStepLimit);
    prefs.putLong("limMax", maxStepLimit);
    prefs.putBool("invDir", invertFreqDir);
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });

  server.on("/save_wifi", []() {
    for (int i = 0; i < MAX_WIFI_SLOTS; i++) {
      String newSSID = server.arg(String("s") + i);
      String newPASS = server.arg(String("p") + i);
      prefs.putString((String("ws_") + i).c_str(), newSSID);
      if (newSSID.length() == 0) {
        prefs.putString((String("wp_") + i).c_str(), "");
      } else if (newPASS.length() > 0) {
        prefs.putString((String("wp_") + i).c_str(), newPASS);
      }
    }
    server.send(200, "text/plain", "OK");
    delay(400);
    ESP.restart();
  });

  server.on("/export", []() {
    String j = "{\"spr\":" + String(stepsPerRev) + ",\"bl\":" + String(backlashSteps) +
               ",\"tol\":" + String(atPosTol) +
               ",\"le\":" + (limitsEnabled ? "true" : "false") +
               ",\"inv\":" + (invertFreqDir ? "true" : "false") +
               ",\"lmin\":" + String(minStepLimit) + ",\"lmax\":" + String(maxStepLimit) +
               ",\"names\":[";
    for (int i = 0; i < NUM_BANDS; i++) {
      if (i > 0) j += ",";
      j += "\"" + presetNames[i] + "\"";
    }
    j += "],\"bands\":[";
    for (int i = 0; i < NUM_BANDS; i++) {
      if (i > 0) j += ",";
      j += presetValid[i] ? String(presetSteps[i]) : "null";
    }
    j += "],\"freqs\":[";
    for (int i = 0; i < NUM_BANDS; i++) {
      if (i > 0) j += ",";
      j += String(presetFreqMHz[i], 3);
    }
    j += "]}";
    server.send(200, "application/json", j);
  });

  server.on("/import", HTTP_POST, []() {
    String body = server.arg("plain");
    int ni = body.indexOf("\"names\":[");
    if (ni >= 0) {
      int start = ni + 9, end = body.indexOf("]", start);
      String arr = body.substring(start, end);
      int idx = 0, pos = 0;
      while (idx < NUM_BANDS && pos >= 0) {
        int comma = arr.indexOf(",", pos);
        String tok = (comma >= 0) ? arr.substring(pos, comma) : arr.substring(pos);
        tok.trim(); tok.replace("\"", "");
        if (tok.length() > 0) {
          presetNames[idx] = tok.substring(0, 10);
          prefs.putString((String("bN_") + idx).c_str(), presetNames[idx]);
        }
        pos = (comma >= 0) ? comma + 1 : -1;
        idx++;
      }
    }
    int bi = body.indexOf("\"bands\":[");
    if (bi >= 0) {
      int start = bi + 9, end = body.indexOf("]", start);
      String arr = body.substring(start, end);
      int idx = 0, pos = 0;
      while (idx < NUM_BANDS && pos >= 0) {
        int comma = arr.indexOf(",", pos);
        String tok = (comma >= 0) ? arr.substring(pos, comma) : arr.substring(pos);
        tok.trim();
        if (tok == "null" || tok.length() == 0) {
          presetValid[idx] = false;
          prefs.putBool((String("bV_") + idx).c_str(), false);
        } else {
          presetSteps[idx] = tok.toInt();
          presetValid[idx] = true;
          prefs.putLong((String("bS_") + idx).c_str(), presetSteps[idx]);
          prefs.putBool((String("bV_") + idx).c_str(), true);
        }
        pos = (comma >= 0) ? comma + 1 : -1;
        idx++;
      }
    }
    int fi = body.indexOf("\"freqs\":[");
    if (fi >= 0) {
      int start = fi + 9, end = body.indexOf("]", start);
      String arr = body.substring(start, end);
      int idx = 0, pos = 0;
      while (idx < NUM_BANDS && pos >= 0) {
        int comma = arr.indexOf(",", pos);
        String tok = (comma >= 0) ? arr.substring(pos, comma) : arr.substring(pos);
        tok.trim();
        float f = tok.toFloat();
        if (f > 0.0f) {
          presetFreqMHz[idx] = f;
          prefs.putFloat((String("bF_") + idx).c_str(), f);
        }
        pos = (comma >= 0) ? comma + 1 : -1;
        idx++;
      }
    }
    uiDirty = true;
    server.send(200, "text/plain", "OK");
  });

  server.on("/status", []() {
    long cur;
    portENTER_CRITICAL(&timerMux);
    cur = currentStep;
    portEXIT_CRITICAL(&timerMux);
    const char* m = (currentMode == MODE_STOPPED) ? "STOPPED" :
                    (currentMode == MODE_CONTINUOUS) ? "CONTINUOUS" :
                    (currentMode == MODE_JOG) ? "JOGGING" :
                    (currentMode == MODE_ANGLE) ? "ANGLE" : "GOTO";
    String namesJson = "[", bandsJson = "[", freqsJson = "[", wifiJson = "[";
    String eLoF = "[", eLoS = "[", eLoV = "[", eHiF = "[", eHiS = "[", eHiV = "[";
    for (int i = 0; i < NUM_BANDS; i++) {
      if (i > 0) {
        namesJson += ","; bandsJson += ","; freqsJson += ",";
        eLoF += ","; eLoS += ","; eLoV += ","; eHiF += ","; eHiS += ","; eHiV += ",";
      }
      namesJson += "\"" + presetNames[i] + "\"";
      bandsJson += presetValid[i] ? String(presetSteps[i]) : "null";
      freqsJson += String(presetFreqMHz[i], 3);
      eLoF += String(edgeLoFreq[i], 3); eLoS += String(edgeLoStep[i]); eLoV += edgeLoValid[i] ? "true" : "false";
      eHiF += String(edgeHiFreq[i], 3); eHiS += String(edgeHiStep[i]); eHiV += edgeHiValid[i] ? "true" : "false";
    }
    for (int i = 0; i < MAX_WIFI_SLOTS; i++) {
      if (i > 0) wifiJson += ",";
      String s = wifiSSID[i];
      s.replace("\\", "\\\\");
      s.replace("\"", "\\\"");
      wifiJson += "\"" + s + "\"";
    }
    namesJson += "]"; bandsJson += "]"; freqsJson += "]"; wifiJson += "]";
    eLoF += "]"; eLoS += "]"; eLoV += "]"; eHiF += "]"; eHiS += "]"; eHiV += "]";
    String json = "{\"fw\":\"" + String(FW_VERSION) +
                  "\",\"author\":\"" + String(FW_AUTHOR) +
                  "\",\"mode\":\"" + String(m) + "\",\"pos\":" + String(cur) +
                  ",\"tol\":" + String(atPosTol) +
                  ",\"en\":" + (motorEnabled ? "true" : "false") +
                  ",\"ant\":" + (antennaMode ? "true" : "false") +
                  ",\"inv\":" + (invertFreqDir ? "true" : "false") +
                  ",\"ap\":" + (isAPMode ? "true" : "false") +
                  ",\"spr\":" + String(stepsPerRev) + ",\"bl\":" + String(backlashSteps) +
                  ",\"le\":" + (limitsEnabled ? "true" : "false") +
                  ",\"lmin\":" + String(minStepLimit) + ",\"lmax\":" + String(maxStepLimit) +
                  ",\"ndA\":" + String(nudgeValA) + ",\"ndB\":" + String(nudgeValB) +
                  ",\"names\":" + namesJson + ",\"bands\":" + bandsJson + ",\"freqs\":" + freqsJson +
                  ",\"eLoF\":" + eLoF + ",\"eLoS\":" + eLoS + ",\"eLoV\":" + eLoV +
                  ",\"eHiF\":" + eHiF + ",\"eHiS\":" + eHiS + ",\"eHiV\":" + eHiV +
                  ",\"wssids\":" + wifiJson + "}";
    server.send(200, "application/json", json);
  });

  server.on("/update", HTTP_POST, []() {
    server.sendHeader("Connection", "close");
    server.send(200, "text/plain", Update.hasError() ? "OTA FAILED" : "OTA OK - Rebooting...");
    delay(500);
    ESP.restart();
  }, []() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
      stopMotor();
      if (stepTimer) timerStop(stepTimer);
      Update.begin(UPDATE_SIZE_UNKNOWN);
    } else if (upload.status == UPLOAD_FILE_WRITE) {
      Update.write(upload.buf, upload.currentSize);
    } else if (upload.status == UPLOAD_FILE_END) {
      Update.end(true);
    }
  });

  server.begin();
}

// =========================================================================
// 7. DYNAMIC WIFI MANAGER (STA FROM PREFERENCES -> AP FALLBACK)
// =========================================================================
void startFallbackAP() {
  isAPMode = true;
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  ipText = "AP:" + WiFi.softAPIP().toString();
  MDNS.begin(MDNS_NAME);
}

void connectBestWiFi() {
  bool anyConfigured = false;
  for (int i = 0; i < MAX_WIFI_SLOTS; i++) {
    wifiSSID[i] = prefs.getString((String("ws_") + i).c_str(), "");
    wifiPASS[i] = prefs.getString((String("wp_") + i).c_str(), "");
    if (wifiSSID[i].length() > 0) anyConfigured = true;
  }

  if (!anyConfigured) {
    startFallbackAP();
    return;
  }

  WiFi.mode(WIFI_STA);
  WiFi.disconnect(true);
  delay(100);

  int found = WiFi.scanNetworks();
  int matchedIndex = -1;
  for (int i = 0; i < MAX_WIFI_SLOTS; i++) {
    if (wifiSSID[i].length() == 0) continue;
    for (int j = 0; j < found; j++) {
      if (WiFi.SSID(j) == wifiSSID[i]) {
        matchedIndex = i;
        break;
      }
    }
    if (matchedIndex >= 0) break;
  }
  WiFi.scanDelete();

  if (matchedIndex >= 0) {
    WiFi.begin(wifiSSID[matchedIndex].c_str(), wifiPASS[matchedIndex].c_str());
    uint32_t startAttempt = millis();
    while (WiFi.status() != WL_CONNECTED && millis() - startAttempt < 7000) {
      delay(200);
    }
    if (WiFi.status() == WL_CONNECTED) {
      isAPMode = false;
      ipText = WiFi.localIP().toString();
      MDNS.begin(MDNS_NAME);
      return;
    }
  }
  startFallbackAP();
}

// =========================================================================
// 8. SETUP & MAIN LOOP - Copyright (c) 2026 G2DJM
// =========================================================================
void setup() {
  Serial.begin(115200);

  prefs.begin("magloop", false);
  antennaMode   = prefs.getBool("antMode", false);
  currentStep   = prefs.getLong("curStep", 0);
  stepsPerRev   = prefs.getLong("spr", 1600);
  backlashSteps = prefs.getLong("bl", 40);
  limitsEnabled = prefs.getBool("limEn", false);
  minStepLimit  = prefs.getLong("limMin", -5000);
  maxStepLimit  = prefs.getLong("limMax", 5000);
  invertFreqDir = prefs.getBool("invDir", true);
  atPosTol      = prefs.getLong("atTol", 10);
  nudgeValA     = prefs.getLong("nd_A2", 50);
  nudgeValB     = prefs.getLong("nd_B2", 200);

  for (int i = 0; i < NUM_BANDS; i++) {
    presetNames[i]   = prefs.getString((String("bN_") + i).c_str(), DEFAULT_NAMES[i]);
    presetValid[i]   = prefs.getBool((String("bV_") + i).c_str(), false);
    presetSteps[i]   = prefs.getLong((String("bS_") + i).c_str(), 0);
    presetFreqMHz[i] = prefs.getFloat((String("bF_") + i).c_str(), DEFAULT_FREQS[i]);

    edgeLoFreq[i]    = prefs.getFloat((String("bLoF_") + i).c_str(), DEFAULT_EDGE_LO[i]);
    edgeLoStep[i]    = prefs.getLong((String("bLoS_") + i).c_str(), 0);
    edgeLoValid[i]   = prefs.getBool((String("bLoV_") + i).c_str(), false);
    edgeHiFreq[i]    = prefs.getFloat((String("bHiF_") + i).c_str(), DEFAULT_EDGE_HI[i]);
    edgeHiStep[i]    = prefs.getLong((String("bHiS_") + i).c_str(), 0);
    edgeHiValid[i]   = prefs.getBool((String("bHiV_") + i).c_str(), false);
  }

  motorEnabled = !antennaMode;

  pinMode(PUL_PIN, OUTPUT);
  pinMode(DIR_PIN, OUTPUT);
  pinMode(ENA_PIN, OUTPUT);
  digitalWrite(PUL_PIN, LOW);
  digitalWrite(DIR_PIN, LOW);
  digitalWrite(ENA_PIN, motorEnabled ? HIGH : LOW);

  tft.init();
  tft.setRotation(0);
  tft.setBrightness(255);

  // Brief boot splash showing installed firmware version and copyright
  tft.fillScreen(0x0841);
  tft.setTextDatum(MC_DATUM);
  tft.setTextColor(0x38BDF8, 0x0841);
  tft.drawString("MagLoop Control", 120, 134, 4);
  tft.setTextColor(0xFFE0, 0x0841);
  tft.drawString(FW_VERSION, 120, 168, 2);
  tft.setTextColor(0xAD55, 0x0841);
  tft.drawString("(c) 2026 " FW_AUTHOR, 120, 194, 1);
  delay(900);

  drawUI();

  stepTimer = timerBegin(1000000);
  timerAttachInterrupt(stepTimer, &onStepTimer);
  applyTimerSpeed(contSpeedPct);

  connectBestWiFi();
  setupWebRoutes();
  uiDirty = true;
}

void loop() {
  server.handleClient();
  handleTouch();

  if (pendingBacklashFinal && currentMode == MODE_STOPPED) {
    pendingBacklashFinal = false;
    delay(60);
    goToStep(backlashTargetStep);
  }

  if (posDirtySave) {
    posDirtySave = false;
    saveCurrentStep();
  }

  if (statusToast.length() > 0 && millis() >= toastUntil) {
    statusToast = "";
    uiDirty = true;
  }

  if (uiDirty) {
    drawUI();
  }
}