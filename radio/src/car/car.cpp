/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

// edgetx-car: settings, car function layer, track keys, EasyLap laps.
// See car.h for the overview.

#include "edgetx.h"
#include "os/time.h"
#include "ff.h"
#include "car/car.h"
#include "telemetry/sensor_names.h"

#if defined(CAR_FORK)

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

extern int32_t getSourceNumFieldValue(int16_t val, int16_t min, int16_t max);

CarSettings carSettings;
CarLapState carLaps;
bool carQuickPick = false;

const char * const carKeyNames[CAR_KEY_COUNT] = {
  "Trim", "ST D/R", "ST expo", "TH fwd", "Brake", "Punch", "Neut brk",
  "ABS", "Traction", "Gyro", "4WS mode", "ESC mode", "Lap tgt",
};
const char * const car4wsModeNames[4] = {"Front", "Counter", "Crab", "Rear"};
const char * const carEscModeNames[3] = {"4WD", "Front", "Rear"};

// Inputs used by the track keys (surface default model: I1 = ST, I2 = TH)
static constexpr uint8_t CAR_INPUT_ST = 0;

// ================================================================ settings

static volatile bool carSettingsDirty = false;

// switch names (storage/yaml/yaml_datastructs_funcs.cpp)
int32_t carSwitchParse(const char * val, uint8_t len);
void carSwitchFormat(int32_t sw, char * buf, size_t len);

void carSettingsDefaults()
{
#define CAR_DEF(f, k, mn, mx, d) carSettings.f = d;
  CAR_SETTINGS(CAR_DEF)
#undef CAR_DEF
}

static int16_t clampSetting(int v, int mn, int mx)
{
  return (int16_t)(v < mn ? mn : (v > mx ? mx : v));
}

void carSettingsLoad()
{
  carSettingsDefaults();
  carLapsClear();
  carResetState();

  UserData * ud = g_model.getUserData("car");
  if (!ud) return;

  // "key=value;key=value;..."
  const char * p = ud->value.c_str();
  while (*p) {
    const char * eq = strchr(p, '=');
    if (!eq) break;
    char key[8];
    size_t klen = eq - p;
    if (klen >= sizeof(key)) klen = sizeof(key) - 1;
    memcpy(key, p, klen);
    key[klen] = '\0';
    const char * val = eq + 1;
    const char * end = val;
    while (*end && *end != ';') end++;
    // numbers, or a switch by name ("SA2", "!SB0"); older files: numbers
    long v;
    bool isNum = (*val >= '0' && *val <= '9') || (*val == '-' && val[1] >= '0' && val[1] <= '9');
    if (isNum) v = strtol(val, nullptr, 10);
    else v = carSwitchParse(val, (uint8_t)min<size_t>(end - val, 32));
#define CAR_PARSE(f, k, mn, mx, d) \
    if (!strcmp(key, k)) carSettings.f = clampSetting(v, mn, mx); else
    CAR_SETTINGS(CAR_PARSE)
#undef CAR_PARSE
    {}  // unknown key: ignored (newer/older fork version)
    p = end;
    while (*p && *p != ';') p++;
    if (*p == ';') p++;
  }
  carResetState();
}

void carSettingsChanged()
{
  carSettingsDirty = true;
}

static void carSettingsSave()
{
  char buf[1024];
  int len = 0;
  buf[0] = '\0';
  // only values that differ from the default are written
  // switches (range -512..512) are written by name, like the model file
#define CAR_SAVE(f, k, mn, mx, d)                                          \
  if (carSettings.f != (d) && len < (int)sizeof(buf) - 24) {               \
    char sw[16] = "";                                                      \
    if ((mn) == -512 && (mx) == 512) carSwitchFormat(carSettings.f, sw, sizeof(sw)); \
    if (sw[0])                                                             \
      len += snprintf(buf + len, sizeof(buf) - len, "%s=%s;", k, sw);      \
    else                                                                   \
      len += snprintf(buf + len, sizeof(buf) - len, "%s=%d;", k, (int)carSettings.f); \
  }
  CAR_SETTINGS(CAR_SAVE)
#undef CAR_SAVE

  if (len == 0) {
    if (g_model.getUserData("car")) g_model.deleteUserData("car");
  } else {
    g_model.setUserData("car", buf);
  }
}

bool carChannelValid(int16_t ch)
{
  return ch >= 1 && ch <= MAX_OUTPUT_CHANNELS;
}

const char * const carChannelUserNames[] = {
  "free", "Steering", "Throttle", "4WS", "Dual ESC", "Gyro", "Brake mix",
};

CarChannelUser carChannelUser(const CarSettings & c, int16_t ch, const int16_t * except)
{
  if (!carChannelValid(ch)) return CAR_CH_FREE;
  struct { const int16_t * f; CarChannelUser u; } order[] = {
    {&c.stCh, CAR_CH_STEERING}, {&c.thCh, CAR_CH_THROTTLE}, {&c.ws4Ch, CAR_CH_4WS},
    {&c.escCh, CAR_CH_ESC}, {&c.gyroCh, CAR_CH_GYRO}, {&c.bmixCh, CAR_CH_BRAKEMIX},
  };
  for (auto & o : order) {
    if (o.f == except) continue;
    if (*o.f == ch) return o.u;
  }
  return CAR_CH_FREE;
}

bool carChannelOwned(const CarSettings & c, const int16_t * chField)
{
  if (!carChannelValid(*chField)) return false;
  // owned when no function before it in the order uses the same channel
  const int16_t * order[] = {&c.stCh, &c.thCh, &c.ws4Ch, &c.escCh, &c.gyroCh, &c.bmixCh};
  for (const int16_t * f : order) {
    if (f == chField) return true;
    if (*f == *chField) return false;
  }
  return true;
}

// ================================================================ helpers

static bool swOn(int16_t sw)            // switch set and active
{
  return sw != SWSRC_NONE && getSwitch(sw);
}

static bool swAllows(int16_t sw)        // no switch = always, else switch active
{
  return sw == SWSRC_NONE || getSwitch(sw);
}

static int32_t pct(int32_t x, int32_t p)  // x * p / 100
{
  return x * p / 100;
}

ExpoData * carActiveExpoLine(uint8_t chn, int8_t side)
{
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    if (ed->chn != chn) continue;
    if (ed->flightModes & (1 << mixerCurrentFlightMode)) continue;
    if (!getSwitch(ed->swtch)) continue;
    if (side < 0 && !(ed->mode & 1)) continue;
    if (side > 0 && !(ed->mode & 2)) continue;
    return ed;
  }
  return nullptr;
}

// ================================================================ mixer layer

static constexpr int32_t NEUTRAL_BAND = 20;  // about 2 % of travel

static void showPopup(const char * label, const char * value);
static void showPopupNum(const char * label, int v, const char * unit);

static uint32_t mixLastMs = 0;
static int32_t stPos = 0;          // steering output after speed, -1024..1024
static int32_t thRamp = 0;         // forward throttle after ramp (traction ramp)
static uint32_t absStartMs = 0;    // brake passed the ABS point
static uint32_t tcStartMs = 0;     // throttle passed the traction point
static CarLaunchState launchState = CAR_LAUNCH_OFF;
static uint32_t launchStartMs = 0;
static CarSettings effective;      // carSettings with knob overrides
static int16_t knobLast[4];
static bool knobPrimed = false;

const char * const carKnobNames[CAR_KNOB_COUNT] = {
  "---", "Fwd rate", "Brake rate", "Punch", "Neut brk", "Gyro gain",
  "4WS rate", "ESC rate", "ABS release", "TC cut",
};
const char * const carBigTimerNames[3] = {"Timer 1", "Lap", "Run"};

void carResetState()
{
  mixLastMs = 0;
  stPos = 0;
  thRamp = 0;
  absStartMs = tcStartMs = 0;
  launchState = CAR_LAUNCH_OFF;
  launchStartMs = 0;
  effective = carSettings;
  knobPrimed = false;
}

CarLaunchState carLaunchState() { return launchState; }
const CarSettings & carEffectiveSettings() { return effective; }

int carKnobPercent(uint8_t i)
{
  if (i >= MAX_POTS) return 0;
  return limit<int>(-100, getValue(MIXSRC_FIRST_POT + i) * 100 / RESX, 100);
}

// ---- knobs: live values between the knob's min and max
static int16_t * knobTarget(CarSettings & e, int16_t fn, int & mn, int & mx)
{
  mn = 0;
  mx = 100;
  switch (fn) {
    case CAR_KNOB_FWD_RATE: return &e.thFwdRate;
    case CAR_KNOB_BRK_RATE: return &e.thBrkRate;
    case CAR_KNOB_PUNCH: mx = 30; return &e.thPunch;
    case CAR_KNOB_NEUT_BRAKE: mx = 50; return &e.thNeutBrk;
    case CAR_KNOB_GYRO:
      return (e.gyroSw != SWSRC_NONE && getSwitch(e.gyroSw)) ? &e.gyroGain2 : &e.gyroGain1;
    case CAR_KNOB_4WS_RATE: return &e.ws4Rate;
    case CAR_KNOB_ESC_RATE: return &e.escRate;
    case CAR_KNOB_ABS_RELEASE: return &e.absRelease;
    case CAR_KNOB_TC_CUT: return &e.tcCut;
    default: return nullptr;
  }
}

static void applyKnobs(CarSettings & e)
{
  const int16_t fn[4] = {e.kn1Fn, e.kn2Fn, e.kn3Fn, e.kn4Fn};
  const int16_t lo[4] = {e.kn1Min, e.kn2Min, e.kn3Min, e.kn4Min};
  const int16_t hi[4] = {e.kn1Max, e.kn2Max, e.kn3Max, e.kn4Max};
  for (uint8_t i = 0; i < 4; i++) {
    bool taken = false;
    for (uint8_t j = 0; j < i; j++) taken = taken || fn[j] == fn[i];
    if (taken) continue;   // an earlier knob already sets this function
    int mn, mx;
    int16_t * target = knobTarget(e, fn[i], mn, mx);
    if (!target) continue;
    int v = carKnobPercent(i);
    int val = lo[i] + (hi[i] - lo[i]) * (v + 100) / 200;
    val = limit<int>(mn, val, mx);
    *target = (int16_t)val;
    if (!knobPrimed) {
      knobLast[i] = v;
    } else if (abs(v - knobLast[i]) >= 3) {
      knobLast[i] = v;
      showPopupNum(carKnobNames[fn[i]], val, "%");
    }
  }
  knobPrimed = true;
}

// ---- throttle shaping shared by the car and the preview graphs
static int32_t fwdShape(const CarSettings & c, int32_t x)
{
  x = min<int32_t>(RESX, x * 100 / c.thFwdFull);           // full throttle at
  if (c.thFwdExpo) x = expo(x, c.thFwdExpo);
  if (c.thPunch) {
    // jump to the punch level off neutral; full trigger stays full
    int32_t p = pct(RESX, c.thPunch);
    x = p + x * (RESX - p) / RESX;
  }
  return x;
}

static int32_t brkShape(const CarSettings & c, int32_t x)
{
  x = max<int32_t>(-RESX, x * 100 / c.thBrkFull);          // full brake at
  if (c.thBrkExpo) x = expo(x, c.thBrkExpo);
  return x;
}

static int32_t fwdFinal(const CarSettings & c, int32_t x, bool idle)
{
  x = pct(x, c.thFwdRate);
  if (idle) {
    int32_t i = pct(RESX, c.thIdleUp);
    x = i + x * (RESX - i) / RESX;
  }
  return x;
}

static int32_t neutralOut(const CarSettings & c, int32_t x, bool idle)
{
  if (idle) return pct(RESX, c.thIdleUp);
  if (c.thNeutBrk > 0 && swAllows(c.thNeutSw)) return -pct(RESX, c.thNeutBrk);
  return x;
}

int32_t carShapeThrottleStatic(const CarSettings & c, int32_t x)
{
  if (swOn(c.thCutSw)) return pct(RESX, c.thCutPos);
  bool idle = c.thIdleUp > 0 && swOn(c.thIdleSw);
  if (x > NEUTRAL_BAND) return fwdFinal(c, fwdShape(c, x), idle);
  if (x < -NEUTRAL_BAND) return pct(brkShape(c, x), c.thBrkRate);
  return neutralOut(c, x, idle);
}

int32_t carShapeSteeringStatic(const CarSettings & c, int32_t x)
{
  return x > 0 ? pct(x, c.stRight) : pct(x, c.stLeft);
}

static int32_t pulse(uint32_t now, uint32_t startMs, int16_t rateHz, int16_t duty)
{
  // returns 1 while the pulse is "on" (full), 0 while released
  uint32_t period = 1000 / (rateHz > 0 ? rateHz : 1);
  uint32_t phase = (now - startMs) % period;
  return phase < period * duty / 100 ? 1 : 0;
}

static int32_t carSteering(const CarSettings & c, int32_t target, uint32_t dt)
{
  if (c.stTurnSpd == 0 && c.stRetSpd == 0) {
    stPos = target;
  } else {
    bool away = (abs(target) > abs(stPos)) && ((target >= 0) == (stPos >= 0));
    int16_t spd = away ? c.stTurnSpd : c.stRetSpd;
    if (spd == 0) {
      stPos = target;
    } else {
      // spd = time in 10 ms for a full sweep (2048 units)
      int32_t step = (int32_t)(2048 * dt / (spd * 10));
      if (step < 1) step = 1;
      if (target > stPos) stPos = min<int32_t>(target, stPos + step);
      else stPos = max<int32_t>(target, stPos - step);
    }
  }
  return carShapeSteeringStatic(c, stPos);
}

static void updateLaunch(const CarSettings & c, int32_t x, uint32_t now)
{
  bool armed = c.thLaunch > 0 && swOn(c.thLaunchSw);
  if (!armed) {
    launchState = CAR_LAUNCH_OFF;
    return;
  }
  bool neutral = abs(x) <= NEUTRAL_BAND;
  switch (launchState) {
    case CAR_LAUNCH_OFF:
      // arming with the trigger pulled waits for neutral first
      if (neutral) launchState = CAR_LAUNCH_READY;
      break;
    case CAR_LAUNCH_READY:
      if (x > NEUTRAL_BAND) {
        launchState = CAR_LAUNCH_ACTIVE;
        launchStartMs = now;
      }
      break;
    case CAR_LAUNCH_ACTIVE:
      if (neutral) launchState = CAR_LAUNCH_READY;
      break;
  }
}

static int32_t carThrottle(const CarSettings & c, int32_t x, uint32_t now, uint32_t dt)
{
  // engine cut overrides everything
  if (swOn(c.thCutSw)) {
    thRamp = 0;
    absStartMs = tcStartMs = 0;
    launchState = CAR_LAUNCH_OFF;
    return pct(RESX, c.thCutPos);
  }

  bool idle = c.thIdleUp > 0 && swOn(c.thIdleSw);
  updateLaunch(c, x, now);

  if (x > NEUTRAL_BAND) {
    absStartMs = 0;
    int32_t y = fwdShape(c, x);

    if (c.tcOn && swAllows(c.tcSw)) {
      if (c.tcMode == 1) {
        // ramp: limit how fast forward throttle can rise
        int32_t step = (int32_t)(RESX * dt / (c.tcRise * 10));
        if (step < 1) step = 1;
        if (y > thRamp + step) y = thRamp + step;
      } else if (y > pct(RESX, c.tcPoint)) {
        if (!tcStartMs) tcStartMs = now;
        if (!pulse(now, tcStartMs, c.tcRate, c.tcDuty))
          y = pct(y, 100 - c.tcCut);
      } else {
        tcStartMs = 0;
      }
    }
    thRamp = y;

    if (launchState == CAR_LAUNCH_ACTIVE) {
      // launch: hold at the launch throttle, then ramp up to the trigger
      uint32_t t = now - launchStartMs;
      uint32_t hold = (uint32_t)c.lcHold * 10, ramp = (uint32_t)c.lcRamp * 10;
      int32_t l = pct(RESX, c.thLaunch);
      if (t < hold) {
        y = min<int32_t>(y, l);
      } else if (t < hold + ramp) {
        y = min<int32_t>(y, l + (RESX - l) * (int32_t)(t - hold) / (int32_t)ramp);
      }
    }
    return fwdFinal(c, y, idle);
  }

  thRamp = 0;
  tcStartMs = 0;

  if (x < -NEUTRAL_BAND) {
    // brake / reverse
    int32_t y = brkShape(c, x);
    if (c.absOn && swAllows(c.absSw) && -y > pct(RESX, c.absPoint)) {
      if (!absStartMs) absStartMs = now;
      uint32_t delay = (uint32_t)c.absDelay * 10;
      if (now - absStartMs >= delay &&
          !pulse(now, absStartMs + delay, c.absRate, c.absDuty))
        y = pct(y, 100 - c.absRelease);
    } else {
      absStartMs = 0;
    }
    return pct(y, c.thBrkRate);
  }

  absStartMs = 0;
  return neutralOut(c, x, idle);
}

void carApplyFunctionsAt(int32_t * q, uint8_t count, uint32_t now)
{
  CarSettings e = carSettings;
  applyKnobs(e);
  effective = e;
  const CarSettings & c = e;

  uint32_t dt = mixLastMs ? now - mixLastMs : 0;
  if (dt > 100) dt = 100;
  mixLastMs = now;

  const bool stOk = carChannelOwned(c, &c.stCh) && c.stCh <= count;
  const bool thOk = carChannelOwned(c, &c.thCh) && c.thCh <= count;
  const uint8_t st = c.stCh - 1, th = c.thCh - 1;

  int32_t steer = 0, thr = 0;

  // outputs are written back only when a function changed them, so the
  // mixer's full resolution is kept when nothing applies
  if (stOk) {
    int32_t in = limit<int32_t>(-RESX, q[st] / 256, RESX);
    steer = carSteering(c, in, dt);
    if (steer != in) q[st] = steer * 256;
  }
  if (thOk) {
    int32_t in = limit<int32_t>(-RESX, q[th] / 256, RESX);
    thr = carThrottle(c, in, now, dt);
    if (thr != in) q[th] = thr * 256;
  }

  // 4WS: rear steering from the steering output
  if (stOk && carChannelOwned(c, &c.ws4Ch) && c.ws4Ch <= count) {
    int32_t rear = pct(steer, c.ws4Rate);
    switch (c.ws4Mode) {
      case 0: rear = 0; break;                       // front only
      case 1: rear = -rear; break;                   // counter steer
      case 2: break;                                 // crab
      case 3: rear = -rear; q[st] = 0; break;        // rear only
    }
    q[c.ws4Ch - 1] = rear * 256;
  }

  // dual ESC: front ESC from the throttle output
  if (thOk && carChannelOwned(c, &c.escCh) && c.escCh <= count) {
    int32_t front = pct(thr, c.escRate);
    if (c.escMode == 1) q[th] = 0;          // front only
    if (c.escMode == 2) front = 0;          // rear only
    q[c.escCh - 1] = front * 256;
  }

  // gyro gain on its own channel
  if (carChannelOwned(c, &c.gyroCh) && c.gyroCh <= count) {
    int16_t gain = swOn(c.gyroSw) ? c.gyroGain2 : c.gyroGain1;
    q[c.gyroCh - 1] = pct(RESX, gain) * 256;
  }

  // brake mixing: brake part of the throttle on a second channel
  if (thOk && carChannelOwned(c, &c.bmixCh) && c.bmixCh <= count) {
    q[c.bmixCh - 1] = (thr < 0 ? pct(thr, c.bmixRate) : 0) * 256;
  }
}

void carApplyFunctions(int32_t * q, uint8_t count)
{
  carApplyFunctionsAt(q, count, time_get_ms());
}

// ================================================================ popup

static char popupLabel[16];
static char popupValue[16];
static volatile uint32_t popupUntil = 0;

static void showPopup(const char * label, const char * value)
{
  strncpy(popupLabel, label, sizeof(popupLabel) - 1);
  popupLabel[sizeof(popupLabel) - 1] = '\0';
  strncpy(popupValue, value, sizeof(popupValue) - 1);
  popupValue[sizeof(popupValue) - 1] = '\0';
  popupUntil = time_get_ms() + 2000;
}

static void showPopupNum(const char * label, int v, const char * unit)
{
  char buf[16];
  snprintf(buf, sizeof(buf), "%d%s", v, unit);
  showPopup(label, buf);
}

void carShowPopup(const char * label, const char * value) { showPopup(label, value); }
void carPopupHide() { popupUntil = 0; }
bool carPopupActive() { return popupUntil && (int32_t)(popupUntil - time_get_ms()) > 0; }
const char * carPopupLabel() { return popupLabel; }
const char * carPopupValue() { return popupValue; }

// ================================================================ track keys

static int16_t stepSetting(int16_t v, bool up, int mn, int mx, int step = 1)
{
  return clampSetting(v + (up ? step : -step), mn, mx);
}

bool carTrackKey(uint8_t trimIdx, bool up, bool first)
{
  if (trimIdx >= 5) return false;
  const int16_t keys[5] = {carSettings.key1, carSettings.key2, carSettings.key3,
                           carSettings.key4, carSettings.key5};
  const int16_t fn = keys[trimIdx];
  if (fn <= CAR_KEY_TRIM || fn >= CAR_KEY_COUNT) return false;

  CarSettings & c = carSettings;
  const char * name = carKeyNames[fn];

  // the knob decides this value: say so instead of changing a stored value
  // that would have no effect
  {
    const int16_t * target = nullptr;
    switch (fn) {
      case CAR_KEY_TH_FWD: target = &c.thFwdRate; break;
      case CAR_KEY_TH_BRAKE: target = &c.thBrkRate; break;
      case CAR_KEY_PUNCH: target = &c.thPunch; break;
      case CAR_KEY_NEUT_BRAKE: target = &c.thNeutBrk; break;
      case CAR_KEY_GYRO: target = swOn(c.gyroSw) ? &c.gyroGain2 : &c.gyroGain1; break;
      default: break;
    }
    int8_t knob = target ? carKnobFor(target) : -1;
    if (knob >= 0) {
      if (first) {
        char buf[16];
        snprintf(buf, sizeof(buf), "KNOB S%d", knob + 1);
        showPopup(name, buf);
      }
      return true;
    }
  }

  switch (fn) {
    case CAR_KEY_ST_DR: {
      ExpoData * ed = carActiveExpoLine(CAR_INPUT_ST, +1);
      SourceNumVal w;
      w.rawValue = ed ? ed->weight : 0;
      if (!ed || w.isSource) {
        showPopup(name, ed ? "source" : "no line");
        return true;
      }
      int v = limit<int>(0, w.value + (up ? 1 : -1), 100);
      w.value = v;
      ed->weight = w.rawValue;
      storageDirty(EE_MODEL);
      showPopupNum(name, v, "%");
      return true;
    }

    case CAR_KEY_ST_EXPO: {
      ExpoData * ed = carActiveExpoLine(CAR_INPUT_ST, +1);
      if (!ed || (ed->curve.type != CURVE_REF_EXPO && ed->curve.value != 0)) {
        showPopup(name, ed ? "curve" : "no line");
        return true;
      }
      SourceNumVal e;
      e.rawValue = ed->curve.value;
      if (e.isSource) {
        showPopup(name, "source");
        return true;
      }
      int v = limit<int>(-100, e.value + (up ? 1 : -1), 100);
      e.value = v;
      ed->curve.type = CURVE_REF_EXPO;
      ed->curve.value = e.rawValue;
      storageDirty(EE_MODEL);
      showPopupNum(name, v, "%");
      return true;
    }

    case CAR_KEY_TH_FWD:
      c.thFwdRate = stepSetting(c.thFwdRate, up, 0, 100);
      showPopupNum(name, c.thFwdRate, "%");
      break;

    case CAR_KEY_TH_BRAKE:
      c.thBrkRate = stepSetting(c.thBrkRate, up, 0, 100);
      showPopupNum(name, c.thBrkRate, "%");
      break;

    case CAR_KEY_PUNCH:
      c.thPunch = stepSetting(c.thPunch, up, 0, 30);
      showPopupNum(name, c.thPunch, "%");
      break;

    case CAR_KEY_NEUT_BRAKE:
      c.thNeutBrk = stepSetting(c.thNeutBrk, up, 0, 50);
      showPopupNum(name, c.thNeutBrk, "%");
      break;

    case CAR_KEY_ABS:
      if (!first) return true;
      c.absOn = up ? 1 : 0;
      showPopup(name, c.absOn ? "ON" : "OFF");
      break;

    case CAR_KEY_TC:
      if (!first) return true;
      c.tcOn = up ? 1 : 0;
      showPopup(name, c.tcOn ? "ON" : "OFF");
      break;

    case CAR_KEY_GYRO:
      if (swOn(c.gyroSw)) {
        c.gyroGain2 = stepSetting(c.gyroGain2, up, 0, 100);
        showPopupNum("Gyro gain 2", c.gyroGain2, "%");
      } else {
        c.gyroGain1 = stepSetting(c.gyroGain1, up, 0, 100);
        showPopupNum("Gyro gain 1", c.gyroGain1, "%");
      }
      break;

    case CAR_KEY_4WS_MODE:
      if (!first) return true;
      c.ws4Mode = (c.ws4Mode + (up ? 1 : 3)) % 4;
      showPopup(name, car4wsModeNames[c.ws4Mode]);
      break;

    case CAR_KEY_ESC_MODE:
      if (!first) return true;
      c.escMode = (c.escMode + (up ? 1 : 2)) % 3;
      showPopup(name, carEscModeNames[c.escMode]);
      break;

    case CAR_KEY_LAP_TARGET: {
      c.lapTarget = stepSetting(c.lapTarget, up, 0, 9999, 10);
      char buf[16];
      if (c.lapTarget == 0)
        strcpy(buf, "OFF");
      else
        snprintf(buf, sizeof(buf), "%d.%02d", c.lapTarget / 100, c.lapTarget % 100);
      showPopup(name, buf);
      break;
    }
  }

  carSettingsChanged();
  return true;
}

// ================================================================ racing mode

bool carRacingMode()
{
  return swOn(carSettings.raceSw);
}

// ================================================================ laps

enum CarLapEventType : uint8_t { LAP_EVT_NONE, LAP_EVT_LAP, LAP_EVT_START };
struct CarLapEvent {
  CarLapEventType type;
  bool best;
  bool slower;
  uint16_t number;
  uint32_t ms;
  int32_t cv;   // car battery at the crossing, 0.01 V (-1 unknown)
};

static CarLapEvent lapEvents[4];
static volatile uint8_t lapEvtHead = 0, lapEvtTail = 0;
static char lastLapText[20];
static bool lapTextPrimed = false;
static bool lapMuted = false;

void carLapsClear()
{
  memset(&carLaps, 0, sizeof(carLaps));
}

bool carLapsMuted() { return lapMuted; }
void carLapsToggleMute() { lapMuted = !lapMuted; }

void carFormatLap(char * buf, uint32_t ms)
{
  if (ms > 999999) ms = 999999;  // 999.999 s: keeps the text short
  snprintf(buf, 16, "%u.%03u", (unsigned)(ms / 1000), (unsigned)(ms % 1000));
}

static void pushLapEvent(const CarLapEvent & e)
{
  uint8_t next = (lapEvtHead + 1) % 4;
  if (next == lapEvtTail) return;  // queue full: drop
  lapEvents[lapEvtHead] = e;
  lapEvtHead = next;
}

void carLapText(uint8_t module, const char * text)
{
  (void)module;
  if (!text) return;

  // the trackside repeats the same text: act on changes only
  if (lapTextPrimed && !strncmp(text, lastLapText, sizeof(lastLapText) - 1)) return;
  strncpy(lastLapText, text, sizeof(lastLapText) - 1);
  lastLapText[sizeof(lastLapText) - 1] = '\0';
  carLaps.seen = true;

  if (!lapTextPrimed) {
    // first text after power-on / model load: don't replay an old lap
    lapTextPrimed = true;
    carLaps.waiting = !strncmp(text, "EZ WAIT", 7);
    return;
  }

  if (!strncmp(text, "EZ WAIT", 7)) {
    carLaps.waiting = true;
    return;
  }
  carLaps.waiting = false;

  if (text[0] != 'L') return;
  char * end;
  long n = strtol(text + 1, &end, 10);
  if (end == text + 1) return;

  if (n == 0) {
    // "L0 START": new run
    carLapsClear();
    carLaps.seen = true;
    carLaps.lastCrossMs = time_get_ms();
    CarLapEvent e = {LAP_EVT_START, false, false, 0, 0, -1};
    pushLapEvent(e);
    return;
  }

  // "L12 23.456"
  if (*end != ' ') return;
  char * end2;
  long sec = strtol(end + 1, &end2, 10);
  if (*end2 != '.') return;
  const char * f = end2 + 1;
  long frac = 0;
  int digits = 0;
  while (*f >= '0' && *f <= '9' && digits < 3) {
    frac = frac * 10 + (*f - '0');
    f++;
    digits++;
  }
  while (digits < 3) { frac *= 10; digits++; }
  uint32_t ms = (uint32_t)sec * 1000 + (uint32_t)frac;
  if (ms == 0) return;

  CarLapEvent e = {LAP_EVT_LAP, false, false, (uint16_t)n, ms, -1};
  e.best = carLaps.bestMs == 0 || ms < carLaps.bestMs;
  e.slower = carLaps.bestMs != 0 && !e.best;

  if (carLaps.count == CAR_MAX_LAPS) {
    memmove(&carLaps.laps[0], &carLaps.laps[1], sizeof(CarLap) * (CAR_MAX_LAPS - 1));
    carLaps.count--;
  }
  carLaps.laps[carLaps.count].number = (uint16_t)n;
  carLaps.laps[carLaps.count].ms = ms;
  carLaps.count++;
  carLaps.total++;
  carLaps.sumMs += ms;
  if (e.best) {
    carLaps.bestMs = ms;
    carLaps.bestLap = (uint16_t)n;
  }
  carLaps.lastCrossMs = time_get_ms();
  pushLapEvent(e);
}

// car battery (RxBt sensor) in 0.01 V, or -1 when there is no fresh value
int32_t carBatteryCentivolts()
{
  for (int i = 0; i < MAX_TELEMETRY_SENSORS; i++) {
    const TelemetrySensor & s = g_model.telemetrySensors[i];
    if (!s.isAvailable() || strncmp(s.label, STR_SENSOR_BATT, TELEM_LABEL_LEN) != 0) continue;
    if (!telemetryItems[i].isAvailable() || telemetryItems[i].isOld()) return -1;
    int32_t v = telemetryItems[i].value;
    if (s.prec == 1) v *= 10;
    else if (s.prec == 0) v *= 100;
    return v;
  }
  return -1;
}

static void logLap(const CarLapEvent & e)
{
  FIL file;
  if (f_open(&file, "/LOGS/ezlap.csv", FA_OPEN_ALWAYS | FA_WRITE | FA_OPEN_APPEND) != FR_OK) {
    f_mkdir("/LOGS");  // first lap on a fresh SD card
    if (f_open(&file, "/LOGS/ezlap.csv", FA_OPEN_ALWAYS | FA_WRITE | FA_OPEN_APPEND) != FR_OK)
      return;
  }
  char name[LEN_MODEL_NAME + 1];
  memcpy(name, g_model.header.name, LEN_MODEL_NAME);
  name[LEN_MODEL_NAME] = '\0';
  for (char * c = name; *c; c++)
    if (*c == ',') *c = ' ';
  // date time,model,lap,ms,car volts (5th column empty without telemetry)
  char volts[12] = "";
  if (e.cv >= 0) snprintf(volts, sizeof(volts), "%d.%02d", (int)(e.cv / 100), (int)(e.cv % 100));
  char line[112];
#if defined(RTCLOCK)
  struct gtm t;
  gettime(&t);
  snprintf(line, sizeof(line), "%04d-%02d-%02d %02d:%02d:%02d,%s,%u,%lu,%s\n",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min,
           t.tm_sec, name, (unsigned)e.number, (unsigned long)e.ms, volts);
#else
  snprintf(line, sizeof(line), "0000-00-00 00:00:00,%s,%u,%lu,%s\n", name,
           (unsigned)e.number, (unsigned long)e.ms, volts);
#endif
  f_puts(line, &file);
  f_close(&file);
}

static void announceLap(const CarLapEvent & e)
{
  const CarSettings & c = carSettings;
  if (lapMuted) return;

  if (e.type == LAP_EVT_START) {
    if (c.lapBeep) audioQueue.playTone(1500, 80, 0);
    return;
  }

  if (c.lapVoice) {
    if (c.lapTarget > 0) {
      // lap navigate: say how far from the target lap time (+ slower, - faster)
      int32_t delta10 = (int32_t)(e.ms / 10) - c.lapTarget;
      playNumber(delta10, UNIT_SECONDS, PREC2, 0);
    } else {
      playNumber(e.ms / 10, UNIT_SECONDS, PREC2, 0);
    }
  }
  if (c.lapBeep) {
    if (e.best && carLaps.total > 1) {
      audioQueue.playTone(2000, 120, 40);
      audioQueue.playTone(2500, 120, 0);
    } else if (e.slower) {
      audioQueue.playTone(600, 150, 0);
    }
  }
}

// ================================================================ periodic (UI task)

static uint32_t voltLowSince = 0;
static uint32_t voltAlarmNext = 0;

// ---- cell count: manual, or detected 1 s after the battery reading
// appears (LiPo/LiFe/LiHV packs: cells = pack / 4.35 V rounded up)
static uint8_t detectedCells = 0;
static uint32_t battSeenSince = 0;

static void detectCells(uint32_t now)
{
  int32_t cv = carBatteryCentivolts();
  if (cv <= 0) {
    battSeenSince = 0;
    detectedCells = 0;   // pack changed or link lost: detect again
    return;
  }
  if (!battSeenSince) battSeenSince = now;
  if (!detectedCells && now - battSeenSince > 1000)
    detectedCells = (uint8_t)limit<int32_t>(1, (cv + 434) / 435, 8);
}

uint8_t carCellCount()
{
  return carSettings.cells ? (uint8_t)carSettings.cells : detectedCells;
}

int32_t carCellCentivolts()
{
  int32_t cv = carBatteryCentivolts();
  uint8_t n = carCellCount();
  if (cv < 0 || !n) return -1;
  return cv / n;
}

static void checkVoltageAlarm(uint32_t now)
{
  const CarSettings & c = carSettings;
  detectCells(now);
  if (!c.cellAlarm) return;
  int32_t cell = carCellCentivolts();
  if (cell < 0) {
    voltLowSince = 0;
    return;
  }
  if (cell > 0 && cell < c.cellAlarm) {
    if (!voltLowSince) voltLowSince = now;
    if (now - voltLowSince > 2000 && (int32_t)(now - voltAlarmNext) >= 0) {
      AUDIO_WARNING1();
      haptic.play(30, 10, PLAY_NOW);
      char buf[16];
      snprintf(buf, sizeof(buf), "%d.%02dV/cell", (int)(cell / 100), (int)(cell % 100));
      showPopup("CAR BATT LOW", buf);
      voltAlarmNext = now + 15000;
    }
  } else {
    voltLowSince = 0;
  }
}

// ---- which control sets a setting (Car Setup marks those rows)
int8_t carKnobFor(const int16_t * field)
{
  const int16_t fn[4] = {carSettings.kn1Fn, carSettings.kn2Fn, carSettings.kn3Fn, carSettings.kn4Fn};
  for (int8_t i = 0; i < 4; i++) {
    if (fn[i] == CAR_KNOB_GYRO) {
      if (field == &carSettings.gyroGain1 || field == &carSettings.gyroGain2) return i;
      continue;
    }
    int mn, mx;
    if (fn[i] && knobTarget(carSettings, fn[i], mn, mx) == field) return i;
  }
  return -1;
}

int8_t carKeyFor(uint8_t keyFunction)
{
  const int16_t k[5] = {carSettings.key1, carSettings.key2, carSettings.key3, carSettings.key4, carSettings.key5};
  for (int8_t i = 0; i < 5; i++)
    if (k[i] == keyFunction) return i;
  return -1;
}

bool carSetTargetFromBest()
{
  if (!carLaps.bestMs) return false;
  carSettings.lapTarget = (int16_t)limit<uint32_t>(1, (carLaps.bestMs + 5) / 10, 9999);
  carSettingsChanged();
  char buf[16];
  snprintf(buf, sizeof(buf), "%d.%02d", carSettings.lapTarget / 100, carSettings.lapTarget % 100);
  showPopup("LAP TARGET", buf);
  return true;
}

void carPeriodic()
{
  uint32_t now = time_get_ms();

  if (carSettingsDirty) {
    carSettingsDirty = false;
    carSettingsSave();
  }

  while (lapEvtTail != lapEvtHead) {
    CarLapEvent e = lapEvents[lapEvtTail];
    lapEvtTail = (lapEvtTail + 1) % 4;
    announceLap(e);
    if (e.type == LAP_EVT_LAP) {
      e.cv = carBatteryCentivolts();
      logLap(e);
    }
  }

  checkVoltageAlarm(now);
}

#endif  // CAR_FORK
