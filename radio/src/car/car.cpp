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
#include "hal/adc_driver.h"
#include "ff.h"
#include "car/car.h"
#include "tasks/mixer_task.h"
#include "serial.h"
#include "hal/serial_driver.h"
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
  "ABS", "Traction", "Gyro", "4WS mode", "ESC mode", "Lap tgt", "Lap",
  "Aux 1", "Aux 2", "Aux 3", "Aux 4", "Profile", "Speak",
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

// ---- track profiles: the settings each profile holds its own value of

#define CAR_PROFILED(P)                                                          \
  P(stDr) P(stExpo) P(stCurve) P(stP1) P(stP2) P(stP3) P(stTurnSpd) P(stRetSpd)  \
  P(thFwdRate) P(thBrkRate) P(thFwdFull) P(thBrkFull) P(thFwdExpo) P(thBrkExpo)  \
  P(thFwdCurve) P(thF1) P(thF2) P(thF3) P(thBrkCurve) P(thB1) P(thB2) P(thB3)    \
  P(thPunch) P(thNeutBrk) P(thBrkSpd) P(absOn) P(absPoint) P(absRelease)         \
  P(absRate) P(absDuty) P(absDelay) P(absSteer) P(tcOn) P(tcMode) P(tcPoint)     \
  P(tcCut) P(tcRate) P(tcDuty) P(tcRise) P(gyroGain1) P(gyroGain2) P(ws4Rate)    \
  P(escRate) P(lapTarget)

#define PROF_OFFSET(f) (uint16_t) offsetof(CarSettings, f),
static const uint16_t profOffsets[] = {CAR_PROFILED(PROF_OFFSET)};
#undef PROF_OFFSET
static constexpr uint8_t PROF_COUNT = DIM(profOffsets);
static int16_t profVals[3][PROF_COUNT];   // P1..P3 (the active one may be newer in carSettings)
static uint8_t activeProfile = 0;
static bool profPrimed = false;
static void knobPickupRearm();   // knobs: pick up the (new) saved values again
static void knobPickupForce();   // knobs hold restored values, also with pickup off
static void knobForceClear();
static bool knobHolds(int8_t knob);   // a restored value until the knob reaches it
static int8_t inputJobOfField(const int16_t * field);   // a knob does it on the inputs
static void knobJobsLoaded();                          // earlier knob jobs onto the inputs
static void knobJobsRescan();                          // the model's inputs changed

static int16_t & profField(CarSettings & c, uint8_t i)
{
  return *(int16_t *)((char *)&c + profOffsets[i]);
}

// every setting: offset, key and range (for the profile keys)
struct CarKeyInfo {
  uint16_t off;
  const char * key;
  int32_t mn, mx;
};
#define CAR_INFO(f, k, mn, mx, d) {(uint16_t)offsetof(CarSettings, f), k, (mn), (mx)},
static const CarKeyInfo carInfo[] = {CAR_SETTINGS(CAR_INFO)};
#undef CAR_INFO

static const CarKeyInfo * infoAt(uint16_t off)
{
  for (const CarKeyInfo & k : carInfo)
    if (k.off == off) return &k;
  return nullptr;
}

// the active profile's values (in carSettings) into its slot. P2 and P3
// follow P1 where they hold the same value: a change made in P1 also goes to
// them (only their own changes are kept apart, as in the model file).
static void profCapture()
{
  for (uint8_t i = 0; i < PROF_COUNT; i++) {
    const int16_t now = profField(carSettings, i);
    if (activeProfile == 0 && profVals[0][i] != now) {
      for (uint8_t p = 1; p < 3; p++)
        if (profVals[p][i] == profVals[0][i]) profVals[p][i] = now;
    }
    profVals[activeProfile][i] = now;
  }
}

static void profAllFromSettings()
{
  for (uint8_t p = 0; p < 3; p++)
    for (uint8_t i = 0; i < PROF_COUNT; i++) profVals[p][i] = profField(carSettings, i);
}

uint8_t carProfile() { return activeProfile; }

// slot of a per-profile setting of carSettings, -1 = not per profile
static int profIndex(const int16_t * field)
{
  const char * p = (const char *)field;
  const char * base = (const char *)&carSettings;
  if (p < base || p >= base + sizeof(CarSettings)) return -1;
  for (uint8_t i = 0; i < PROF_COUNT; i++)
    if (profOffsets[i] == (uint16_t)(p - base)) return i;
  return -1;
}

bool carProfileField(const int16_t * field)
{
  return profIndex(field) >= 0;
}

void carProfileSelect(uint8_t p)
{
  if (p > 2 || p == activeProfile) return;
  profCapture();                         // keep the edits of the profile we leave
  for (uint8_t i = 0; i < PROF_COUNT; i++) profField(carSettings, i) = profVals[p][i];
  activeProfile = p;
  knobForceClear();                      // a restore's hold was for the profile we leave
  knobPickupRearm();                     // knobs leave the new profile's values alone
}

uint8_t carProfileDiffers(uint8_t p)
{
  if (p > 2) return 0;
  profCapture();
  uint8_t n = 0;
  for (uint8_t i = 0; i < PROF_COUNT; i++) n += profVals[p][i] != profVals[0][i];
  return n;
}

bool carProfilesUsed()
{
  return carSettings.profSrc != 0 || carSettings.profSel != 0 || activeProfile != 0 ||
         carProfileDiffers(1) || carProfileDiffers(2);
}

void carProfileCopy(uint8_t from, uint8_t to)
{
  if (from > 2 || to > 2 || from == to) return;
  profCapture();
  memcpy(profVals[to], profVals[from], sizeof(profVals[0]));
  if (to == activeProfile)
    for (uint8_t i = 0; i < PROF_COUNT; i++) profField(carSettings, i) = profVals[to][i];
  carSettingsChanged();
}

void carSetForProfiles(int16_t * field, int16_t value)
{
  const int i = profIndex(field);
  if (i < 0) {
    *field = value;
    return;
  }
  profCapture();                      // the active profile's edits first
  const int16_t was = profVals[0][i];
  for (uint8_t p = 0; p < 3; p++)
    if (p == 0 || profVals[p][i] == was) profVals[p][i] = value;
  *field = profVals[activeProfile][i];
}

// ---- baselines: each profile's tuning as it was saved. A baseline holds
// the values the car uses: where a knob sets a value (pickup off: the knob
// decides), the knob's value, not the saved one it overrides.
static int16_t baseVals[3][PROF_COUNT];
static uint8_t baseSaved = 0;      // bit per profile
static uint32_t baseStamp[3];      // MMDDhhmm when saved, 0 = no clock

bool carBaselineSaved(uint8_t p) { return p < 3 && (baseSaved & (1 << p)); }
uint32_t carBaselineStamp(uint8_t p) { return p < 3 ? baseStamp[p] : 0; }

// per-profile setting i of the active profile as the car uses it now: the
// knob's value where a knob decides it (pickup off, not holding a restored
// value); with pickup on the saved value is the knob's once it took over
static int16_t profInUse(uint8_t i)
{
  const int16_t * stored = &profField(carSettings, i);
  if (inputJobOfField(stored) >= 0) return *stored;   // the input's knob: not in baselines
  const int8_t knob = carKnobFor(stored);
  if (knob < 0 || carSettings.knobPick || knobHolds(knob)) return *stored;
  return *(const int16_t *)((const char *)&carEffectiveSettings() + profOffsets[i]);
}

uint8_t carBaselineChanges(uint8_t p)
{
  if (!carBaselineSaved(p)) return 0;
  profCapture();
  uint8_t n = 0;
  for (uint8_t i = 0; i < PROF_COUNT; i++)
    n += (p == activeProfile ? profInUse(i) : profVals[p][i]) != baseVals[p][i];
  return n;
}

void carBaselineSave()
{
  const uint8_t p = activeProfile;
  profCapture();
  for (uint8_t i = 0; i < PROF_COUNT; i++) baseVals[p][i] = profInUse(i);
  baseSaved |= 1 << p;
  baseStamp[p] = 0;
#if defined(RTCLOCK)
  if (rtcIsValid()) {
    struct gtm t;
    gettime(&t);
    baseStamp[p] = (uint32_t)(t.tm_mon + 1) * 1000000 + t.tm_mday * 10000 + t.tm_hour * 100 + t.tm_min;
  }
#endif
  carSettingsChanged();
}

bool carBaselineRestore()
{
  const uint8_t p = activeProfile;
  if (!carBaselineSaved(p)) return false;
  profCapture();
  for (uint8_t i = 0; i < PROF_COUNT; i++) {
    const int16_t was = profVals[p][i];
    for (uint8_t q = 0; q < 3; q++) {
      // P1 back to its baseline: P2 / P3 that followed P1 follow it back
      if (q == p || (p == 0 && profVals[q][i] == was)) profVals[q][i] = baseVals[p][i];
    }
    profField(carSettings, i) = profVals[p][i];
  }
  // a value a knob sets comes back too: it holds until the knob reaches it
  // (as with pickup, whatever the Pickup setting), so the car uses the
  // baseline from now on
  knobPickupForce();
  carSettingsChanged();
  return true;
}

void carSettingsCopyFrom(uint8_t carType, const char * text)
{
  g_model.carType = carType & 3;   // Race, Bash, Crawler or Drift (2 bits)
  if (!text || !*text) g_model.deleteUserData("car");
  else g_model.setUserData("car", text);
  carSettingsLoad(false);
  // the setup checks were the other car's (its channels, servos, ESC and
  // receiver): this car's are still to do, and CAR SETUP offers them
  carWizardRestart();
  carSettings.wizFlags = CAR_WIZ_RUNNING;
}

// ---- setup wizard progress: a state per step, and for a verified step a
// signature of what the driver checked

static_assert(offsetof(CarSettings, wizSig8) - offsetof(CarSettings, wizSig1) ==
                (CAR_WIZ_STEPS - 1) * sizeof(int16_t), "wizard signatures in a row");

static int16_t & wizSig(uint8_t step) { return (&carSettings.wizSig1)[step]; }

uint8_t carWizardState(uint8_t step)
{
  if (step == CAR_WIZ_RECEIVER) return carSettings.wizRx;
  return step < CAR_WIZ_STEPS ? (carSettings.wizState >> (2 * step)) & 3 : CAR_WIZ_PENDING;
}

// a limit as set: its number, or for a source its code (not the value it
// has now, which may change while driving)
static int32_t limitCode(uint16_t raw, int32_t number)
{
  LimitNumVal v;
  v.rawValue = raw;
  return v.isSource ? 0x10000 + raw : number;
}

// what a step checks, as a number: its channel, then what the check saw of
// that channel's output. Centre and ends as the servo gets them (reverse
// applies after the end points), so reversing a channel with no sub-trim
// keeps its centre.
static int16_t wizardSignature(uint8_t step)
{
  const bool steer = step <= CAR_WIZ_ST_RIGHT;
  const int16_t ch = steer ? carSettings.stCh : carSettings.thCh;
  uint32_t h = 2166136261u;   // FNV-1a
  auto mix = [&h](int32_t v) {
    for (uint8_t b = 0; b < 4; b++) {
      h ^= (uint8_t)(v >> (8 * b));
      h *= 16777619u;
    }
  };
  mix(step);
  if (step == CAR_WIZ_RECEIVER) {
    // the receiver: how the radio talks to it (each RF module's type,
    // protocol and receiver number), not its power or telemetry settings
    for (uint8_t m = 0; m < NUM_MODULES; m++) {
      const ModuleData & md = g_model.moduleData[m];
      mix(md.type);
      if (md.type == MODULE_TYPE_NONE) continue;
      mix(md.subType);
      mix(g_model.header.modelId[m]);
      if (md.type == MODULE_TYPE_MULTIMODULE) mix(md.raw[0]);   // its RF protocol
    }
  } else {
    mix(ch);
  }
  if (step != CAR_WIZ_RECEIVER && ch >= 1 && ch <= MAX_OUTPUT_CHANNELS) {
    const LimitData * ld = limitAddress(ch - 1);
    const int32_t sign = ld->revert ? -1 : 1;
    const int32_t ofs = limitCode(ld->offset, sign * LIMIT_OFS(ld));
    const int32_t lo = limitCode(ld->min, sign * LIMIT_MIN(ld));
    const int32_t hi = limitCode(ld->max, sign * LIMIT_MAX(ld));
    switch (step) {
      case CAR_WIZ_ST_DIR:
      case CAR_WIZ_TH_DIR:
        mix(ld->revert);
        mix(ld->curve);
        break;
      case CAR_WIZ_ST_CENTRE:
        mix(ld->ppmCenter);
        mix(ofs);
        mix(ld->curve);
        break;
      case CAR_WIZ_ST_LEFT:
      case CAR_WIZ_ST_RIGHT:
        mix(ld->ppmCenter);
        mix(step == CAR_WIZ_ST_LEFT ? lo : hi);
        mix(ld->symetrical);
        if (ld->symetrical) mix(ofs);
        mix(ld->curve);
        break;
      case CAR_WIZ_ESC:   // the ESC learnt neutral, full throttle and full brake
        mix(ld->ppmCenter);
        mix(ofs);
        mix(lo);
        mix(hi);
        mix(ld->symetrical);
        mix(ld->curve);
        break;
      default:            // failsafe: the throttle's neutral, the radio's failsafe
        mix(ld->ppmCenter);
        mix(ofs);
        mix(ld->curve);
        for (uint8_t m = 0; m < NUM_MODULES; m++) mix(g_model.moduleData[m].failsafeMode);
        mix(g_model.failsafeChannels[ch - 1]);
        break;
    }
  }
  const int16_t sig = (int16_t)((h ^ (h >> 15)) & 0x7fff);
  return sig ? sig : 1;
}

void carWizardSetState(uint8_t step, uint8_t state)
{
  if (step >= CAR_WIZ_STEPS) return;
  const int16_t sig = state == CAR_WIZ_VERIFIED ? wizardSignature(step) : 0;
  if (step == CAR_WIZ_RECEIVER) {
    if (carSettings.wizRx == (state & 3) && sig == wizSig(step)) return;
    carSettings.wizRx = state & 3;
  } else {
    const int shift = 2 * step;
    const int16_t v = (carSettings.wizState & ~(3 << shift)) | ((state & 3) << shift);
    if (v == carSettings.wizState && sig == wizSig(step)) return;
    carSettings.wizState = v;
  }
  wizSig(step) = sig;
  carSettingsChanged();
}

void carWizardRestart()
{
  carSettings.wizState = 0;
  carSettings.wizRx = 0;
  carSettings.wizFlags = 0;
  for (uint8_t s = 0; s < CAR_WIZ_STEPS; s++) wizSig(s) = 0;
  carSettingsChanged();
}

// a verified step whose channel or output changed since the driver checked
// it (Servos, Outputs, Companion...): configured again, Continue setup.
// The receiver step: verified whenever the radio gets its telemetry.
static void checkWizardSteps()
{
  if (TELEMETRY_STREAMING()) {
    if (carSettings.wizFlags & CAR_WIZ_RX_BY_HAND) {   // the radio sees it now
      carSettings.wizFlags &= ~CAR_WIZ_RX_BY_HAND;
      carSettingsChanged();
    }
    // (also after a change of the RF setup: the link shows it still works)
    carWizardSetState(CAR_WIZ_RECEIVER, CAR_WIZ_VERIFIED);
  }
  if (!(carSettings.wizState & 0x2aaa) && carSettings.wizRx != CAR_WIZ_VERIFIED) return;
  bool undone = false;
  for (uint8_t s = 0; s < CAR_WIZ_STEPS; s++) {
    if (carWizardState(s) != CAR_WIZ_VERIFIED || wizSig(s) == wizardSignature(s)) continue;
    carWizardSetState(s, CAR_WIZ_CONFIGURED);
    if (s == CAR_WIZ_RECEIVER) carSettings.wizFlags &= ~CAR_WIZ_RX_BY_HAND;
    undone = true;
  }
  if (undone && !(carSettings.wizFlags & CAR_WIZ_RUNNING)) {
    carSettings.wizFlags |= CAR_WIZ_RUNNING;
    carSettingsChanged();
  }
}

void carSettingsDefaults()
{
#define CAR_DEF(f, k, mn, mx, d) carSettings.f = d;
  CAR_SETTINGS(CAR_DEF)
#undef CAR_DEF
  activeProfile = 0;
  profPrimed = false;
  profAllFromSettings();
  baseSaved = 0;
  for (uint8_t p = 0; p < 3; p++) baseStamp[p] = 0;
}

static int16_t clampSetting(int v, int mn, int mx)
{
  return (int16_t)(v < mn ? mn : (v > mx ? mx : v));
}

// The first car settings (December 2026) held the steering end points as
// "stl" / "str" (% of the full travel, applied before the output limits).
// The end points are the steering channel's output limits now (Servos):
// scale those limits by the old values, so the servo travels as before.
static void migrateSteeringEnds(int left, int right)
{
  if (!carChannelValid(carSettings.stCh)) return;
  LimitData * ld = limitAddress(carSettings.stCh - 1);
  auto isSource = [](uint16_t raw) {
    LimitNumVal v;
    v.rawValue = raw;
    return (bool)v.isSource;
  };
  // EdgeTX scales the travel from the sub-trim to each end point
  int ofs = isSource(ld->offset) ? 0 : LIMIT_OFS(ld);
#if defined(PPM_LIMITS_SYMETRICAL)
  if (ld->symetrical) ofs = 0;
#endif
  auto scale = [ofs](int end, int pct) {
    const int d = (end - ofs) * pct;
    return ofs + (d >= 0 ? (d + 50) / 100 : (d - 50) / 100);
  };
  if (right >= 0 && right != 100 && !isSource(ld->max)) {
    const int mx = limit<int>(0, scale(LIMIT_MAX(ld), right), LIMIT_EXT_MAX);
    ld->max = makeLimitNumVal(mx - LIMIT_STD_MAX);
  }
  if (left >= 0 && left != 100 && !isSource(ld->min)) {
    const int mn = limit<int>(-LIMIT_EXT_MAX, scale(LIMIT_MIN(ld), left), 0);
    ld->min = makeLimitNumVal(mn + LIMIT_STD_MAX);
  }
  storageDirty(EE_MODEL);
}

void carSettingsLoad(bool fromModelFile)
{
  carSettingsDefaults();
  carLapsReset();
  carResetState();
  carWarningsClear();
  carRfReturn();   // a failsafe check in progress ends (back at neutral)

  UserData * ud = g_model.getUserData("car");
  if (!ud) {
    knobJobsLoaded();   // knobs set by hand on the inputs
    return;
  }

  int oldLeft = -1, oldRight = -1;   // "stl" / "str" of the first version

  // "key=value;key=value;...": the plain keys, then "2key" / "3key" of
  // profiles 2 and 3 (they start as profile 1), then the baselines of
  // P1-P3: "4@" / "5@" / "6@" (when saved) and "4key" ... (defaults otherwise)
  const CarSettings & def = carDefaults();
  for (int pass = 0; pass < 2; pass++) {
  if (pass == 1) profAllFromSettings();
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
    const bool profKey = key[0] == '2' || key[0] == '3';
    const bool baseKey = key[0] >= '4' && key[0] <= '6';
    if (pass == 0 && baseKey && key[1] == '@') {
      const uint8_t b = key[0] - '4';
      baseSaved |= 1 << b;
      baseStamp[b] = (uint32_t)(v < 0 ? 0 : v);
      for (uint8_t i = 0; i < PROF_COUNT; i++)
        baseVals[b][i] = profField(const_cast<CarSettings &>(def), i);
    } else if (pass == 1 && baseKey) {
      const uint8_t b = key[0] - '4';
      for (uint8_t i = 0; i < PROF_COUNT; i++) {
        const CarKeyInfo * k = infoAt(profOffsets[i]);
        if (k && !strcmp(key + 1, k->key)) baseVals[b][i] = clampSetting(v, k->mn, k->mx);
      }
    } else if (baseKey) {
      // the other pass
    } else if (pass == 0 && !profKey) {
#define CAR_PARSE(f, k, mn, mx, d) \
      if (!strcmp(key, k)) carSettings.f = clampSetting(v, mn, mx); else
      CAR_SETTINGS(CAR_PARSE)
#undef CAR_PARSE
      {
        // unknown key: ignored (newer/older fork version), except the
        // steering end points of the first version
        if (!strcmp(key, "stl")) oldLeft = clampSetting(v, 0, 100);
        else if (!strcmp(key, "str")) oldRight = clampSetting(v, 0, 100);
      }
    } else if (pass == 1 && profKey) {
      const uint8_t prof = key[0] - '1';
      for (uint8_t i = 0; i < PROF_COUNT; i++) {
        const CarKeyInfo * k = infoAt(profOffsets[i]);
        if (k && !strcmp(key + 1, k->key)) profVals[prof][i] = clampSetting(v, k->mn, k->mx);
      }
    }
    p = end;
    while (*p && *p != ';') p++;
    if (*p == ';') p++;
  }
  }
  if (oldLeft >= 0 || oldRight >= 0) {
    // the model's own file: its limits and the settings text are saved
    // together, so this happens once. Settings copied from another model
    // don't bring that model's end points.
    if (fromModelFile) migrateSteeringEnds(oldLeft, oldRight);
    carSettingsChanged();   // saved again without the old keys
  }
  knobJobsLoaded();
  // earlier builds checked the failsafe by switching the radio off and on
  carSettings.wizFlags &= ~CAR_WIZ_OLD_FAILSAFE;
  carResetState();
}

void carSettingsChanged()
{
  carSettingsDirty = true;
}

// ---- the settings as text in the model file: "key=value;" for every
// setting away from its default (switches by name, like the model file),
// then "2key=value;" / "3key=value;" where profiles 2 and 3 differ from
// profile 1. The save buffer holds the longest text the settings can take
// (every setting at its longest value, the longest switch name on every
// switch, P2 and P3 different everywhere), so a save never drops a setting.

static constexpr size_t CAR_SW_TEXT = 23;   // longest switch name: "!TELEMETRY_STREAMING"

static constexpr size_t textLen(const char * s)
{
  size_t n = 0;
  while (s[n]) n++;
  return n;
}

static constexpr size_t numLen(int32_t v)
{
  return v < 0 ? 1 + numLen(-v) : (v < 10 ? 1 : 1 + numLen(v / 10));
}

// longest value text of a setting with this range (a value between the
// ends never has more digits than the end on its side)
static constexpr size_t valueLen(int32_t mn, int32_t mx)
{
  const size_t n = numLen(mn) > numLen(mx) ? numLen(mn) : numLen(mx);
  return (mn == -512 && mx == 512 && CAR_SW_TEXT > n) ? CAR_SW_TEXT : n;
}

struct CarTextLen {
  uint16_t off;
  uint8_t len;   // "key=value;"
};
#define CAR_TLEN(f, k, mn, mx, d) \
  {(uint16_t)offsetof(CarSettings, f), (uint8_t)(textLen(k) + 2 + valueLen((mn), (mx)))},
static constexpr CarTextLen carTextLens[] = {CAR_SETTINGS(CAR_TLEN)};
#undef CAR_TLEN

static constexpr size_t entryLen(uint16_t off)
{
  for (const CarTextLen & t : carTextLens)
    if (t.off == off) return t.len;
  return 0;
}

static constexpr size_t plainTextMax()
{
  size_t n = 0;
  for (const CarTextLen & t : carTextLens) n += t.len;
  return n;
}

// P2 and P3: "2" / "3" in front of the key; the baselines of P1-P3: "4" /
// "5" / "6" in front of the key, and "4@=MMDDhhmm;" (when it was saved)
#define PROF_TEXT(f) +(1 + entryLen((uint16_t)offsetof(CarSettings, f)))
static constexpr size_t CAR_TEXT_ONE_PROFILE = 0 CAR_PROFILED(PROF_TEXT);
#undef PROF_TEXT
static constexpr size_t CAR_TEXT_STAMP = 14;   // "4@=4294967295;"
static constexpr size_t CAR_TEXT_MAX =
  plainTextMax() + 2 * CAR_TEXT_ONE_PROFILE + 3 * (CAR_TEXT_ONE_PROFILE + CAR_TEXT_STAMP);
static_assert(CAR_TEXT_MAX < 8192, "car settings text");

size_t carSettingsTextMax() { return CAR_TEXT_MAX; }

static void carSettingsSave()
{
  // the longest text fits (static: not on the task stack)
  static char buf[CAR_TEXT_MAX + 1];
  size_t len = 0;
  buf[0] = '\0';
  // one "key=value;" (never cut: the buffer holds every setting at its longest)
  auto add = [&](const char * item, int n) {
    if (n <= 0) return;
    if (len + (size_t)n >= sizeof(buf)) {
      TRACE("car: settings text full");
      return;
    }
    memcpy(buf + len, item, (size_t)n + 1);
    len += (size_t)n;
  };
  // profile 1 goes under the plain keys (whatever profile is active now)
  static CarSettings base;
  profCapture();
  base = carSettings;
  for (uint8_t i = 0; i < PROF_COUNT; i++) profField(base, i) = profVals[0][i];
  // only values that differ from the default are written
  // switches (range -512..512) are written by name, like the model file
  char item[48];                      // one "key=value;"
  char sw[CAR_SW_TEXT + 1];
#define CAR_SAVE(f, k, mn, mx, d)                                                   \
  if (base.f != (d)) {                                                              \
    sw[0] = '\0';                                                                   \
    if ((mn) == -512 && (mx) == 512) carSwitchFormat(base.f, sw, sizeof(sw));       \
    add(item, sw[0] ? snprintf(item, sizeof(item), "%s=%s;", k, sw)                 \
                    : snprintf(item, sizeof(item), "%s=%d;", k, (int)base.f));      \
  }
  CAR_SETTINGS(CAR_SAVE)
#undef CAR_SAVE
  // profiles 2 and 3: only where they differ from profile 1
  for (uint8_t p = 1; p < 3; p++) {
    for (uint8_t i = 0; i < PROF_COUNT; i++) {
      if (profVals[p][i] == profVals[0][i]) continue;
      const CarKeyInfo * k = infoAt(profOffsets[i]);
      if (!k) continue;
      add(item, snprintf(item, sizeof(item), "%d%s=%d;", p + 1, k->key, (int)profVals[p][i]));
    }
  }
  // baselines: when, then the values away from their default
  const CarSettings & def = carDefaults();
  for (uint8_t p = 0; p < 3; p++) {
    if (!carBaselineSaved(p)) continue;
    add(item, snprintf(item, sizeof(item), "%d@=%lu;", p + 4, (unsigned long)baseStamp[p]));
    for (uint8_t i = 0; i < PROF_COUNT; i++) {
      if (baseVals[p][i] == profField(const_cast<CarSettings &>(def), i)) continue;
      const CarKeyInfo * k = infoAt(profOffsets[i]);
      if (!k) continue;
      add(item, snprintf(item, sizeof(item), "%d%s=%d;", p + 4, k->key, (int)baseVals[p][i]));
    }
  }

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
  "free", "Steering", "Throttle", "4WS", "Dual ESC", "Gyro", "Brake mix", "Brake mix 2",
  "Steering 2", "Tank", "Aux 1", "Aux 2", "Aux 3", "Aux 4", "Lights",
};

struct ChannelSlot { const int16_t * f; CarChannelUser u; };

// every channel setting, in the order that decides who owns a channel
static uint8_t channelOrder(const CarSettings & c, ChannelSlot * o)
{
  uint8_t n = 0;
  o[n++] = {&c.stCh, CAR_CH_STEERING};
  o[n++] = {&c.thCh, CAR_CH_THROTTLE};
  o[n++] = {&c.ws4Ch, CAR_CH_4WS};
  o[n++] = {&c.escCh, CAR_CH_ESC};
  o[n++] = {&c.gyroCh, CAR_CH_GYRO};
  o[n++] = {&c.bmixCh, CAR_CH_BRAKEMIX};
  o[n++] = {&c.bmix2Ch, CAR_CH_BRAKEMIX2};
  o[n++] = {&c.st2Ch, CAR_CH_STEER2};
  o[n++] = {&c.tankCh, CAR_CH_TANK};
  o[n++] = {&c.a1Ch, CAR_CH_AUX1};
  o[n++] = {&c.a2Ch, CAR_CH_AUX2};
  o[n++] = {&c.a3Ch, CAR_CH_AUX3};
  o[n++] = {&c.a4Ch, CAR_CH_AUX4};
  o[n++] = {&c.lFrCh, CAR_CH_LIGHTS};
  o[n++] = {&c.lRrCh, CAR_CH_LIGHTS};
  o[n++] = {&c.lBrCh, CAR_CH_LIGHTS};
  o[n++] = {&c.lRvCh, CAR_CH_LIGHTS};
  o[n++] = {&c.lTlCh, CAR_CH_LIGHTS};
  o[n++] = {&c.lTrCh, CAR_CH_LIGHTS};
  return n;
}

bool carIsLightChannel(const CarSettings & c, const int16_t * chField)
{
  return chField == &c.lFrCh || chField == &c.lRrCh || chField == &c.lBrCh ||
         chField == &c.lRvCh || chField == &c.lTlCh || chField == &c.lTrCh;
}

CarChannelUser carChannelUser(const CarSettings & c, int16_t ch, const int16_t * except)
{
  if (!carChannelValid(ch)) return CAR_CH_FREE;
  ChannelSlot order[20];
  uint8_t n = channelOrder(c, order);
  for (uint8_t i = 0; i < n; i++) {
    if (order[i].f == except) continue;
    if (*order[i].f == ch) return order[i].u;
  }
  return CAR_CH_FREE;
}

bool carChannelOwned(const CarSettings & c, const int16_t * chField)
{
  if (!carChannelValid(*chField)) return false;
  // owned when no function before it in the order uses the same channel;
  // lights only give way to the functions that are not lights
  const bool light = carIsLightChannel(c, chField);
  ChannelSlot order[20];
  uint8_t n = channelOrder(c, order);
  for (uint8_t i = 0; i < n; i++) {
    if (order[i].f == chField) return true;
    if (*order[i].f == *chField && !(light && order[i].u == CAR_CH_LIGHTS)) return false;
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

bool carGyroGain2(const CarSettings & c)
{
  return swOn(c.gyroSw);
}

// ---- Channels page: a bit per channel in four settings of eight
static_assert(MAX_OUTPUT_CHANNELS <= 32, "Channels page: 32 channels at most");

bool carChannelShown(const CarSettings & c, int16_t ch)
{
  if (ch < 1 || ch > MAX_OUTPUT_CHANNELS) return false;
  const int16_t bank[4] = {c.chShow1, c.chShow2, c.chShow3, c.chShow4};
  return (bank[(ch - 1) / 8] >> ((ch - 1) % 8)) & 1;
}

void carChannelSetShown(CarSettings & c, int16_t ch, bool shown)
{
  if (ch < 1 || ch > MAX_OUTPUT_CHANNELS) return;
  int16_t * const bank[4] = {&c.chShow1, &c.chShow2, &c.chShow3, &c.chShow4};
  int16_t & b = *bank[(ch - 1) / 8];
  const int16_t bit = 1 << ((ch - 1) % 8);
  b = shown ? (b | bit) : (b & ~bit);
}

uint8_t carChannelsShownCount(const CarSettings & c)
{
  uint8_t n = 0;
  for (int16_t ch = 1; ch <= MAX_OUTPUT_CHANNELS; ch++) n += carChannelShown(c, ch);
  return n;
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

#if defined(SIMU)
uint32_t carTestClockMs = 0;
uint32_t carClockMs() { return carTestClockMs ? carTestClockMs : time_get_ms(); }
#else
uint32_t carClockMs() { return time_get_ms(); }
#endif

static uint32_t mixLastMs = 0;
static int16_t servoTestCh = 0;        // Car Setup > Servos test sweep (1-based, 0 = off)
static uint32_t servoTestUntil = 0;
// Positions that move at a set speed are kept in 1/256 units, so the
// fraction of a step carries over to the next mixer cycle: at 1000 Hz a
// cycle is 1 ms and whole-unit steps would round slow speeds badly.
static int32_t stPosQ = 0;         // steering after the servo speed, from neutral, 1/256
static int32_t thRampQ = 0;        // forward throttle after the traction ramp, 1/256
// Channel value while the wheel / trigger is at rest: the trims (and any
// offset from the mixer). The car functions shape the movement away from it.
static int32_t stNeutral = 0;
static int32_t thNeutral = 0;
static uint32_t absStartMs = 0;    // brake passed the ABS point
static uint32_t tcStartMs = 0;     // throttle passed the traction point
static CarLaunchState launchState = CAR_LAUNCH_OFF;
static uint32_t launchStartMs = 0;
static bool transHeld = false;     // trans brake held in the last cycle
static bool launchByTrans = false; // released trans brake arms the launch
static int32_t brkPosQ = 0;        // brake after the brake speed (<= 0), 1/256
static int32_t brkNoAbs = 0;       // brake movement before the ABS pulses
static uint32_t brakeStartMs = 0;  // trigger went into the brake side
static int32_t wheelNow = 0;       // steering wheel this cycle (ABS steering)
static bool escReverse = false;    // ESC in reverse (reverse lights)
static bool brakedOnce = false;    // braked, then back to neutral
static bool lastTrigBrake = false;
static int32_t auxQ[4];            // aux outputs after their speed, 1/256
static uint8_t auxPos[4];          // aux position 0..2 (keys, toggle)
static int8_t auxLastSw[4];        // aux switch position last cycle (-1 none)
static int16_t auxOut[4];          // aux outputs for the screens, -100..100
static uint8_t lightsOn = 0;       // CarLightBits
static CarSettings mixSettings;    // the mixer's copy (not on its small stack)
static CarSettings effective;      // carSettings with knob overrides
static int16_t knobLast[4];
static bool knobPrimed = false;
// knob pickup: knobs that set their value now (bit each); the side of the
// saved value the knob was on; the knob setup they were picked up with
static volatile uint8_t knobFollow = 0;
static int8_t knobSide[4];
static int16_t knobSetup[4][4];          // function, min, max, the setting it sets
static volatile int8_t knobDir[4];       // which way to turn (for the screens)
static volatile int16_t knobWait[4];     // the saved value a knob waits for
static volatile uint8_t knobForce = 0;   // pickup for these knobs, also with pickup off
static bool knobSavePending = false;     // a knob changed the model: saved once it rests
static uint32_t knobChangedAt = 0;       // (the last change)

static void knobPickupRearm()
{
  knobFollow = 0;
  for (uint8_t i = 0; i < 4; i++) knobSide[i] = 0;
}

static void knobPickupForce()
{
  knobPickupRearm();
  knobForce = 0x0f;
}

static void knobForceClear() { knobForce = 0; }
static bool knobHolds(int8_t knob) { return knob >= 0 && knob < 4 && (knobForce & (1 << knob)); }

const char * const carKnobNames[CAR_KNOB_COUNT] = {
  "---", "Fwd rate", "Brake rate", "Punch", "Neut brk", "Gyro gain",
  "4WS rate", "ESC rate", "ABS release", "TC cut", "ST D/R", "ST expo",
};
const char * const carBigTimerNames[4] = {"Timer 1", "Lap", "Run", "Race"};

void carResetState()
{
  mixLastMs = 0;
  stPosQ = 0;
  thRampQ = 0;
  stNeutral = 0;
  thNeutral = 0;
  absStartMs = tcStartMs = 0;
  launchState = CAR_LAUNCH_OFF;
  launchStartMs = 0;
  transHeld = launchByTrans = false;
  brkPosQ = brkNoAbs = 0;
  brakeStartMs = 0;
  wheelNow = 0;
  escReverse = brakedOnce = lastTrigBrake = false;
  memset(auxQ, 0, sizeof(auxQ));
  memset(auxPos, 0, sizeof(auxPos));
  memset(auxLastSw, -1, sizeof(auxLastSw));
  memset(auxOut, 0, sizeof(auxOut));
  lightsOn = 0;
  effective = carSettings;
  knobPrimed = false;
  knobPickupRearm();
  knobForce = 0;
  for (uint8_t i = 0; i < 4; i++) knobDir[i] = 0;
  knobJobsRescan();
}

int8_t carKnobPickupDir(uint8_t knob) { return knob < 4 ? knobDir[knob] : 0; }
int16_t carKnobPickupValue(uint8_t knob) { return knob < 4 ? knobWait[knob] : 0; }

CarLaunchState carLaunchState() { return launchState; }
const CarSettings & carEffectiveSettings() { return effective; }

bool carKnobUsable(uint8_t i)
{
  // a pot or slider: not missing, not set up as a switch or multi-position
  return i < adcGetMaxInputs(ADC_INPUT_FLEX) && IS_POT_AVAILABLE(i) && !IS_POT_MULTIPOS(i);
}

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
    case CAR_KNOB_PUNCH: mx = 30; return &e.thPunch;
    case CAR_KNOB_NEUT_BRAKE: mx = 50; return &e.thNeutBrk;
    case CAR_KNOB_GYRO:
      return carGyroGain2(e) ? &e.gyroGain2 : &e.gyroGain1;
    case CAR_KNOB_4WS_RATE: return &e.ws4Rate;
    case CAR_KNOB_ESC_RATE: return &e.escRate;
    case CAR_KNOB_ABS_RELEASE: return &e.absRelease;
    case CAR_KNOB_TC_CUT: return &e.tcCut;
    default: return nullptr;   // and the jobs on the inputs (D/R, expo, rates)
  }
}

static void applyKnobs(CarSettings & e, uint32_t now)
{
  const int16_t fn[4] = {e.kn1Fn, e.kn2Fn, e.kn3Fn, e.kn4Fn};
  const int16_t lo[4] = {e.kn1Min, e.kn2Min, e.kn3Min, e.kn4Min};
  const int16_t hi[4] = {e.kn1Max, e.kn2Max, e.kn3Max, e.kn4Max};
  for (uint8_t i = 0; i < 4; i++) {
    const uint8_t bit = 1 << i;
    bool taken = false;
    for (uint8_t j = 0; j < i; j++) taken = taken || (fn[j] == fn[i] && carKnobUsable(j));
    int mn, mx;
    int16_t * target = carKnobUsable(i) && !taken ? knobTarget(e, fn[i], mn, mx) : nullptr;
    if (!target) {
      // not a pot on this radio, an earlier knob already sets this
      // function, or no function: it sets nothing
      knobDir[i] = 0;
      knobForce &= ~bit;
      continue;
    }
    int v = carKnobPercent(i);
    int val = lo[i] + (hi[i] - lo[i]) * (v + 100) / 200;
    val = limit<int>(mn, val, mx);
    const bool moved = knobPrimed && abs(v - knobLast[i]) >= 3;
    if (!knobPrimed || moved) knobLast[i] = v;

    if (e.knobPick || (knobForce & bit)) {
      // pickup (or a restored baseline): the saved value stays until the
      // knob reaches it
      const int16_t off = (int16_t)((char *)target - (char *)&e);
      if (knobSetup[i][0] != fn[i] || knobSetup[i][1] != lo[i] || knobSetup[i][2] != hi[i] ||
          knobSetup[i][3] != off) {
        // another function, range or setting (the gyro gain switch picks
        // gain 1 or 2): pick up again
        knobSetup[i][0] = fn[i];
        knobSetup[i][1] = lo[i];
        knobSetup[i][2] = hi[i];
        knobSetup[i][3] = off;
        knobFollow &= ~bit;
        knobSide[i] = 0;
      }
      const int16_t saved = *target;
      if (!(knobFollow & bit)) {
        // a saved value the knob's range can't reach: picked up at its end
        const int reach = limit<int>(max<int>(mn, min(lo[i], hi[i])), saved,
                                     min<int>(mx, max(lo[i], hi[i])));
        const int8_t side = val > reach ? 1 : (val < reach ? -1 : 0);
        if (side == 0 || (knobSide[i] && side != knobSide[i])) {
          knobFollow |= bit;       // reached (or crossed) the saved value
          knobForce &= ~bit;       // a restore's hold ends here
        } else {
          knobSide[i] = side;
          knobWait[i] = saved;
          // turn up to raise the value (down if the knob's range is reversed)
          knobDir[i] = (side < 0) == (hi[i] >= lo[i]) ? 1 : -1;
          if (moved) {
            char buf[16];
            snprintf(buf, sizeof(buf), "%d%% %s", saved, knobDir[i] > 0 ? CHAR_RIGHT : CHAR_LEFT);
            showPopup(carKnobNames[fn[i]], buf);
          }
          continue;
        }
      }
      knobDir[i] = 0;
      *target = (int16_t)val;
      if (e.knobPick && val != saved) {
        // the knob sets it now: the model keeps it (saved once the knob rests)
        int16_t * stored = (int16_t *)((char *)&carSettings + ((char *)target - (char *)&e));
        *stored = (int16_t)val;
        knobSavePending = true;
        knobChangedAt = now;
      }
    } else {
      knobDir[i] = 0;
      *target = (int16_t)val;
    }
    if (moved) {
      // a setting that does nothing as things are set now: why, not a value
      if (const char * why = carSettingUnused(e, target)) showPopup(carKnobNames[fn[i]], why);
      else showPopupNum(carKnobNames[fn[i]], val, "%");
    }
  }
  knobPrimed = true;
  // half a second after the last change: saved once, not on every step
  if (knobSavePending && (int32_t)(now - knobChangedAt) >= 500) {
    knobSavePending = false;
    carSettingsChanged();
  }
}

// ================================================================ knob jobs on the inputs
//
// Steering D/R and expo, forward and brake rate on a knob, EdgeTX's own way:
// the knob is the source of the steering input's weight or expo, or of the
// throttle input's forward or brake line weight (MDL > Inputs), as set by
// hand there: the whole knob travel, -100 % to +100 %. The inputs are what
// counts (a knob set there by hand shows too). Meanwhile the car setting
// behind the job stays neutral, so the knob alone decides.

enum CarInputJob : uint8_t { IJ_ST_DR, IJ_ST_EXPO, IJ_FWD, IJ_BRK, IJ_COUNT };
static const int16_t inputJobFn[IJ_COUNT] = {CAR_KNOB_ST_DR, CAR_KNOB_ST_EXPO,
                                             CAR_KNOB_FWD_RATE, CAR_KNOB_BRK_RATE};
static volatile uint8_t ijKnob[IJ_COUNT];    // the knob + 1 doing each job now (0: none)
static volatile int16_t ijValue[IJ_COUNT];   // its value now (weight or expo, %)
static uint16_t ijMemo[IJ_COUNT];            // a field as it was before a knob took it
static uint8_t ijMemoSet = 0;                // (this model, this power-on)

int32_t getSourceNumFieldValue(int16_t val, int16_t min, int16_t max);   // mixer.cpp
static void showPopupNum(const char * label, int v, const char * unit);
static int16_t ijShown[IJ_COUNT];            // the value last shown on the strip
static uint8_t ijShownKnob[IJ_COUNT];        // (for that knob)

static int8_t inputJobIndex(int16_t fn)
{
  for (uint8_t j = 0; j < IJ_COUNT; j++)
    if (inputJobFn[j] == fn) return j;
  return -1;
}

bool carKnobIsInputJob(int16_t fn) { return inputJobIndex(fn) >= 0; }

static int16_t * knobFnField(uint8_t knob)
{
  int16_t * const f[4] = {&carSettings.kn1Fn, &carSettings.kn2Fn, &carSettings.kn3Fn, &carSettings.kn4Fn};
  return f[knob & 3];
}

static mixsrc_t wheelSource() { return MIXSRC_FIRST_STICK + ADC_MAIN_ST; }
static mixsrc_t triggerSource() { return MIXSRC_FIRST_STICK + ADC_MAIN_TH; }

// the input the wheel (or trigger) feeds: the first one, -1 = none
static int8_t inputOf(mixsrc_t src)
{
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    const ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    if ((mixsrc_t)abs(ed->srcRaw) == src) return ed->chn;
  }
  return -1;
}

// a line a job sets: the steering input's lines fed by the wheel; the
// throttle input's line for the forward side (trigger pulled) or the brake
// side (an inverted trigger swaps the sides)
static bool jobLine(const ExpoData * ed, uint8_t job, int8_t stIn, int8_t thIn)
{
  const mixsrc_t src = abs(ed->srcRaw);
  if (job <= IJ_ST_EXPO) return ed->chn == stIn && src == wheelSource();
  if (ed->chn != thIn || src != triggerSource()) return false;
  const uint8_t fwdMode = ed->srcRaw < 0 ? 1 : 2;   // 2: x > 0, 1: x < 0
  return ed->mode == (job == IJ_FWD ? fwdMode : 3 - fwdMode);
}

// the job's field of a line: the weight, or the expo
static uint16_t jobFieldGet(const ExpoData * ed, uint8_t job)
{
  if (job == IJ_ST_EXPO) return ed->curve.type == CURVE_REF_EXPO ? ed->curve.value : 0;
  return ed->weight;
}

static void jobFieldSet(ExpoData * ed, uint8_t job, uint16_t raw)
{
  if (job == IJ_ST_EXPO) {
    ed->curve.type = CURVE_REF_EXPO;
    ed->curve.value = raw;
  } else {
    ed->weight = raw;
  }
}

// the knob (0..3) a field takes its value from, -1: a number or another source
static int8_t fieldKnob(uint16_t raw)
{
  SourceNumVal v;
  v.rawValue = raw;
  if (!v.isSource) return -1;
  const int src = abs((int)v.value);
  if (src < MIXSRC_FIRST_POT || src >= MIXSRC_FIRST_POT + min<int>(4, MAX_POTS)) return -1;
  return src - MIXSRC_FIRST_POT;
}

// which knob does each job, and the value it gives (UI task, each loop)
static void scanInputJobs()
{
  const int8_t stIn = inputOf(wheelSource()), thIn = inputOf(triggerSource());
  uint8_t knob[IJ_COUNT] = {};
  int16_t value[IJ_COUNT] = {};
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    const ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    for (uint8_t j = 0; j < IJ_COUNT; j++) {
      if (knob[j] || !jobLine(ed, j, stIn, thIn)) continue;
      const uint16_t raw = jobFieldGet(ed, j);
      const int8_t k = fieldKnob(raw);
      if (k < 0 || !carKnobUsable(k)) continue;
      knob[j] = k + 1;
      value[j] = getSourceNumFieldValue(raw, -100, 100) / 10;
    }
  }
  for (uint8_t j = 0; j < IJ_COUNT; j++) {
    ijKnob[j] = knob[j];
    ijValue[j] = value[j];
    // turned: its value on the strip, as for the car's own knob jobs (not
    // when the knob just got the job, or the model was just loaded)
    if (knob[j] && ijShownKnob[j] == knob[j] && abs(value[j] - ijShown[j]) >= 3) {
      showPopupNum(carKnobNames[inputJobFn[j]], value[j], "%");
      ijShown[j] = value[j];
    } else if (ijShownKnob[j] != knob[j]) {
      ijShownKnob[j] = knob[j];
      ijShown[j] = value[j];
    }
  }
}

static int8_t inputJobOfField(const int16_t * field)
{
  const int8_t j = field == &carSettings.stDr ? IJ_ST_DR
                 : field == &carSettings.stExpo ? IJ_ST_EXPO
                 : field == &carSettings.thFwdRate ? IJ_FWD
                 : field == &carSettings.thBrkRate ? IJ_BRK : -1;
  return j >= 0 && ijKnob[j] ? j : -1;
}

// the throttle input as a forward and a brake line, so each side has its
// own weight: a line for both sides becomes two (false: no room)
static bool splitThrottle(int8_t thIn)
{
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    if (ed->chn != thIn || (mixsrc_t)abs(ed->srcRaw) != triggerSource() || ed->mode != 3) continue;
    if (EXPO_VALID(expoAddress(MAX_EXPOS - 1))) return false;   // the list is full
    memmove(ed + 1, ed, (MAX_EXPOS - i - 1) * sizeof(ExpoData));
    const uint8_t fwdMode = ed->srcRaw < 0 ? 1 : 2;
    ed->mode = fwdMode;
    (ed + 1)->mode = 3 - fwdMode;
  }
  return true;
}

// forward and brake lines that are the same again: one line for both sides
static void mergeThrottle(int8_t thIn)
{
  for (uint8_t i = 0; i + 1 < MAX_EXPOS; i++) {
    ExpoData * a = expoAddress(i);
    ExpoData * b = a + 1;
    if (!EXPO_VALID(a) || !EXPO_VALID(b)) break;
    if (a->chn != thIn || (mixsrc_t)abs(a->srcRaw) != triggerSource()) continue;
    if (a->mode == 3 || b->mode != 3 - a->mode) continue;
    ExpoData same = *b;
    same.mode = a->mode;
    if (memcmp(&same, a, sizeof(ExpoData))) continue;
    a->mode = 3;
    memmove(b, b + 1, (MAX_EXPOS - i - 2) * sizeof(ExpoData));
    memset(expoAddress(MAX_EXPOS - 1), 0, sizeof(ExpoData));
  }
}

// the job's lines take the knob as their source
static bool inputJobTake(uint8_t job, uint8_t knob)
{
  const int8_t stIn = inputOf(wheelSource()), thIn = inputOf(triggerSource());
  if ((job <= IJ_ST_EXPO ? stIn : thIn) < 0) return false;   // no such input
  const bool running = mixerTaskRunning();
  if (running) mixerTaskStop();
  uint8_t lines = 0;
  if (job <= IJ_ST_EXPO || splitThrottle(thIn)) {
    for (uint8_t i = 0; i < MAX_EXPOS; i++) {
      ExpoData * ed = expoAddress(i);
      if (!EXPO_VALID(ed)) break;
      if (!jobLine(ed, job, stIn, thIn)) continue;
      if (fieldKnob(jobFieldGet(ed, job)) < 0 && !(ijMemoSet & (1 << job))) {
        // its own value, for when the knob leaves it again
        ijMemo[job] = job == IJ_ST_EXPO ? (ed->curve.type << 12) | ed->curve.value : ed->weight;
        ijMemoSet |= 1 << job;
      }
      jobFieldSet(ed, job, makeSourceNumVal(MIXSRC_FIRST_POT + knob, true));
      lines++;
    }
  }
  if (running) mixerTaskStart();
  if (lines) storageDirty(EE_MODEL);
  return lines > 0;
}

// the job leaves the knob: its lines get their own value back (from before
// the knob took them), else 100 % / no expo
static void inputJobRelease(uint8_t job, uint8_t knob)
{
  const int8_t stIn = inputOf(wheelSource()), thIn = inputOf(triggerSource());
  const bool running = mixerTaskRunning();
  if (running) mixerTaskStop();
  const bool memo = ijMemoSet & (1 << job);
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    if (!jobLine(ed, job, stIn, thIn) || fieldKnob(jobFieldGet(ed, job)) != knob) continue;
    if (job == IJ_ST_EXPO) {
      ed->curve.type = memo ? ijMemo[job] >> 12 : CURVE_REF_EXPO;
      ed->curve.value = memo ? ijMemo[job] & 0x0fff : makeSourceNumVal(0);
    } else {
      ed->weight = memo ? ijMemo[job] : makeSourceNumVal(100);
    }
  }
  ijMemoSet &= ~(1 << job);
  if (job >= IJ_FWD && thIn >= 0) mergeThrottle(thIn);
  if (running) mixerTaskStart();
  storageDirty(EE_MODEL);
}

bool carKnobInputJobPossible(int16_t fn)
{
  const int8_t job = inputJobIndex(fn);
  if (job < 0) return false;
  return inputOf(job <= IJ_ST_EXPO ? wheelSource() : triggerSource()) >= 0;
}

int16_t carKnobJob(uint8_t knob)
{
  if (knob >= 4) return CAR_KNOB_NONE;
  const int16_t fn = *knobFnField(knob);
  if (fn && !carKnobIsInputJob(fn)) return fn;
  for (uint8_t j = 0; j < IJ_COUNT; j++)
    if (ijKnob[j] == knob + 1) return inputJobFn[j];
  return CAR_KNOB_NONE;
}

int16_t carKnobInputJobValue(int16_t fn)
{
  const int8_t job = inputJobIndex(fn);
  return job >= 0 && ijKnob[job] ? ijValue[job] : 0;
}

bool carKnobJobSet(uint8_t knob, int16_t fn)
{
  if (knob >= 4 || fn < 0 || fn >= CAR_KNOB_COUNT) return false;
  scanInputJobs();
  const int8_t job = inputJobIndex(fn);
  // what the knob did on the inputs is undone
  for (uint8_t j = 0; j < IJ_COUNT; j++)
    if (ijKnob[j] == knob + 1 && j != job) inputJobRelease(j, knob);
  bool ok = true;
  int16_t * stored = knobFnField(knob);
  if (job >= 0) {
    // another knob on the job is replaced by this one
    if (ijKnob[job] != knob + 1) ok = inputJobTake(job, knob);
    if (ok) *stored = CAR_KNOB_NONE;   // input jobs live on the inputs
  } else {
    *stored = fn;
  }
  carSettingsChanged();
  scanInputJobs();
  return ok;
}

// another model, or the car state reset: the jobs as its inputs have them
// (no strip for the values found)
static void knobJobsRescan()
{
  for (uint8_t j = 0; j < IJ_COUNT; j++) ijShownKnob[j] = 0;
  scanInputJobs();
}

// knob jobs on the inputs kept as car settings (earlier versions, Companion's
// Car tab): onto the inputs now
static void knobJobsLoaded()
{
  ijMemoSet = 0;
  knobJobsRescan();
  for (uint8_t k = 0; k < 4; k++) {
    int16_t * f = knobFnField(k);
    if (!carKnobIsInputJob(*f)) continue;
    const int16_t fn = *f;
    *f = CAR_KNOB_NONE;
    if (carKnobUsable(k)) carKnobJobSet(k, fn);
  }
}

// 5-point curve on 0..RESX: (0,0), (25 %, p1), (50 %, p2), (75 %, p3),
// (100 %, 100 %); p in %
static int32_t pointCurve(int32_t x, int16_t p1, int16_t p2, int16_t p3)
{
  const int32_t q = RESX / 4;
  const int32_t pts[5] = {0, pct(RESX, p1), pct(RESX, p2), pct(RESX, p3), RESX};
  int32_t a = limit<int32_t>(0, x, RESX);
  int32_t i = min<int32_t>(3, a / q);
  return pts[i] + (pts[i + 1] - pts[i]) * (a - i * q) / q;
}

// symmetric: the same curve on both sides of centre
static int32_t pointCurveSym(int32_t x, int16_t p1, int16_t p2, int16_t p3)
{
  return x < 0 ? -pointCurve(-x, p1, p2, p3) : pointCurve(x, p1, p2, p3);
}

// ---- throttle shaping shared by the car and the preview graphs
static int32_t fwdShape(const CarSettings & c, int32_t x)
{
  x = min<int32_t>(RESX, x * 100 / c.thFwdFull);           // full throttle at
  if (c.thFwdCurve) x = pointCurve(x, c.thF1, c.thF2, c.thF3);
  else if (c.thFwdExpo) x = expo(x, c.thFwdExpo);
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
  if (c.thBrkCurve) x = -pointCurve(-x, c.thB1, c.thB2, c.thB3);
  else if (c.thBrkExpo) x = expo(x, c.thBrkExpo);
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

// steering movement (no trims): expo, then dual rate. End points are the
// channel's output limits (Car Setup > Servos), applied after the car layer.
int32_t carShapeSteeringStatic(const CarSettings & c, int32_t x)
{
  if (c.stCurve) x = pointCurveSym(x, c.stP1, c.stP2, c.stP3);
  else if (c.stExpo) x = expo(x, c.stExpo);
  return pct(x, c.stDr);
}

static int32_t pulse(uint32_t now, uint32_t startMs, int16_t rateHz, int16_t duty)
{
  // returns 1 while the pulse is "on" (full), 0 while released
  uint32_t period = 1000 / (rateHz > 0 ? rateHz : 1);
  uint32_t phase = (now - startMs) % period;
  return phase < period * duty / 100 ? 1 : 0;
}

// distance (1/256 units) covered in dt ms when 'span' units take t10 x 10 ms
static int32_t speedStepQ(int32_t span, uint32_t dt, int16_t t10)
{
  return (int32_t)(((int64_t)span * 256 * dt) / ((int32_t)t10 * 10));
}

// wheel: the steering wheel (no trims); x: the steering channel value.
// Returns the channel value; base = the part away from neutral (no trims).
static int32_t carSteering(const CarSettings & c, int32_t wheel, int32_t x, uint32_t dt, int32_t & base)
{
  if (abs(wheel) <= NEUTRAL_BAND) stNeutral = x;   // wheel at rest: trims
  const int32_t target = carShapeSteeringStatic(c, x - stNeutral);
  const int32_t targetQ = target * 256;

  if (c.stTurnSpd == 0 && c.stRetSpd == 0) {
    stPosQ = targetQ;
  } else {
    const int32_t pos = stPosQ / 256;
    bool away = (abs(target) > abs(pos)) && ((target >= 0) == (pos >= 0));
    int16_t spd = away ? c.stTurnSpd : c.stRetSpd;
    if (spd == 0) {
      stPosQ = targetQ;
    } else {
      // spd = time in 10 ms for a full sweep (2048 units)
      int32_t step = speedStepQ(2048, dt, spd);
      if (targetQ > stPosQ) stPosQ = min<int32_t>(targetQ, stPosQ + step);
      else stPosQ = max<int32_t>(targetQ, stPosQ - step);
    }
  }
  base = stPosQ / 256;
  return stNeutral + base;
}

static void updateLaunch(const CarSettings & c, int32_t trig, uint32_t now)
{
  // armed by its switch, or by the trans brake that was just released
  bool armed = c.thLaunch > 0 && (swOn(c.thLaunchSw) || launchByTrans);
  if (!armed) {
    launchState = CAR_LAUNCH_OFF;
    return;
  }
  bool neutral = abs(trig) <= NEUTRAL_BAND;
  if (launchByTrans && neutral && launchState == CAR_LAUNCH_ACTIVE) {
    launchByTrans = false;            // the launch after the trans brake is done
    launchState = CAR_LAUNCH_OFF;
    return;
  }
  switch (launchState) {
    case CAR_LAUNCH_OFF:
      // arming with the trigger pulled waits for neutral first
      if (neutral) {
        launchState = CAR_LAUNCH_READY;
        carSayLater(CAR_SAY_LAUNCH_READY);
      }
      break;
    case CAR_LAUNCH_READY:
      if (trig > NEUTRAL_BAND) {
        launchState = CAR_LAUNCH_ACTIVE;
        launchStartMs = now;
      }
      break;
    case CAR_LAUNCH_ACTIVE:
      if (neutral) launchState = CAR_LAUNCH_READY;
      break;
  }
}

// launch power at t ms into the hold (%): the launch throttle, then the
// profile points at 1/3, 2/3 and the end of the hold (0 = keep the last)
static int32_t launchPower(const CarSettings & c, uint32_t t, uint32_t hold)
{
  int32_t p[4] = {c.thLaunch, c.lp1, c.lp2, c.lp3};
  for (int i = 1; i < 4; i++)
    if (!p[i]) p[i] = p[i - 1];
  if (!hold || t >= hold) return p[3];
  uint32_t seg = hold / 3 ? hold / 3 : 1;
  uint32_t i = min<uint32_t>(2, t / seg);
  uint32_t into = t - i * seg;
  uint32_t len = i == 2 ? hold - 2 * seg : seg;
  return p[i] + (p[i + 1] - p[i]) * (int32_t)into / (int32_t)(len ? len : 1);
}

int32_t carLaunchPowerStatic(const CarSettings & c, uint32_t t)
{
  return launchPower(c, t, (uint32_t)c.lcHold * 10);
}

// trig: the throttle trigger (no trims); x: the throttle channel value.
// Forward / brake / neutral come from the trigger, so a trim (which moves the
// channel at rest) is never taken for a pulled trigger. Returns the channel
// value; base = the part away from neutral (no trims), for dual ESC and
// brake mix.
static int32_t carThrottle(const CarSettings & c, int32_t trig, int32_t x, uint32_t now,
                           uint32_t dt, int32_t & base)
{
  if (abs(trig) <= NEUTRAL_BAND) thNeutral = x;    // trigger at rest: trims
  const int32_t b = x - thNeutral;

  // engine cut overrides everything (a fixed position)
  if (swOn(c.thCutSw)) {
    thRampQ = 0;
    absStartMs = tcStartMs = 0;
    launchState = CAR_LAUNCH_OFF;
    int32_t out = pct(RESX, c.thCutPos);
    base = out - thNeutral;
    brkNoAbs = base < 0 ? base : 0;
    return out;
  }

  bool idle = c.thIdleUp > 0 && swOn(c.thIdleSw);

  // trans brake: held, the throttle stays at the hold position whatever the
  // trigger does (the launch waits); released, the launch starts
  if (swOn(c.transSw)) {
    transHeld = true;
    thRampQ = brkPosQ = 0;
    absStartMs = tcStartMs = 0;
    launchByTrans = false;
    launchState = c.thLaunch > 0 ? CAR_LAUNCH_READY : CAR_LAUNCH_OFF;
    base = pct(RESX, c.transPos);
    brkNoAbs = base;
    return thNeutral + base;
  }
  if (transHeld) {
    transHeld = false;
    launchByTrans = c.thLaunch > 0;
  }

  updateLaunch(c, trig, now);

  if (trig > NEUTRAL_BAND) {
    absStartMs = 0;
    if (b <= 0) {
      // the channel doesn't move with the trigger (reversed in a mix, or
      // another source): leave it as the mixer made it
      thRampQ = 0;
      base = b;
      return x;
    }
    int32_t y = fwdShape(c, b);

    bool launchHold = false;
    if (launchState == CAR_LAUNCH_ACTIVE) {
      // launch: hold at the launch throttle (or its profile), then ramp up
      // to the trigger
      uint32_t t = now - launchStartMs;
      uint32_t hold = (uint32_t)c.lcHold * 10, ramp = (uint32_t)c.lcRamp * 10;
      if (t < hold) {
        y = min<int32_t>(y, pct(RESX, launchPower(c, t, hold)));
        launchHold = true;
      } else if (t < hold + ramp) {
        int32_t l = pct(RESX, launchPower(c, hold, hold));
        y = min<int32_t>(y, l + (RESX - l) * (int32_t)(t - hold) / (int32_t)ramp);
      }
    }

    if (c.tcOn && swAllows(c.tcSw)) {
      if (c.tcMode == 1) {
        // ramp: forward throttle rises no faster than RESX per rise time.
        // The launch hold sets its own level; after it, the ramp goes on
        // from where the launch left the throttle.
        int32_t limQ = thRampQ + speedStepQ(RESX, dt, c.tcRise);
        if (!launchHold && y * 256 > limQ) {
          y = limQ / 256;
          thRampQ = limQ;
        } else {
          thRampQ = y * 256;
        }
      } else {
        if (y > pct(RESX, c.tcPoint)) {
          if (!tcStartMs) tcStartMs = now;
          if (!pulse(now, tcStartMs, c.tcRate, c.tcDuty))
            y = pct(y, 100 - c.tcCut);
        } else {
          tcStartMs = 0;
        }
        thRampQ = y * 256;
      }
    } else {
      thRampQ = y * 256;
    }

    brkPosQ = 0;
    brkNoAbs = 0;
    base = fwdFinal(c, y, idle);
    return thNeutral + base;
  }

  thRampQ = 0;
  tcStartMs = 0;

  if (trig < -NEUTRAL_BAND) {
    if (b >= 0) {
      absStartMs = 0;
      base = b;
      brkNoAbs = 0;
      return x;   // the channel doesn't move with the trigger: as the mixer made it
    }
    // brake / reverse
    int32_t y = brkShape(c, b);
    if (c.thBrkSpd) {
      // brake speed: the brake goes on no faster than full brake per time;
      // it comes off at once
      int32_t tQ = y * 256;
      int32_t stepQ = speedStepQ(RESX, dt, c.thBrkSpd);
      brkPosQ = tQ < brkPosQ ? max<int32_t>(tQ, brkPosQ - stepQ) : tQ;
      y = brkPosQ / 256;
    } else {
      brkPosQ = y * 256;
    }
    brkNoAbs = pct(y, c.thBrkRate);
    const bool absSteerOk = c.absSteer == 0 || abs(wheelNow) * 100 >= (int32_t)c.absSteer * RESX;
    if (c.absOn && swAllows(c.absSw) && absSteerOk && -y > pct(RESX, c.absPoint)) {
      if (!absStartMs) absStartMs = now;
      uint32_t delay = (uint32_t)c.absDelay * 10;
      if (now - absStartMs >= delay &&
          !pulse(now, absStartMs + delay, c.absRate, c.absDuty))
        y = pct(y, 100 - c.absRelease);
    } else {
      absStartMs = 0;
    }
    base = pct(y, c.thBrkRate);
    return thNeutral + base;
  }

  // trigger at rest
  absStartMs = 0;
  brkPosQ = 0;
  base = neutralOut(c, 0, idle);
  brkNoAbs = base < 0 ? base : 0;
  return thNeutral + base;
}

// ---- aux channels

static CarAuxRef auxOf(CarSettings & c, uint8_t n)
{
  switch (n) {
    case 0: return {&c.a1Ch, &c.a1Src, &c.a1Mode, &c.a1P1, &c.a1P2, &c.a1P3, &c.a1Spd};
    case 1: return {&c.a2Ch, &c.a2Src, &c.a2Mode, &c.a2P1, &c.a2P2, &c.a2P3, &c.a2Spd};
    case 2: return {&c.a3Ch, &c.a3Src, &c.a3Mode, &c.a3P1, &c.a3P2, &c.a3P3, &c.a3Spd};
    default: return {&c.a4Ch, &c.a4Src, &c.a4Mode, &c.a4P1, &c.a4P2, &c.a4P3, &c.a4Spd};
  }
}

CarAuxRef carAux(uint8_t n) { return auxOf(carSettings, n); }

bool carAuxSourceAvailable(int16_t src)
{
  if (src == CAR_AUX_SRC_NONE || src == CAR_AUX_SRC_KEY) return true;
  if (src >= CAR_AUX_SRC_SW && src < CAR_AUX_SRC_POT) {
    int i = src - CAR_AUX_SRC_SW;
    return i < switchGetMaxSwitches() && SWITCH_EXISTS(i);
  }
  if (src >= CAR_AUX_SRC_POT && src < CAR_AUX_SRC_KEY) return carKnobUsable(src - CAR_AUX_SRC_POT);
  return false;
}

const char * carAuxSourceName(int16_t src)
{
  static char buf[16];
  if (src >= CAR_AUX_SRC_SW && src < CAR_AUX_SRC_POT) {
    getSwitchName(buf, src - CAR_AUX_SRC_SW);
    return buf;
  }
  if (src >= CAR_AUX_SRC_POT && src < CAR_AUX_SRC_KEY) return getPotLabel(src - CAR_AUX_SRC_POT);
  if (src == CAR_AUX_SRC_KEY) return "Keys";
  return "---";
}

int carAuxOutput(uint8_t n) { return n < 4 ? auxOut[n] : 0; }

// a key set to "Aux n": up / down step through positions 1..3 (toggle
// mode: any press swaps 1 and 3)
static void auxKey(uint8_t n, bool up)
{
  CarAuxRef a = carAux(n);
  if (*a.src != CAR_AUX_SRC_KEY) return;
  if (*a.mode == CAR_AUX_TOGGLE) auxPos[n] = auxPos[n] == 2 ? 0 : 2;
  else if (up && auxPos[n] < 2) auxPos[n]++;
  else if (!up && auxPos[n] > 0) auxPos[n]--;
}

// target of aux n now, -RESX..RESX
static int32_t auxTarget(const CarAuxRef & a, uint8_t n)
{
  const int32_t pos[3] = {pct(RESX, *a.p1), pct(RESX, *a.p2), pct(RESX, *a.p3)};
  const int16_t src = *a.src;
  if (src >= CAR_AUX_SRC_POT && src < CAR_AUX_SRC_KEY) {
    // a knob: positions 1, 2, 3 at its min, centre and max
    int32_t v = limit<int32_t>(-RESX, getValue(MIXSRC_FIRST_POT + src - CAR_AUX_SRC_POT), RESX);
    return v < 0 ? pos[1] + (pos[1] - pos[0]) * v / RESX : pos[1] + (pos[2] - pos[1]) * v / RESX;
  }
  if (src >= CAR_AUX_SRC_SW && src < CAR_AUX_SRC_POT) {
    int32_t v = getValue(MIXSRC_FIRST_SWITCH + src - CAR_AUX_SRC_SW);
    int8_t sw = v < -RESX / 2 ? 0 : (v > RESX / 2 ? 2 : 1);   // up, middle, down
    int8_t last = auxLastSw[n];
    auxLastSw[n] = sw;
    switch (*a.mode) {
      case CAR_AUX_TOGGLE:
        // each time the switch leaves its first position
        if (last == 0 && sw != 0) auxPos[n] = auxPos[n] == 2 ? 0 : 2;
        return pos[auxPos[n]];
      case CAR_AUX_MOMENTARY:
        return sw != 0 ? pos[2] : pos[0];
      default:
        return pos[sw];
    }
  }
  if (src == CAR_AUX_SRC_KEY) return pos[auxPos[n] % 3];
  return 0;
}

// ---- lights

uint8_t carLightsOn() { return lightsOn; }

static bool blinkPhase(const CarSettings & c, uint32_t now)
{
  uint32_t half = (uint32_t)c.lBlink * 100;
  return (now / (half ? half : 1)) % 2 == 0;
}

// one light: channel level (0..100) and its bit when on
static void lightLevel(int16_t * level, int16_t ch, int lvl, uint8_t bit)
{
  if (lvl <= 0) return;
  lightsOn |= bit;
  if (!carChannelValid(ch)) return;
  if (lvl > level[ch - 1]) level[ch - 1] = lvl;
}

static void applyLights(const CarSettings & c, int32_t * q, uint8_t count, uint32_t now,
                        int32_t wheel, int32_t trigger)
{
  const bool blink = blinkPhase(c, now);

  // ESC reverse: direct, or the second push to the brake side after the
  // trigger came back to neutral (forward clears it)
  const bool brakeSide = trigger < -NEUTRAL_BAND;
  if (trigger > NEUTRAL_BAND) {
    escReverse = brakedOnce = false;
  } else if (brakeSide && !lastTrigBrake) {
    if (c.lRvMode == 1 || brakedOnce) escReverse = true;
    brakedOnce = true;
  }
  lastTrigBrake = brakeSide;
  const bool reversing = brakeSide && escReverse;

  static int16_t level[MAX_OUTPUT_CHANNELS];   // static: the mixer's stack is small
  memset(level, 0, sizeof(level));
  lightsOn = 0;

  // front and rear: on by their switch (none = always), steady or blinking
  auto group = [&](int16_t ch, int16_t sw, int16_t mode, int16_t blSw, int lvl, uint8_t bit) {
    if (!carChannelValid(ch) || !swAllows(sw)) return;
    bool blinks = mode == 1 || (mode == 2 && swOn(blSw));
    lightLevel(level, ch, blinks && !blink ? 0 : lvl, bit);
  };
  group(c.lFrCh, c.lFrSw, c.lFrBlink, c.lFrBlSw, 100, CAR_LIGHT_FRONT);
  group(c.lRrCh, c.lRrSw, c.lRrBlink, c.lRrBlSw, c.lRrLvl, CAR_LIGHT_REAR);

  if (carChannelValid(c.lBrCh) && brakeSide && !reversing) lightLevel(level, c.lBrCh, 100, CAR_LIGHT_BRAKE);
  if (carChannelValid(c.lRvCh) && reversing) lightLevel(level, c.lRvCh, 100, CAR_LIGHT_REVERSE);

  // turn signals: steering beyond the point (and the enable switch), or hazard
  const bool hazard = swOn(c.lHzSw);
  const bool turnOk = swAllows(c.lTurnSw);
  const int32_t pt = (int32_t)c.lTurnPt * RESX / 100;
  bool left = hazard || (turnOk && wheel < -pt);
  bool right = hazard || (turnOk && wheel > pt);
  if (carChannelValid(c.lTlCh) && left && blink) lightLevel(level, c.lTlCh, 100, CAR_LIGHT_LEFT);
  if (carChannelValid(c.lTrCh) && right && blink) lightLevel(level, c.lTrCh, 100, CAR_LIGHT_RIGHT);

  // each light channel this layer owns: off level, or the brightest light on it
  const int16_t * chans[] = {&c.lFrCh, &c.lRrCh, &c.lBrCh, &c.lRvCh, &c.lTlCh, &c.lTrCh};
  for (const int16_t * f : chans) {
    if (!carChannelOwned(c, f) || *f > count) continue;
    int16_t l = level[*f - 1];
    int32_t v = pct(RESX, c.lOff) + (pct(RESX, c.lOn) - pct(RESX, c.lOff)) * l / 100;
    q[*f - 1] = v * 256;
  }
}

void carApplyFunctionsAt(int32_t * q, uint8_t count, uint32_t now, int32_t wheel, int32_t trigger)
{
  // the mixer task has a small stack: the copy with knob values is static
  CarSettings & e = mixSettings;
  e = carSettings;
  applyKnobs(e, now);
  // knobs on the inputs (D/R, expo, rates): the input does it, the car
  // setting behind it stays neutral
  if (ijKnob[IJ_ST_DR]) e.stDr = 100;
  if (ijKnob[IJ_ST_EXPO]) e.stExpo = 0;
  if (ijKnob[IJ_FWD]) e.thFwdRate = 100;
  if (ijKnob[IJ_BRK]) e.thBrkRate = 100;
  effective = e;
  // the screens show what the knob gives on the input
  if (ijKnob[IJ_ST_DR]) effective.stDr = ijValue[IJ_ST_DR];
  if (ijKnob[IJ_ST_EXPO]) effective.stExpo = ijValue[IJ_ST_EXPO];
  if (ijKnob[IJ_FWD]) effective.thFwdRate = ijValue[IJ_FWD];
  if (ijKnob[IJ_BRK]) effective.thBrkRate = ijValue[IJ_BRK];
  const CarSettings & c = e;
  wheelNow = wheel;

  uint32_t dt = mixLastMs ? now - mixLastMs : 0;
  if (dt > 100) dt = 100;
  mixLastMs = now;

  const bool stOk = carChannelOwned(c, &c.stCh) && c.stCh <= count;
  const bool thOk = carChannelOwned(c, &c.thCh) && c.thCh <= count;
  const uint8_t st = c.stCh - 1, th = c.thCh - 1;

  // movement away from neutral (no trims): what the other channels follow
  int32_t steerBase = 0, thrBase = 0;

  // outputs are written back only when a function changed them, so the
  // mixer's full resolution is kept when nothing applies
  if (stOk) {
    int32_t in = limit<int32_t>(-2 * RESX, q[st] / 256, 2 * RESX);
    int32_t steer = carSteering(c, wheel, in, dt, steerBase);
    if (steer != in) q[st] = steer * 256;
  }
  if (thOk) {
    int32_t in = limit<int32_t>(-2 * RESX, q[th] / 256, 2 * RESX);
    int32_t thr = carThrottle(c, trigger, in, now, dt, thrBase);
    if (thr != in) q[th] = thr * 256;
  }

  // second steering servo (one servo per front wheel); Ackermann: the outer
  // wheel turns less (+: the steering channel's wheel is the outer one when
  // turning to +, the second servo's when turning to -)
  if (stOk && carChannelOwned(c, &c.st2Ch) && c.st2Ch <= count) {
    int32_t mainB = steerBase, secB = pct(steerBase, c.st2Rate);
    const int32_t a = c.st2Ack;
    if (a > 0) {
      if (steerBase > 0) mainB = pct(mainB, 100 - a);
      else secB = pct(secB, 100 - a);
    } else if (a < 0) {
      if (steerBase < 0) mainB = pct(mainB, 100 + a);
      else secB = pct(secB, 100 + a);
    }
    if (mainB != steerBase) q[st] = (stNeutral + mainB) * 256;
    q[c.st2Ch - 1] = secB * 256;
  }

  // 4WS: rear steering follows the steering (its own trim is its sub-trim)
  if (stOk && carChannelOwned(c, &c.ws4Ch) && c.ws4Ch <= count) {
    int32_t rear = pct(steerBase, c.ws4Rate);
    switch (c.ws4Mode) {
      case 0: rear = 0; break;                                   // front only
      case 1: rear = -rear; break;                               // counter steer
      case 2: break;                                             // crab
      case 3: rear = -rear; q[st] = stNeutral * 256; break;      // rear only: front centred
    }
    q[c.ws4Ch - 1] = rear * 256;
  }

  // dual ESC: front ESC follows the throttle
  if (thOk && carChannelOwned(c, &c.escCh) && c.escCh <= count) {
    int32_t front = pct(thrBase, c.escRate);
    if (c.escMode == 1) q[th] = thNeutral * 256;   // front only: rear ESC at its neutral
    if (c.escMode == 2) front = 0;                 // rear only
    q[c.escCh - 1] = front * 256;
  }

  // gyro gain on its own channel
  if (carChannelOwned(c, &c.gyroCh) && c.gyroCh <= count) {
    int16_t gain = carGyroGain2(c) ? c.gyroGain2 : c.gyroGain1;
    q[c.gyroCh - 1] = pct(RESX, gain) * 256;
  }

  // brake mixing: the brake part of the throttle on a second (and third)
  // channel, after a delay from the moment the brake goes on, with or
  // without the ABS pulses
  if (trigger < -NEUTRAL_BAND) {
    if (!brakeStartMs) brakeStartMs = now ? now : 1;
  } else {
    brakeStartMs = 0;
  }
  auto brakeMix = [&](const int16_t * chField, int16_t rate, int16_t delay, int16_t absOn) {
    if (!thOk || !carChannelOwned(c, chField) || *chField > count) return;
    int32_t b = absOn ? thrBase : brkNoAbs;
    bool waiting = delay && (!brakeStartMs || now - brakeStartMs < (uint32_t)delay * 10);
    if (b > 0 || (waiting && trigger < -NEUTRAL_BAND)) b = 0;
    q[*chField - 1] = pct(b, rate) * 256;
  };
  brakeMix(&c.bmixCh, c.bmixRate, c.bmixDelay, c.bmixAbs);
  brakeMix(&c.bmix2Ch, c.bmix2Rate, c.bmix2Delay, c.bmix2Abs);

  // tank / skid steer: left track on the throttle channel, right track on
  // its own channel; steering turns them in opposite directions
  if (thOk && stOk && carChannelOwned(c, &c.tankCh) && c.tankCh <= count) {
    int32_t m = pct(steerBase, c.tankMix);
    int32_t left = limit<int32_t>(-RESX, thrBase + m, RESX);
    int32_t right = limit<int32_t>(-RESX, thrBase - m, RESX);
    q[th] = (thNeutral + left) * 256;
    q[c.tankCh - 1] = right * 256;
  }

  // aux channels A1..A4: switch, knob or keys, at their speed
  for (uint8_t n = 0; n < 4; n++) {
    CarAuxRef a = auxOf(e, n);
    if (!carChannelOwned(c, a.ch) || *a.ch > count || *a.src == CAR_AUX_SRC_NONE) {
      auxOut[n] = 0;
      continue;
    }
    int32_t tQ = auxTarget(a, n) * 256;
    if (*a.spd && dt) {
      int32_t stepQ = speedStepQ(2 * RESX, dt, *a.spd * 10);
      if (auxQ[n] < tQ) auxQ[n] = min(tQ, auxQ[n] + stepQ);
      else auxQ[n] = max(tQ, auxQ[n] - stepQ);
    } else {
      auxQ[n] = tQ;
    }
    q[*a.ch - 1] = auxQ[n];
    auxOut[n] = (int16_t)(auxQ[n] / 256 * 100 / RESX);
  }

  applyLights(c, q, count, now, wheel, trigger);

  // servo test (Car Setup > Servos): a slow sweep, end to end in 2 s, while
  // the screen is open; output limits, sub-trim and reverse still apply
  if (servoTestCh && (int32_t)(servoTestUntil - now) > 0 && servoTestCh <= count &&
      carServoTestAllowed(servoTestCh)) {
    uint32_t phase = now % 4000;
    int32_t v = phase < 2000 ? -RESX + (int32_t)(2 * RESX * phase / 2000)
                             : RESX - (int32_t)(2 * RESX * (phase - 2000) / 2000);
    q[servoTestCh - 1] = v * 256;
  } else {
    servoTestCh = 0;
  }
}

void carApplyFunctions(int32_t * q, uint8_t count)
{
  carApplyFunctionsAt(q, count, time_get_ms(),
                      getValue(MIXSRC_FIRST_STICK + ADC_MAIN_ST),
                      getValue(MIXSRC_FIRST_STICK + ADC_MAIN_TH));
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

// ---- the signal off for the failsafe check (RAM only, never saved)
static volatile uint8_t rfState = CAR_RF_ON;
static uint32_t rfOffAt = 0;
static constexpr uint32_t RF_OFF_MAX_MS = 15000;   // whatever the screen does

bool carTriggerAtNeutral() { return abs(getValue(triggerSource())) <= NEUTRAL_BAND; }

void carRfOff()
{
  rfOffAt = carClockMs();
  rfState = CAR_RF_OFF;
}

void carRfReturn()
{
  if (rfState == CAR_RF_OFF) rfState = CAR_RF_RETURN;
  if (rfState == CAR_RF_RETURN && carTriggerAtNeutral()) rfState = CAR_RF_ON;
}

uint8_t carRfState() { return rfState; }
bool carRfSilenced() { return rfState != CAR_RF_ON; }

#if defined(SIMU)
void carRfReset() { rfState = CAR_RF_ON; }
#endif

// carPeriodic: off for 15 s at most, then back once the trigger is at rest
static void checkRf()
{
  if (rfState == CAR_RF_OFF && carClockMs() - rfOffAt >= RF_OFF_MAX_MS) rfState = CAR_RF_RETURN;
  if (rfState == CAR_RF_RETURN && carTriggerAtNeutral()) rfState = CAR_RF_ON;
}

// ---- warnings: they stay up while their alarm holds, whatever feedback
// comes in meanwhile
enum CarWarningId : uint8_t { CAR_WARN_BATT, CAR_WARN_RX, CAR_WARN_TEMP, CAR_WARN_COUNT };
static char warnText[CAR_WARN_COUNT][24];
static volatile uint32_t warnUntil[CAR_WARN_COUNT];

// the alarm holds now: the warning shows (for 3 s more after the last call)
static void raiseWarning(uint8_t id, const char * label, const char * value)
{
  snprintf(warnText[id], sizeof(warnText[id]), "%s %s", label, value);
  warnUntil[id] = carClockMs() + 3000;
  if (!warnUntil[id]) warnUntil[id] = 1;
}

const char * carWarningText()
{
  // the signal off (failsafe check) comes first: the car has no control
  if (rfState == CAR_RF_RETURN) return "LET GO OF THE TRIGGER";
  if (rfState == CAR_RF_OFF) return "NO SIGNAL (CHECK)";
  const uint32_t now = carClockMs();
  uint8_t active[CAR_WARN_COUNT], n = 0;
  for (uint8_t i = 0; i < CAR_WARN_COUNT; i++)
    if (warnUntil[i] && (int32_t)(warnUntil[i] - now) > 0) active[n++] = i;
  if (!n) return nullptr;
  return warnText[active[(now / 2000) % n]];   // several: each for 2 s in turn
}

void carWarningsClear()
{
  for (uint8_t i = 0; i < CAR_WARN_COUNT; i++) warnUntil[i] = 0;
}
bool carPopupActive() { return popupUntil && (int32_t)(popupUntil - time_get_ms()) > 0; }
const char * carPopupLabel() { return popupLabel; }
const char * carPopupValue() { return popupValue; }

// ================================================================ track keys

// ---- feedback for track keys: played from carPeriodic once the key has
// been still for half a second (a held key steps quickly: say only the end)
static volatile uint8_t feedbackFn = 0;   // CarKeyFunction, 0 = nothing pending
static volatile uint32_t feedbackAt = 0;

static void queueFeedback(uint8_t fn)
{
  feedbackFn = fn;
  feedbackAt = time_get_ms();
}

// "/SOUNDS/<lang>/car/<name>.wav" if it is on the SD card
// ---- spoken car messages

const char * const carPromptNames[CAR_SAY_COUNT] = {
  "abs_on", "abs_off", "tc_on", "tc_off", "race_start", "last_lap", "race_over", "best_lap",
  "launch_ready", "profile_1", "profile_2", "profile_3", "racing_on", "racing_off",
  "batt_low", "rx_low", "temp_high",
};
static_assert(CAR_SAY_COUNT <= 32, "prompt bits");

static uint32_t promptsOnCard = 0;     // bit per message whose file is on the card
static char promptsLang[3] = "";       // voice language they were looked for in
static volatile uint32_t sayPending = 0;

static void promptPath(char * path, size_t len, uint8_t prompt)
{
  char * str = getAudioPath(path);
  snprintf(str, len - (str - path), "car/%s.wav", carPromptNames[prompt]);
}

// UI task: which message files the card has, once per voice language
static void scanPrompts()
{
  if (!sdMounted()) return;
  if (promptsLang[0] && !strncmp(promptsLang, currentLanguagePack->id, 2)) return;
  promptsLang[0] = currentLanguagePack->id[0];
  promptsLang[1] = currentLanguagePack->id[1];
  promptsLang[2] = '\0';
  uint32_t found = 0;
  char path[AUDIO_FILENAME_MAXLEN + 1];
  for (uint8_t i = 0; i < CAR_SAY_COUNT; i++) {
    promptPath(path, sizeof(path), i);
    if (isFileAvailable(path, true)) found |= 1u << i;
  }
  promptsOnCard = found;
}

uint32_t carPromptsOnCard() { return promptsOnCard; }

void carPromptsRescan()
{
  promptsLang[0] = '\0';
  scanPrompts();
}

bool carSay(uint8_t prompt)
{
  if (prompt >= CAR_SAY_COUNT || !carSettings.sayOn || !(promptsOnCard & (1u << prompt)))
    return false;
  char path[AUDIO_FILENAME_MAXLEN + 1];
  promptPath(path, sizeof(path), prompt);
  audioQueue.playFile(path);
  return true;
}

void carSayLater(uint8_t prompt)
{
  if (prompt < CAR_SAY_COUNT) __atomic_fetch_or(&sayPending, 1u << prompt, __ATOMIC_RELAXED);
}

// beeps for a message that has no file (or messages off)
static void sayFallback(uint8_t prompt)
{
  switch (prompt) {
    case CAR_SAY_RACE_START:
      audioQueue.playTone(2000, 300, 0);
      break;
    case CAR_SAY_RACE_OVER:
      audioQueue.playTone(1500, 150, 60);
      audioQueue.playTone(1500, 150, 60);
      audioQueue.playTone(1000, 400, 0);
      break;
    default:
      break;
  }
}

// UI task: the messages queued from other tasks
static void sayPendingNow()
{
  uint32_t pend = __atomic_exchange_n(&sayPending, 0u, __ATOMIC_RELAXED);
  for (uint8_t i = 0; pend && i < CAR_SAY_COUNT; i++) {
    if (!(pend & (1u << i))) continue;
    pend &= ~(1u << i);
    if (!carSay(i)) sayFallback(i);
  }
}

static void beepOnOff(bool on)
{
  if (on) {
    audioQueue.playTone(1500, 60, 20);
    audioQueue.playTone(2200, 80, 0);
  } else {
    audioQueue.playTone(2200, 60, 20);
    audioQueue.playTone(1500, 80, 0);
  }
}

static void playKeyFeedback(uint8_t fn)
{
  const CarSettings & c = carSettings;
  const bool voice = c.keyVoice == 2;
  switch (fn) {
    case CAR_KEY_ABS:
      if (!(voice && carSay(c.absOn ? CAR_SAY_ABS_ON : CAR_SAY_ABS_OFF))) beepOnOff(c.absOn);
      return;
    case CAR_KEY_TC:
      if (!(voice && carSay(c.tcOn ? CAR_SAY_TC_ON : CAR_SAY_TC_OFF))) beepOnOff(c.tcOn);
      return;
    case CAR_KEY_4WS_MODE:
    case CAR_KEY_ESC_MODE: {
      // one short beep per mode number (1 = first mode)
      int mode = fn == CAR_KEY_4WS_MODE ? c.ws4Mode : c.escMode;
      for (int i = 0; i <= mode; i++) audioQueue.playTone(1800, 50, 80);
      return;
    }
    default:
      break;
  }
  if (!voice) return;   // beeps: the trim beep already sounded on each step
  switch (fn) {
    case CAR_KEY_ST_DR: playNumber(c.stDr, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_ST_EXPO: playNumber(c.stExpo, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_TH_FWD: playNumber(c.thFwdRate, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_TH_BRAKE: playNumber(c.thBrkRate, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_PUNCH: playNumber(c.thPunch, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_NEUT_BRAKE: playNumber(c.thNeutBrk, UNIT_PERCENT, 0, 0); break;
    case CAR_KEY_GYRO:
      playNumber(carGyroGain2(c) ? c.gyroGain2 : c.gyroGain1, UNIT_PERCENT, 0, 0);
      break;
    case CAR_KEY_LAP_TARGET: playNumber(c.lapTarget, UNIT_SECONDS, PREC2, 0); break;
    default: break;
  }
}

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

  // a knob decides this value, or the setting does nothing as things are
  // set now (expo with the 5-point curve, 4WS mode without the rear
  // channel...): say so instead of changing a value that would have no effect
  {
    const int16_t * target = nullptr;
    switch (fn) {
      case CAR_KEY_ST_DR: target = &c.stDr; break;
      case CAR_KEY_ST_EXPO: target = &c.stExpo; break;
      case CAR_KEY_TH_FWD: target = &c.thFwdRate; break;
      case CAR_KEY_TH_BRAKE: target = &c.thBrkRate; break;
      case CAR_KEY_PUNCH: target = &c.thPunch; break;
      case CAR_KEY_NEUT_BRAKE: target = &c.thNeutBrk; break;
      case CAR_KEY_GYRO: target = carGyroGain2(c) ? &c.gyroGain2 : &c.gyroGain1; break;
      case CAR_KEY_4WS_MODE: target = &c.ws4Mode; break;
      case CAR_KEY_ESC_MODE: target = &c.escMode; break;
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
    if (const char * why = carSettingUnused(c, target)) {
      if (first) showPopup(name, why);
      return true;
    }
  }

  switch (fn) {
    case CAR_KEY_ST_DR:
      c.stDr = stepSetting(c.stDr, up, 0, 100);
      showPopupNum(name, c.stDr, "%");
      break;

    case CAR_KEY_ST_EXPO:
      c.stExpo = stepSetting(c.stExpo, up, -100, 100);
      showPopupNum(name, c.stExpo, "%");
      break;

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
      if (carGyroGain2(c)) {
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

    case CAR_KEY_LAP:
      if (first) carManualLap();
      return true;

    case CAR_KEY_PROFILE: {
      if (!first) return true;
      if (c.profSrc != 0) {
        showPopup(name, "BY SWITCH");    // the switch decides the profile
        return true;
      }
      // the UI task switches to it (and shows / says the profile)
      int sel = c.profSel + (up ? 1 : -1);
      c.profSel = sel < 0 ? 0 : (sel > 2 ? 2 : sel);
      carSettingsChanged();
      return true;
    }

    case CAR_KEY_SPEAK:
      if (first) carSpeak();
      return true;

    case CAR_KEY_AUX1: case CAR_KEY_AUX2: case CAR_KEY_AUX3: case CAR_KEY_AUX4: {
      if (!first) return true;
      uint8_t n = fn - CAR_KEY_AUX1;
      auxKey(n, up);
      CarAuxRef a = carAux(n);
      char buf[16];
      if (*a.src != CAR_AUX_SRC_KEY) snprintf(buf, sizeof(buf), "not on keys");
      else snprintf(buf, sizeof(buf), "POS %d", auxPos[n] + 1);
      showPopup(name, buf);
      return true;
    }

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
  queueFeedback((uint8_t)fn);
  return true;
}

// ================================================================ racing mode

bool carRacingMode()
{
  // the racing switch, or the race timer running with "racing mode" on
  return swOn(carSettings.raceSw) ||
         (carSettings.raceAuto && carRace.running && !carRace.finished);
}

const CarSettings & carDefaults()
{
  static CarSettings d;
  static bool done = false;
  if (!done) {
#define CAR_DEFVAL(f, k, mn, mx, dv) d.f = dv;
    CAR_SETTINGS(CAR_DEFVAL)
#undef CAR_DEFVAL
    done = true;
  }
  return d;
}

// ---- settings that change nothing as things are set now (texts fit the
// big line of the value popup)

const char * carSettingUnused(const CarSettings & c, const int16_t * field)
{
  if (!field) return nullptr;
  const char * p = (const char *)field;
  const char * base = (const char *)&c;
  if (p < base || p >= base + sizeof(CarSettings)) return nullptr;
  const size_t off = (size_t)(p - base);
#define IS(f) (off == offsetof(CarSettings, f))
  // a function that needs its own output channel
  auto channel = [&c](const int16_t & ch) -> const char * {
    if (!carChannelValid(ch)) return "NO CH";
    if (!carChannelOwned(c, &ch)) return "CH BUSY";
    return nullptr;
  };

  // curves: expo or the 5 points
  if (IS(stExpo)) return c.stCurve ? "5-PT ON" : nullptr;
  if (IS(stP1) || IS(stP2) || IS(stP3)) return c.stCurve ? nullptr : "EXPO ON";
  if (IS(thFwdExpo)) return c.thFwdCurve ? "5-PT ON" : nullptr;
  if (IS(thF1) || IS(thF2) || IS(thF3)) return c.thFwdCurve ? nullptr : "EXPO ON";
  if (IS(thBrkExpo)) return c.thBrkCurve ? "5-PT ON" : nullptr;
  if (IS(thB1) || IS(thB2) || IS(thB3)) return c.thBrkCurve ? nullptr : "EXPO ON";

  // ABS and traction values while the function is off; each traction mode
  // uses its own values
  if (IS(absPoint) || IS(absRelease) || IS(absRate) || IS(absDuty) || IS(absDelay) ||
      IS(absSteer))
    return c.absOn ? nullptr : "ABS OFF";
  if (IS(tcPoint) || IS(tcCut) || IS(tcRate) || IS(tcDuty) || IS(tcRise)) {
    if (!c.tcOn) return "TC OFF";
    if (IS(tcRise)) return c.tcMode == 1 ? nullptr : "PULSE ON";
    return c.tcMode == 1 ? "RAMP ON" : nullptr;
  }

  // mixing functions without their channel
  if (IS(gyroGain1) || IS(gyroGain2) || IS(gyroSw)) {
    if (const char * why = channel(c.gyroCh)) return why;
    if (IS(gyroGain2) && c.gyroSw == SWSRC_NONE) return "NO SWITCH";
    return nullptr;
  }
  if (IS(ws4Mode) || IS(ws4Rate)) return channel(c.ws4Ch);
  if (IS(escMode) || IS(escRate)) return channel(c.escCh);
  if (IS(bmixRate) || IS(bmixDelay) || IS(bmixAbs)) return channel(c.bmixCh);
  if (IS(bmix2Rate) || IS(bmix2Delay) || IS(bmix2Abs)) return channel(c.bmix2Ch);
  if (IS(st2Rate) || IS(st2Ack)) return channel(c.st2Ch);
  if (IS(tankMix)) return channel(c.tankCh);

  // launch: armed by its switch or by the trans brake
  if (IS(thLaunch))
    return (c.thLaunchSw != SWSRC_NONE || c.transSw != SWSRC_NONE) ? nullptr : "NO SWITCH";
  if (IS(lp1) || IS(lp2) || IS(lp3) || IS(lcHold) || IS(lcRamp))
    return c.thLaunch ? nullptr : "NO LAUNCH";
  if (IS(transPos)) return c.transSw != SWSRC_NONE ? nullptr : "NO SWITCH";
#undef IS
  return nullptr;
}

// ---- racing mode locks

bool carTrimLocked(uint8_t trimIdx)
{
  if (trimIdx >= 5) return false;
  const int16_t keys[5] = {carSettings.key1, carSettings.key2, carSettings.key3,
                           carSettings.key4, carSettings.key5};
  if (keys[trimIdx] == CAR_KEY_LAP) return false;   // the lap key always works
  return (carSettings.raceLockT & (1 << trimIdx)) && carRacingMode();
}

void carTrimLockedFeedback(uint8_t trimIdx)
{
  char buf[16];
  snprintf(buf, sizeof(buf), "T%d LOCKED", trimIdx + 1);
  showPopup("RACING MODE", buf);
}

static int16_t frozenKnob[4];
static uint8_t frozenMask = 0;

void carFreezeKnobs(int16_t * pots, uint8_t count)
{
  const bool racing = carRacingMode();
  for (uint8_t i = 0; i < 4 && i < count; i++) {
    bool lock = racing && (carSettings.raceLockS & (1 << i));
    if (!lock) {
      if (frozenMask & (1 << i)) {
        frozenMask &= ~(1 << i);
        knobFollow &= ~(1 << i);   // it may have moved while locked: pick up again
        knobSide[i] = 0;
      }
      continue;
    }
    if (!(frozenMask & (1 << i))) {
      frozenKnob[i] = pots[i];   // racing mode came on: keep this position
      frozenMask |= (1 << i);
    }
    pots[i] = frozenKnob[i];
  }
}

// ---- servo test

bool carServoTestAllowed(int16_t ch)
{
  const CarSettings & c = carSettings;
  // never on a motor: throttle (a tank's left track), front ESC, a tank's
  // right track
  return carChannelValid(ch) && ch != c.thCh && ch != c.escCh && ch != c.tankCh;
}

void carServoTest(int16_t ch)
{
  if (!carServoTestAllowed(ch)) return;
  servoTestCh = ch;
  servoTestUntil = time_get_ms() + 200;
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
// EasyLap text comes on two links: telemetry (the FM sensor) and the AUX port
enum { EZ_TELEM, EZ_AUX, EZ_LINKS };
static char lastLapText[EZ_LINKS][20];
static bool lapTextPrimed[EZ_LINKS];

// the AUX port (the socket and the AUX1 header): the lines coming in, and
// what the last lines said
struct AuxLineIn {
  char buf[24];
  uint8_t len;
  bool over;
};
static AuxLineIn auxIn, sockIn;   // the AUX1 header, the AUX socket
static char sockPrev[24];         // the socket's last line
static bool sockHeard = false;    // an EZ line on the socket (since the model load)
static uint32_t sockHeardAt = 0;
static volatile uint32_t sockEdges = 0;   // edges on the socket's S pin
static uint32_t sockSecAt = 0, sockSecEdges = 0, sockEdges0 = 0;   // in the last second
static bool auxSeen = false;        // an EZ line came in (since the model load)
static uint32_t auxLineAt = 0;      // the last EZ line
static uint32_t auxLapAt = 0;       // the last one with lap text (not NOLINK)
static bool auxLapSeen = false;
static bool auxNoLink = false;      // "EZ NOLINK": no trackside heard
static uint8_t lapSrcSeen = 0xff;   // the lap source the links were primed for
static constexpr uint32_t AUX_FRESH_MS = 3000;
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

static void setupNameInvalidate();
static void telemReset();
static bool speakSwPrev = false, speakSwPrimed = false;   // speak switch

CarRaceState carRace;
CarRunStats carRun;
bool carRunSummaryPending = false;
static bool lapSwPrimed = false;      // lap switch: first look after a model load
static bool lapSwPrev = false;
static bool raceSwPrimed = false;     // race start switch: as for the lap switch
static bool raceSwPrev = false;

static void runStatsStart(uint32_t now)
{
  memset(&carRun, 0, sizeof(carRun));
  carRun.active = true;
  carRun.startMs = now;
  carRun.minCv = -1;
  carRun.maxTemp10 = INT32_MIN;
  carRun.topSpeed10 = -1;
}

static volatile bool runEndPending = false;   // log it from carPeriodic (SD access)
static CarRunSummary lastRun;

static void fillSummary(CarRunSummary & r, uint32_t now)
{
  r.valid = true;
  r.total = carLaps.total;
  r.received = carLaps.received;
  r.missed = carLaps.missed;
  r.bestMs = carLaps.bestMs;
  r.bestLap = carLaps.bestLap;
  r.avgMs = carLaps.received ? carLaps.sumMs / carLaps.received : 0;
  r.durationMs = (carRun.endMs ? carRun.endMs : now) - carRun.startMs;
  r.minCv = carRun.minCv;
  r.maxTemp10 = carRun.maxTemp10;
  r.topSpeed10 = carRun.topSpeed10;
}

void carRunSummaryGet(CarRunSummary & r)
{
  if (carRun.active) fillSummary(r, carClockMs());
  else r = lastRun;
}

// the run ends: a copy for the summary, logged later (if it had laps)
static void runStatsEnd(uint32_t now)
{
  if (!carRun.active) return;
  carRun.active = false;
  carRun.endMs = now;
  fillSummary(lastRun, now);
  if (lastRun.received) runEndPending = true;
}

void carLapsReset()
{
  carLapsClear();
  lapEvtHead = lapEvtTail = 0;
  memset(lapTextPrimed, 0, sizeof(lapTextPrimed));
  memset(lastLapText, 0, sizeof(lastLapText));
  auxIn.len = sockIn.len = 0;
  auxIn.over = sockIn.over = false;
  sockPrev[0] = '\0';
  sockHeard = false;
  sockSecEdges = 0;
  sockEdges0 = sockEdges;
  auxSeen = auxLapSeen = auxNoLink = false;
  lapSrcSeen = 0xff;
  lapSwPrimed = false;
  raceSwPrimed = false;
  speakSwPrimed = false;
  telemReset();
  setupNameInvalidate();       // another model: another sheet
  carRunSummaryPending = false;
  memset(&carRun, 0, sizeof(carRun));
  memset(&lastRun, 0, sizeof(lastRun));
  runEndPending = false;
  carRaceReset();
}

void carRunClear()
{
  runStatsEnd(carClockMs());
  carLapsClear();
  carRaceReset();
}

// a new run: laps cleared, the start beep, the race timer if it starts on
// the first lap
static void startRun(uint32_t now)
{
  runStatsEnd(now);
  if (carRace.finished) carRaceReset();   // a new run arms the race timer again
  carLapsClear();
  carLaps.seen = true;
  carLaps.lastCrossMs = carLaps.runStartMs = now;
  CarLapEvent e = {LAP_EVT_START, false, false, 0, 0, -1};
  pushLapEvent(e);
  runStatsStart(now);
  if (carSettings.raceLen && carSettings.raceStart == 1 && !carRace.running && !carRace.finished)
    carRaceStart();
}

// lap n took ms: stored, announced and logged; after "time up" it finishes
// the race
static void recordLap(uint16_t n, uint32_t ms, uint32_t now)
{
  CarLapEvent e = {LAP_EVT_LAP, false, false, n, ms, -1};
  e.best = carLaps.bestMs == 0 || ms < carLaps.bestMs;
  e.slower = carLaps.bestMs != 0 && !e.best;

  if (carLaps.count == CAR_MAX_LAPS) {
    memmove(&carLaps.laps[0], &carLaps.laps[1], sizeof(CarLap) * (CAR_MAX_LAPS - 1));
    carLaps.count--;
  }
  carLaps.laps[carLaps.count].number = n;
  carLaps.laps[carLaps.count].ms = ms;
  carLaps.count++;
  carLaps.total = n;
  carLaps.received++;
  carLaps.sumMs += ms;
  if (e.best) {
    carLaps.bestMs = ms;
    carLaps.bestLap = n;
  }
  carLaps.lastCrossMs = now;
  if (!carRun.active) runStatsStart(now - ms);
  pushLapEvent(e);

  if (carRace.timeUp && !carRace.finished) {
    carRace.finished = true;
    carRace.running = false;
    runStatsEnd(now);
    carRunSummaryPending = true;
    carSayLater(CAR_SAY_RACE_OVER);
  }
}

void carManualLap()
{
  // EasyLap only: the button doesn't make laps (say where they come from)
  if (carSettings.lapSrc == CAR_LAPS_AUX || carSettings.lapSrc == CAR_LAPS_TELEM) {
    showPopup("LAPS FROM", carSettings.lapSrc == CAR_LAPS_AUX ? "AUX PORT" : "TELEMETRY");
    return;
  }
  uint32_t now = carClockMs();
  if (!carLaps.lastCrossMs || carRace.finished) {
    startRun(now);   // the first press starts the run
    showPopup("LAPS", "START");
    return;
  }
  if (now - carLaps.lastCrossMs < (uint32_t)carSettings.lapMin * 100) return;   // too soon
  uint32_t ms = now - carLaps.lastCrossMs;
  recordLap(carLaps.total + 1, ms, now);
  char label[12], buf[16];
  snprintf(label, sizeof(label), "LAP %u", (unsigned)carLaps.total);
  carFormatLap(buf, ms);
  showPopup(label, buf);
}

// ---- race timer

void carRaceReset()
{
  memset(&carRace, 0, sizeof(carRace));
}

void carRaceStart()
{
  uint32_t now = carClockMs();
  carRace.running = true;
  carRace.timeUp = false;
  carRace.finished = false;
  carRace.startMs = now;
  carRace.endMs = now + (uint32_t)carSettings.raceLen * 15000;
  if (!carRun.active) runStatsStart(now);
  carSayLater(CAR_SAY_RACE_START);   // or its beep
  haptic.play(30, 10, PLAY_NOW);
}

int32_t carRaceRemainingMs()
{
  if (!carRace.running && !carRace.timeUp && !carRace.finished)
    return (int32_t)carSettings.raceLen * 15000;   // not started: the full length
  return (int32_t)(carRace.endMs - carClockMs());
}

static bool lapsFrom(uint8_t source)
{
  return carSettings.lapSrc == CAR_LAPS_AUTO || carSettings.lapSrc == source;
}

// one EasyLap text from a link; act false: only noted (in Auto, the AUX port
// has the laps), so that link stays in step and replays nothing later
static void lapTextFrom(uint8_t link, const char * text, bool act)
{
  // the trackside repeats the same text: act on changes only
  char * last = lastLapText[link];
  if (lapTextPrimed[link] && !strncmp(text, last, sizeof(lastLapText[0]) - 1)) return;
  strncpy(last, text, sizeof(lastLapText[0]) - 1);
  last[sizeof(lastLapText[0]) - 1] = '\0';

  if (!lapTextPrimed[link]) {
    // first text after power-on / model load: don't replay an old lap
    lapTextPrimed[link] = true;
    if (act) {
      carLaps.seen = true;
      carLaps.waiting = !strncmp(text, "EZ WAIT", 7);
    }
    return;
  }
  if (!act) return;
  carLaps.seen = true;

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
    startRun(carClockMs());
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
  if (ms == 0 || n > 9999) return;

  if (carLaps.total && n <= carLaps.total) {
    // a lap already recorded (the other link brought it first): nothing new
    for (int i = carLaps.count - 1; i >= 0; i--) {
      if (carLaps.laps[i].number != n) continue;
      if (carLaps.laps[i].ms == ms) return;
      break;
    }
    // the lap number went back without "L0 START" (that message was lost):
    // a new run
    startRun(carClockMs());
    carLaps.runStartMs = 0;   // its real start is not known
  }
  if (carLaps.total && n > carLaps.total + 1) {
    // lap messages lost on the way: count them, the lap numbers show the gap
    carLaps.missed += (uint16_t)(n - carLaps.total - 1);
  }

  recordLap((uint16_t)n, ms, carClockMs());
}

static bool auxLapsFresh(uint32_t now)
{
  return auxLapSeen && now - auxLapAt < AUX_FRESH_MS;
}

void carLapText(uint8_t module, const char * text)
{
  if (!text) return;

#if defined(HARDWARE_INTERNAL_MODULE) && defined(HARDWARE_EXTERNAL_MODULE)
  // with ELRS on both modules the trackside link is the external one: text
  // from the car's own link (a flight controller's mode name, say) is not a lap
  if (module != EXTERNAL_MODULE && isModuleCrossfire(EXTERNAL_MODULE)) return;
#else
  (void)module;
#endif

  if (!lapsFrom(CAR_LAPS_TELEM)) return;
  // Auto: while the AUX port brings lap text, the FM text is only noted
  const bool aux = carSettings.lapSrc == CAR_LAPS_AUTO && auxLapsFresh(carClockMs());
  lapTextFrom(EZ_TELEM, text, !aux);
}

// ---- EasyLap on the AUX port ("EZ <text>" lines, 115200 8N1)
//
// Two ways in: the MT12's AUX socket on the side (S pin = PB0, which has no
// UART: read in software below) and the internal AUX1 header in LUA mode.
// A line from the socket only counts when it comes twice in a row: the ESP32
// repeats each line 4 times a second and 8N1 has no parity, so a damaged line
// can't make a lap.

static void auxLineIn(const char * line, uint32_t now)
{
  if (strncmp(line, "EZ ", 3)) return;   // not EasyLap: someone else's line
  const char * text = line + 3;
  auxSeen = true;
  auxLineAt = now;
  if (!strcmp(text, "NOLINK")) {   // the ESP32 hears no trackside
    auxNoLink = true;
    return;
  }
  auxNoLink = false;
  auxLapSeen = true;
  auxLapAt = now;
  lapTextFrom(EZ_AUX, text, true);
}

// a byte into a line: true when a line is complete in in.buf (LF or CR ends it)
static bool lineByte(AuxLineIn & in, uint8_t c)
{
  if (c == '\n' || c == '\r') {
    const bool done = in.len && !in.over;
    if (done) in.buf[in.len] = '\0';
    in.len = 0;
    in.over = false;
    return done;
  }
  if (in.len < sizeof(in.buf) - 1)
    in.buf[in.len++] = (char)c;
  else
    in.over = true;   // too long for an EZ line: dropped
  return false;
}

// a byte from the AUX1 header
static void auxByteIn(uint8_t c, uint32_t now)
{
  if (lineByte(auxIn, c)) auxLineIn(auxIn.buf, now);
}

const char * const carAuxSocketNames[] = {"Laps", "Servo", "Off"};

// a byte from the AUX socket: a line counts the second time in a row (only
// with the socket set to Laps)
static void sockByteIn(uint8_t c, uint32_t now)
{
  if (g_eeGeneral.carAuxSocket != CAR_SOCKET_LAPS) return;
  if (!lineByte(sockIn, c) || strncmp(sockIn.buf, "EZ ", 3)) return;
  sockHeard = true;
  sockHeardAt = now;
  const bool twice = !strcmp(sockIn.buf, sockPrev);
  strcpy(sockPrev, sockIn.buf);
  if (twice && lapsFrom(CAR_LAPS_AUX)) auxLineIn(sockIn.buf, now);
}

// The socket's software serial: each edge on the S pin is timed with the
// cycle counter. A falling edge from idle starts a byte; each bit is the
// level in the middle of its slot (start, 8 data bits LSB first, stop).
static uint32_t sockBit = 0;      // cycles per bit
static bool sockActive = false;   // inside a byte
static uint8_t sockNext = 0;      // the next bit to sample: 0 start .. 9 stop
static uint8_t sockLevel = 1;     // the line since the last edge
static uint16_t sockBits = 0;
static uint32_t sockStart = 0;    // the start bit's falling edge
static bool sockPwm = false;      // SYS > TOOLS > PWM output has the pin
static bool sockPn = false;       // TEST: the PN servo test has the pin
static void (*sockSink)(uint8_t) = nullptr;   // TEST: bytes to the PN test instead

// the bits whose middle is before t were at sockLevel
static void sockFill(uint32_t t, uint32_t now)
{
  while (sockNext < 10 &&
         (int32_t)(t - (sockStart + sockNext * sockBit + sockBit / 2)) > 0) {
    if (sockLevel) sockBits |= 1u << sockNext;
    sockNext++;
  }
  if (sockNext < 10) return;
  sockActive = false;
  if (!(sockBits & 1u) && (sockBits & (1u << 9)))   // start 0, stop 1
    sockSink ? sockSink((uint8_t)(sockBits >> 1)) : sockByteIn((uint8_t)(sockBits >> 1), now);
}

static void sockEdge(uint32_t t, uint8_t level, uint32_t now)
{
  if (sockActive) sockFill(t, now);
  if (!sockActive && !level) {   // a falling edge from idle: a start bit
    sockActive = true;
    sockStart = t;
    sockNext = 0;
    sockBits = 0;
  }
  sockLevel = level;
}

#if defined(RADIO_MT12) && !defined(SIMU)
#define CAR_AUX_SOCKET

static constexpr uint16_t SOCK_Q = 512;   // edges waiting (power of 2)
static volatile uint32_t sockQ[SOCK_Q];   // cycle count, bit 0 = the level after
static volatile uint16_t sockW = 0, sockR = 0;
static bool sockOn = false;               // the S pin is an input for laps

extern "C" void EXTI0_IRQHandler()
{
  const uint32_t t = DWT->CYCCNT;
  EXTI->PR = 1u;   // line 0
  const uint32_t e = (t & ~1u) | (GPIOB->IDR & 1u);
  const uint16_t w = sockW, n = (w + 1) & (SOCK_Q - 1);
  if (n != sockR) {
    sockQ[w] = e;
    sockW = n;
  }
  sockEdges = sockEdges + 1;
}

// the S pin (PB0) as an input, an interrupt on both edges
static void sockPinOn()
{
  sockBit = SystemCoreClock / 115200;
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
  GPIOB->MODER &= ~3u;                          // input
  GPIOB->PUPDR = (GPIOB->PUPDR & ~3u) | 1u;     // pull-up: a UART idles high
  SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~0xFu) | 1u;   // EXTI0 from port B
  EXTI->RTSR |= 1u;
  EXTI->FTSR |= 1u;
  EXTI->PR = 1u;
  EXTI->IMR |= 1u;
  NVIC_SetPriority(EXTI0_IRQn, 2);
  NVIC_EnableIRQ(EXTI0_IRQn);
}

static void sockPinOff()
{
  EXTI->IMR &= ~1u;
  NVIC_DisableIRQ(EXTI0_IRQn);
  EXTI->PR = 1u;
}
#endif

// carTimingTick: what came in on the AUX socket. Set to Laps or Servo, the pin
// is watched whatever the lap source (laps only come from it in Laps, and
// only for the AUX port's lap sources), so the servo tools know when
// something sends on it. Off: the pin is left alone.
static void readAuxSocket(uint32_t now)
{
#if defined(CAR_AUX_SOCKET)
  const uint8_t mode = g_eeGeneral.carAuxSocket;
  const bool watch = (mode == CAR_SOCKET_LAPS || mode == CAR_SOCKET_SERVO) && !sockPwm && !sockPn;
  __disable_irq();   // the PWM output tool may take the pin meanwhile
  if (watch && !sockOn) {
    sockR = sockW;
    sockActive = false;
    sockLevel = 1;
    sockIn.len = 0;
    sockPinOn();
    sockOn = true;
  } else if (!watch && sockOn) {   // set to Off (the PWM tool lets go itself)
    sockPinOff();
    GPIOB->PUPDR &= ~3u;           // no pull-up either
    sockOn = false;
  }
  __enable_irq();
  if (sockOn) {
    const uint32_t t = DWT->CYCCNT;   // every edge before this is queued
    while (sockR != sockW) {
      const uint32_t e = sockQ[sockR];
      if ((int32_t)((e & ~1u) - t) > 0) break;
      sockR = (sockR + 1) & (SOCK_Q - 1);
      sockEdge(e & ~1u, e & 1u, now);
    }
    if (sockActive) sockFill(t, now);   // no edge since: the line stayed
  }
#endif
  if (now - sockSecAt >= 1000) {
    sockSecAt = now;
    const uint32_t e = sockEdges;
    sockSecEdges = e - sockEdges0;
    sockEdges0 = e;
  }
}

// something drives the socket's S pin: EasyLap lines lately, or a stream of edges
bool carAuxSocketBusy()
{
  return (sockHeard && carClockMs() - sockHeardAt < AUX_FRESH_MS) || sockSecEdges >= 20;
}

// SYS > TOOLS > PWM output takes the socket (on) or gives it back. Only with
// the socket set to Servo, and refused while something sends on it (a lap
// receiver): both would drive the same wire.
bool carAuxSocketPwm(bool on)
{
  if (!on) {
    sockPwm = false;   // the timing tick takes the pin back
    return true;
  }
  if (g_eeGeneral.carAuxSocket != CAR_SOCKET_SERVO || carAuxSocketBusy()) return false;
#if defined(CAR_AUX_SOCKET)
  __disable_irq();
  sockPwm = true;
  if (sockOn) {
    sockPinOff();
    sockOn = false;
  }
  __enable_irq();
#else
  sockPwm = true;
#endif
  return true;
}

#if defined(CAR_AUX_SOCKET)
// ---- TEST BUILD: a PN Racing servo on the AUX socket (pn-servo-programmer's
// docs/PROTOCOL.md): the line is open drain, held low between requests;
// every 300 ms it goes high for 5 ms, a poll goes out at 9600 8N2 and the
// servo answers while the line is let go. Dynamixel 1.0 style frames.
#include <FreeRTOS/include/FreeRTOS.h>
#include <FreeRTOS/include/task.h>

CarPnTest carPnTest;
static uint8_t pnFrame[72];
static uint8_t pnLen = 0;
static uint8_t pnSinceTx = 0;
static bool pnListening = false;
static uint32_t pnStartAt = 0, pnPolledAt = 0;

static void pnByteIn(uint8_t c)
{
  carPnTest.bytes++;
  if (++pnSinceTx > 8 && carPnTest.rawLen < sizeof(carPnTest.raw))   // after the poll's own echo
    carPnTest.raw[carPnTest.rawLen++] = c;
  if (pnLen < 2) {   // FF FF
    pnLen = (c == 0xFF) ? pnLen + 1 : 0;
    if (pnLen) pnFrame[pnLen - 1] = c;
    return;
  }
  if (pnLen == 2 && c == 0xFF) return;
  pnFrame[pnLen++] = c;
  if (pnLen >= 4 && pnLen == 4 + pnFrame[3]) {   // FF FF ID LEN, then LEN bytes
    uint8_t sum = 0;
    for (uint8_t i = 2; i < pnLen - 1; i++) sum += pnFrame[i];
    if ((uint8_t)~sum != pnFrame[pnLen - 1]) {
      carPnTest.bad++;
    } else if (pnFrame[4] == 0x8A) {
      carPnTest.echoes++;   // our own poll
    } else if (pnFrame[4] == 0x00) {
      carPnTest.replies++;
      if (pnFrame[3] == 6)
        snprintf(carPnTest.version, sizeof(carPnTest.version), "%02X%02X%02X",
                 pnFrame[6], pnFrame[7], pnFrame[8]);
    }
    pnLen = 0;
  } else if (pnLen >= sizeof(pnFrame) || (pnLen == 4 && pnFrame[3] > sizeof(pnFrame) - 4)) {
    pnLen = 0;
  }
}

// 5 ms high, then the bytes, open drain (0: pull low, 1: let go); the line
// stays let go for the answer. The scheduler waits meanwhile (~15 ms).
static void pnSend(const uint8_t * b, uint8_t n)
{
  const uint32_t bit = SystemCoreClock / 9600;
  vTaskSuspendAll();
  GPIOB->BSRR = 1u;
  uint32_t t = DWT->CYCCNT + SystemCoreClock / 200;
  while ((int32_t)(DWT->CYCCNT - t) < 0) {}
  for (uint8_t i = 0; i < n; i++) {
    const uint16_t f = (uint16_t)((b[i] << 1) | (3u << 9));   // start, 8 data, 2 stop
    for (uint8_t k = 0; k < 11; k++) {
      GPIOB->BSRR = ((f >> k) & 1u) ? 1u : (1u << 16);
      t += bit;
      while ((int32_t)(DWT->CYCCNT - t) < 0) {}
    }
  }
  xTaskResumeAll();
}

// 0 started, 1 the socket isn't set to Servo, 2 something sends on it
uint8_t carPnTestStart()
{
  if (g_eeGeneral.carAuxSocket != CAR_SOCKET_SERVO) return 1;
  if (carAuxSocketBusy()) return 2;
  __disable_irq();
  sockPn = true;
  if (sockOn) {
    sockPinOff();
    sockOn = false;
  }
  sockR = sockW;
  sockActive = false;
  sockLevel = 1;
  sockBit = SystemCoreClock / 9600;
  sockSink = pnByteIn;
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
  RCC->APB2ENR |= RCC_APB2ENR_SYSCFGEN;
  GPIOB->BSRR = 1u << 16;                       // held low
  GPIOB->OTYPER |= 1u;                          // open drain
  GPIOB->PUPDR = (GPIOB->PUPDR & ~3u) | 1u;     // weak pull-up (~40 kOhm) for the echo
  GPIOB->MODER = (GPIOB->MODER & ~3u) | 1u;     // output
  SYSCFG->EXTICR[0] = (SYSCFG->EXTICR[0] & ~0xFu) | 1u;
  EXTI->RTSR |= 1u;
  EXTI->FTSR |= 1u;
  EXTI->PR = 1u;
  EXTI->IMR |= 1u;
  NVIC_SetPriority(EXTI0_IRQn, 2);
  NVIC_EnableIRQ(EXTI0_IRQn);
  __enable_irq();
  memset(&carPnTest, 0, sizeof(carPnTest));
  pnLen = 0;
  pnListening = false;
  pnStartAt = pnPolledAt = carClockMs();
  return 0;
}

void carPnTestStop()
{
  if (!sockPn) return;
  __disable_irq();
  sockPinOff();
  GPIOB->MODER &= ~3u;     // input again
  GPIOB->OTYPER &= ~1u;
  sockSink = nullptr;
  sockPn = false;          // the timing tick watches the pin again
  __enable_irq();
}

void carPnTestRun()
{
  if (!sockPn) return;
  const uint32_t now = carClockMs();
  const uint32_t t = DWT->CYCCNT;
  while (sockR != sockW) {
    const uint32_t e = sockQ[sockR];
    if ((int32_t)((e & ~1u) - t) > 0) break;
    sockR = (sockR + 1) & (SOCK_Q - 1);
    sockEdge(e & ~1u, e & 1u, now);
  }
  if (sockActive) sockFill(t, now);
  if (pnListening && now - pnPolledAt >= 40) {
    GPIOB->BSRR = 1u << 16;   // held low until the next request
    pnListening = false;
  } else if (!pnListening && now - pnStartAt >= 1400 && now - pnPolledAt >= 300) {
    static const uint8_t poll[] = {0xFF, 0xFF, 0x01, 0x04, 0x8A, 0x00, 0x04, 0x6C};
    carPnTest.rawLen = 0;
    pnSinceTx = 0;
    pnLen = 0;
    pnSend(poll, sizeof(poll));
    carPnTest.polls++;
    pnPolledAt = carClockMs();
    pnListening = true;
  }
}
#endif

// carTimingTick: the lines that came in on the AUX1 header (only while the lap
// source takes the AUX port: otherwise a Lua script may use it)
static void readAuxLaps(uint32_t now)
{
  if (!lapsFrom(CAR_LAPS_AUX)) return;
  const int port = serialGetModePort(UART_MODE_LUA);
  void * ctx = nullptr;
  const etx_serial_driver_t * drv = nullptr;
  if (port < 0 || !serialGetPortCtx(port, &ctx, &drv) || !drv->getByte) return;
  uint8_t c;
  for (uint16_t i = 0; i < 512 && drv->getByte(ctx, &c) > 0; i++) auxByteIn(c, now);
}

#if defined(SIMU)
void carAuxLapBytes(const char * bytes)   // unit tests: bytes on the AUX1 header
{
  if (!lapsFrom(CAR_LAPS_AUX)) return;
  while (*bytes) auxByteIn((uint8_t)*bytes++, carClockMs());
}

// unit tests: bytes on the AUX socket's S pin, as 115200 8N1 edges timed with
// a 168 MHz cycle counter (that wraps during the tests)
void carAuxSocketBytes(const char * bytes)
{
  static uint32_t t = 0xFFFF0000u;
  const uint32_t now = carClockMs();
  sockBit = 168000000u / 115200;
  t += 20 * sockBit;   // idle before
  uint8_t level = 1;
  for (; *bytes; bytes++) {
    const uint16_t frame = (uint16_t)(((uint8_t)*bytes << 1) | (1u << 9));   // start, data, stop
    for (uint8_t k = 0; k < 10; k++) {
      const uint8_t v = (frame >> k) & 1u;
      if (v == level) continue;
      sockEdge(t + k * sockBit, v, now);
      sockEdges = sockEdges + 1;
      level = v;
    }
    t += 10 * sockBit;
  }
  t += 20 * sockBit;   // idle after
  if (sockActive) sockFill(t, now);
}
#endif

bool carLapsNoLink()
{
  return lapsFrom(CAR_LAPS_AUX) && auxNoLink && auxSeen &&
         carClockMs() - auxLineAt < AUX_FRESH_MS;
}

// what the lap input gets now: "AUX L12 23.456", "AUX: no trackside",
// "AUX: bad signal", "FM EZ WAIT"...
const char * carLapInputText()
{
  static char buf[24];
  const uint32_t now = carClockMs();
  const uint8_t src = carSettings.lapSrc;
  if (src == CAR_LAPS_BUTTON) return "lap button";
  if (src != CAR_LAPS_TELEM) {
    if (auxSeen && now - auxLineAt < AUX_FRESH_MS) {
      if (auxNoLink) return "AUX: no trackside";
      snprintf(buf, sizeof(buf), "AUX %s", lastLapText[EZ_AUX]);
      return buf;
    }
    if (src == CAR_LAPS_AUX) {
      if (g_eeGeneral.carAuxSocket == CAR_SOCKET_SERVO) return "AUX socket: Servo";
      if (g_eeGeneral.carAuxSocket != CAR_SOCKET_LAPS) return "AUX socket: Off";
      return carAuxSocketBusy() ? "AUX: bad signal" : "AUX: nothing";
    }
  }
  if (lapTextPrimed[EZ_TELEM] && TELEMETRY_STREAMING()) {
    snprintf(buf, sizeof(buf), "FM %s", lastLapText[EZ_TELEM]);
    return buf;
  }
  return src == CAR_LAPS_TELEM ? "FM: nothing" : "nothing yet";
}

// ---- voltages from telemetry
//
// The car battery is the sensor chosen in Car Setup > Safety, or the one
// named RxBt. Depending on the receiver and its wiring RxBt can be the main
// pack, the receiver's own supply (BEC) or missing, so the sensor can be
// chosen, and a receiver supply sensor has its own alarm.

// value of sensor idx in 0.01 V, -1 = no sensor / no fresh value
static int32_t sensorCentivolts(int idx)
{
  if (idx < 0 || idx >= MAX_TELEMETRY_SENSORS) return -1;
  const TelemetrySensor & s = g_model.telemetrySensors[idx];
  if (!s.isAvailable()) return -1;
  if (!telemetryItems[idx].isAvailable() || telemetryItems[idx].isOld()) return -1;
  int32_t v = telemetryItems[idx].value;
  if (s.prec == 1) v *= 10;
  else if (s.prec == 0) v *= 100;
  return v;
}

int carBatterySensor()
{
  int16_t chosen = carSettings.battSensor;
  if (chosen > 0 && chosen <= MAX_TELEMETRY_SENSORS)
    return g_model.telemetrySensors[chosen - 1].isAvailable() ? chosen - 1 : -1;
  for (int i = 0; i < MAX_TELEMETRY_SENSORS; i++) {
    const TelemetrySensor & s = g_model.telemetrySensors[i];
    if (s.isAvailable() && strncmp(s.label, STR_SENSOR_BATT, TELEM_LABEL_LEN) == 0) return i;
  }
  return -1;
}

int32_t carBatteryCentivolts()
{
  return sensorCentivolts(carBatterySensor());
}

int32_t carReceiverCentivolts()
{
  int16_t chosen = carSettings.rxSensor;
  if (chosen <= 0) return -1;
  return sensorCentivolts(chosen - 1);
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
  // date time,model,lap,ms,car volts,chassis setup (empty when unknown)
  char volts[24] = "";
  if (e.cv >= 0) snprintf(volts, sizeof(volts), "%d.%02d", (int)(e.cv / 100), (int)(e.cv % 100));
  char setup[24];
  snprintf(setup, sizeof(setup), "%s", carSetupName());
  for (char * c = setup; *c; c++)
    if (*c == ',') *c = ' ';
  char line[140];
#if defined(RTCLOCK)
  struct gtm t;
  gettime(&t);
  snprintf(line, sizeof(line), "%04d-%02d-%02d %02d:%02d:%02d,%s,%u,%lu,%s,%s\n",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min,
           t.tm_sec, name, (unsigned)e.number, (unsigned long)e.ms, volts, setup);
#else
  snprintf(line, sizeof(line), "0000-00-00 00:00:00,%s,%u,%lu,%s,%s\n", name,
           (unsigned)e.number, (unsigned long)e.ms, volts, setup);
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
    if (e.best && carLaps.received > 1) carSay(CAR_SAY_BEST_LAP);
  }
  if (c.lapBeep) {
    if (e.best && carLaps.received > 1) {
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
// appears. Li packs (LiPo, LiHV, LiFe) read 3.30..4.35 V per cell when they
// are plugged in: the fewest cells at <= 4.35 V each is the count, if that
// gives at least 3.30 V per cell. Anything else (a steady 6.0 V receiver
// supply would be "2S at 3.0 V") gives no count, and no cell alarm.
uint8_t carCellsFromVoltage(int32_t cv)
{
  if (cv <= 0) return 0;
  int32_t n = (cv + 434) / 435;
  if (n < 1 || n > 8) return 0;
  if (cv / n < 330) return 0;
  return (uint8_t)n;
}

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
  if (!detectedCells && now - battSeenSince > 1000) detectedCells = carCellsFromVoltage(cv);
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
    if (now - voltLowSince > 2000) {
      char buf[16];
      snprintf(buf, sizeof(buf), "%d.%02dV/cell", (int)(cell / 100), (int)(cell % 100));
      raiseWarning(CAR_WARN_BATT, "BATT LOW", buf);
      if ((int32_t)(now - voltAlarmNext) >= 0) {
        AUDIO_WARNING1();
        carSay(CAR_SAY_BATT_LOW);
        haptic.play(30, 10, PLAY_NOW);
        voltAlarmNext = now + 15000;
      }
    }
  } else {
    voltLowSince = 0;
  }
}

// ---- receiver supply alarm (BEC), on its own sensor
static uint32_t rxLowSince = 0;
static uint32_t rxAlarmNext = 0;

static void checkReceiverAlarm(uint32_t now)
{
  const CarSettings & c = carSettings;
  int32_t cv = c.rxAlarm ? carReceiverCentivolts() : -1;
  if (cv < 0 || cv >= c.rxAlarm * 10) {
    rxLowSince = 0;
    return;
  }
  if (!rxLowSince) rxLowSince = now;
  if (now - rxLowSince > 1000) {
    char buf[16];
    snprintf(buf, sizeof(buf), "%d.%02dV", (int)(cv / 100), (int)(cv % 100));
    raiseWarning(CAR_WARN_RX, "RX BATT LOW", buf);
    if ((int32_t)(now - rxAlarmNext) >= 0) {
      AUDIO_WARNING2();
      carSay(CAR_SAY_RX_LOW);
      haptic.play(30, 10, PLAY_NOW);
      rxAlarmNext = now + 10000;
    }
  }
}

// ---- which control sets a setting (Car Setup marks those rows)
int8_t carKnobFor(const int16_t * field)
{
  const int16_t fn[4] = {carSettings.kn1Fn, carSettings.kn2Fn, carSettings.kn3Fn, carSettings.kn4Fn};
  for (int8_t i = 0; i < 4; i++) {
    if (!carKnobUsable(i)) continue;   // not a pot: it sets nothing
    if (fn[i] == CAR_KNOB_GYRO) {
      if (field == &carSettings.gyroGain1 || field == &carSettings.gyroGain2) return i;
      continue;
    }
    int mn, mx;
    if (fn[i] && knobTarget(carSettings, fn[i], mn, mx) == field) return i;
  }
  // a knob on the inputs for this setting (D/R, expo, rates)
  const int8_t job = inputJobOfField(field);
  return job >= 0 ? ijKnob[job] - 1 : -1;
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

// ---- chassis setup name: /CARSETUP/<model name>.yml, the setup with
// "current: true" (Chassis Setup tool). Read again when the file changes.

static char setupName[24];
static uint32_t setupCheckedAt = 0;
static WORD setupDate = 0, setupTime = 0;
static bool setupRead = false;

static void setupNameInvalidate()
{
  setupCheckedAt = 0;
  setupRead = false;
  setupName[0] = '\0';
}

static void modelFileName(char * buf, size_t len)
{
  char name[LEN_MODEL_NAME + 1];
  memcpy(name, g_model.header.name, LEN_MODEL_NAME);
  name[LEN_MODEL_NAME] = '\0';
  for (int i = LEN_MODEL_NAME - 1; i >= 0 && (name[i] == ' ' || name[i] == '\0'); i--) name[i] = '\0';
  snprintf(buf, len, "%s", name);
}

// reads the sheet line by line: the setup under "setups:" with "current: true"
struct SetupScan {
  char line[64];
  uint8_t len;
  bool inSetups;
  char candidate[24];
};

// one character of the sheet; true once the current setup is found (in out)
static bool setupScanChar(SetupScan & st, char c, char * out, size_t outLen)
{
  if (c == '\r') return false;
  if (c != '\n') {
    if (st.len < sizeof(st.line) - 1) st.line[st.len++] = c;
    return false;
  }
  st.line[st.len] = '\0';
  st.len = 0;
  const char * line = st.line;
  if (line[0] != ' ' && line[0] != '#' && line[0] != '\0')
    st.inSetups = !strncmp(line, "setups:", 7);   // a new top-level key
  if (!st.inSetups) return false;
  if (!strncmp(line, "  - name: ", 10)) {
    const char * n = line + 10;
    size_t len = strlen(n);
    if (len >= 2 && (n[0] == '"' || n[0] == '\'') && n[len - 1] == n[0]) {
      n++;          // a quoted name
      len -= 2;
    }
    if (len > sizeof(st.candidate) - 1) len = sizeof(st.candidate) - 1;
    memcpy(st.candidate, n, len);
    st.candidate[len] = '\0';
  } else if (!strncmp(line, "    current: true", 17) && st.candidate[0]) {
    snprintf(out, outLen, "%s", st.candidate);
    return true;
  }
  return false;
}

static void parseSetupName(FIL * file)
{
  setupName[0] = '\0';
  SetupScan st;
  memset(&st, 0, sizeof(st));
  char buf[128];
  UINT got;
  while (f_read(file, buf, sizeof(buf), &got) == FR_OK && got > 0) {
    for (UINT i = 0; i < got; i++)
      if (setupScanChar(st, buf[i], setupName, sizeof(setupName))) return;
  }
  setupScanChar(st, '\n', setupName, sizeof(setupName));   // a last line without newline
}

#if defined(SIMU)
const char * carSetupNameFromText(const char * text)
{
  static char name[24];
  name[0] = '\0';
  SetupScan st;
  memset(&st, 0, sizeof(st));
  for (const char * c = text; *c; c++)
    if (setupScanChar(st, *c, name, sizeof(name))) return name;
  setupScanChar(st, '\n', name, sizeof(name));
  return name;
}
#endif

const char * carSetupName()
{
  uint32_t now = time_get_ms();
  if (setupCheckedAt && now - setupCheckedAt < 5000) return setupName;
  setupCheckedAt = now ? now : 1;
  char name[LEN_MODEL_NAME + 1];
  modelFileName(name, sizeof(name));
  char path[48];
  snprintf(path, sizeof(path), "/CARSETUP/%s.yml", name);
  FILINFO info;
  if (!name[0] || f_stat(path, &info) != FR_OK) {
    setupName[0] = '\0';
    setupRead = false;
    return setupName;
  }
  if (setupRead && info.fdate == setupDate && info.ftime == setupTime) return setupName;
  FIL file;
  if (f_open(&file, path, FA_READ) != FR_OK) return setupName;
  parseSetupName(&file);
  f_close(&file);
  setupDate = info.fdate;
  setupTime = info.ftime;
  setupRead = true;
  return setupName;
}

// ---- run statistics from telemetry: lowest battery, highest temperature
// and speed (sensors found by their unit)

static int32_t speed10kmh(int32_t v, uint8_t unit, uint8_t prec)
{
  // to 0.1 km/h
  for (uint8_t p = prec; p > 1; p--) v /= 10;
  if (prec == 0) v *= 10;
  switch (unit) {
    case UNIT_KMH: return v;
    case UNIT_METERS_PER_SECOND: return v * 36 / 10;
    case UNIT_MPH: return v * 1609 / 1000;
    case UNIT_KTS: return v * 1852 / 1000;
    default: return -1;
  }
}

// a value with 'prec' decimals as one with 'want' decimals
static int32_t toPrec(int32_t v, uint8_t prec, uint8_t want)
{
  for (; prec > want; prec--) v /= 10;
  for (; prec < want; prec++) v *= 10;
  return v;
}

static CarTelemetry telem;

const CarTelemetry & carTelemetry() { return telem; }

int32_t carSpeedFromRpm(int32_t rpm)
{
  const CarSettings & c = carSettings;
  if (rpm < 0 || !c.gearFdr || !c.tireDia) return -1;
  // km/h = wheel rpm * pi * d(mm) * 60 / 1e6, wheel rpm = rpm * 100 / fdr (x100);
  // x10 for 0.1 km/h, pi as 31416 / 1e4
  int64_t num = (int64_t)rpm * 100 * 31416 * c.tireDia * 60 * 10;
  int64_t den = (int64_t)c.gearFdr * 10000 * 1000000;
  return (int32_t)(num / den);
}

static void telemReset()
{
  memset(&telem, 0, sizeof(telem));
  telem.temp10[0] = telem.temp10[1] = INT16_MIN;
  telem.tempIdx[0] = telem.tempIdx[1] = -1;
  telem.rpmIdx = telem.speedIdx = telem.currIdx = telem.usedIdx = -1;
  telem.rpm = telem.speed10 = telem.current10 = telem.used = -1;
  telem.maxTemp10 = INT16_MIN;
  telem.maxRpm = telem.maxSpeed10 = telem.maxCurrent10 = -1;
}

// the sensors the Telemetry page shows, found by their unit: the first two
// temperatures, the first rpm, speed (GPS or ESC), current and capacity
static void sampleTelemetry()
{
  CarTelemetry & t = telem;
  t.tempIdx[0] = t.tempIdx[1] = -1;
  t.temp10[0] = t.temp10[1] = INT16_MIN;
  t.rpmIdx = t.speedIdx = t.currIdx = t.usedIdx = -1;
  t.rpm = t.speed10 = t.current10 = t.used = -1;
  t.speedFromRpm = false;
  for (int i = 0; i < MAX_TELEMETRY_SENSORS; i++) {
    const TelemetrySensor & s = g_model.telemetrySensors[i];
    if (!s.isAvailable() || !telemetryItems[i].isAvailable() || telemetryItems[i].isOld()) continue;
    int32_t v = telemetryItems[i].value;
    switch (s.unit) {
      case UNIT_CELSIUS:
      case UNIT_FAHRENHEIT: {
        int32_t t10 = toPrec(v, s.prec, 1);
        if (s.unit == UNIT_FAHRENHEIT) t10 = (t10 - 320) * 5 / 9;
        for (int k = 0; k < 2; k++) {
          if (t.tempIdx[k] < 0) {
            t.tempIdx[k] = i;
            t.temp10[k] = (int16_t)limit<int32_t>(-32000, t10, 32000);
            break;
          }
        }
        break;
      }
      case UNIT_RPMS:
        if (t.rpmIdx < 0) {
          t.rpmIdx = i;
          t.rpm = toPrec(v, s.prec, 0);
          if (carSettings.motorPoles >= 2) t.rpm = t.rpm * 2 / carSettings.motorPoles;   // eRPM
        }
        break;
      case UNIT_AMPS:
        if (t.currIdx < 0) {
          t.currIdx = i;
          t.current10 = toPrec(v, s.prec, 1);
        }
        break;
      case UNIT_MAH:
        if (t.usedIdx < 0) {
          t.usedIdx = i;
          t.used = toPrec(v, s.prec, 0);
        }
        break;
      default: {
        int32_t sp = speed10kmh(v, s.unit, s.prec);
        if (sp >= 0 && t.speedIdx < 0) {
          t.speedIdx = i;
          t.speed10 = sp;
        }
        break;
      }
    }
  }
  if (t.speedIdx < 0 && t.rpm >= 0) {
    t.speed10 = carSpeedFromRpm(t.rpm);
    t.speedFromRpm = t.speed10 >= 0;
  }
  for (int k = 0; k < 2; k++)
    if (t.tempIdx[k] >= 0 && t.temp10[k] > t.maxTemp10) t.maxTemp10 = t.temp10[k];
  if (t.rpm > t.maxRpm) t.maxRpm = t.rpm;
  if (t.speed10 > t.maxSpeed10) t.maxSpeed10 = t.speed10;
  if (t.current10 > t.maxCurrent10) t.maxCurrent10 = t.current10;
}

static void sampleRunStats()
{
  int32_t cv = carBatteryCentivolts();
  if (cv > 0 && (carRun.minCv < 0 || cv < carRun.minCv)) carRun.minCv = cv;
  const CarTelemetry & t = telem;
  for (int k = 0; k < 2; k++)
    if (t.tempIdx[k] >= 0 && t.temp10[k] > carRun.maxTemp10) carRun.maxTemp10 = t.temp10[k];
  if (t.speed10 > carRun.topSpeed10) carRun.topSpeed10 = t.speed10;
}

// ---- temperature alarm: any temperature over the limit, every 10 s
static uint32_t tempAlarmNext = 0;

static void checkTempAlarm(uint32_t now)
{
  const int16_t limit10 = carSettings.tempAlarm * 10;
  if (!limit10) return;
  for (int k = 0; k < 2; k++) {
    if (telem.tempIdx[k] < 0 || telem.temp10[k] < limit10) continue;
    char label[16], buf[16];
    snprintf(label, sizeof(label), "%.*s HOT", TELEM_LABEL_LEN,
             g_model.telemetrySensors[telem.tempIdx[k]].label);
    snprintf(buf, sizeof(buf), "%dC", telem.temp10[k] / 10);
    raiseWarning(CAR_WARN_TEMP, label, buf);   // while it stays hot
    if ((int32_t)(now - tempAlarmNext) < 0) return;
    audioQueue.playTone(1800, 250, 80);
    audioQueue.playTone(1800, 250, 0);
    haptic.play(30, 10, PLAY_NOW);
    carSay(CAR_SAY_TEMP_HIGH);
    playNumber(telem.temp10[k] / 10, UNIT_CELSIUS, 0, 0);
    tempAlarmNext = now + 10000;
    return;
  }
}

// ---- speak: a switch turning on, or a trim set to Speak
void carSpeak()
{
  const uint8_t w = (uint8_t)carSettings.speakWhat;
  if (w & 1) {
    int32_t cv = carBatteryCentivolts();
    if (cv >= 0) playNumber(cv, UNIT_VOLTS, PREC2, 0);
  }
  if (w & 2) {
    int32_t cell = carCellCentivolts();
    if (cell >= 0) playNumber(cell, UNIT_VOLTS, PREC2, 0);
  }
  if (w & 4) {
    int16_t hot = INT16_MIN;
    for (int k = 0; k < 2; k++)
      if (telem.tempIdx[k] >= 0 && telem.temp10[k] > hot) hot = telem.temp10[k];
    if (hot != INT16_MIN) playNumber(hot / 10, UNIT_CELSIUS, 0, 0);
  }
  if (w & 8) {
    if (telem.speed10 >= 0) playNumber(telem.speed10, UNIT_KMH, PREC1, 0);
  }
  if ((w & 16) && carLaps.count) playNumber(carLaps.laps[carLaps.count - 1].ms / 10, UNIT_SECONDS, PREC2, 0);
}

// ---- profile switch
static void profileTick()
{
  const CarSettings & c = carSettings;
  uint8_t want = (uint8_t)c.profSel;
  if (c.profSrc >= CAR_AUX_SRC_SW && c.profSrc < CAR_AUX_SRC_POT) {
    uint8_t idx = c.profSrc - CAR_AUX_SRC_SW;
    int32_t v = getValue(MIXSRC_FIRST_SWITCH + idx);
    bool three = g_model.getSwitchType(idx) == SWITCH_3POS;
    want = v < -RESX / 2 ? 0 : (v > RESX / 2 ? (three ? 2 : 1) : 1);
  }
  if (want != activeProfile) {
    carProfileSelect(want);
    if (profPrimed) {
      char buf[8];
      snprintf(buf, sizeof(buf), "P%d", want + 1);
      showPopup("PROFILE", buf);
      if (!carSay(CAR_SAY_PROFILE_1 + want)) {
        audioQueue.playTone(1500, 60, 40);
        for (uint8_t i = 0; i < want; i++) audioQueue.playTone(1500, 60, 40);
      }
    }
  }
  profPrimed = true;
}

// one line per run: /LOGS/carruns.csv
// date time,model,setup,laps,best ms,avg ms,run s,top speed km/h,max temp C,min volts
static void logRun()
{
  const CarRunSummary & r = lastRun;
  FIL file;
  if (f_open(&file, "/LOGS/carruns.csv", FA_OPEN_ALWAYS | FA_WRITE | FA_OPEN_APPEND) != FR_OK) {
    f_mkdir("/LOGS");
    if (f_open(&file, "/LOGS/carruns.csv", FA_OPEN_ALWAYS | FA_WRITE | FA_OPEN_APPEND) != FR_OK)
      return;
  }
  char name[LEN_MODEL_NAME + 1];
  modelFileName(name, sizeof(name));
  for (char * c = name; *c; c++)
    if (*c == ',') *c = ' ';
  char setup[24];
  snprintf(setup, sizeof(setup), "%s", carSetupName());
  for (char * c = setup; *c; c++)
    if (*c == ',') *c = ' ';
  char volts[24] = "", temp[24] = "", speed[24] = "";
  if (r.minCv >= 0) snprintf(volts, sizeof(volts), "%d.%02d", (int)(r.minCv / 100), (int)(r.minCv % 100));
  if (r.maxTemp10 != INT32_MIN)
    snprintf(temp, sizeof(temp), "%s%d.%d", r.maxTemp10 < 0 ? "-" : "", (int)(abs(r.maxTemp10) / 10), (int)(abs(r.maxTemp10) % 10));
  if (r.topSpeed10 >= 0) snprintf(speed, sizeof(speed), "%d.%d", (int)(r.topSpeed10 / 10), (int)(r.topSpeed10 % 10));
  char line[224];
#if defined(RTCLOCK)
  struct gtm t;
  gettime(&t);
  snprintf(line, sizeof(line), "%04d-%02d-%02d %02d:%02d:%02d,%s,%s,%u,%lu,%lu,%lu,%s,%s,%s\n",
           t.tm_year + 1900, t.tm_mon + 1, t.tm_mday, t.tm_hour, t.tm_min, t.tm_sec, name, setup,
           (unsigned)r.total, (unsigned long)r.bestMs, (unsigned long)r.avgMs,
           (unsigned long)(r.durationMs / 1000), speed, temp, volts);
#else
  snprintf(line, sizeof(line), "0000-00-00 00:00:00,%s,%s,%u,%lu,%lu,%lu,%s,%s,%s\n", name, setup,
           (unsigned)r.total, (unsigned long)r.bestMs, (unsigned long)r.avgMs,
           (unsigned long)(r.durationMs / 1000), speed, temp, volts);
#endif
  f_puts(line, &file);
  f_close(&file);
}

// ---- race timer: start, minute calls, last seconds, time up
static int32_t raceLastCall = -1;   // last announced second

static void raceTick(uint32_t now)
{
  const CarSettings & c = carSettings;
  if (!c.raceLen) return;

  // start: first throttle or the start switch
  if (!carRace.running && !carRace.timeUp && !carRace.finished) {
    bool sw = swOn(c.raceStartSw);
    if (!raceSwPrimed) {           // the position at load doesn't start a race
      raceSwPrev = sw;
      raceSwPrimed = true;
    }
    // throttle: only on the main screen (not while setting up the ESC in a menu)
    if (c.raceStart == 0 && menuLevel == 0 && getValue(MIXSRC_FIRST_STICK + ADC_MAIN_TH) > RESX / 10)
      carRaceStart();
    else if (c.raceStart == 2 && sw && !raceSwPrev) carRaceStart();
    raceSwPrev = sw;
    raceLastCall = -1;
    return;
  }
  if (!carRace.running) return;

  int32_t left = (int32_t)(carRace.endMs - now);
  int32_t sec = (left + 999) / 1000;   // whole seconds left, rounded up
  if (left > 0) {
    if (sec != raceLastCall) {
      raceLastCall = sec;
      if (sec % 60 == 0 && sec < (int32_t)c.raceLen * 15) {
        playDuration(sec, 0, 0);            // each full minute
      } else if (sec == 30) {
        playDuration(30, 0, 0);
      } else if (sec <= 10) {
        audioQueue.playTone(sec <= 3 ? 1800 : 1200, 80, 0);   // the last ten seconds
      }
    }
    return;
  }

  // time up: finish the lap (or the race ends now without laps)
  if (!carRace.timeUp) {
    carRace.timeUp = true;
    if (!carSay(carLaps.received ? CAR_SAY_LAST_LAP : CAR_SAY_RACE_OVER))
      audioQueue.playTone(900, 600, 0);
    haptic.play(60, 20, PLAY_NOW);
    showPopup("TIME UP", carLaps.received ? "LAST LAP" : "FINISH");
    if (!carLaps.received) {
      carRace.finished = true;
      carRace.running = false;
      runStatsEnd(now);
      carRunSummaryPending = true;
    }
  }
}

// lap switch, race timer and run statistics (no SD card access)
void carTimingTick()
{
  uint32_t now = carClockMs();

  // another lap source: each link primes again (replays nothing)
  if (lapSrcSeen != carSettings.lapSrc) {
    if (lapSrcSeen != 0xff) memset(lapTextPrimed, 0, sizeof(lapTextPrimed));
    lapSrcSeen = carSettings.lapSrc;
  }
  readAuxSocket(now);   // EasyLap lines on the AUX socket
  readAuxLaps(now);     // ... and on the AUX1 header

  // lap switch: each time it comes on (not the position it had at load)
  bool on = swOn(carSettings.lapSw);
  if (lapSwPrimed && on && !lapSwPrev) carManualLap();
  lapSwPrev = on;
  lapSwPrimed = true;

  raceTick(now);

  // telemetry and run statistics, a few times a second
  static uint32_t statsAt = 0;
  if (now - statsAt >= 200) {
    statsAt = now;
    sampleTelemetry();
    if (carRun.active) sampleRunStats();
  }

  // speak switch: each time it comes on (not its position at load)
  bool sp = swOn(carSettings.speakSw);
  if (speakSwPrimed && sp && !speakSwPrev) carSpeak();
  speakSwPrev = sp;
  speakSwPrimed = true;

  profileTick();
}

void carPeriodic()
{
  uint32_t now = carClockMs();

  scanInputJobs();   // knobs on the inputs: set here or by hand on MDL > Inputs
  checkRf();         // the failsafe check's signal: back at neutral
  checkWizardSteps();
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

  scanPrompts();
  sayPendingNow();

  // racing switch: say when it goes on or off (not its position at load)
  {
    static bool racingPrev = false, racingPrimed = false;
    bool racing = swOn(carSettings.raceSw);
    if (racingPrimed && racing != racingPrev) carSay(racing ? CAR_SAY_RACING_ON : CAR_SAY_RACING_OFF);
    racingPrev = racing;
    racingPrimed = true;
  }

  checkVoltageAlarm(now);
  checkReceiverAlarm(now);
  checkTempAlarm(now);

  carTimingTick();
  if (runEndPending) {
    runEndPending = false;
    logRun();
  }

  // track key feedback, once the key is still
  if (feedbackFn && now - feedbackAt > 500) {
    uint8_t fn = feedbackFn;
    feedbackFn = 0;
    playKeyFeedback(fn);
  }
}

#endif  // CAR_FORK
