/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

// edgetx-car: CAR SETUP (MT12, CAR_FORK only).
//
// The model-menu page is a hub: one line per function with a short summary
// of its current state. ENTER opens that function's own screen. Screens
// that shape the output show a live preview on the right (curves, ABS and
// traction pulses, launch profile, 4WS wheels, output bars).
//
// Values live in carSettings (saved as model User Data "car"); steering dual
// rate and expo edit the active steering input line directly.

#include "edgetx.h"
#include "car/car.h"
#include "view_main_car.h"
#include "hal/adc_driver.h"

#if defined(CAR_FORK)

#include <stdio.h>

extern int32_t getSourceNumFieldValue(int16_t val, int16_t min, int16_t max);

// ================================================================ rows

enum CarRowType : uint8_t {
  ROW_NUM,      // number (prec 0/1/2), unit, optional text for 0
  ROW_CH,       // output channel, 0 = OFF when min is 0
  ROW_SW,       // switch, --- = none
  ROW_ONOFF,    // 0/1
  ROW_CHOICE,   // text choice
  ROW_ST_DR,    // active steering line weight
  ROW_ST_EXPO,  // active steering line expo
  ROW_INFO,     // text only, not selectable
  ROW_ACTION,   // ENTER twice runs the screen's action
};

struct CarRow {
  CarRowType type;
  const char * label;
  int16_t * field;
  int16_t min, max;
  uint8_t prec;
  const char * unit;
  const char * zero;
  const char * const * names;
};

typedef bool (*RowFilter)(const CarRow & r);

struct CarScreen {
  const char * title;
  const CarRow * rows;
  uint8_t count;
  bool compact;                  // small rows, preview on the right
  void (*preview)();             // draws in x 79..127 (compact screens)
  const char * (*status)();      // right side of the title bar
  RowFilter filter;              // hides rows that don't apply
  void (*action)();              // ROW_ACTION
};

static const char * const onOffNames[] = {"OFF", "ON"};
static const char * const tcModeNames[] = {"Pulse", "Ramp"};

#define C(f) &carSettings.f

// ================================================================ text helpers

static void formatValue(char * buf, size_t len, int v, uint8_t prec, const char * unit)
{
  const char * sign = v < 0 ? "-" : "";
  int a = abs(v);
  if (prec == 1)
    snprintf(buf, len, "%s%d.%d%s", sign, a / 10, a % 10, unit ? unit : "");
  else if (prec == 2)
    snprintf(buf, len, "%s%d.%02d%s", sign, a / 100, a % 100, unit ? unit : "");
  else
    snprintf(buf, len, "%d%s", v, unit ? unit : "");
}

static const char * swText(int16_t sw)
{
  static char buf[16];
  if (sw == SWSRC_NONE) return "---";
  getSwitchPositionName(buf, sw);
  return buf;
}

static void chText(char * buf, size_t len, int16_t ch)
{
  if (ch <= 0) snprintf(buf, len, "OFF");
  else snprintf(buf, len, "CH%d", ch);
}

// ================================================================ previews

// preview area right of the rows; label line at y 57
static constexpr coord_t PV_X = 80, PV_Y = 11, PV_W = 47, PV_H = 45;

static void previewFrame()
{
  lcdDrawSolidVerticalLine(PV_X - 2, 9, LCD_H - 9);
}

// transfer curve: out = fn(in) for in -1024..1024, dot at the live input
static void drawCurve(int32_t (*fn)(int32_t), int32_t liveIn, const char * label)
{
  previewFrame();
  const coord_t cx = PV_X + PV_W / 2, cy = PV_Y + PV_H / 2;
  lcdDrawRect(PV_X, PV_Y, PV_W, PV_H, DOTTED);
  lcdDrawHorizontalLine(PV_X, cy, PV_W, DOTTED);
  lcdDrawVerticalLine(cx, PV_Y, PV_H, DOTTED);
  coord_t px = 0, py = 0;
  for (coord_t i = 0; i < PV_W; i++) {
    int32_t in = -RESX + (2 * RESX * i) / (PV_W - 1);
    int32_t out = limit<int32_t>(-RESX, fn(in), RESX);
    coord_t x = PV_X + i;
    coord_t y = cy - (out * (PV_H / 2 - 1)) / RESX;
    if (i) lcdDrawLine(px, py, x, y, SOLID, FORCE);
    px = x;
    py = y;
  }
  int32_t out = limit<int32_t>(-RESX, fn(liveIn), RESX);
  coord_t dx = cx + (liveIn * (PV_W / 2 - 1)) / RESX;
  coord_t dy = cy - (out * (PV_H / 2 - 1)) / RESX;
  lcdDrawSolidFilledRect(dx - 1, dy - 1, 3, 3, FORCE);
  if (label) lcdDrawText(PV_X, PV_Y + PV_H + 1, label, SMLSIZE);
}

static int32_t steerCurveFn(int32_t x)
{
  ExpoData * ed = carActiveExpoLine(0, x >= 0 ? +1 : -1);
  if (ed) {
    SourceNumVal e;
    e.rawValue = ed->curve.value;
    if (ed->curve.type == CURVE_REF_EXPO && !e.isSource && e.value) x = expo(x, e.value);
    x = x * getSourceNumFieldValue(ed->weight, -100, 100) / 1000;
  }
  return carShapeSteeringStatic(carEffectiveSettings(), x);
}

static void previewSteering()
{
  drawCurve(steerCurveFn, getValue(MIXSRC_FIRST_STICK + ADC_MAIN_ST), "WHEEL");
}

static int32_t throttleCurveFn(int32_t x)
{
  return carShapeThrottleStatic(carEffectiveSettings(), x);
}

static void previewThrottle()
{
  drawCurve(throttleCurveFn, getValue(MIXSRC_FIRST_STICK + ADC_MAIN_TH), "TRIGGER");
}

// output level over time: level(t) in 0..100, t in ms
static void drawTimeline(int (*level)(uint32_t), uint32_t spanMs, const char * label)
{
  previewFrame();
  lcdDrawRect(PV_X, PV_Y, PV_W, PV_H, DOTTED);
  const coord_t base = PV_Y + PV_H - 3;
  const coord_t amp = PV_H - 6;
  coord_t py = 0;
  for (coord_t i = 0; i < PV_W - 2; i++) {
    uint32_t t = spanMs * i / (PV_W - 3);
    int v = level(t);
    coord_t x = PV_X + 1 + i;
    coord_t y = base - (v * amp) / 100;
    if (i && y != py) lcdDrawSolidVerticalLine(x, min(y, py), abs(y - py) + 1, FORCE);
    else lcdDrawPoint(x, y, FORCE);
    py = y;
  }
  char buf[12];
  snprintf(buf, sizeof(buf), "%u.%us", (unsigned)(spanMs / 1000), (unsigned)(spanMs / 100 % 10));
  lcdDrawText(PV_X, PV_Y + PV_H + 1, label, SMLSIZE);
  lcdDrawText(LCD_W - 1, PV_Y + PV_H + 1, buf, SMLSIZE | RIGHT);
}

static int absLevel(uint32_t t)
{
  const CarSettings & c = carEffectiveSettings();
  if (t < 40) return 0;                         // trigger reaches the ABS point
  t -= 40;
  uint32_t delay = (uint32_t)c.absDelay * 10;
  if (!c.absOn || t < delay) return 100;
  uint32_t period = 1000 / (c.absRate > 0 ? c.absRate : 1);
  uint32_t phase = (t - delay) % period;
  return phase < period * c.absDuty / 100 ? 100 : 100 - c.absRelease;
}

static void previewAbs()
{
  drawTimeline(absLevel, 500, "BRAKE");
}

static uint32_t tcSpan()
{
  const CarSettings & c = carEffectiveSettings();
  if (c.tcMode == 1) return max<uint32_t>(300, (uint32_t)c.tcRise * 10 * 3 / 2);
  return 500;
}

static int tcLevel(uint32_t t)
{
  const CarSettings & c = carEffectiveSettings();
  if (t < 40) return 0;
  t -= 40;
  if (!c.tcOn) return 100;
  if (c.tcMode == 1) {
    uint32_t rise = (uint32_t)c.tcRise * 10;
    return t >= rise ? 100 : (int)(100 * t / rise);
  }
  uint32_t period = 1000 / (c.tcRate > 0 ? c.tcRate : 1);
  uint32_t phase = t % period;
  return phase < period * c.tcDuty / 100 ? 100 : 100 - c.tcCut;
}

static void previewTraction()
{
  drawTimeline(tcLevel, tcSpan(), "THR");
}

static uint32_t launchSpan()
{
  const CarSettings & c = carEffectiveSettings();
  return max<uint32_t>(400, ((uint32_t)c.lcHold + c.lcRamp) * 10 * 4 / 3);
}

static int launchLevel(uint32_t t)
{
  const CarSettings & c = carEffectiveSettings();
  if (t < 30) return 0;
  t -= 30;
  if (c.thLaunch == 0) return 100;
  uint32_t hold = (uint32_t)c.lcHold * 10, ramp = (uint32_t)c.lcRamp * 10;
  if (t < hold) return c.thLaunch;
  if (t < hold + ramp) return c.thLaunch + (100 - c.thLaunch) * (int)(t - hold) / (int)ramp;
  return 100;
}

static void previewLaunch()
{
  drawTimeline(launchLevel, launchSpan(), "THR");
}

static int channelPct(int16_t ch1)
{
  if (ch1 < 1 || ch1 > MAX_OUTPUT_CHANNELS) return 0;
  return limit(-100, calcRESXto100(channelOutputs[ch1 - 1]), 100);
}

// vertical output bar, -100..100 centred, label and value under it
static void drawVBar(coord_t x, const char * label, int v)
{
  const coord_t top = PV_Y + 1, h = PV_H - 12, mid = top + h / 2;
  lcdDrawRect(x, top, 9, h);
  coord_t n = v * (h / 2 - 1) / 100;
  if (n > 0) lcdDrawSolidFilledRect(x + 1, mid - n, 7, n);
  else if (n < 0) lcdDrawSolidFilledRect(x + 1, mid, 7, -n);
  lcdDrawSolidHorizontalLine(x - 1, mid, 11);
  lcdDrawText(x + 5, top + h + 1, label, SMLSIZE | CENTERED);
  char buf[8];
  snprintf(buf, sizeof(buf), "%d", v);
  lcdDrawText(x + 5, top + h + 8, buf, SMLSIZE | CENTERED);
}

static void previewEngine()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  drawVBar(PV_X + 4, "TH", channelPct(c.thCh));
  coord_t y = PV_Y + 2;
  if (c.thCutSw != SWSRC_NONE && getSwitch(c.thCutSw)) {
    lcdDrawText(PV_X + 20, y, "CUT", SMLSIZE | INVERS);
    y += 8;
  }
  if (c.thIdleUp > 0 && c.thIdleSw != SWSRC_NONE && getSwitch(c.thIdleSw)) {
    lcdDrawText(PV_X + 20, y, "IDLE", SMLSIZE | INVERS);
    y += 8;
  }
  if (c.thNeutBrk > 0 && (c.thNeutSw == SWSRC_NONE || getSwitch(c.thNeutSw)))
    lcdDrawText(PV_X + 20, y, "NB", SMLSIZE | INVERS);
}

static void preview4ws()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  // live steering, or 20 degrees when the wheel is centred, to show the mode
  int st = channelPct(c.stCh);
  int front = abs(st) < 5 ? 20 : st * 30 / 100;
  int rear = 0;
  switch (c.ws4Mode) {
    case 1: rear = -front * c.ws4Rate / 100; break;
    case 2: rear = front * c.ws4Rate / 100; break;
    case 3: rear = -front * c.ws4Rate / 100; front = 0; break;
    default: break;
  }
  if (c.ws4Ch == 0) rear = 0;
  const coord_t cx = PV_X + PV_W / 2, fy = PV_Y + 9, ry = PV_Y + 33;
  lcdDrawRect(cx - 6, PV_Y + 3, 13, 37);
  lcdDrawSolidHorizontalLine(cx - 14, fy, 8);
  lcdDrawSolidHorizontalLine(cx + 7, fy, 8);
  lcdDrawSolidHorizontalLine(cx - 14, ry, 8);
  lcdDrawSolidHorizontalLine(cx + 7, ry, 8);
  carDrawTyre(cx - 17, fy, front);
  carDrawTyre(cx + 17, fy, front);
  carDrawTyre(cx - 17, ry, rear);
  carDrawTyre(cx + 17, ry, rear);
  lcdDrawText(cx, PV_Y + PV_H + 1, c.ws4Ch ? car4wsModeNames[c.ws4Mode] : "2WS",
              SMLSIZE | CENTERED);
}

static void previewEsc()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  drawVBar(PV_X + 8, "F", channelPct(c.escCh));
  drawVBar(PV_X + 28, "R", channelPct(c.thCh));
}

static void previewGyro()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  bool g2 = c.gyroSw != SWSRC_NONE && getSwitch(c.gyroSw);
  char buf[8];
  snprintf(buf, sizeof(buf), "%d", g2 ? c.gyroGain2 : c.gyroGain1);
  lcdDrawText(PV_X + 2, PV_Y + 2, g2 ? "GAIN 2" : "GAIN 1", SMLSIZE | INVERS);
  lcdDrawText(PV_X + PV_W / 2, PV_Y + 16, buf, DBLSIZE | CENTERED);
  char ch[8];
  chText(ch, sizeof(ch), c.gyroCh);
  lcdDrawText(PV_X + PV_W / 2, PV_Y + 36, ch, SMLSIZE | CENTERED);
}

static void previewBrakeMix()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  drawVBar(PV_X + 8, "TH", channelPct(c.thCh));
  drawVBar(PV_X + 28, "BRK", channelPct(c.bmixCh));
}

static int knobRowIndex();  // defined with the screen runner

static void previewKnob()
{
  previewFrame();
  int i = knobRowIndex();
  const CarSettings & c = carSettings;
  const int16_t fn[4] = {c.kn1Fn, c.kn2Fn, c.kn3Fn, c.kn4Fn};
  const int16_t lo[4] = {c.kn1Min, c.kn2Min, c.kn3Min, c.kn4Min};
  const int16_t hi[4] = {c.kn1Max, c.kn2Max, c.kn3Max, c.kn4Max};
  char buf[12];
  snprintf(buf, sizeof(buf), "S%d", i + 1);
  lcdDrawText(PV_X + 2, PV_Y + 2, buf, SMLSIZE | INVERS);
  int v = carKnobPercent(i);
  const coord_t bx = PV_X + 2, by = PV_Y + 12, bw = PV_W - 4;
  lcdDrawRect(bx, by, bw, 6);
  lcdDrawSolidFilledRect(bx + 1, by + 1, (v + 100) * (bw - 2) / 200, 4);
  if (fn[i]) {
    int val = lo[i] + (hi[i] - lo[i]) * (v + 100) / 200;
    snprintf(buf, sizeof(buf), "%d%%", val);
    lcdDrawText(PV_X + PV_W / 2, PV_Y + 24, buf, MIDSIZE | CENTERED);
    lcdDrawText(PV_X + PV_W / 2, PV_Y + 40, carKnobNames[fn[i]], SMLSIZE | CENTERED);
  } else {
    lcdDrawText(PV_X + PV_W / 2, PV_Y + 28, "not used", SMLSIZE | CENTERED);
  }
}

// ================================================================ status texts

static const char * absStatus() { return carSettings.absOn ? "ON" : "OFF"; }
static const char * tcStatus() { return carSettings.tcOn ? "ON" : "OFF"; }
static const char * launchStatus()
{
  switch (carLaunchState()) {
    case CAR_LAUNCH_READY: return "READY";
    case CAR_LAUNCH_ACTIVE: return "GO";
    default: return carSettings.thLaunch ? "SET" : "OFF";
  }
}

// ================================================================ screens

static const CarRow rowsSteering[] = {
  {ROW_ST_DR,   "Dual rate"},
  {ROW_ST_EXPO, "Expo"},
  {ROW_NUM,     "Left end", C(stLeft), 0, 100, 0, "%"},
  {ROW_NUM,     "Right end", C(stRight), 0, 100, 0, "%"},
  {ROW_NUM,     "Turn speed", C(stTurnSpd), 0, 100, 2, "s", "OFF"},
  {ROW_NUM,     "Return spd", C(stRetSpd), 0, 100, 2, "s", "OFF"},
};

static const CarRow rowsThrottle[] = {
  {ROW_NUM, "Fwd rate", C(thFwdRate), 0, 100, 0, "%"},
  {ROW_NUM, "Brake rate", C(thBrkRate), 0, 100, 0, "%"},
  {ROW_NUM, "Full fwd at", C(thFwdFull), 50, 100, 0, "%"},
  {ROW_NUM, "Full brk at", C(thBrkFull), 50, 100, 0, "%"},
  {ROW_NUM, "Fwd expo", C(thFwdExpo), -100, 100, 0, "%"},
  {ROW_NUM, "Brake expo", C(thBrkExpo), -100, 100, 0, "%"},
  {ROW_NUM, "Punch", C(thPunch), 0, 30, 0, "%", "OFF"},
};

static const CarRow rowsEngine[] = {
  {ROW_NUM, "Neutral brk", C(thNeutBrk), 0, 50, 0, "%", "OFF"},
  {ROW_SW,  " NB switch", C(thNeutSw)},
  {ROW_NUM, "Idle up", C(thIdleUp), 0, 50, 0, "%", "OFF"},
  {ROW_SW,  " Idle sw", C(thIdleSw)},
  {ROW_SW,  "Cut switch", C(thCutSw)},
  {ROW_NUM, " Cut pos", C(thCutPos), -100, 0, 0, "%"},
};

static const CarRow rowsLaunch[] = {
  {ROW_NUM, "Launch thr", C(thLaunch), 0, 100, 0, "%", "OFF"},
  {ROW_SW,  "Arm switch", C(thLaunchSw)},
  {ROW_NUM, "Hold time", C(lcHold), 0, 300, 2, "s"},
  {ROW_NUM, "Ramp time", C(lcRamp), 0, 300, 2, "s"},
  {ROW_INFO, "Arm, neutral,"},
  {ROW_INFO, "then pull"},
};

static const CarRow rowsAbs[] = {
  {ROW_ONOFF, "ABS", C(absOn), 0, 1},
  {ROW_SW,    "Switch", C(absSw)},
  {ROW_NUM,   "Trig point", C(absPoint), 0, 100, 0, "%"},
  {ROW_NUM,   "Release", C(absRelease), 0, 100, 0, "%"},
  {ROW_NUM,   "Pulse rate", C(absRate), 1, 30, 0, "Hz"},
  {ROW_NUM,   "Duty", C(absDuty), 10, 90, 0, "%"},
  {ROW_NUM,   "Delay", C(absDelay), 0, 100, 2, "s"},
};

static const CarRow rowsTraction[] = {
  {ROW_ONOFF,  "Traction", C(tcOn), 0, 1},
  {ROW_SW,     "Switch", C(tcSw)},
  {ROW_CHOICE, "Mode", C(tcMode), 0, 1, 0, nullptr, nullptr, tcModeNames},
  {ROW_NUM,    "Trig point", C(tcPoint), 0, 100, 0, "%"},
  {ROW_NUM,    "Cut", C(tcCut), 0, 100, 0, "%"},
  {ROW_NUM,    "Pulse rate", C(tcRate), 1, 30, 0, "Hz"},
  {ROW_NUM,    "Duty", C(tcDuty), 10, 90, 0, "%"},
  {ROW_NUM,    "Rise time", C(tcRise), 1, 200, 2, "s"},
};

static bool tcFilter(const CarRow & r)
{
  bool ramp = carSettings.tcMode == 1;
  if (r.field == C(tcRise)) return ramp;
  if (r.field == C(tcPoint) || r.field == C(tcCut) || r.field == C(tcRate) || r.field == C(tcDuty))
    return !ramp;
  return true;
}

static const CarRow rows4ws[] = {
  {ROW_CH,     "Rear ch", C(ws4Ch), 0, 16},
  {ROW_CHOICE, "Mode", C(ws4Mode), 0, 3, 0, nullptr, nullptr, car4wsModeNames},
  {ROW_NUM,    "Rear rate", C(ws4Rate), 0, 100, 0, "%"},
  {ROW_INFO,   "Rear ch follows"},
  {ROW_INFO,   "the steering"},
};

static const CarRow rowsEsc[] = {
  {ROW_CH,     "Front ch", C(escCh), 0, 16},
  {ROW_CHOICE, "Mode", C(escMode), 0, 2, 0, nullptr, nullptr, carEscModeNames},
  {ROW_NUM,    "Front rate", C(escRate), 0, 100, 0, "%"},
  {ROW_INFO,   "Rear ESC = TH ch"},
};

static const CarRow rowsGyro[] = {
  {ROW_CH,  "Gain ch", C(gyroCh), 0, 16},
  {ROW_NUM, "Gain 1", C(gyroGain1), 0, 100, 0, "%"},
  {ROW_NUM, "Gain 2", C(gyroGain2), 0, 100, 0, "%"},
  {ROW_SW,  "Gain 2 sw", C(gyroSw)},
};

static const CarRow rowsBrakeMix[] = {
  {ROW_CH,  "Brake ch", C(bmixCh), 0, 16},
  {ROW_NUM, "Rate", C(bmixRate), -100, 100, 0, "%"},
  {ROW_INFO, "Brake side of"},
  {ROW_INFO, "the trigger only"},
};

static const CarRow rowsKeys[] = {
  {ROW_CHOICE, "T1", C(key1), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T2", C(key2), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T3", C(key3), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T4", C(key4), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T5", C(key5), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_INFO,   "Trim = normal trim"},
};

static const CarRow rowsKnobs[] = {
  {ROW_CHOICE, "S1", C(kn1Fn), 0, CAR_KNOB_COUNT - 1, 0, nullptr, nullptr, carKnobNames},
  {ROW_NUM,    " Min", C(kn1Min), -100, 100, 0, "%"},
  {ROW_NUM,    " Max", C(kn1Max), -100, 100, 0, "%"},
  {ROW_CHOICE, "S2", C(kn2Fn), 0, CAR_KNOB_COUNT - 1, 0, nullptr, nullptr, carKnobNames},
  {ROW_NUM,    " Min", C(kn2Min), -100, 100, 0, "%"},
  {ROW_NUM,    " Max", C(kn2Max), -100, 100, 0, "%"},
  {ROW_CHOICE, "S3", C(kn3Fn), 0, CAR_KNOB_COUNT - 1, 0, nullptr, nullptr, carKnobNames},
  {ROW_NUM,    " Min", C(kn3Min), -100, 100, 0, "%"},
  {ROW_NUM,    " Max", C(kn3Max), -100, 100, 0, "%"},
  {ROW_CHOICE, "S4", C(kn4Fn), 0, CAR_KNOB_COUNT - 1, 0, nullptr, nullptr, carKnobNames},
  {ROW_NUM,    " Min", C(kn4Min), -100, 100, 0, "%"},
  {ROW_NUM,    " Max", C(kn4Max), -100, 100, 0, "%"},
};

static const CarRow rowsLaps[] = {
  {ROW_NUM,    "Lap target", C(lapTarget), 0, 9999, 2, "s", "OFF"},
  {ROW_CHOICE, "Big timer", C(bigTimer), 0, 2, 0, nullptr, nullptr, carBigTimerNames},
  {ROW_ONOFF,  "Lap voice", C(lapVoice), 0, 1},
  {ROW_ONOFF,  "Lap beeps", C(lapBeep), 0, 1},
  {ROW_SW,     "Racing sw", C(raceSw)},
  {ROW_INFO,   "Racing locks menus"},
};

static const CarRow rowsSafety[] = {
  {ROW_INFO, "Throttle warn: ON"},
  {ROW_INFO, " always, locked"},
  {ROW_NUM,  "Car batt low", C(voltAlarm), 0, 250, 1, "V", "OFF"},
  {ROW_INFO, "Failsafe is set on"},
  {ROW_INFO, " the receiver (ELRS"},
  {ROW_INFO, " Lua > Failsafe)"},
};

static const CarRow rowsChannels[] = {
  {ROW_CH, "Steering ch", C(stCh), 1, 16},
  {ROW_CH, "Throttle ch", C(thCh), 1, 16},
  {ROW_INFO, "Car functions work"},
  {ROW_INFO, "on these channels"},
};

static void applyCarTemplate();

static const CarRow rowsTemplate[] = {
  {ROW_INFO,   "Names channels and"},
  {ROW_INFO,   "sets presets for"},
  {ROW_INFO,   "the car type"},
  {ROW_ACTION, "Apply"},
};

#define SCREEN(var, ttl, rows, compact, pv, st, flt, act) \
  static const CarScreen var = {ttl, rows, (uint8_t)DIM(rows), compact, pv, st, flt, act}

SCREEN(scrSteering, "STEERING", rowsSteering, true, previewSteering, nullptr, nullptr, nullptr);
SCREEN(scrThrottle, "THROTTLE", rowsThrottle, true, previewThrottle, nullptr, nullptr, nullptr);
SCREEN(scrEngine, "NEUTRAL/ENGINE", rowsEngine, true, previewEngine, nullptr, nullptr, nullptr);
SCREEN(scrLaunch, "LAUNCH", rowsLaunch, true, previewLaunch, launchStatus, nullptr, nullptr);
SCREEN(scrAbs, "ABS", rowsAbs, true, previewAbs, absStatus, nullptr, nullptr);
SCREEN(scrTraction, "TRACTION", rowsTraction, true, previewTraction, tcStatus, tcFilter, nullptr);
SCREEN(scr4ws, "4WS", rows4ws, true, preview4ws, nullptr, nullptr, nullptr);
SCREEN(scrEsc, "DUAL ESC", rowsEsc, true, previewEsc, nullptr, nullptr, nullptr);
SCREEN(scrGyro, "GYRO", rowsGyro, true, previewGyro, nullptr, nullptr, nullptr);
SCREEN(scrBrakeMix, "BRAKE MIX", rowsBrakeMix, true, previewBrakeMix, nullptr, nullptr, nullptr);
SCREEN(scrKeys, "TRACK KEYS", rowsKeys, false, nullptr, nullptr, nullptr, nullptr);
SCREEN(scrKnobs, "KNOBS", rowsKnobs, true, previewKnob, nullptr, nullptr, nullptr);
SCREEN(scrLaps, "LAPS & RACE", rowsLaps, false, nullptr, nullptr, nullptr, nullptr);
SCREEN(scrSafety, "SAFETY", rowsSafety, false, nullptr, nullptr, nullptr, nullptr);
SCREEN(scrChannels, "CHANNELS", rowsChannels, false, nullptr, nullptr, nullptr, nullptr);
SCREEN(scrTemplate, "TEMPLATE", rowsTemplate, false, nullptr, nullptr, nullptr, applyCarTemplate);

// ================================================================ template

static void setChannelName(uint8_t ch, const char * name)
{
  if (ch >= MAX_OUTPUT_CHANNELS) return;
  char * dst = g_model.limitData[ch].name;
  memset(dst, 0, sizeof(g_model.limitData[ch].name));
  strncpy(dst, name, sizeof(g_model.limitData[ch].name));
}

// names the channels and sets the presets for the model's car type
static void applyCarTemplate()
{
  CarSettings & c = carSettings;
  c.stCh = 1;
  c.thCh = 2;
  setChannelName(0, "ST");
  setChannelName(1, "TH");
  switch (g_model.carType) {
    case CAR_TYPE_CRAWLER:
      setChannelName(2, "R.ST");
      setChannelName(3, "2SPD");
      setChannelName(4, "DIG");
      setChannelName(5, "WINCH");
      c.ws4Ch = 3;
      c.ws4Mode = 0;
      c.thNeutBrk = 10;
      c.lapVoice = 0;
      c.lapBeep = 0;
      break;
    case CAR_TYPE_DRIFT:
      setChannelName(2, "GYRO");
      c.gyroCh = 3;
      break;
    case CAR_TYPE_BASH:
      setChannelName(2, "LIGHT");
      c.lapVoice = 0;
      break;
    default:  // race
      setChannelName(2, "AUX");
      c.lapVoice = 1;
      c.lapBeep = 1;
      break;
  }
  carSettingsChanged();
  storageDirty(EE_MODEL);
  carShowPopup("TEMPLATE", carTypeNames[g_model.carType]);
}

// ================================================================ screen runner

static const CarScreen * curScreen = nullptr;
static bool actionArmed = false;
static const CarRow * visibleRows[16];
static uint8_t visibleCount = 0;

static void collectRows(const CarScreen & s)
{
  visibleCount = 0;
  for (uint8_t i = 0; i < s.count && visibleCount < DIM(visibleRows); i++) {
    if (!s.filter || s.filter(s.rows[i])) visibleRows[visibleCount++] = &s.rows[i];
  }
}

static int knobRowIndex()
{
  int sub = menuVerticalPosition - HEADER_LINE;
  if (sub < 0) sub = 0;
  return limit(0, sub / 3, 3);
}

// value text of a row (right aligned at xr), and its editing
static void drawRowValue(const CarRow & r, coord_t xr, coord_t y, LcdFlags font, LcdFlags attr,
                         event_t event)
{
  char buf[24];
  int v = r.field ? *r.field : 0;

  switch (r.type) {
    case ROW_NUM:
      if (r.zero && v == 0) snprintf(buf, sizeof(buf), "%s", r.zero);
      else formatValue(buf, sizeof(buf), v, r.prec, r.unit);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      break;

    case ROW_CH:
      chText(buf, sizeof(buf), v);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, min<int>(r.max, MAX_OUTPUT_CHANNELS));
      break;

    case ROW_SW:
      snprintf(buf, sizeof(buf), "%s", swText(v));
      if (attr & INVERS)
        CHECK_INCDEC_MODELSWITCH(event, v, SWSRC_FIRST_IN_MIXES, SWSRC_LAST_IN_MIXES,
                                 isSwitchAvailableInMixes);
      break;

    case ROW_ONOFF:
      snprintf(buf, sizeof(buf), "%s", onOffNames[v ? 1 : 0]);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, 0, 1);
      break;

    case ROW_CHOICE:
      snprintf(buf, sizeof(buf), "%s", r.names[limit<int>(r.min, v, r.max)]);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      break;

    case ROW_ST_DR:
    case ROW_ST_EXPO: {
      ExpoData * ed = carActiveExpoLine(0, +1);
      if (!ed) {
        snprintf(buf, sizeof(buf), "no line");
        break;
      }
      if (r.type == ROW_ST_DR) {
        SourceNumVal w;
        w.rawValue = ed->weight;
        if (w.isSource) {
          // set by a knob/source in the input line: live value, marked *
          snprintf(buf, sizeof(buf), "%d%%*", (int)(getSourceNumFieldValue(ed->weight, -100, 100) / 10));
          break;
        }
        int dr = w.value;
        if (attr & INVERS) {
          CHECK_INCDEC_MODELVAR(event, dr, 0, 100);
          if (dr != w.value) {
            w.value = dr;
            ed->weight = w.rawValue;
          }
        }
        snprintf(buf, sizeof(buf), "%d%%", dr);
      } else {
        SourceNumVal e;
        e.rawValue = ed->curve.value;
        if (ed->curve.type != CURVE_REF_EXPO && ed->curve.value != 0) {
          snprintf(buf, sizeof(buf), "curve");
          break;
        }
        if (e.isSource) {
          snprintf(buf, sizeof(buf), "%+d%%*", (int)(getSourceNumFieldValue(ed->curve.value, -100, 100) / 10));
          break;
        }
        int ex = e.value;
        if (attr & INVERS) {
          CHECK_INCDEC_MODELVAR(event, ex, -100, 100);
          if (ex != e.value) {
            e.value = ex;
            ed->curve.type = CURVE_REF_EXPO;
            ed->curve.value = e.rawValue;
          }
        }
        snprintf(buf, sizeof(buf), "%+d%%", ex);
      }
      break;
    }

    case ROW_ACTION:
      snprintf(buf, sizeof(buf), "%s", actionArmed ? "SURE? ENTER" : "ENTER");
      if (attr && actionArmed) attr |= BLINK;
      break;

    default:
      buf[0] = '\0';
      break;
  }

  if (buf[0]) lcdDrawText(xr, y, buf, RIGHT | font | attr);

  if (r.field && v != *r.field) {
    *r.field = (int16_t)v;
    carSettingsChanged();
  }
}

static void runCarScreen(event_t event, const CarScreen & s)
{
  static uint8_t tab[HEADER_LINE + 16];

  if (curScreen != &s || event == EVT_ENTRY) {
    curScreen = &s;
    actionArmed = false;
  }
  collectRows(s);
  for (uint8_t i = 0; i < DIM(tab); i++) tab[i] = 0;
  for (uint8_t i = 0; i < visibleCount; i++)
    tab[HEADER_LINE + i] = visibleRows[i]->type == ROW_INFO ? READONLY_ROW : 0;

  check(event, 0, nullptr, 0, tab, HEADER_LINE + visibleCount - 1, HEADER_LINE + visibleCount);

  // title bar: name left, status right
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, s.title, INVERS);
  if (s.status) lcdDrawText(LCD_W - 1, 0, s.status(), INVERS | RIGHT);

  const int sub = menuVerticalPosition - HEADER_LINE;
  const coord_t rowH = s.compact ? 7 : FH;
  const LcdFlags font = s.compact ? SMLSIZE : 0;
  const coord_t valueX = s.compact ? PV_X - 4 : LCD_W - 1;

  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= visibleCount) break;
    const CarRow & r = *visibleRows[k];
    coord_t y = (s.compact ? 9 : MENU_HEADER_HEIGHT + 1) + i * rowH;
    LcdFlags blink = (s_editMode > 0 ? BLINK | INVERS : INVERS);
    LcdFlags attr = (sub == k ? blink : 0);

    lcdDrawText(0, y, r.label, font);
    if (r.type == ROW_INFO) continue;

    if (r.type == ROW_ACTION) {
      if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
        s_editMode = 0;
        if (actionArmed) {
          if (s.action) s.action();
          actionArmed = false;
          AUDIO_KEY_PRESS();
        } else {
          actionArmed = true;
        }
      }
      if (sub != k) actionArmed = false;
    }
    drawRowValue(r, valueX, y, font, attr, event);
  }

  if (s.preview) s.preview();
}

#define SCREEN_MENU(fn, scr) \
  static void fn(event_t event) { runCarScreen(event, scr); }

SCREEN_MENU(menuCarSteering, scrSteering)
SCREEN_MENU(menuCarThrottle, scrThrottle)
SCREEN_MENU(menuCarEngine, scrEngine)
SCREEN_MENU(menuCarLaunch, scrLaunch)
SCREEN_MENU(menuCarAbs, scrAbs)
SCREEN_MENU(menuCarTraction, scrTraction)
SCREEN_MENU(menuCar4ws, scr4ws)
SCREEN_MENU(menuCarEsc, scrEsc)
SCREEN_MENU(menuCarGyro, scrGyro)
SCREEN_MENU(menuCarBrakeMix, scrBrakeMix)
SCREEN_MENU(menuCarKeys, scrKeys)
SCREEN_MENU(menuCarKnobs, scrKnobs)
SCREEN_MENU(menuCarLaps, scrLaps)
SCREEN_MENU(menuCarSafety, scrSafety)
SCREEN_MENU(menuCarChannels, scrChannels)
SCREEN_MENU(menuCarTemplate, scrTemplate)

// ================================================================ hub summaries

static void sumSteering(char * b, size_t n)
{
  ExpoData * ed = carActiveExpoLine(0, +1);
  int dr = ed ? abs(getSourceNumFieldValue(ed->weight, -100, 100)) / 10 : 100;
  int ex = 0;
  if (ed && ed->curve.type == CURVE_REF_EXPO)
    ex = getSourceNumFieldValue(ed->curve.value, -100, 100) / 10;
  snprintf(b, n, "D%d E%+d", dr, ex);
}

static void sumThrottle(char * b, size_t n)
{
  snprintf(b, n, "F%d B%d", carSettings.thFwdRate, carSettings.thBrkRate);
}

static void sumEngine(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (!c.thNeutBrk && !c.thIdleUp && c.thCutSw == SWSRC_NONE) snprintf(b, n, "OFF");
  else snprintf(b, n, "%s%s%s", c.thNeutBrk ? "NB " : "", c.thIdleUp ? "IDLE " : "",
                c.thCutSw != SWSRC_NONE ? "CUT" : "");
}

static void sumLaunch(char * b, size_t n)
{
  if (!carSettings.thLaunch) snprintf(b, n, "OFF");
  else snprintf(b, n, "%d%% %s", carSettings.thLaunch, swText(carSettings.thLaunchSw));
}

static void sumAbs(char * b, size_t n)
{
  if (!carSettings.absOn) snprintf(b, n, "OFF");
  else snprintf(b, n, "%dHz %d%%", carSettings.absRate, carSettings.absRelease);
}

static void sumTraction(char * b, size_t n)
{
  if (!carSettings.tcOn) snprintf(b, n, "OFF");
  else snprintf(b, n, "%s", tcModeNames[carSettings.tcMode]);
}

static void sumChMode(char * b, size_t n, int16_t ch, const char * mode)
{
  if (ch <= 0) snprintf(b, n, "OFF");
  else snprintf(b, n, "CH%d %s", ch, mode);
}

static void sum4ws(char * b, size_t n) { sumChMode(b, n, carSettings.ws4Ch, car4wsModeNames[carSettings.ws4Mode]); }
static void sumEsc(char * b, size_t n) { sumChMode(b, n, carSettings.escCh, carEscModeNames[carSettings.escMode]); }

static void sumGyro(char * b, size_t n)
{
  if (carSettings.gyroCh <= 0) snprintf(b, n, "OFF");
  else snprintf(b, n, "CH%d %d/%d", carSettings.gyroCh, carSettings.gyroGain1, carSettings.gyroGain2);
}

static void sumBrakeMix(char * b, size_t n)
{
  if (carSettings.bmixCh <= 0) snprintf(b, n, "OFF");
  else snprintf(b, n, "CH%d %d%%", carSettings.bmixCh, carSettings.bmixRate);
}

static void sumKeys(char * b, size_t n)
{
  const int16_t k[5] = {carSettings.key1, carSettings.key2, carSettings.key3, carSettings.key4, carSettings.key5};
  size_t len = 0;
  b[0] = '\0';
  for (int i = 0; i < 5 && len + 4 < n; i++)
    if (k[i] != CAR_KEY_TRIM) len += snprintf(b + len, n - len, "T%d ", i + 1);
  if (!len) snprintf(b, n, "trims");
}

static void sumKnobs(char * b, size_t n)
{
  const int16_t k[4] = {carSettings.kn1Fn, carSettings.kn2Fn, carSettings.kn3Fn, carSettings.kn4Fn};
  size_t len = 0;
  b[0] = '\0';
  for (int i = 0; i < 4 && len + 4 < n; i++)
    if (k[i]) len += snprintf(b + len, n - len, "S%d ", i + 1);
  if (!len) snprintf(b, n, "---");
}

static void sumLaps(char * b, size_t n)
{
  if (carSettings.lapTarget) snprintf(b, n, "T %d.%02d", carSettings.lapTarget / 100, carSettings.lapTarget % 100);
  else snprintf(b, n, "%s", carBigTimerNames[carSettings.bigTimer]);
}

static void sumSafety(char * b, size_t n)
{
  if (carSettings.voltAlarm) snprintf(b, n, "%d.%dV", carSettings.voltAlarm / 10, carSettings.voltAlarm % 10);
  else snprintf(b, n, "no alarm");
}

static void sumChannels(char * b, size_t n)
{
  snprintf(b, n, "ST%d TH%d", carSettings.stCh, carSettings.thCh);
}

static void sumTemplate(char * b, size_t n)
{
  snprintf(b, n, "%s", carTypeNames[g_model.carType]);
}

struct HubItem {
  const char * label;
  void (*summary)(char *, size_t);
  void (*menu)(event_t);
};

static const HubItem hubItems[] = {
  {"Car type", nullptr, nullptr},
  {"Steering", sumSteering, menuCarSteering},
  {"Throttle", sumThrottle, menuCarThrottle},
  {"Neutral/engine", sumEngine, menuCarEngine},
  {"Launch", sumLaunch, menuCarLaunch},
  {"ABS", sumAbs, menuCarAbs},
  {"Traction", sumTraction, menuCarTraction},
  {"4WS", sum4ws, menuCar4ws},
  {"Dual ESC", sumEsc, menuCarEsc},
  {"Gyro", sumGyro, menuCarGyro},
  {"Brake mix", sumBrakeMix, menuCarBrakeMix},
  {"Track keys", sumKeys, menuCarKeys},
  {"Knobs", sumKnobs, menuCarKnobs},
  {"Laps & race", sumLaps, menuCarLaps},
  {"Safety", sumSafety, menuCarSafety},
  {"Channels", sumChannels, menuCarChannels},
  {"Template", sumTemplate, menuCarTemplate},
};

#define HUB_ROWS ((int)DIM(hubItems))

// ================================================================ hub page

void menuModelCarSetup(event_t event)
{
  static uint8_t mstate_tab[HEADER_LINE + HUB_ROWS];  // all zero: one column each

  MENU_CHECK(menuTabModel, MENU_MODEL_CAR_SETUP, HEADER_LINE + HUB_ROWS);
  title("CAR SETUP");

  const int sub = menuVerticalPosition - HEADER_LINE;
  coord_t y = MENU_HEADER_HEIGHT + 1;

  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= HUB_ROWS) break;
    const HubItem & it = hubItems[k];
    LcdFlags blink = (s_editMode > 0 ? BLINK | INVERS : INVERS);
    LcdFlags attr = (sub == k ? blink : 0);

    if (k == 0) {
      // car type, edited here (also in Model Setup)
      lcdDrawText(0, y, it.label);
      int t = g_model.carType;
      lcdDrawText(LCD_W - 1, y, carTypeNames[t], RIGHT | attr);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, t, 0, CAR_TYPE_COUNT - 1);
      g_model.carType = t;
    } else {
      lcdDrawText(0, y, it.label, attr);
      char buf[24];
      it.summary(buf, sizeof(buf));
      lcdDrawText(LCD_W - 1, y + 1, buf, SMLSIZE | RIGHT);
      if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
        s_editMode = 0;
        pushMenu(it.menu);
      }
    }
    y += FH;
  }
}

#if defined(SIMU)
// unit tests: draw the hub or one of its screens
int carSetupItemCount() { return HUB_ROWS; }
const char * carSetupItemLabel(int k) { return hubItems[k].label; }
void carSetupRunItem(int k, event_t event)
{
  if (k < 0) menuModelCarSetup(event);
  else if (hubItems[k].menu) hubItems[k].menu(event);
}
#endif

#endif  // CAR_FORK
