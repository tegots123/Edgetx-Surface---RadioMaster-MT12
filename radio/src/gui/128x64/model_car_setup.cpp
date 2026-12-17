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
#include "storage/sdcard_yaml.h"

#include <string>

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
  ROW_LIM_END,  // an output end point: min -1 = steering channel, 0 = servo screen
                // channel; max -1 = left/brake side, +1 = right/forward side
  ROW_LIM_SUB,  // the channel's sub-trim (min as for ROW_LIM_END)
  ROW_LIM_REV,  // the channel's reverse
  ROW_TEST,     // servo test sweep on/off
  ROW_BIT,      // one bit (min) of a field: locked / free
  ROW_RESET,    // ENTER twice: the screen's settings back to defaults
  ROW_LINK,     // ENTER opens another screen (live: the menu function)
  ROW_INFO,     // text only, not selectable
  ROW_ACTION,   // ENTER twice runs the screen's action
  ROW_LIVE,     // live text from a function, not selectable
  ROW_SENSOR,   // a voltage telemetry sensor (0 = zero text)
  ROW_TIME,     // a time in 15 s steps, shown m:ss (0 = zero text)
  ROW_AUXSRC,   // an aux channel source (switch, knob, keys)
  ROW_KNOBJOB,  // knob min's job: a car function or a job on EdgeTX's inputs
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
  const char * (*live)();        // ROW_LIVE; ROW_ACTION: its value text
  void (*link)(event_t);         // ROW_LINK: menu to open
  void (*act)();                 // ROW_ACTION: its own action (else the screen's)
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
  const char * help;             // long ENTER
  bool noReset;                  // no "Reset screen" row
};

static int16_t servoCh = 1;        // channel on the servo screen, 1-based
static bool servoTestOn = false;   // servo test sweep running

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
  if (t < hold) return carLaunchPowerStatic(c, t);
  int end = carLaunchPowerStatic(c, hold);
  if (t < hold + ramp) return end + (100 - end) * (int)(t - hold) / (int)ramp;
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
  if (c.bmix2Ch) {
    drawVBar(PV_X + 2, "TH", channelPct(c.thCh));
    drawVBar(PV_X + 18, "B1", channelPct(c.bmixCh));
    drawVBar(PV_X + 34, "B2", channelPct(c.bmix2Ch));
  } else {
    drawVBar(PV_X + 8, "TH", channelPct(c.thCh));
    drawVBar(PV_X + 28, "BRK", channelPct(c.bmixCh));
  }
}

static void previewTank()
{
  previewFrame();
  const CarSettings & c = carEffectiveSettings();
  drawVBar(PV_X + 8, "L", channelPct(c.thCh));
  drawVBar(PV_X + 28, "R", channelPct(c.tankCh));
}

static int knobRowIndex();  // defined with the screen runner

static void previewKnob()
{
  previewFrame();
  const CarSettings & c = carSettings;
  const int16_t fn[4] = {c.kn1Fn, c.kn2Fn, c.kn3Fn, c.kn4Fn};
  const int16_t lo[4] = {c.kn1Min, c.kn2Min, c.kn3Min, c.kn4Min};
  const int16_t hi[4] = {c.kn1Max, c.kn2Max, c.kn3Max, c.kn4Max};
  char buf[16];

  // Pickup: each knob on a car function, waiting (the way to turn) or set
  const int i = knobRowIndex();
  if (i < 0) {
    lcdDrawText(PV_X + 2, PV_Y + 2, "Pickup", SMLSIZE);
    coord_t y = PV_Y + 12;
    for (uint8_t k = 0; k < 4; k++) {
      const int16_t job = carKnobJob(k);
      if (!carKnobUsable(k) || !job) continue;
      if (carKnobIsInputJob(job)) {   // EdgeTX's input: no pickup
        snprintf(buf, sizeof(buf), "S%d", k + 1);
        lcdDrawText(PV_X + 2, y, buf, SMLSIZE | INVERS);
        lcdDrawText(PV_X + 13, y, "Inputs", SMLSIZE);
        y += 9;
        continue;
      }
      snprintf(buf, sizeof(buf), "S%d", k + 1);
      lcdDrawText(PV_X + 2, y, buf, SMLSIZE | INVERS);
      // waiting (pickup, or holding a restored baseline): which way to turn
      const int8_t d = carKnobPickupDir(k);
      lcdDrawText(PV_X + 13, y, d > 0 ? "turn " CHAR_RIGHT : d < 0 ? "turn " CHAR_LEFT
                                : c.knobPick ? "set" : "at once",
                  SMLSIZE);
      y += 9;
    }
    if (y == PV_Y + 12) lcdDrawText(PV_X + PV_W / 2, PV_Y + 28, "no knob", SMLSIZE | CENTERED);
    return;
  }

  // a job on EdgeTX's input: the knob is the input's weight or expo
  const int16_t job = carKnobJob(i);
  if (carKnobIsInputJob(job)) {
    snprintf(buf, sizeof(buf), "S%d", i + 1);
    lcdDrawText(PV_X + 2, PV_Y + 2, buf, SMLSIZE | INVERS);
    lcdDrawText(PV_X + PV_W - 1, PV_Y + 2, "INPUT", SMLSIZE | RIGHT);
    const int v = carKnobPercent(i);
    const coord_t bx = PV_X + 2, by = PV_Y + 12, bw = PV_W - 4;
    lcdDrawRect(bx, by, bw, 6);
    lcdDrawSolidVerticalLine(bx + bw / 2, by - 2, 10);      // the middle: 0 %
    lcdDrawSolidFilledRect(bx + 1, by + 1, (v + 100) * (bw - 2) / 200, 4);
    const int value = carKnobInputJobValue(job);
    snprintf(buf, sizeof(buf), "%d%%", value);
    lcdDrawText(PV_X + PV_W / 2, PV_Y + 22, buf, MIDSIZE | CENTERED);
    const bool weight = job != CAR_KNOB_ST_EXPO;
    static const char * const what[] = {"TH fwd weight", "TH brk weight", "ST weight", "ST expo"};
    const char * name = job == CAR_KNOB_FWD_RATE ? what[0] : job == CAR_KNOB_BRK_RATE ? what[1]
                      : job == CAR_KNOB_ST_DR ? what[2] : what[3];
    lcdDrawText(PV_X + PV_W / 2, PV_Y + 36, name, SMLSIZE | CENTERED);
    if (weight && value < 0)
      lcdDrawText(PV_X + PV_W / 2, PV_Y + 44, "REVERSED", SMLSIZE | CENTERED | INVERS);
    else if (weight && value == 0)
      lcdDrawText(PV_X + PV_W / 2, PV_Y + 44, "nothing", SMLSIZE | CENTERED);
    return;
  }

  const int8_t d = fn[i] ? carKnobPickupDir(i) : 0;
  snprintf(buf, sizeof(buf), "S%d%s", i + 1, d > 0 ? CHAR_RIGHT : d < 0 ? CHAR_LEFT : "");
  lcdDrawText(PV_X + 2, PV_Y + 2, buf, SMLSIZE | INVERS);
  int v = carKnobPercent(i);
  const coord_t bx = PV_X + 2, by = PV_Y + 12, bw = PV_W - 4;
  lcdDrawRect(bx, by, bw, 6);
  lcdDrawSolidFilledRect(bx + 1, by + 1, (v + 100) * (bw - 2) / 200, 4);
  if (fn[i]) {
    int val = lo[i] + (hi[i] - lo[i]) * (v + 100) / 200;
    if (d) {
      // waiting: the saved value stays; a mark where the knob picks it up
      val = carKnobPickupValue(i);
      if (hi[i] != lo[i]) {
        const int p = limit<int>(0, (val - lo[i]) * 200 / (hi[i] - lo[i]), 200);
        const coord_t x = bx + 1 + p * (bw - 3) / 200;
        lcdDrawSolidVerticalLine(x, by - 2, 10);
        lcdDrawSolidVerticalLine(x + 1, by - 2, 10);
      }
    }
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
  if (carSettings.transSw != SWSRC_NONE && getSwitch(carSettings.transSw)) return "TRANS";
  switch (carLaunchState()) {
    case CAR_LAUNCH_READY: return "READY";
    case CAR_LAUNCH_ACTIVE: return "GO";
    default: return carSettings.thLaunch ? "SET" : "OFF";
  }
}

// ================================================================ screens

static const char * const curveNames[] = {"Expo", "5-pt"};

static const CarRow rowsSteering[] = {
  {ROW_NUM,     "Dual rate", C(stDr), 0, 100, 0, "%"},
  {ROW_CHOICE,  "Curve", C(stCurve), 0, 1, 0, nullptr, nullptr, curveNames},
  {ROW_NUM,     "Expo", C(stExpo), -100, 100, 0, "%"},
  {ROW_NUM,     " at 25%", C(stP1), 0, 100, 0, "%"},
  {ROW_NUM,     " at 50%", C(stP2), 0, 100, 0, "%"},
  {ROW_NUM,     " at 75%", C(stP3), 0, 100, 0, "%"},
  {ROW_LIM_END, "End left", nullptr, -1, -1},
  {ROW_LIM_END, "End right", nullptr, -1, +1},
  {ROW_NUM,     "Turn speed", C(stTurnSpd), 0, 100, 2, "s", "OFF"},
  {ROW_NUM,     "Return spd", C(stRetSpd), 0, 100, 2, "s", "OFF"},
  {ROW_CH,      "2nd servo", C(st2Ch), 0, 16},
  {ROW_NUM,     " Rate", C(st2Rate), -100, 100, 0, "%"},
  {ROW_NUM,     " Ackermann", C(st2Ack), -50, 50, 0, "%"},
};

static bool steeringFilter(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == C(stExpo)) return !c.stCurve;
  if (r.field == C(stP1) || r.field == C(stP2) || r.field == C(stP3)) return c.stCurve;
  if (r.field == C(st2Rate) || r.field == C(st2Ack)) return c.st2Ch != 0;
  return true;
}

static const CarRow rowsThrottle[] = {
  {ROW_NUM,    "Fwd rate", C(thFwdRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Brake rate", C(thBrkRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Full fwd at", C(thFwdFull), 50, 100, 0, "%"},
  {ROW_NUM,    "Full brk at", C(thBrkFull), 50, 100, 0, "%"},
  {ROW_CHOICE, "Fwd curve", C(thFwdCurve), 0, 1, 0, nullptr, nullptr, curveNames},
  {ROW_NUM,    "Fwd expo", C(thFwdExpo), -100, 100, 0, "%"},
  {ROW_NUM,    " F at 25%", C(thF1), 0, 100, 0, "%"},
  {ROW_NUM,    " F at 50%", C(thF2), 0, 100, 0, "%"},
  {ROW_NUM,    " F at 75%", C(thF3), 0, 100, 0, "%"},
  {ROW_CHOICE, "Brk curve", C(thBrkCurve), 0, 1, 0, nullptr, nullptr, curveNames},
  {ROW_NUM,    "Brake expo", C(thBrkExpo), -100, 100, 0, "%"},
  {ROW_NUM,    " B at 25%", C(thB1), 0, 100, 0, "%"},
  {ROW_NUM,    " B at 50%", C(thB2), 0, 100, 0, "%"},
  {ROW_NUM,    " B at 75%", C(thB3), 0, 100, 0, "%"},
  {ROW_NUM,    "Punch", C(thPunch), 0, 30, 0, "%", "OFF"},
  {ROW_NUM,    "Brk speed", C(thBrkSpd), 0, 100, 2, "s", "OFF"},
};

static bool throttleFilter(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == C(thFwdExpo)) return !c.thFwdCurve;
  if (r.field == C(thF1) || r.field == C(thF2) || r.field == C(thF3)) return c.thFwdCurve;
  if (r.field == C(thBrkExpo)) return !c.thBrkCurve;
  if (r.field == C(thB1) || r.field == C(thB2) || r.field == C(thB3)) return c.thBrkCurve;
  return true;
}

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
  {ROW_NUM, " Power 1/3", C(lp1), 0, 100, 0, "%", "flat"},
  {ROW_NUM, " Power 2/3", C(lp2), 0, 100, 0, "%", "flat"},
  {ROW_NUM, " Power end", C(lp3), 0, 100, 0, "%", "flat"},
  {ROW_NUM, "Ramp time", C(lcRamp), 0, 300, 2, "s"},
  {ROW_SW,  "Trans brake", C(transSw)},
  {ROW_NUM, " Hold at", C(transPos), -100, 0, 0, "%", "NEUT"},
};

static bool launchFilter(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == C(lp1) || r.field == C(lp2) || r.field == C(lp3)) return c.thLaunch > 0;
  if (r.field == C(transPos)) return c.transSw != SWSRC_NONE;
  return true;
}

static const CarRow rowsAbs[] = {
  {ROW_ONOFF, "ABS", C(absOn), 0, 1},
  {ROW_SW,    "Switch", C(absSw)},
  {ROW_NUM,   "Trig point", C(absPoint), 0, 100, 0, "%"},
  {ROW_NUM,   "Release", C(absRelease), 0, 100, 0, "%"},
  {ROW_NUM,   "Pulse rate", C(absRate), 1, 30, 0, "Hz"},
  {ROW_NUM,   "Duty", C(absDuty), 10, 90, 0, "%"},
  {ROW_NUM,   "Delay", C(absDelay), 0, 100, 2, "s"},
  {ROW_NUM,   "Steer over", C(absSteer), 0, 100, 0, "%", "ANY"},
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
};

static const CarRow rowsEsc[] = {
  {ROW_CH,     "Front ch", C(escCh), 0, 16},
  {ROW_CHOICE, "Mode", C(escMode), 0, 2, 0, nullptr, nullptr, carEscModeNames},
  {ROW_NUM,    "Front rate", C(escRate), 0, 100, 0, "%"},
};

static const CarRow rowsGyro[] = {
  {ROW_CH,  "Gain ch", C(gyroCh), 0, 16},
  {ROW_NUM, "Gain 1", C(gyroGain1), 0, 100, 0, "%"},
  {ROW_NUM, "Gain 2", C(gyroGain2), 0, 100, 0, "%"},
  {ROW_SW,  "Gain 2 sw", C(gyroSw)},
};

static const CarRow rowsBrakeMix[] = {
  {ROW_CH,    "Brake ch", C(bmixCh), 0, 16},
  {ROW_NUM,   " Rate", C(bmixRate), -100, 100, 0, "%"},
  {ROW_NUM,   " Delay", C(bmixDelay), 0, 100, 2, "s", "OFF"},
  {ROW_ONOFF, " ABS", C(bmixAbs), 0, 1},
  {ROW_CH,    "Brake ch 2", C(bmix2Ch), 0, 16},
  {ROW_NUM,   " Rate", C(bmix2Rate), -100, 100, 0, "%"},
  {ROW_NUM,   " Delay", C(bmix2Delay), 0, 100, 2, "s", "OFF"},
  {ROW_ONOFF, " ABS", C(bmix2Abs), 0, 1},
};

static bool brakeMixFilter(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == C(bmixRate) || r.field == C(bmixDelay) || r.field == C(bmixAbs)) return c.bmixCh != 0;
  if (r.field == C(bmix2Rate) || r.field == C(bmix2Delay) || r.field == C(bmix2Abs)) return c.bmix2Ch != 0;
  return true;
}

// ---- track profiles

static const char * const profileNames[] = {"P1", "P2", "P3"};

static const char * liveProfile()
{
  static char buf[20];
  snprintf(buf, sizeof(buf), "P%d", carProfile() + 1);
  return buf;
}

static const char * liveProfileDiff()
{
  static char buf[24];
  snprintf(buf, sizeof(buf), "P2 %d, P3 %d", carProfileDiffers(1), carProfileDiffers(2));
  return buf;
}

// ---- baselines: the tuning of the profile in use, saved to come back to

static const char * const monthNames[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun",
                                          "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};

// "P2 16 Dec 14:32", "P2 saved" (no clock), "P2 none"
static const char * liveBaseline()
{
  static char buf[24];
  const uint8_t p = carProfile();
  const uint32_t t = carBaselineStamp(p);
  const int mon = t / 1000000, day = t / 10000 % 100;
  if (!carBaselineSaved(p)) snprintf(buf, sizeof(buf), "P%d none", p + 1);
  else if (t && mon >= 1 && mon <= 12)
    snprintf(buf, sizeof(buf), "P%d %d %s %02d:%02d", p + 1, day, monthNames[mon - 1],
             (int)(t / 100 % 100), (int)(t % 100));
  else snprintf(buf, sizeof(buf), "P%d saved", p + 1);
  return buf;
}

// "5 chg": the settings changed since the baseline
static const char * liveBaseChanges()
{
  static char buf[12];
  snprintf(buf, sizeof(buf), "%d chg", carBaselineChanges(carProfile()));
  return buf;
}

static void baselineSave()
{
  carBaselineSave();
  char label[16];
  snprintf(label, sizeof(label), "BASELINE P%d", carProfile() + 1);
  carShowPopup(label, "SAVED");
}

static void baselineRestore()
{
  if (!carBaselineRestore()) return;
  char label[16];
  snprintf(label, sizeof(label), "BASELINE P%d", carProfile() + 1);
  carShowPopup(label, "RESTORED");
}

static const CarRow rowsProfiles[] = {
  {ROW_AUXSRC, "Switch", C(profSrc), 0, CAR_AUX_SRC_POT - 1},
  {ROW_CHOICE, "Profile", C(profSel), 0, 2, 0, nullptr, nullptr, profileNames},
  {ROW_LIVE,   "Active", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveProfile},
  {ROW_LIVE,   "Changed", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveProfileDiff},
  {ROW_ACTION, "Same as P1", nullptr},
  {ROW_LIVE,   "Baseline", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveBaseline},
  {ROW_ACTION, "Save baseline", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, nullptr, nullptr,
   baselineSave},
  {ROW_ACTION, "Restore baseline", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveBaseChanges,
   nullptr, baselineRestore},
};

static bool profilesFilter(const CarRow & r)
{
  if (r.field == C(profSel)) return carSettings.profSrc == 0;
  if (r.type == ROW_ACTION && r.act == baselineRestore) return carBaselineSaved(carProfile());
  if (r.type == ROW_ACTION && !r.act) return carProfile() != 0;   // Same as P1
  return true;
}

static void profileCopyFromP1() { carProfileCopy(0, carProfile()); }

// ---- telemetry

static const char * const sayNames[] = {"OFF", "ON"};

static const char * livePrompts()
{
  static char buf[20];
  uint32_t on = carPromptsOnCard();
  int n = 0;
  for (uint8_t i = 0; i < CAR_SAY_COUNT; i++) n += (on >> i) & 1;
  if (!n) return "no files";
  snprintf(buf, sizeof(buf), "%d/%d files", n, (int)CAR_SAY_COUNT);
  return buf;
}

static const char * liveSpeed()
{
  static char buf[20];
  const CarTelemetry & t = carTelemetry();
  if (t.rpm < 0) return "no rpm";
  int32_t s10 = carSpeedFromRpm(t.rpm);
  if (s10 < 0) return "set gearing";
  snprintf(buf, sizeof(buf), "%ld.%ldkm/h", (long)(s10 / 10), (long)(s10 % 10));
  return buf;
}

static const CarRow rowsTelemetry[] = {
  {ROW_NUM,  "Temp alarm", C(tempAlarm), 0, 150, 0, "C", "OFF"},
  {ROW_NUM,  "Final drive", C(gearFdr), 0, 9999, 2, nullptr, "OFF"},
  {ROW_NUM,  "Tyre dia", C(tireDia), 0, 300, 0, "mm", "OFF"},
  {ROW_NUM,  "Motor poles", C(motorPoles), 0, 24, 0, nullptr, "RPM"},
  {ROW_LIVE, "Speed", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveSpeed},
  {ROW_SW,   "Speak sw", C(speakSw)},
  {ROW_BIT,  "Say battery", C(speakWhat), 0, 0, 0, nullptr, nullptr, sayNames},
  {ROW_BIT,  "Say cell", C(speakWhat), 1, 0, 0, nullptr, nullptr, sayNames},
  {ROW_BIT,  "Say temp", C(speakWhat), 2, 0, 0, nullptr, nullptr, sayNames},
  {ROW_BIT,  "Say speed", C(speakWhat), 3, 0, 0, nullptr, nullptr, sayNames},
  {ROW_BIT,  "Say lap", C(speakWhat), 4, 0, 0, nullptr, nullptr, sayNames},
  {ROW_ONOFF, "Voice msgs", C(sayOn), 0, 1},
  {ROW_LIVE, " On SD card", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, livePrompts},
};

// ---- tank / skid steer

static const CarRow rowsTank[] = {
  {ROW_CH,  "Right track", C(tankCh), 0, 16},
  {ROW_NUM, "Steer mix", C(tankMix), 0, 100, 0, "%"},
};

// ---- aux channels A1..A4: one screen each, the same rows

static const char * const auxModeNames[] = {"Position", "Toggle", "Momentary"};

#define AUX_ROWS(n)                                                              \
  static const CarRow rowsAux##n[] = {                                           \
    {ROW_CH,     "Channel", C(a##n##Ch), 0, 16},                                \
    {ROW_AUXSRC, "Source", C(a##n##Src), 0, CAR_AUX_SRC_MAX},                   \
    {ROW_CHOICE, "Mode", C(a##n##Mode), 0, 2, 0, nullptr, nullptr, auxModeNames}, \
    {ROW_NUM,    "Pos 1", C(a##n##P1), -100, 100, 0, "%"},                     \
    {ROW_NUM,    "Pos 2", C(a##n##P2), -100, 100, 0, "%"},                     \
    {ROW_NUM,    "Pos 3", C(a##n##P3), -100, 100, 0, "%"},                     \
    {ROW_NUM,    "Speed", C(a##n##Spd), 0, 100, 1, "s", "OFF"},               \
  };
AUX_ROWS(1)
AUX_ROWS(2)
AUX_ROWS(3)
AUX_ROWS(4)

static uint8_t auxScreen = 0;   // aux channel of the screen open now, 0..3

static bool isTwoPosSwitch(int16_t src)
{
  if (src < CAR_AUX_SRC_SW || src >= CAR_AUX_SRC_POT) return false;
  return g_model.getSwitchType(src - CAR_AUX_SRC_SW) != SWITCH_3POS;
}

static bool auxFilter(const CarRow & r)
{
  CarAuxRef a = carAux(auxScreen);
  if (r.field == a.ch) return true;
  if (*a.ch == 0) return false;                      // no channel: nothing else
  const int16_t src = *a.src;
  const bool knob = src >= CAR_AUX_SRC_POT && src < CAR_AUX_SRC_KEY;
  if (r.field == a.mode) return src != CAR_AUX_SRC_NONE && !knob;
  if (r.field == a.p2)
    return knob || (*a.mode == CAR_AUX_POSITION && !isTwoPosSwitch(src));
  return true;
}

static void previewAux()
{
  previewFrame();
  CarAuxRef a = carAux(auxScreen);
  drawVBar(PV_X + 4, "OUT", carAuxOutput(auxScreen));
  lcdDrawText(PV_X + 18, PV_Y + 2, carAuxSourceName(*a.src), SMLSIZE);
}

// ---- lights

static const char * const blinkNames[] = {"No", "Yes", "Switch"};
static const char * const reverseNames[] = {"Brake x2", "Direct"};

static const CarRow rowsLights[] = {
  {ROW_CH,     "Front", C(lFrCh), 0, 16},
  {ROW_SW,     " Switch", C(lFrSw)},
  {ROW_CHOICE, " Blink", C(lFrBlink), 0, 2, 0, nullptr, nullptr, blinkNames},
  {ROW_SW,     " Blink sw", C(lFrBlSw)},
  {ROW_CH,     "Rear", C(lRrCh), 0, 16},
  {ROW_SW,     " Switch", C(lRrSw)},
  {ROW_CHOICE, " Blink", C(lRrBlink), 0, 2, 0, nullptr, nullptr, blinkNames},
  {ROW_SW,     " Blink sw", C(lRrBlSw)},
  {ROW_NUM,    " Level", C(lRrLvl), 0, 100, 0, "%"},
  {ROW_CH,     "Brake", C(lBrCh), 0, 16},
  {ROW_CH,     "Reverse", C(lRvCh), 0, 16},
  {ROW_CHOICE, " Reverse", C(lRvMode), 0, 1, 0, nullptr, nullptr, reverseNames},
  {ROW_CH,     "Turn left", C(lTlCh), 0, 16},
  {ROW_CH,     "Turn right", C(lTrCh), 0, 16},
  {ROW_NUM,    " Turn at", C(lTurnPt), 5, 100, 0, "%"},
  {ROW_SW,     " Turn sw", C(lTurnSw)},
  {ROW_SW,     "Hazard sw", C(lHzSw)},
  {ROW_NUM,    "Blink time", C(lBlink), 1, 20, 1, "s"},
  {ROW_NUM,    "Output on", C(lOn), -100, 100, 0, "%"},
  {ROW_NUM,    "Output off", C(lOff), -100, 100, 0, "%"},
};

static bool lightsFilter(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == C(lFrSw) || r.field == C(lFrBlink)) return c.lFrCh != 0;
  if (r.field == C(lFrBlSw)) return c.lFrCh != 0 && c.lFrBlink == 2;
  if (r.field == C(lRrSw) || r.field == C(lRrBlink) || r.field == C(lRrLvl)) return c.lRrCh != 0;
  if (r.field == C(lRrBlSw)) return c.lRrCh != 0 && c.lRrBlink == 2;
  if (r.field == C(lRvMode)) return c.lRvCh != 0;
  const bool turn = c.lTlCh != 0 || c.lTrCh != 0;
  if (r.field == C(lTurnPt) || r.field == C(lTurnSw) || r.field == C(lHzSw)) return turn;
  const bool any = c.lFrCh || c.lRrCh || c.lBrCh || c.lRvCh || turn;
  if (r.field == C(lBlink) || r.field == C(lOn) || r.field == C(lOff)) return any;
  return true;
}

// top view of the car, front up: the lights that are on are filled
static void previewLights()
{
  previewFrame();
  const uint8_t on = carLightsOn();
  const coord_t x = PV_X + 12, y = PV_Y + 2, w = 23, h = 38;
  lcdDrawRect(x, y, w, h);                                   // body
  lcdDrawRect(x + 4, y + 9, w - 8, 9, DOTTED);               // cabin
  auto lamp = [](coord_t lx, coord_t ly, coord_t lw, coord_t lh, bool lit) {
    if (lit) lcdDrawSolidFilledRect(lx, ly, lw, lh);
    else lcdDrawRect(lx, ly, lw, lh);
  };
  lamp(x + 2, y + 1, 5, 3, on & CAR_LIGHT_FRONT);            // headlights
  lamp(x + w - 7, y + 1, 5, 3, on & CAR_LIGHT_FRONT);
  lamp(x + 2, y + h - 4, 5, 3, on & (CAR_LIGHT_REAR | CAR_LIGHT_BRAKE));
  lamp(x + w - 7, y + h - 4, 5, 3, on & (CAR_LIGHT_REAR | CAR_LIGHT_BRAKE));
  lamp(x + w / 2 - 2, y + h - 4, 4, 3, on & CAR_LIGHT_REVERSE);
  lamp(x - 5, y + 3, 4, 3, on & CAR_LIGHT_LEFT);             // indicators
  lamp(x - 5, y + h - 6, 4, 3, on & CAR_LIGHT_LEFT);
  lamp(x + w + 1, y + 3, 4, 3, on & CAR_LIGHT_RIGHT);
  lamp(x + w + 1, y + h - 6, 4, 3, on & CAR_LIGHT_RIGHT);
  if (on & CAR_LIGHT_BRAKE) lcdDrawText(PV_X + PV_W / 2, PV_Y + PV_H + 1, "BRAKE", SMLSIZE | CENTERED);
  else if (on & CAR_LIGHT_REVERSE) lcdDrawText(PV_X + PV_W / 2, PV_Y + PV_H + 1, "REV", SMLSIZE | CENTERED);
}

static const char * const feedbackNames[] = {"Off", "Beeps", "Voice"};

static const CarRow rowsKeys[] = {
  {ROW_CHOICE, "Feedback", C(keyVoice), 0, 2, 0, nullptr, nullptr, feedbackNames},
  {ROW_CHOICE, "T1", C(key1), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T2", C(key2), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T3", C(key3), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T4", C(key4), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T5", C(key5), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
};

static const CarRow rowsKnobs[] = {
  {ROW_KNOBJOB, "S1", nullptr, 0, CAR_KNOB_COUNT - 1},
  {ROW_NUM,     " Min", C(kn1Min), -100, 100, 0, "%"},
  {ROW_NUM,     " Max", C(kn1Max), -100, 100, 0, "%"},
  {ROW_KNOBJOB, "S2", nullptr, 1, CAR_KNOB_COUNT - 1},
  {ROW_NUM,     " Min", C(kn2Min), -100, 100, 0, "%"},
  {ROW_NUM,     " Max", C(kn2Max), -100, 100, 0, "%"},
  {ROW_KNOBJOB, "S3", nullptr, 2, CAR_KNOB_COUNT - 1},
  {ROW_NUM,     " Min", C(kn3Min), -100, 100, 0, "%"},
  {ROW_NUM,     " Max", C(kn3Max), -100, 100, 0, "%"},
  {ROW_KNOBJOB, "S4", nullptr, 3, CAR_KNOB_COUNT - 1},
  {ROW_NUM,     " Min", C(kn4Min), -100, 100, 0, "%"},
  {ROW_NUM,     " Max", C(kn4Max), -100, 100, 0, "%"},
  {ROW_ONOFF,   "Pickup", C(knobPick), 0, 1},
};

// the knob a Knobs screen row belongs to (its job, Min or Max), -1: Pickup
static int8_t knobOfRow(const CarRow & r)
{
  if (r.type == ROW_KNOBJOB) return r.min;
  const int16_t * mins[4] = {C(kn1Min), C(kn2Min), C(kn3Min), C(kn4Min)};
  for (int8_t k = 0; k < 4; k++)
    if (r.field == mins[k] || r.field == mins[k] + 1) return k;   // Min, then Max
  return -1;
}

// a knob that is no pot on this radio (MT12: S3, S4) is not listed; Min /
// Max only for a car job (a job on the inputs takes the whole knob)
static bool knobsFilter(const CarRow & r)
{
  const int8_t k = knobOfRow(r);
  if (k >= 0 && !carKnobUsable(k)) return false;
  if (r.type != ROW_NUM) return true;
  const int16_t job = carKnobJob(k);
  return job != CAR_KNOB_NONE && !carKnobIsInputJob(job);
}

static const char * const lapSourceNames[] = {"Auto", "AUX port", "Telemetry", "Lap button"};
static const char * liveLapInput() { return carLapInputText(); }
#if defined(RADIO_MT12) && !defined(SIMU)   // TEST build: the side AUX socket
static const char * liveSidePin() { return carSidePinText(); }
#endif

static const CarRow rowsLaps[] = {
  {ROW_CHOICE, "Lap source", C(lapSrc), 0, 3, 0, nullptr, nullptr, lapSourceNames},
  {ROW_LIVE,   "Input", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveLapInput},
#if defined(RADIO_MT12) && !defined(SIMU)
  {ROW_LIVE,   "S pin", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveSidePin},
#endif
  {ROW_NUM,    "Lap target", C(lapTarget), 0, 9999, 2, "s", "OFF"},
  {ROW_CHOICE, "Big timer", C(bigTimer), 0, 3, 0, nullptr, nullptr, carBigTimerNames},
  {ROW_ONOFF,  "Lap voice", C(lapVoice), 0, 1},
  {ROW_ONOFF,  "Lap beeps", C(lapBeep), 0, 1},
  {ROW_SW,     "Lap switch", C(lapSw), 0, 0},
  {ROW_NUM,    "Shortest lap", C(lapMin), 10, 600, 1, "s"},
};

// the lap switch and its shortest lap only where the button makes laps; what
// comes in only where EasyLap does
static bool lapsFilter(const CarRow & r)
{
  const uint8_t src = carSettings.lapSrc;
  if (r.field == C(lapSw) || r.field == C(lapMin))
    return src == CAR_LAPS_AUTO || src == CAR_LAPS_BUTTON;
  if (r.live == liveLapInput) return src != CAR_LAPS_BUTTON;
#if defined(RADIO_MT12) && !defined(SIMU)
  if (r.live == liveSidePin) return src == CAR_LAPS_AUX || src == CAR_LAPS_AUTO;
#endif
  return true;
}

static const char * const raceStartNames[] = {"Throttle", "Start line", "Switch"};

static bool raceFilter(const CarRow & r)
{
  if (r.field == C(raceLen)) return true;
  if (!carSettings.raceLen) return false;   // timer off: only its length
  if (r.field == C(raceStartSw)) return carSettings.raceStart == 2;
  return true;
}

static const char * liveRace()
{
  static char buf[20];
  if (!carSettings.raceLen) return "off";
  if (carRace.finished) return "finished";
  if (carRace.timeUp) return "time up";
  if (!carRace.running) return "ready";
  int32_t left = carRaceRemainingMs();
  if (left < 0) left = 0;
  snprintf(buf, sizeof(buf), "%d:%02d left", (int)(left / 60000), (int)(left / 1000 % 60));
  return buf;
}

static const CarRow rowsRace[] = {
  {ROW_TIME,   "Length", C(raceLen), 0, 240, 0, nullptr, "OFF"},
  {ROW_CHOICE, "Starts on", C(raceStart), 0, 2, 0, nullptr, nullptr, raceStartNames},
  {ROW_SW,     "Start switch", C(raceStartSw), 0, 0},
  {ROW_ONOFF,  "Racing mode", C(raceAuto), 0, 1},
  {ROW_LIVE,   "Race", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveRace},
};

static const char * const cellNames[] = {"Auto", "1S", "2S", "3S", "4S", "5S", "6S", "7S", "8S"};

static const char * liveThrWarn() { return "Always"; }
static const char * liveFailsafe() { return "On the RX"; }
static const char * liveBattery()
{
  static char buf[20];
  int32_t cv = carBatteryCentivolts();
  int32_t cell = carCellCentivolts();
  if (carBatterySensor() < 0) return "no sensor";
  if (cv < 0) return "no telemetry";
  if (cell < 0)   // no cell count fits: not a pack reading (receiver supply?)
    snprintf(buf, sizeof(buf), "%d.%02dV cells?", (int)(cv / 100), (int)(cv % 100));
  else
    snprintf(buf, sizeof(buf), "%dS %d.%02dV/c", carCellCount(), (int)(cell / 100), (int)(cell % 100));
  return buf;
}

static const char * liveReceiver()
{
  static char buf[16];
  int32_t cv = carReceiverCentivolts();
  if (carSettings.rxSensor <= 0) return "---";
  if (cv < 0) return "no telemetry";
  snprintf(buf, sizeof(buf), "%d.%02dV", (int)(cv / 100), (int)(cv % 100));
  return buf;
}

static const CarRow rowsSafety[] = {
  {ROW_LIVE,   "Throttle warn", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveThrWarn},
  {ROW_SENSOR, "Batt sensor", C(battSensor), 0, MAX_TELEMETRY_SENSORS, 0, nullptr, "RxBt"},
  {ROW_LIVE,   "Battery", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveBattery},
  {ROW_CHOICE, "Cells", C(cells), 0, 8, 0, nullptr, nullptr, cellNames},
  {ROW_NUM,    "Cell alarm", C(cellAlarm), 0, 420, 2, "V", "OFF"},
  {ROW_SENSOR, "RX sensor", C(rxSensor), 0, MAX_TELEMETRY_SENSORS, 0, nullptr, "---"},
  {ROW_LIVE,   "Receiver", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveReceiver},
  {ROW_NUM,    "RX alarm", C(rxAlarm), 0, 120, 1, "V", "OFF"},
  {ROW_LIVE,   "Failsafe", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveFailsafe},
};

static const CarRow rowsChannels[] = {
  {ROW_CH, "Steering ch", C(stCh), 1, 16},
  {ROW_CH, "Throttle ch", C(thCh), 1, 16},
};

void carApplyTemplate();

static const char * liveTemplateType() { return carTypeNames[g_model.carType]; }

static const CarRow rowsTemplate[] = {
  {ROW_LIVE,   "For car type", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, liveTemplateType},
  {ROW_INFO,   "Replaces 4WS, ESC,"},
  {ROW_INFO,   "gyro, brake mix."},
  {ROW_ACTION, "Apply"},
};

// ---- Servos: one channel's reverse, sub-trim and end points (the EdgeTX
// output limits) with a live output bar and a slow test sweep
static const CarRow rowsServo[] = {
  {ROW_LIM_REV, "Reverse", nullptr, 0},
  {ROW_LIM_SUB, "Sub-trim", nullptr, 0},
  {ROW_LIM_END, "End left", nullptr, 0, -1},
  {ROW_LIM_END, "End right", nullptr, 0, +1},
  {ROW_TEST,    "Sweep", nullptr, 0},
};

static void channelName(char * buf, size_t len, int16_t ch)
{
  // "CH2 TH": number and the channel's name, if it has one
  char name[LEN_CHANNEL_NAME + 1];
  memset(name, 0, sizeof(name));
  if (carChannelValid(ch)) memcpy(name, g_model.limitData[ch - 1].name, LEN_CHANNEL_NAME);
  for (int i = LEN_CHANNEL_NAME - 1; i >= 0 && (name[i] == ' ' || name[i] == '\0'); i--) name[i] = '\0';
  if (name[0]) snprintf(buf, len, "CH%d %s", ch, name);
  else snprintf(buf, len, "CH%d", ch);
}

static const char * servoStatus()
{
  static char buf[16];
  channelName(buf, sizeof(buf), servoCh);
  return buf;
}

static void previewServo()
{
  previewFrame();
  // output after limits, sub-trim and reverse: -100..100 % (150 % extended)
  int32_t out = carChannelValid(servoCh) ? channelOutputs[servoCh - 1] : 0;
  int pctOut = (int)(out * 100 / RESX);
  const coord_t top = PV_Y + 2, h = 30, x = PV_X + PV_W / 2 - 4, mid = top + h / 2;
  lcdDrawRect(x, top, 9, h);
  coord_t n = limit<int>(-(h / 2 - 1), pctOut * (h / 2 - 1) / 100, h / 2 - 1);
  if (n > 0) lcdDrawSolidFilledRect(x + 1, mid - n, 7, n);
  else if (n < 0) lcdDrawSolidFilledRect(x + 1, mid, 7, -n);
  lcdDrawSolidHorizontalLine(x - 2, mid, 13);
  char buf[12];
  snprintf(buf, sizeof(buf), "%d%%", pctOut);
  lcdDrawText(PV_X + PV_W / 2, top + h + 2, buf, SMLSIZE | CENTERED);
  if (carChannelValid(servoCh)) {
    snprintf(buf, sizeof(buf), "%dus", (int)(PPM_CH_CENTER(servoCh - 1) + out / 2));
    lcdDrawText(PV_X + PV_W / 2, PV_Y + PV_H + 1, buf, SMLSIZE | CENTERED);
  }
}

// ---- Racing mode: what it locks besides the menus
static const CarRow rowsRacing[] = {
  {ROW_SW,  "Racing sw", C(raceSw)},
  {ROW_BIT, "T1 trim", C(raceLockT), 0},
  {ROW_BIT, "T2 trim", C(raceLockT), 1},
  {ROW_BIT, "T3 trim", C(raceLockT), 2},
  {ROW_BIT, "T4 trim", C(raceLockT), 3},
  {ROW_BIT, "T5 trim", C(raceLockT), 4},
  {ROW_BIT, "S1 knob", C(raceLockS), 0},
  {ROW_BIT, "S2 knob", C(raceLockS), 1},
  {ROW_BIT, "S3 knob", C(raceLockS), 2},
  {ROW_BIT, "S4 knob", C(raceLockS), 3},
};

static bool racingFilter(const CarRow & r)
{
  // knobs that are not pots on this radio are not listed
  if (r.type == ROW_BIT && r.field == C(raceLockS)) return carKnobUsable(r.min);
  return true;
}

static const char * racingStatus() { return carRacingMode() ? "ON" : "OFF"; }

#define SCREEN(var, ttl, rows, compact, pv, st, flt, act, help) \
  static const CarScreen var = {ttl, rows, (uint8_t)DIM(rows), compact, pv, st, flt, act, help, false}

SCREEN(scrSteering, "STEERING", rowsSteering, true, previewSteering, nullptr, steeringFilter, nullptr,
       "Dual rate and the curve shape the steering movement (a knob or trim can adjust them "
       "while driving). Curve: Expo, or 5-pt: the output at 25, 50 and 75 % of the wheel, the "
       "same on both sides. End left and end right are the steering servo's end points, as in "
       "Servos. Turn and return speed slow the servo: the time for a full sweep. 2nd servo: one "
       "servo per front wheel; Ackermann turns the outer wheel less (+ or - picks which side).");
SCREEN(scrServo, "SERVO", rowsServo, true, previewServo, servoStatus, nullptr, nullptr,
       "Reverse, sub-trim (centre) and end points of this output channel. End points stop the "
       "servo before it binds; the bar shows the output now. Test sweep moves the servo slowly "
       "end to end while this screen is open (never on a motor: throttle, front ESC or a "
       "tank's right track): keep the wheels off the ground.");
SCREEN(scrRacing, "RACING MODE", rowsRacing, false, nullptr, racingStatus, racingFilter, nullptr,
       "While the racing switch is on, menus and main-screen pages are locked: a menu that is "
       "open when racing mode comes on closes, back to the Drive page. Choose which trims and "
       "knobs are locked too: a locked knob keeps the value it had when racing mode came on, a "
       "locked trim does nothing. Leave free the ones you adjust while driving. Turn a knob: "
       "its line is selected.");
SCREEN(scrThrottle, "THROTTLE", rowsThrottle, true, previewThrottle, nullptr, throttleFilter, nullptr,
       "Rates scale forward and brake. Full fwd/brk at: the trigger travel where full throttle or "
       "full brake is reached. Curve: Expo softens around neutral; 5-pt sets the output at 25, "
       "50 and 75 % of the trigger. Punch: the throttle jumps to this level as soon as it leaves "
       "neutral. Brake speed: the time the brake takes to go fully on (it comes off at once).");
SCREEN(scrEngine, "NEUTRAL/ENGINE", rowsEngine, true, previewEngine, nullptr, nullptr, nullptr,
       "Neutral brake: drag brake while the trigger is at neutral (optional switch). Idle up "
       "raises the idle of a nitro engine. The cut switch holds the throttle at the cut position.");
SCREEN(scrLaunch, "LAUNCH", rowsLaunch, true, previewLaunch, launchStatus, launchFilter, nullptr,
       "Arm with the switch and hold the trigger at neutral: READY. Pull the trigger: the "
       "throttle holds at the launch value for the hold time, then ramps up to the trigger over "
       "the ramp time. Power 1/3, 2/3, end: a profile during the hold (flat = keep the level). "
       "Trans brake (drag): while its switch is held the throttle stays at the hold position "
       "whatever the trigger does; let go with the trigger pulled and the launch starts.");
SCREEN(scrAbs, "ABS", rowsAbs, true, previewAbs, absStatus, nullptr, nullptr,
       "Brake pulled past the trigger point: after the delay the brake pulses, letting off by the "
       "release amount at the pulse rate. Duty is the part of each pulse at full brake. Steer "
       "over: ABS only while the steering is turned more than this (ANY = always).");
SCREEN(scrTraction, "TRACTION", rowsTraction, true, previewTraction, tcStatus, tcFilter, nullptr,
       "Pulse: above the trigger point the throttle is cut by the cut amount in pulses. Ramp: "
       "the throttle can rise from neutral to full no faster than the rise time.");
SCREEN(scr4ws, "4WS", rows4ws, true, preview4ws, nullptr, nullptr, nullptr,
       "The rear steering channel follows the steering. Front: rear stays straight. Counter: "
       "rear turns the other way (tighter turns). Crab: same way. Rear: rear only. Use a free "
       "channel: its mixer output is replaced.");
SCREEN(scrEsc, "DUAL ESC", rowsEsc, true, previewEsc, nullptr, nullptr, nullptr,
       "Front ESC on its own channel; the rear ESC is the throttle channel. Mode: 4WD, front "
       "only or rear only. Use a free channel: its mixer output is replaced.");
SCREEN(scrGyro, "GYRO", rowsGyro, true, previewGyro, nullptr, nullptr, nullptr,
       "The gain channel sends gain 1, or gain 2 while the switch is on. Only channels no other "
       "car function uses can be picked; CHx busy means another function has it and this one is off.");
SCREEN(scrBrakeMix, "BRAKE MIX", rowsBrakeMix, true, previewBrakeMix, nullptr, brakeMixFilter, nullptr,
       "The brake side of the trigger also goes to other channels, for separate brake servos "
       "(front brakes of a large scale car). A negative rate reverses it. Delay: the brake "
       "servo follows that long after the brake goes on. ABS: the ABS pulses on that channel "
       "too. Use free channels.");
SCREEN(scrProfiles, "PROFILES", rowsProfiles, false, nullptr, nullptr, profilesFilter, profileCopyFromP1,
       "Three track profiles (dry, wet, practice...), each with its own steering, throttle, "
       "brake, ABS, traction, gyro gains and lap target. Switch: its position picks P1, P2, "
       "P3 (--- = pick it here or with a trim set to Profile). Every screen edits the profile "
       "in use; the Drive page shows it. Same as P1 (ENTER twice): this profile back to P1. "
       "Save baseline keeps this profile's tuning as the car uses it (a knob's value where a "
       "knob sets it; not servo reverse, centre or end points) with the time; Restore "
       "baseline (also in quick adjust) brings it back after you experiment, and a value a "
       "knob sets holds until the knob reaches it. The changes count what the car uses now. "
       "Each profile has its own.");
SCREEN(scrTelemetry, "TELEMETRY", rowsTelemetry, false, nullptr, nullptr, nullptr, nullptr,
       "The Telemetry page shows the first two temperatures, motor rpm, speed, current and "
       "capacity. Temp alarm: warns when a temperature passes it. Speed without a speed "
       "sensor: from the motor rpm with the final drive ratio and the tyre diameter (Motor "
       "poles: for a sensor that sends eRPM). Speak: the switch (or a trim set to Speak) says "
       "the items that are ON. Voice msgs: spoken messages (ABS on, race start, last lap, best "
       "lap, profile 2, battery low...) from /SOUNDS/<language>/car/ on the SD card (the "
       "edgetx-car SD card has them in English); without them the radio beeps.");
SCREEN(scrTank, "TANK MIX", rowsTank, true, previewTank, nullptr, nullptr, nullptr,
       "Tracked and skid-steer vehicles: the throttle channel drives the left side and the right "
       "track channel the right side. Turning the wheel slows one side and speeds the other; "
       "with the trigger at neutral the vehicle turns on the spot. Steer mix: how much.");
SCREEN(scrLights, "LIGHTS", rowsLights, true, previewLights, nullptr, lightsFilter, nullptr,
       "Each light has its channel (lights can share one: the brightest wins). Front and rear: "
       "on by their switch (--- = always), steady or blinking (Switch: blinks while the blink "
       "switch is on). Rear level: a dim tail light; brake on the same channel is full. Brake: "
       "on while braking. Reverse: Brake x2 = an ESC that reverses on the second push after "
       "neutral, Direct = the brake side is reverse. Turn signals blink with the wheel past "
       "Turn at (and the turn switch on); the hazard switch blinks both. Output on/off: the "
       "channel values for a light on and off.");
#define AUX_SCREEN(n)                                                                     \
  SCREEN(scrAux##n, "AUX " #n, rowsAux##n, true, previewAux, nullptr, auxFilter, nullptr, \
         "A spare channel for a winch, gearbox, lights, a horn... Source: a switch, a knob or " \
         "the trims set to Aux " #n " in Track keys. Position: switch up / middle / down = "   \
         "pos 1 / 2 / 3, knob min / centre / max = pos 1 / 2 / 3, keys step through them. "   \
         "Toggle: each flip or press swaps pos 1 and 3. Momentary: pos 3 while the switch is " \
         "away from up. Speed: the time to move end to end.");
AUX_SCREEN(1)
AUX_SCREEN(2)
AUX_SCREEN(3)
AUX_SCREEN(4)
SCREEN(scrKeys, "TRACK KEYS", rowsKeys, false, nullptr, nullptr, nullptr, nullptr,
       "Each trim switch can adjust a car setting while driving instead of trimming. The new "
       "value pops up on the screen. Rows set by a trim show T1..T5 on their screen. Feedback: "
       "Beeps gives a beep per step and on/off tones; Voice also speaks the value once the key "
       "is still (and plays /SOUNDS/<lang>/car/abs_on.wav etc. if you add such files).");
SCREEN(scrKnobs, "KNOBS", rowsKnobs, true, previewKnob, nullptr, knobsFilter, nullptr,
       "Turn a knob: its line is selected (not while you edit a value). Only the radio's pots "
       "are listed (MT12: S1, S2). "
       "ST D/R, ST expo, Fwd rate and Brake rate set EdgeTX's own input (MDL > Inputs): the knob "
       "becomes the steering input's weight or expo, or the weight of the throttle input's "
       "forward or brake line (split in two for it), as you would set it there by hand. The "
       "whole knob travel counts, -100 % to +100 %: below the middle a weight is negative and "
       "the steering or throttle REVERSES. A knob set there by hand shows here too. The other "
       "jobs are car functions: the knob sets them between Min and Max, and the setting shows "
       "S1..S4 and the knob's value on its screen. Pickup (car functions): OFF, the knob decides "
       "at once; ON, after a model load, a profile change or racing mode letting the knob go, "
       "the saved value stays until the knob reaches it (an arrow shows which way to turn). "
       "After Restore baseline every car-function knob holds the restored value until it "
       "reaches it.");
SCREEN(scrLaps, "LAPS", rowsLaps, false, nullptr, nullptr, lapsFilter, nullptr,
       "Lap source: where the laps come from. AUX PORT: EasyLap lines from an ESP32 on the "
       "AUX port (SYS > Hardware > Serial port: AUX1 = LUA; the radio reads them itself, so "
       "remove ezlap.lua). TELEMETRY: EasyLap text from a trackside ELRS receiver (the FM "
       "sensor). LAP BUTTON: the lap switch below, or a trim set to Lap in Track keys: the "
       "first press starts the run, presses closer than the shortest lap are ignored. AUTO: "
       "all of them, the AUX port first (FM text only counts after 3 s without AUX laps). "
       "Input: what came in last (AUX: no trackside = the ESP32 hears no trackside). Laps "
       "are spoken; with a lap target, the difference to it. Laps page > ENTER > Set target "
       "sets it from your best lap. Big timer: Timer 1, current lap, whole run or race time "
       "left.");
SCREEN(scrRace, "RACE TIMER", rowsRace, false, nullptr, nullptr, raceFilter, nullptr,
       "A count-down for heats and finals. It starts on the first throttle, the first lap or a "
       "switch, calls each minute, 30 s and the last 10 s. At time up you finish the lap you "
       "are on; then the run summary shows. Racing mode on: menus lock while the race runs. "
       "Laps page > ENTER > Reset race arms it again.");
SCREEN(scrSafety, "SAFETY", rowsSafety, false, nullptr, nullptr, nullptr, nullptr,
       "The throttle warning is always on. Batt sensor: the telemetry sensor that reads the car "
       "battery (RxBt unless you pick another). Some receivers report their own supply on RxBt "
       "instead of the pack: a steady 6 V or 7.4 V is the receiver, not the battery. Pick the "
       "sensor that reads the pack, or wire the receiver's battery input. Cells Auto counts Li "
       "cells when the battery is connected; 'cells?' means the reading fits no pack, so set the "
       "count (and use it for NiMH). Cell alarm: warns under this voltage per cell. RX sensor "
       "and RX alarm: warns when the receiver supply drops (BEC). Failsafe is set on the "
       "receiver (ELRS Lua > Failsafe).");
SCREEN(scrChannels, "CHANNELS", rowsChannels, false, nullptr, nullptr, nullptr, nullptr,
       "Steering and throttle functions work on these output channels.");
SCREEN(scrTemplate, "TEMPLATE", rowsTemplate, false, nullptr, nullptr, nullptr, carApplyTemplate,
       "Names the channels and sets the presets for the car type: crawler gets 4WS on CH3, "
       "drift a gyro on CH3, and so on. 4WS, dual ESC, gyro, brake mix, neutral brake and lap "
       "voice are reset first, so nothing from another template stays on. Other settings and "
       "channel names you typed are kept, and track profiles P2 and P3 keep the values they "
       "have of their own. ENTER twice to apply.");

// ================================================================ template

static void setChannelName(uint8_t ch, const char * name)
{
  if (ch >= MAX_OUTPUT_CHANNELS) return;
  char * dst = g_model.limitData[ch].name;
  memset(dst, 0, sizeof(g_model.limitData[ch].name));
  strncpy(dst, name, sizeof(g_model.limitData[ch].name));
}

// names the channels and sets the presets for the model's car type
// channel names the templates use: cleared when another template is applied
// (names you typed yourself are kept)
static const char * const templateNames[] = {"R.ST", "2SPD", "DIG", "WINCH", "GYRO", "LIGHT", "AUX"};

static void clearTemplateName(uint8_t ch)
{
  if (ch >= MAX_OUTPUT_CHANNELS) return;
  char name[sizeof(g_model.limitData[ch].name) + 1];
  memset(name, 0, sizeof(name));
  memcpy(name, g_model.limitData[ch].name, sizeof(g_model.limitData[ch].name));
  for (const char * t : templateNames)
    if (!strcmp(name, t)) memset(g_model.limitData[ch].name, 0, sizeof(g_model.limitData[ch].name));
}

void carApplyTemplate()
{
  CarSettings & c = carSettings;
  const CarSettings & d = carDefaults();

  // start clean: every function a template can set goes back to its
  // default first, so nothing from an earlier template stays on
  CarSettings t = c;
  t.ws4Ch = d.ws4Ch;   t.ws4Mode = d.ws4Mode;   t.ws4Rate = d.ws4Rate;
  t.escCh = d.escCh;   t.escMode = d.escMode;   t.escRate = d.escRate;
  t.gyroCh = d.gyroCh; t.gyroGain1 = d.gyroGain1; t.gyroGain2 = d.gyroGain2;
  t.gyroSw = d.gyroSw;
  t.bmixCh = d.bmixCh; t.bmixRate = d.bmixRate;
  t.thNeutBrk = d.thNeutBrk;
  t.lapVoice = d.lapVoice;
  t.lapBeep = d.lapBeep;
  for (uint8_t ch = 2; ch < 6; ch++) clearTemplateName(ch);

  t.stCh = 1;
  t.thCh = 2;
  setChannelName(0, "ST");
  setChannelName(1, "TH");
  switch (g_model.carType) {
    case CAR_TYPE_CRAWLER:
      setChannelName(2, "R.ST");
      setChannelName(3, "2SPD");
      setChannelName(4, "DIG");
      setChannelName(5, "WINCH");
      t.ws4Ch = 3;
      t.ws4Mode = 0;
      t.thNeutBrk = 10;
      t.lapVoice = 0;
      t.lapBeep = 0;
      break;
    case CAR_TYPE_DRIFT:
      setChannelName(2, "GYRO");
      t.gyroCh = 3;
      break;
    case CAR_TYPE_BASH:
      setChannelName(2, "LIGHT");
      t.lapVoice = 0;
      break;
    default:  // race
      setChannelName(2, "AUX");
      t.lapVoice = 1;
      t.lapBeep = 1;
      break;
  }

  // only what the template sets changes. Per-profile values (neutral brake,
  // gains, rates) change as an edit in P1 does: P2 / P3 keep the values
  // they have of their own, and every other setting of every profile stays.
  int16_t * const set[] = {&c.stCh, &c.thCh, &c.ws4Ch, &c.ws4Mode, &c.ws4Rate, &c.escCh,
                           &c.escMode, &c.escRate, &c.gyroCh, &c.gyroGain1, &c.gyroGain2,
                           &c.gyroSw, &c.bmixCh, &c.bmixRate, &c.thNeutBrk, &c.lapVoice,
                           &c.lapBeep};
  for (int16_t * f : set) {
    const size_t off = (const char *)f - (const char *)&c;
    carSetForProfiles(f, *(const int16_t *)((const char *)&t + off));
  }
  carSettingsChanged();
  storageDirty(EE_MODEL);
  carShowPopup("TEMPLATE", carTypeNames[g_model.carType]);
}

// ================================================================ help

static const char * helpTitle = "";
static const char * helpBody = "";
static uint8_t helpTop = 0;

// word-wrapped small text; returns the number of lines, draws lines
// first..first+count-1 from y
static uint8_t drawWrapped(const char * text, uint8_t first, uint8_t count, coord_t y)
{
  const coord_t maxW = LCD_W - 3;
  uint8_t line = 0;
  const char * p = text;
  while (*p) {
    while (*p == ' ') p++;
    const char * start = p;
    const char * lastBreak = nullptr;
    const char * q = p;
    while (*q) {
      const char * w = q;
      while (*w && *w != ' ') w++;
      if (getTextWidth(start, w - start, SMLSIZE) > maxW && lastBreak) break;
      lastBreak = w;
      q = w;
      if (!*q) break;
      q++;
    }
    const char * end = lastBreak ? lastBreak : q;
    if (line >= first && line < first + count)
      lcdDrawSizedText(1, y + (line - first) * 7, start, end - start, SMLSIZE);
    line++;
    p = end;
  }
  return line;
}

static void menuCarHelp(event_t event)
{
  const uint8_t visible = 7;
  if (event == EVT_ENTRY) helpTop = 0;
  if (event == EVT_KEY_BREAK(KEY_EXIT) || event == EVT_KEY_BREAK(KEY_ENTER)) {
    popMenu();
    return;
  }
  uint8_t total = drawWrapped(helpBody, 0, 0, 0);
  uint8_t maxTop = total > visible ? total - visible : 0;
  if (IS_NEXT_EVENT(event) && helpTop < maxTop) helpTop++;
  if (IS_PREVIOUS_EVENT(event) && helpTop > 0) helpTop--;

  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, helpTitle, INVERS);
  lcdDrawText(LCD_W - 1, 0, "HELP", INVERS | RIGHT);
  drawWrapped(helpBody, helpTop, visible, 9);
  if (maxTop) {  // scroll bar
    coord_t h = 54 * visible / total;
    coord_t y = 9 + (54 - h) * helpTop / maxTop;
    lcdDrawSolidVerticalLine(LCD_W - 1, y, h);
  }
}

static void openHelp(const char * title, const char * body)
{
  if (!body) return;
  helpTitle = title;
  helpBody = body;
  pushMenu(menuCarHelp);
}

// ================================================================ overrides

// track key function that changes a row's setting, CAR_KEY_TRIM = none
static uint8_t rowKeyFunction(const CarRow & r)
{
  const CarSettings & c = carSettings;
  if (r.field == &c.stDr) return CAR_KEY_ST_DR;
  if (r.field == &c.stExpo) return CAR_KEY_ST_EXPO;
  if (r.field == &c.thFwdRate) return CAR_KEY_TH_FWD;
  if (r.field == &c.thBrkRate) return CAR_KEY_TH_BRAKE;
  if (r.field == &c.thPunch) return CAR_KEY_PUNCH;
  if (r.field == &c.thNeutBrk) return CAR_KEY_NEUT_BRAKE;
  if (r.field == &c.absOn) return CAR_KEY_ABS;
  if (r.field == &c.tcOn) return CAR_KEY_TC;
  if (r.field == &c.gyroGain1 || r.field == &c.gyroGain2) return CAR_KEY_GYRO;
  if (r.field == &c.ws4Mode) return CAR_KEY_4WS_MODE;
  if (r.field == &c.escMode) return CAR_KEY_ESC_MODE;
  if (r.field == &c.lapTarget) return CAR_KEY_LAP_TARGET;
  return CAR_KEY_TRIM;
}

// knob (0..3) that sets this row now, or -1
static int8_t rowKnob(const CarRow & r)
{
  if (r.type != ROW_NUM || !r.field) return -1;
  return carKnobFor(r.field);
}

// value the car uses now for a row's setting (knobs applied)
static int16_t effectiveValue(const CarRow & r)
{
  const char * base = (const char *)&carSettings;
  size_t off = (const char *)r.field - base;
  return *(const int16_t *)((const char *)&carEffectiveSettings() + off);
}

// ================================================================ new model

static void onNewCarType(const char * result)
{
  for (uint8_t t = 0; t < CAR_TYPE_COUNT; t++) {
    if (result == carTypeNames[t]) {
      g_model.carType = t;
      carApplyTemplate();
      storageDirty(EE_MODEL);
      pushMenu(menuCarWizard);   // then steering, throttle, ESC and failsafe, step by step
      return;
    }
  }
}

void carNewModelWizard()
{
  POPUP_MENU_TITLE("New car: type?");
  for (uint8_t t = 0; t < CAR_TYPE_COUNT; t++) POPUP_MENU_ADD_ITEM(carTypeNames[t]);
  POPUP_MENU_START(onNewCarType);
}

// ================================================================ screen runner

static const CarScreen * curScreen = nullptr;
static int8_t armedRow = -1;         // row waiting for the second ENTER
static const CarRow * visibleRows[32];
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
  if (sub >= visibleCount) return 0;
  return knobOfRow(*visibleRows[sub]);   // -1: the Pickup line
}

// ---- what can be picked: a channel no other car function uses, a knob
// function no other knob has
static const int16_t * pickingField = nullptr;

static bool isCarChannelFree(int v)
{
  if (v == 0) return true;
  CarChannelUser u = carChannelUser(carSettings, v, pickingField);
  if (u == CAR_CH_FREE) return true;
  // lights may share a channel with other lights
  return u == CAR_CH_LIGHTS && carIsLightChannel(carSettings, pickingField);
}

static bool isAuxSourceAvailable(int v) { return carAuxSourceAvailable(v); }

static int8_t knobIndexOf(const int16_t * field)
{
  const int16_t * f[4] = {&carSettings.kn1Fn, &carSettings.kn2Fn, &carSettings.kn3Fn, &carSettings.kn4Fn};
  for (int8_t i = 0; i < 4; i++)
    if (f[i] == field) return i;
  return -1;
}

// first knob (other than 'self') set to function fn, or -1
static int8_t knobWithFunction(int fn, int8_t self)
{
  const int16_t k[4] = {carSettings.kn1Fn, carSettings.kn2Fn, carSettings.kn3Fn, carSettings.kn4Fn};
  for (int8_t i = 0; i < 4; i++)
    if (i != self && k[i] == fn && carKnobUsable(i)) return i;
  return -1;
}

static int8_t knobPicking = 0;   // the knob whose job is being picked

// a job no other knob has; a job on the inputs only if the model has that input
static bool isKnobJobFree(int fn)
{
  if (fn == CAR_KNOB_NONE) return true;
  if (!carKnobUsable(knobPicking)) return false;
  if (carKnobIsInputJob(fn) && !carKnobInputJobPossible(fn)) return false;
  for (uint8_t k = 0; k < 4; k++)
    if (k != knobPicking && carKnobUsable(k) && carKnobJob(k) == fn) return false;
  return true;
}

static bool isKnobFunctionFree(int fn)
{
  int8_t self = knobIndexOf(pickingField);
  if (fn == CAR_KNOB_NONE) return true;
  if (self < 0 || !carKnobUsable(self)) return false;   // not a pot on this radio
  return knobWithFunction(fn, self) < 0;
}

// a voltage sensor of this model (index + 1), or 0
static bool isVoltSensorChoice(int v)
{
  if (v == 0) return true;
  if (v < 0 || v > MAX_TELEMETRY_SENSORS) return false;
  const TelemetrySensor & s = g_model.telemetrySensors[v - 1];
  return s.isAvailable() && s.unit == UNIT_VOLTS;
}

// ---- output limits (EdgeTX Outputs) of the steering channel or of the
// channel on the servo screen: end points, sub-trim, reverse

static int16_t limChannel(const CarRow & r)
{
  return r.min < 0 ? carSettings.stCh : servoCh;
}

static LimitData * limOf(int16_t ch)
{
  return carChannelValid(ch) ? limitAddress(ch - 1) : nullptr;
}

static bool limIsSource(uint16_t raw)
{
  LimitNumVal v;
  v.rawValue = raw;
  return v.isSource;
}

// end point in whole percent (left/brake: of min, right/forward: of max)
static int limEndPercent(const LimitData * ld, int side)
{
  return side < 0 ? -LIMIT_MIN(ld) / 10 : LIMIT_MAX(ld) / 10;
}

static void limSetEnd(LimitData * ld, int side, int pct)
{
  if (side < 0) ld->min = makeLimitNumVal(1000 - pct * 10);   // stored: min + 1000
  else ld->max = makeLimitNumVal(pct * 10 - 1000);           // stored: max - 1000
}

// a limit row back to its default: only the part the row shows (Steering
// shows the steering servo's end points, not its reverse or sub-trim)
static void limResetRow(const CarRow & r)
{
  LimitData * ld = limOf(limChannel(r));
  if (!ld) return;
  if (r.type == ROW_LIM_END) {
    if (r.max < 0) ld->min = makeLimitNumVal(0);   // stored: min + 1000
    else ld->max = makeLimitNumVal(0);             // stored: max - 1000
  } else if (r.type == ROW_LIM_SUB) {
    ld->offset = makeLimitNumVal(0);
  } else if (r.type == ROW_LIM_REV) {
    ld->revert = 0;
  }
  storageDirty(EE_MODEL);
}

// ---- defaults: changed-from-default marks and "Reset screen"

static int16_t defaultOf(const int16_t * field)
{
  size_t off = (const char *)field - (const char *)&carSettings;
  return *(const int16_t *)((const char *)&carDefaults() + off);
}

static bool rowHasSetting(const CarRow & r)
{
  switch (r.type) {
    case ROW_NUM: case ROW_CH: case ROW_SW: case ROW_ONOFF: case ROW_CHOICE:
    case ROW_SENSOR: case ROW_BIT: case ROW_TIME: case ROW_AUXSRC:
      return r.field != nullptr;
    case ROW_LIM_END: case ROW_LIM_SUB: case ROW_LIM_REV: case ROW_KNOBJOB:
      return true;
    default:
      return false;
  }
}

static bool rowChanged(const CarRow & r)
{
  switch (r.type) {
    case ROW_KNOBJOB:
      return carKnobJob(r.min) != CAR_KNOB_NONE;
    case ROW_BIT:
      return ((*r.field ^ defaultOf(r.field)) >> r.min) & 1;
    case ROW_LIM_END: {
      const LimitData * ld = limOf(limChannel(r));
      return ld && (limIsSource(r.max < 0 ? ld->min : ld->max) || limEndPercent(ld, r.max) != 100);
    }
    case ROW_LIM_SUB: {
      const LimitData * ld = limOf(limChannel(r));
      return ld && (limIsSource(ld->offset) || LIMIT_OFS(ld) != 0);
    }
    case ROW_LIM_REV: {
      const LimitData * ld = limOf(limChannel(r));
      return ld && ld->revert;
    }
    default:
      return rowHasSetting(r) && *r.field != defaultOf(r.field);
  }
}

// the screen's own settings back to their defaults (rows hidden because
// another mode is chosen included); nothing that only another screen shows
static void resetRows(const CarScreen & s)
{
  for (uint8_t i = 0; i < s.count; i++) {
    const CarRow & r = s.rows[i];
    if (!rowHasSetting(r)) continue;
    if (r.type == ROW_BIT) {
      int16_t d = defaultOf(r.field);
      *r.field = (*r.field & ~(1 << r.min)) | (d & (1 << r.min));
    } else if (r.type == ROW_LIM_END || r.type == ROW_LIM_SUB || r.type == ROW_LIM_REV) {
      limResetRow(r);
    } else if (r.type == ROW_KNOBJOB) {
      carKnobJobSet(r.min, CAR_KNOB_NONE);   // also off EdgeTX's input
    } else {
      *r.field = defaultOf(r.field);
    }
  }
  carSettingsChanged();
  carShowPopup("RESET", s.title);
}

// value text of a row (right aligned at xr), and its editing
static void drawRowValue(const CarRow & r, coord_t xr, coord_t y, LcdFlags font, LcdFlags attr,
                         event_t event, bool armed)
{
  char buf[24];
  int v = r.field ? *r.field : 0;

  switch (r.type) {
    case ROW_NUM: {
      bool knob = rowKnob(r) >= 0;
      int shown = knob ? effectiveValue(r) : v;   // a knob decides: show its value
      if (r.zero && shown == 0) snprintf(buf, sizeof(buf), "%s", r.zero);
      else formatValue(buf, sizeof(buf), shown, r.prec, r.unit);
      if ((attr & INVERS) && !knob) CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      break;
    }

    case ROW_CH: {
      const bool selected = attr & INVERS;
      chText(buf, sizeof(buf), v);
      // set but taken by a function that comes first: this one is off
      if (carChannelValid(v) && !carChannelOwned(carSettings, r.field)) {
        snprintf(buf, sizeof(buf), "CH%d busy", v);
        attr |= INVERS;
      }
      if (selected) {
        pickingField = r.field;
        CHECK_INCDEC_MODELVAR_CHECK(event, v, r.min, min<int>(r.max, MAX_OUTPUT_CHANNELS), isCarChannelFree);
      }
      break;
    }

    case ROW_SW:
      snprintf(buf, sizeof(buf), "%s", swText(v));
      if (attr & INVERS)
        CHECK_INCDEC_MODELSWITCH(event, v, SWSRC_FIRST_IN_MIXES, SWSRC_LAST_IN_MIXES,
                                 isSwitchAvailableInMixes);
      break;

    case ROW_AUXSRC:
      snprintf(buf, sizeof(buf), "%s", carAuxSourceName(v));
      if (attr & INVERS) CHECK_INCDEC_MODELVAR_CHECK(event, v, r.min, r.max, isAuxSourceAvailable);
      break;

    case ROW_TIME:
      if (r.zero && v == 0) snprintf(buf, sizeof(buf), "%s", r.zero);
      else snprintf(buf, sizeof(buf), "%d:%02d", v * 15 / 60, v * 15 % 60);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      break;

    case ROW_ONOFF:
      snprintf(buf, sizeof(buf), "%s", onOffNames[v ? 1 : 0]);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, 0, 1);
      break;

    case ROW_CHOICE:
      snprintf(buf, sizeof(buf), "%s", r.names[limit<int>(r.min, v, r.max)]);
      if (r.names == carKnobNames) {
        // a knob on the same function as an earlier knob is ignored
        int8_t self = knobIndexOf(r.field);
        int8_t first = v ? knobWithFunction(v, self) : -1;
        if (self >= 0 && !carKnobUsable(self)) snprintf(buf, sizeof(buf), v ? "not a pot" : "no pot");
        else if (first >= 0 && first < self) snprintf(buf, sizeof(buf), "same as S%d", first + 1);
        if (attr & INVERS) {
          pickingField = r.field;
          CHECK_INCDEC_MODELVAR_CHECK(event, v, r.min, r.max, isKnobFunctionFree);
        }
      } else if (attr & INVERS) {
        CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      }
      break;

    case ROW_KNOBJOB: {
      const uint8_t knob = r.min;
      int job = carKnobJob(knob);
      if (!carKnobUsable(knob)) {
        snprintf(buf, sizeof(buf), "no pot");
        break;
      }
      if (attr & INVERS) {
        knobPicking = knob;
        const int before = job;
        CHECK_INCDEC_MODELVAR_CHECK(event, job, 0, CAR_KNOB_COUNT - 1, isKnobJobFree);
        if (job != before) carKnobJobSet(knob, job);
      }
      snprintf(buf, sizeof(buf), "%s", carKnobNames[limit<int>(0, job, CAR_KNOB_COUNT - 1)]);
      break;
    }

    case ROW_LIM_END: {
      LimitData * ld = limOf(limChannel(r));
      if (!ld) { snprintf(buf, sizeof(buf), "---"); break; }
      if (limIsSource(r.max < 0 ? ld->min : ld->max)) { snprintf(buf, sizeof(buf), "source"); break; }
      int pv = limEndPercent(ld, r.max);
      if (attr & INVERS) {
        int before = pv;
        CHECK_INCDEC_MODELVAR(event, pv, 0, g_model.extendedLimits ? LIMIT_EXT_PERCENT : LIMIT_STD_PERCENT);
        if (pv != before) limSetEnd(ld, r.max, pv);
      }
      snprintf(buf, sizeof(buf), "%d%%", pv);
      break;
    }

    case ROW_LIM_SUB: {
      LimitData * ld = limOf(limChannel(r));
      if (!ld) { snprintf(buf, sizeof(buf), "---"); break; }
      if (limIsSource(ld->offset)) { snprintf(buf, sizeof(buf), "source"); break; }
      int ofs = LIMIT_OFS(ld);   // 0.1 %
      if (attr & INVERS) {
        int before = ofs;
        CHECK_INCDEC_MODELVAR(event, ofs, -1000, 1000);
        if (ofs != before) ld->offset = makeLimitNumVal(ofs);
      }
      snprintf(buf, sizeof(buf), "%s%d.%d%%", ofs < 0 ? "-" : (ofs > 0 ? "+" : ""), abs(ofs) / 10, abs(ofs) % 10);
      break;
    }

    case ROW_LIM_REV: {
      LimitData * ld = limOf(limChannel(r));
      if (!ld) { snprintf(buf, sizeof(buf), "---"); break; }
      int rv = ld->revert;
      if (attr & INVERS) {
        CHECK_INCDEC_MODELVAR(event, rv, 0, 1);
        ld->revert = rv;
      }
      snprintf(buf, sizeof(buf), "%s", rv ? "Reversed" : "Normal");
      break;
    }

    case ROW_TEST:
      if (!carServoTestAllowed(servoCh)) {
        snprintf(buf, sizeof(buf), "motor");   // never on a motor channel
      } else if (servoTestOn) {
        snprintf(buf, sizeof(buf), "SWEEPING");
        attr |= INVERS | BLINK;
      } else {
        snprintf(buf, sizeof(buf), "ENTER");
      }
      break;

    case ROW_BIT: {
      // live: a reason it can't change now ("in use")
      const char * fixed = r.live ? r.live() : nullptr;
      int bit = (v >> r.min) & 1;
      if ((attr & INVERS) && !fixed) {
        CHECK_INCDEC_MODELVAR(event, bit, 0, 1);
        v = bit ? (v | (1 << r.min)) : (v & ~(1 << r.min));
      }
      snprintf(buf, sizeof(buf), "%s", fixed ? fixed : r.names ? r.names[bit] : (bit ? "locked" : "free"));
      break;
    }

    case ROW_RESET:
      snprintf(buf, sizeof(buf), "%s", armed ? "SURE? ENTER" : "ENTER");
      if (attr && armed) attr |= BLINK;
      break;

    case ROW_LINK:
      snprintf(buf, sizeof(buf), ">");
      break;

    case ROW_LIVE:
      snprintf(buf, sizeof(buf), "%s", r.live ? r.live() : "");
      break;

    case ROW_SENSOR:
      if (v <= 0) {
        snprintf(buf, sizeof(buf), "%s", r.zero ? r.zero : "---");
      } else if (v <= MAX_TELEMETRY_SENSORS && g_model.telemetrySensors[v - 1].isAvailable()) {
        char label[TELEM_LABEL_LEN + 1];
        memcpy(label, g_model.telemetrySensors[v - 1].label, TELEM_LABEL_LEN);
        label[TELEM_LABEL_LEN] = '\0';
        snprintf(buf, sizeof(buf), "%s", label);
      } else {
        snprintf(buf, sizeof(buf), "deleted");
      }
      if (attr & INVERS) CHECK_INCDEC_MODELVAR_CHECK(event, v, r.min, r.max, isVoltSensorChoice);
      break;

    case ROW_ACTION:
      // armed: ENTER again runs it (short when the label is long)
      if (armed) snprintf(buf, sizeof(buf), "%s", strlen(r.label) > 10 ? "SURE?" : "SURE? ENTER");
      else snprintf(buf, sizeof(buf), "%s", r.live ? r.live() : "ENTER");
      if (attr && armed) attr |= BLINK;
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

static const CarRow resetRow = {ROW_RESET, "Reset screen"};

static void runCarScreen(event_t event, const CarScreen & s)
{
  static uint8_t tab[HEADER_LINE + 32];

  if (curScreen != &s || event == EVT_ENTRY) {
    curScreen = &s;
    armedRow = -1;
    servoTestOn = false;
  }
  collectRows(s);
  // every screen with settings ends with "Reset screen"
  bool resettable = false;
  for (uint8_t i = 0; i < s.count; i++) resettable = resettable || rowHasSetting(s.rows[i]);
  if (resettable && !s.noReset && visibleCount < DIM(visibleRows)) visibleRows[visibleCount++] = &resetRow;

  for (uint8_t i = 0; i < DIM(tab); i++) tab[i] = 0;
  for (uint8_t i = 0; i < visibleCount; i++) {
    const CarRow & r = *visibleRows[i];
    bool ro = r.type == ROW_INFO || r.type == ROW_LIVE || rowKnob(r) >= 0 ||
              (r.type == ROW_BIT && r.live && r.live());
    tab[HEADER_LINE + i] = ro ? READONLY_ROW : 0;
  }

  // long ENTER (not while editing): help for this screen
  if (event == EVT_KEY_LONG(KEY_ENTER) && s_editMode <= 0) {
    killEvents(event);
    openHelp(s.title, s.help);
    return;
  }

  check(event, 0, nullptr, 0, tab, HEADER_LINE + visibleCount - 1, HEADER_LINE + visibleCount);

  // title bar: name left, status right (else the profile being edited, on
  // screens with per-profile settings)
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, s.title, INVERS);
  if (s.status) {
    lcdDrawText(LCD_W - 1, 0, s.status(), INVERS | RIGHT);
  } else if (carProfilesUsed()) {
    bool profiled = false;
    for (uint8_t i = 0; i < s.count && !profiled; i++)
      profiled = s.rows[i].field && carProfileField(s.rows[i].field);
    if (profiled) lcdDrawText(LCD_W - 1, 0, liveProfile(), INVERS | RIGHT);
  }

  const int sub = menuVerticalPosition - HEADER_LINE;
  if (armedRow != sub) armedRow = -1;   // moved away: disarm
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

    // label (the end points of the throttle channel are brake / forward)
    const char * label = r.label;
    if (r.type == ROW_LIM_END && limChannel(r) == carSettings.thCh)
      label = r.max < 0 ? "End brake" : "End fwd";
    if (r.type == ROW_RESET && s.compact) label = "Reset";   // room for the preview
    lcdDrawText(3, y, label, font);
    // changed from the default: a mark left of the label
    if (rowHasSetting(r) && rowChanged(r))
      lcdDrawSolidVerticalLine(0, y + 1, s.compact ? 4 : 5);
    if (r.type == ROW_INFO) continue;

    // set by a knob (inverted S1..S4) or a trim switch (T1..T5)
    char tag[8] = "";
    LcdFlags tagAttr = SMLSIZE;
    int8_t knob = rowKnob(r);
    int8_t key = rowKeyFunction(r) != CAR_KEY_TRIM ? carKeyFor(rowKeyFunction(r)) : -1;
    if (knob >= 0) {
      // knob pickup: the way to turn until the knob reaches the saved value
      // (small rows: in turn with the knob's name)
      int8_t dir = carKnobPickupDir(knob);
      // the gyro knob waits on the gain in use only (the other has no arrow)
      if ((r.field == C(gyroGain1) || r.field == C(gyroGain2)) &&
          r.field != (carGyroGain2(carSettings) ? C(gyroGain2) : C(gyroGain1)))
        dir = 0;
      const char * arrow = dir > 0 ? CHAR_RIGHT : dir < 0 ? CHAR_LEFT : "";
      if (dir && s.compact && !BLINK_ON_PHASE) snprintf(tag, sizeof(tag), "%s%d", arrow, knob + 1);
      else if (dir && !s.compact) snprintf(tag, sizeof(tag), "S%d%s", knob + 1, arrow);
      else snprintf(tag, sizeof(tag), "S%d", knob + 1);
      tagAttr |= INVERS;
    } else if (key >= 0) {
      snprintf(tag, sizeof(tag), "T%d", key + 1);
    }
    if (tag[0]) lcdDrawText(s.compact ? 49 : 74, y + (s.compact ? 0 : 1), tag, tagAttr);

    // ENTER twice: Apply / Reset screen; ENTER: servo test on/off
    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      if (r.type == ROW_ACTION || r.type == ROW_RESET) {
        s_editMode = 0;
        if (armedRow == k) {
          if (r.type == ROW_ACTION && r.act) r.act();
          else if (r.type == ROW_ACTION && s.action) s.action();
          if (r.type == ROW_RESET) resetRows(s);
          armedRow = -1;
          AUDIO_KEY_PRESS();
        } else {
          armedRow = k;
        }
      } else if (r.type == ROW_TEST) {
        s_editMode = 0;
        servoTestOn = !servoTestOn && carServoTestAllowed(servoCh);
      } else if (r.type == ROW_LINK) {
        s_editMode = 0;
        if (r.link) pushMenu(r.link);
      }
    }
    drawRowValue(r, valueX, y, font, attr, event, armedRow == k);
  }

  if (servoTestOn) carServoTest(servoCh);
  if (s.preview) s.preview();
}

#define SCREEN_MENU(fn, scr) \
  static void fn(event_t event) { runCarScreen(event, scr); }

SCREEN_MENU(menuCarSteering, scrSteering)
SCREEN_MENU(menuCarThrottle, scrThrottle)
SCREEN_MENU(menuCarEngine, scrEngine)
SCREEN_MENU(menuCarLaunch, scrLaunch)
SCREEN_MENU(menuCarRace, scrRace)
SCREEN_MENU(menuCarTank, scrTank)
SCREEN_MENU(menuCarProfiles, scrProfiles)
SCREEN_MENU(menuCarTelemetry, scrTelemetry)
SCREEN_MENU(menuCarLights, scrLights)
#define AUX_MENU(n)                                \
  static void menuCarAux##n(event_t event)         \
  {                                                \
    auxScreen = n - 1;                             \
    runCarScreen(event, scrAux##n);                \
  }
AUX_MENU(1)
AUX_MENU(2)
AUX_MENU(3)
AUX_MENU(4)
static void (* const auxMenus[4])(event_t) = {menuCarAux1, menuCarAux2, menuCarAux3, menuCarAux4};

// A1..A4: channel, source and output; ENTER opens one
static void menuCarAuxList(event_t event)
{
  static uint8_t tab[HEADER_LINE + 4];
  if (event == EVT_KEY_LONG(KEY_ENTER) && s_editMode <= 0) {
    killEvents(event);
    openHelp("AUX CHANNELS", "Four spare channels driven by a switch, a knob or the trims "
                             "(winch, gearbox, horn, servo-switched lights...). ENTER opens "
                             "one.");
    return;
  }
  check(event, 0, nullptr, 0, tab, HEADER_LINE + 3, HEADER_LINE + 4);

  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, "AUX CHANNELS", INVERS);

  const int sub = menuVerticalPosition - HEADER_LINE;
  for (uint8_t k = 0; k < 4; k++) {
    coord_t y = MENU_HEADER_HEIGHT + 1 + k * FH;
    CarAuxRef a = carAux(k);
    char buf[24];
    snprintf(buf, sizeof(buf), "A%d", k + 1);
    LcdFlags attr = (sub == k) ? INVERS : 0;
    lcdDrawText(0, y, buf, attr);
    if (*a.ch) {
      char ch[12];
      chText(ch, sizeof(ch), *a.ch);
      if (!carChannelOwned(carSettings, a.ch)) snprintf(buf, sizeof(buf), "CH%d busy", *a.ch);
      else snprintf(buf, sizeof(buf), "%s %s %+d%%", ch, carAuxSourceName(*a.src), carAuxOutput(k));
    } else {
      snprintf(buf, sizeof(buf), "OFF");
    }
    lcdDrawText(LCD_W - 1, y, buf, RIGHT);
    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      s_editMode = 0;
      pushMenu(auxMenus[k]);
    }
  }
}
SCREEN_MENU(menuCarAbs, scrAbs)
SCREEN_MENU(menuCarTraction, scrTraction)
SCREEN_MENU(menuCar4ws, scr4ws)
SCREEN_MENU(menuCarEsc, scrEsc)
SCREEN_MENU(menuCarGyro, scrGyro)
SCREEN_MENU(menuCarBrakeMix, scrBrakeMix)
SCREEN_MENU(menuCarKeys, scrKeys)
SCREEN_MENU(menuCarLaps, scrLaps)
SCREEN_MENU(menuCarSafety, scrSafety)
SCREEN_MENU(menuCarChannels, scrChannels)
SCREEN_MENU(menuCarTemplate, scrTemplate)
SCREEN_MENU(menuCarServo, scrServo)

// ---- moving a knob selects its line (Knobs and Racing mode): a turn of more
// than 5 % since the screen opened, or since the knob last moved that far.
// Not while a value is being edited; the knob still does its job meanwhile.
static int8_t knobRef[4];   // where each knob was, %

static void followKnobs(event_t event, const CarScreen & s, int8_t (*knobOf)(const CarRow &))
{
  const bool entry = event == EVT_ENTRY || event == EVT_ENTRY_UP;
  int8_t turned = -1;
  int most = 5;   // a smaller move is jitter
  for (uint8_t k = 0; k < 4; k++) {
    if (!carKnobUsable(k)) continue;
    const int v = carKnobPercent(k);
    const int d = abs(v - knobRef[k]);
    if (!entry && d <= 5) continue;
    knobRef[k] = v;
    if (!entry && d > most) {
      most = d;
      turned = k;
    }
  }
  if (turned < 0 || s_editMode > 0 || popupMenuItemsCount || warningText) return;
  collectRows(s);
  const int sub = menuVerticalPosition - HEADER_LINE;
  if (sub >= 0 && sub < visibleCount && knobOf(*visibleRows[sub]) == turned) return;   // on its lines
  for (uint8_t i = 0; i < visibleCount; i++) {
    if (knobOf(*visibleRows[i]) != turned) continue;
    menuVerticalPosition = HEADER_LINE + i;   // its first line, scrolled into view
    if (i < menuVerticalOffset) menuVerticalOffset = i;
    else if (i >= menuVerticalOffset + NUM_BODY_LINES) menuVerticalOffset = i - NUM_BODY_LINES + 1;
    armedRow = -1;
    return;
  }
}

static void menuCarKnobs(event_t event)
{
  followKnobs(event, scrKnobs, knobOfRow);
  runCarScreen(event, scrKnobs);
}

static int8_t racingKnobOf(const CarRow & r)
{
  return r.type == ROW_BIT && r.field == C(raceLockS) ? r.min : -1;
}

static void menuCarRacing(event_t event)
{
  followKnobs(event, scrRacing, racingKnobOf);
  runCarScreen(event, scrRacing);
}

// ---- Servos: list of output channels; ENTER opens one channel's screen
static constexpr uint8_t SERVO_LIST_CHANNELS = MAX_OUTPUT_CHANNELS;

static void menuCarServos(event_t event)
{
  static uint8_t tab[HEADER_LINE + SERVO_LIST_CHANNELS];
  const uint8_t rows = min<uint8_t>(SERVO_LIST_CHANNELS, MAX_OUTPUT_CHANNELS);
  if (event == EVT_KEY_LONG(KEY_ENTER) && s_editMode <= 0) {
    killEvents(event);
    openHelp("SERVOS", "Each output channel's reverse, sub-trim and end points. ENTER opens "
                       "a channel; there you see its output live and can sweep the servo "
                       "slowly to check its travel.");
    return;
  }
  check(event, 0, nullptr, 0, tab, HEADER_LINE + rows - 1, HEADER_LINE + rows);

  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, "SERVOS", INVERS);
  lcdDrawText(LCD_W - 1, 0, "L/R END", INVERS | RIGHT);

  const int sub = menuVerticalPosition - HEADER_LINE;
  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= rows) break;
    coord_t y = MENU_HEADER_HEIGHT + 1 + i * FH;
    char buf[24];
    channelName(buf, sizeof(buf), k + 1);
    LcdFlags attr = (sub == k) ? INVERS : 0;
    lcdDrawText(0, y, buf, attr);

    // right side: reversed, sub-trim, end points
    const LimitData * ld = limitAddress(k);
    char right[24];
    int ofs = limIsSource(ld->offset) ? 0 : LIMIT_OFS(ld);
    int l = limIsSource(ld->min) ? -1 : limEndPercent(ld, -1);
    int r = limIsSource(ld->max) ? -1 : limEndPercent(ld, +1);
    char ofsText[16] = "";
    if (ofs) snprintf(ofsText, sizeof(ofsText), "%+d.%d ", ofs / 10, abs(ofs) % 10);
    snprintf(right, sizeof(right), "%s%s%d/%d", ld->revert ? "REV " : "", ofsText, l, r);
    lcdDrawText(LCD_W - 1, y + 1, right, SMLSIZE | RIGHT);

    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      s_editMode = 0;
      servoCh = k + 1;
      pushMenu(menuCarServo);
    }
  }
}

// ---- Channels page: which channels the main screen's Channels page shows

static const char * const channelsPageHelp =
  "Which channels the Channels page of the main screen shows (and the crawler's Drive page "
  "under the steering). ENTER shows or hides a channel; move a stick or switch to see which "
  "bar moves. Up to 8 fit on the page; with more, the roller scrolls through them before it "
  "turns the page. ENTER on the page opens this list. The title says which channels the RF "
  "module sends (ExpressLRS: 16). Long ENTER: this help.";

// the channels the RF modules send: "sent 1-16" (all modules together)
static void sentChannelsText(char * buf, size_t len)
{
  int first = 0, last = 0;
  for (uint8_t m = 0; m < NUM_MODULES; m++) {
    if (g_model.moduleData[m].type == MODULE_TYPE_NONE) continue;
    const int a = g_model.moduleData[m].channelsStart + 1;
    const int b = a + sentModuleChannels(m) - 1;
    if (b < a) continue;
    if (!first || a < first) first = a;
    if (b > last) last = b;
  }
  if (first) snprintf(buf, len, "sent %d-%d", first, last);
  else snprintf(buf, len, "no module");
}

void menuCarChannelsPage(event_t event)
{
  static uint8_t tab[HEADER_LINE + MAX_OUTPUT_CHANNELS];
  if (event == EVT_KEY_LONG(KEY_ENTER) && s_editMode <= 0) {
    killEvents(event);
    openHelp("CHANNELS PAGE", channelsPageHelp);
    return;
  }
  check(event, 0, nullptr, 0, tab, HEADER_LINE + MAX_OUTPUT_CHANNELS - 1,
        HEADER_LINE + MAX_OUTPUT_CHANNELS);

  char buf[24];
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, "CHANNELS PAGE", INVERS);
  sentChannelsText(buf, sizeof(buf));
  lcdDrawText(LCD_W - 1, 1, buf, INVERS | SMLSIZE | RIGHT);

  const int sub = menuVerticalPosition - HEADER_LINE;
  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    const int k = i + menuVerticalOffset;
    if (k >= MAX_OUTPUT_CHANNELS) break;
    const int16_t ch = k + 1;
    const coord_t y = MENU_HEADER_HEIGHT + 1 + i * FH;
    channelName(buf, sizeof(buf), ch);
    lcdDrawText(0, y, buf, sub == k ? INVERS : 0);

    // its output now, so a stick or switch shows which channel it is
    const coord_t bx = 68, bw = 38, inner = bw - 2, mid = bx + 1 + inner / 2;
    const coord_t len = channelPct(ch) * (inner / 2) / 100;
    lcdDrawRect(bx, y + 1, bw, 5);
    if (len > 0) lcdDrawSolidFilledRect(mid, y + 2, len, 3);
    else if (len < 0) lcdDrawSolidFilledRect(mid + len, y + 2, -len, 3);
    lcdDrawSolidVerticalLine(mid, y, 7);

    // shown on the page or not
    lcdDrawText(LCD_W - 1, y + 1, carChannelShown(carSettings, ch) ? "ON" : "--",
                SMLSIZE | RIGHT);

    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      s_editMode = 0;
      carChannelSetShown(carSettings, ch, !carChannelShown(carSettings, ch));
      carSettingsChanged();
      storageDirty(EE_MODEL);
    }
  }
}

// ================================================================ quick adjust
//
// ENTER on the Drive page: a short list of settings to change at the track,
// without the menus. CAR SETUP > Quick adjust picks the items; with none
// picked, the list follows the car type.

static const CarRow quickItems[] = {
  {ROW_NUM,    "ST D/R", C(stDr), 0, 100, 0, "%"},
  {ROW_NUM,    "ST expo", C(stExpo), -100, 100, 0, "%"},
  {ROW_NUM,    "Fwd rate", C(thFwdRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Brake rate", C(thBrkRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Fwd expo", C(thFwdExpo), -100, 100, 0, "%"},
  {ROW_NUM,    "Brake expo", C(thBrkExpo), -100, 100, 0, "%"},
  {ROW_NUM,    "Punch", C(thPunch), 0, 30, 0, "%", "OFF"},
  {ROW_NUM,    "Neutral brk", C(thNeutBrk), 0, 50, 0, "%", "OFF"},
  {ROW_ONOFF,  "ABS", C(absOn), 0, 1},
  {ROW_NUM,    "ABS release", C(absRelease), 0, 100, 0, "%"},
  {ROW_ONOFF,  "Traction", C(tcOn), 0, 1},
  {ROW_NUM,    "TC cut", C(tcCut), 0, 100, 0, "%"},
  {ROW_NUM,    "TC rise", C(tcRise), 1, 200, 2, "s"},
  {ROW_NUM,    "Gyro gain 1", C(gyroGain1), 0, 100, 0, "%"},
  {ROW_NUM,    "Gyro gain 2", C(gyroGain2), 0, 100, 0, "%"},
  {ROW_CHOICE, "4WS mode", C(ws4Mode), 0, 3, 0, nullptr, nullptr, car4wsModeNames},
  {ROW_CHOICE, "ESC mode", C(escMode), 0, 2, 0, nullptr, nullptr, carEscModeNames},
  {ROW_NUM,    "Lap target", C(lapTarget), 0, 9999, 2, "s", "OFF"},
  {ROW_NUM,    "Turn speed", C(stTurnSpd), 0, 100, 2, "s", "OFF"},
  {ROW_NUM,    "Launch thr", C(thLaunch), 0, 100, 0, "%", "OFF"},
  // the gyro gain in use: G1, or G2 while the gain switch is on (the row
  // follows the switch while the list is open)
  {ROW_NUM,    "Gyro G1", C(gyroGain1), 0, 100, 0, "%"},
};
static constexpr uint8_t QUICK_ITEMS = DIM(quickItems);
static constexpr uint8_t QUICK_GYRO = 21;   // "Gyro G1/G2" (item numbers are saved: append only)
static_assert(QUICK_GYRO <= QUICK_ITEMS, "quick adjust: gyro gain in use");

// names for the setup screen: "---" then the items
static const char * const quickNames[] = {
  "---", "ST D/R", "ST expo", "Fwd rate", "Brake rate", "Fwd expo", "Brake expo", "Punch",
  "Neutral brk", "ABS", "ABS release", "Traction", "TC cut", "TC rise", "Gyro gain 1",
  "Gyro gain 2", "4WS mode", "ESC mode", "Lap target", "Turn speed", "Launch thr",
  "Gyro G1/G2",
};

// the car type's list when nothing is picked (item numbers, 1-based)
static const uint8_t quickByType[CAR_TYPE_COUNT][6] = {
  {1, 2, 4, 7, 9, 11},      // race: steering, brake, punch, ABS, traction
  {1, 3, 4, 8, 11, 9},      // bash
  {1, 3, 8, 16, 17, 4},     // crawler: 4WS and ESC modes
  {QUICK_GYRO, 1, 2, 3, 11, 4},   // drift: the gyro gain in use first
};

static CarRow quickRows[9];       // six items, the baseline, All settings
static uint8_t quickRowItem[9];   // each row's item number (0 = not an item)

// items that change nothing as things are set now are left out: steering
// expo while the 5-pt curve is on, 4WS mode without a rear channel, ABS
// release with ABS off...
static void baselineRestore();

static bool quickFilter(const CarRow & r)
{
  if (r.type == ROW_ACTION && r.act == baselineRestore) return carBaselineSaved(carProfile());
  return !carSettingUnused(carSettings, r.field);
}

static CarScreen scrQuick = {"QUICK ADJUST", quickRows, 0, false, nullptr, nullptr, quickFilter, nullptr,
                             "The settings you change most at the track. ENTER edits, EXIT goes "
                             "back to driving. Pick the items in CAR SETUP > Quick adjust; with "
                             "none picked the list follows the car type. Gyro G1/G2 is the gain in "
                             "use: G2 while the gain switch is on, G1 otherwise. Items that change "
                             "nothing as things are set now are left out (expo with a 5-pt curve, "
                             "4WS mode without a rear channel, ABS release with ABS off). Save "
                             "baseline before you experiment; Restore baseline (ENTER twice) brings "
                             "the profile's tuning back. Locked in racing mode.",
                             true};

static void buildQuickRows()
{
  const int16_t q[6] = {carSettings.quick1, carSettings.quick2, carSettings.quick3,
                        carSettings.quick4, carSettings.quick5, carSettings.quick6};
  bool any = false;
  for (int16_t v : q) any = any || v;
  uint8_t n = 0;
  for (int i = 0; i < 6; i++) {
    int item = any ? q[i] : quickByType[g_model.carType < CAR_TYPE_COUNT ? g_model.carType : 0][i];
    if (item >= 1 && item <= QUICK_ITEMS) {
      quickRowItem[n] = item;
      quickRows[n++] = quickItems[item - 1];
    }
  }
  // the baseline of the profile in use: back to it in one go, or save it
  quickRowItem[n] = 0;
  quickRows[n++] = {ROW_ACTION, "Restore baseline", nullptr, 0, 0, 0, nullptr, nullptr, nullptr,
                    liveBaseChanges, nullptr, baselineRestore};
  quickRowItem[n] = 0;
  quickRows[n++] = {ROW_ACTION, "Save baseline", nullptr, 0, 0, 0, nullptr, nullptr, nullptr,
                    nullptr, nullptr, baselineSave};
  quickRowItem[n] = 0;
  quickRows[n] = {ROW_LINK, "All settings", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, nullptr,
                  menuModelCarSetup};
  scrQuick.count = n + 1;
}

// Gyro G1/G2 edits the gain in use: it follows the gain switch, also while
// the list is open (flip the switch, the row edits the other gain)
static void followGyroGain()
{
  const bool g2 = carGyroGain2(carSettings);
  for (uint8_t i = 0; i < scrQuick.count; i++) {
    if (quickRowItem[i] != QUICK_GYRO) continue;
    quickRows[i].field = g2 ? &carSettings.gyroGain2 : &carSettings.gyroGain1;
    quickRows[i].label = g2 ? "Gyro G2" : "Gyro G1";
  }
}

void menuCarQuick(event_t event)
{
  if (event == EVT_ENTRY) buildQuickRows();
  followGyroGain();
  runCarScreen(event, scrQuick);
}

static const CarRow rowsQuickSetup[] = {
  {ROW_CHOICE, "Item 1", C(quick1), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
  {ROW_CHOICE, "Item 2", C(quick2), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
  {ROW_CHOICE, "Item 3", C(quick3), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
  {ROW_CHOICE, "Item 4", C(quick4), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
  {ROW_CHOICE, "Item 5", C(quick5), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
  {ROW_CHOICE, "Item 6", C(quick6), 0, QUICK_ITEMS, 0, nullptr, nullptr, quickNames},
};
static_assert(DIM(quickNames) == QUICK_ITEMS + 1, "quick adjust names");
SCREEN(scrQuickSetup, "QUICK ADJUST", rowsQuickSetup, false, nullptr, nullptr, nullptr, nullptr,
       "What ENTER on the Drive page shows: up to 6 settings to change at the track without the "
       "menus. With all six at ---, the list follows the car type. Gyro G1/G2 edits the gain in "
       "use (G2 while the gain switch is on); Gyro gain 1 and 2 always edit that gain. An item "
       "that changes nothing as things are set now is left out of the list until it does (expo "
       "with a 5-pt curve, gyro gain without a gyro channel).");
SCREEN_MENU(menuCarQuickSetup, scrQuickSetup)

// ================================================================ setup wizard
//
// After "Create model" (and from CAR SETUP): the receiver, steering
// direction, centre and end points, throttle direction, ESC calibration and
// the failsafe check. Each step remembers how far it got: pending,
// configured (set here, not checked yet) or verified (the driver saw it
// work; the receiver: the radio gets its telemetry). Left half way, CAR
// SETUP offers "Continue setup". The failsafe check takes the signal off for
// a few seconds (carRfOff) while the driver watches the wheels: the radio
// and this screen stay on.

enum WizardStep {
  WZ_INTRO, WZ_RECEIVER, WZ_ST_DIR, WZ_ST_CENTRE, WZ_ST_LEFT, WZ_ST_RIGHT, WZ_TH_DIR, WZ_ESC,
  WZ_FAILSAFE, WZ_DONE, WZ_COUNT
};
#define WZ_FIRST WZ_RECEIVER
#define WZ_STEPS (WZ_FAILSAFE - WZ_FIRST + 1)   // the steps that keep a state
static_assert(WZ_STEPS == CAR_WIZ_STEPS && WZ_FAILSAFE - WZ_ST_DIR == CAR_WIZ_FAILSAFE_CHECK,
              "the wizard's steps are the car layer's");

// the car layer's number for a step (the receiver, added later, comes last there)
static uint8_t carStepOf(uint8_t step)
{
  return step == WZ_RECEIVER ? CAR_WIZ_RECEIVER : step - WZ_ST_DIR;
}

// how far each step got (the car layer keeps it, with what was checked)
enum WizardState { WS_PENDING = CAR_WIZ_PENDING, WS_CONFIGURED = CAR_WIZ_CONFIGURED,
                   WS_VERIFIED = CAR_WIZ_VERIFIED };
#define WZF_RUNNING    CAR_WIZ_RUNNING      // left before the end: CAR SETUP offers Continue setup
#define WZF_RX_BY_HAND CAR_WIZ_RX_BY_HAND   // the receiver works, the radio gets no telemetry

static const char * const wizStepNames[WZ_STEPS] = {
  "Receiver", "ST direction", "ST centre", "ST end left", "ST end right", "TH direction",
  "ESC calibrate", "Failsafe"};
static const char * const wizStateNames[] = {"pending", "configured", "verified"};

static const char * const wizardHelp =
  "Step by step: receiver, steering direction, centre and end points, throttle direction, "
  "ESC calibration and failsafe. It starts after Create model. Each step shows pending, "
  "configured (set, not checked yet) or verified (you saw it work). EXIT keeps what is done: "
  "Continue setup in CAR SETUP comes back to it, ENTER on a step does it and then the ones "
  "still to do. RECEIVER: verified by itself once the radio gets its telemetry. Not bound: "
  "power the receiver on and off 3 times (its LED blinks twice), then Bind (ExpressLRS 3.4 "
  "or later; else Bind in Model setup or the ExpressLRS Lua), or give both the same binding "
  "phrase. Telemetry off (ExpressLRS Telem Ratio Off): the radio can't see the receiver, so "
  "pick Wheels move once they respond to the wheel. NO RECEIVER on a step: the wheels can't "
  "move yet. "
  "FAILSAFE: Check now, then pull a little throttle: the signal goes off for 5 s (the RF "
  "module powers down, as with RF OFF) and the wheels must stop. The signal comes back once "
  "the trigger is at neutral. A verified step is configured again when what it checked "
  "changes later (the channel, its reverse, sub-trim, end points or PPM centre, in Servos, "
  "Outputs or Companion; the RF module or receiver number in Model setup). Start over: every "
  "step pending again (settings stay).";

static uint8_t wizStep = WZ_INTRO;
static uint8_t wizChoice = 0;        // the answer picked (0 = the first)
static bool wizOverview = false;     // the list of steps (coming back to the wizard)
static bool wizArmed = false;        // Start over: ENTER again
static bool wizRecheck = false;      // reversed: check the direction again
static bool wizLinkShown = false;    // receiver: connected shown since wizLinkAt
static uint32_t wizLinkAt = 0;
static bool wizBindSent = false;     // receiver: Bind sent

// the failsafe check
enum FailsafePhase : uint8_t {
  FS_ASK,          // Check now / Later
  FS_ARM,          // pull a little throttle: the signal goes off in 3 s
  FS_OFF,          // no signal for 5 s: the wheels must stop
  FS_RETURN,       // the signal waits for the trigger at neutral
  FS_RECONNECT,    // the signal on: the receiver connects again
  FS_QUESTION,     // did the wheels stop?
  FS_NO_THROTTLE,  // no throttle when the signal went off: the check showed nothing
  FS_NO_DROP,      // the receiver kept its link: the check did not work
  FS_FIX,          // the wheels did not stop: set the receiver's failsafe
};
static uint8_t fsPhase = FS_ASK;
static uint32_t fsAt = 0;            // when the phase began
static bool fsLink = false;          // the radio saw the receiver when the signal went off
static bool fsDropped = false;       // ...and lost it meanwhile
static uint8_t fsThrottle = 0;       // the trigger when the signal went off, %
static constexpr uint32_t FS_ARM_MS = 3000;
static constexpr uint32_t FS_OFF_MS = 5000;
static constexpr uint32_t FS_SETTLE_MS = 2000;      // no telemetry: the receiver's time back
static constexpr uint32_t FS_RECONNECT_MS = 8000;   // the longest wait for the receiver
static constexpr uint8_t FS_MIN_THROTTLE = 10;      // %: the wheels spin

static bool fsChecking() { return fsPhase >= FS_ARM && fsPhase <= FS_RECONNECT; }

static uint8_t wizStateOf(uint8_t step) { return carWizardState(carStepOf(step)); }

// verified: the car layer also remembers what was checked; a later change
// (Servos, Outputs, Companion...) makes the step configured again
static void wizSetState(uint8_t step, uint8_t state) { carWizardSetState(carStepOf(step), state); }

static void wizSetFlags(uint8_t flags)
{
  if (carSettings.wizFlags == flags) return;
  carSettings.wizFlags = flags;
  carSettingsChanged();
}

// the receiver works: the radio gets its telemetry, or the driver saw the
// wheels respond (telemetry off)
static bool wizRxOk() { return TELEMETRY_STREAMING() || (carSettings.wizFlags & WZF_RX_BY_HAND); }

static uint8_t wizVerified()
{
  uint8_t n = 0;
  for (uint8_t s = WZ_FIRST; s <= WZ_FAILSAFE; s++) n += wizStateOf(s) == WS_VERIFIED;
  return n;
}

// the first step from `from` on that is not verified yet (WZ_DONE: none)
static uint8_t wizNextFrom(uint8_t from)
{
  for (uint8_t s = from; s <= WZ_FAILSAFE; s++)
    if (wizStateOf(s) != WS_VERIFIED) return s;
  return WZ_DONE;
}

// a step's page, from its start
static void wizGo(uint8_t step)
{
  wizChoice = 0;
  wizRecheck = false;
  wizLinkShown = false;
  wizBindSent = false;
  fsPhase = FS_ASK;
  wizStep = step;
  if (wizStep == WZ_DONE) wizSetFlags(carSettings.wizFlags & ~WZF_RUNNING);
}

// a step done: on to the next one still to do
static void wizAdvance() { wizGo(wizNextFrom(wizStep + 1)); }

static uint8_t wizText(coord_t y, const char * text)
{
  return drawWrapped(text, 0, 5, y);
}

static void wizBar(coord_t y, int16_t ch)
{
  // the channel's output (after limits), -100..100 %
  int32_t out = carChannelValid(ch) ? channelOutputs[ch - 1] : 0;
  const coord_t x0 = 14, w = 100, mid = x0 + w / 2;
  lcdDrawRect(x0, y, w, 6);
  coord_t n = limit<int>(-(w / 2 - 1), (int)(out * (w / 2 - 1) / RESX), w / 2 - 1);
  if (n > 0) lcdDrawSolidFilledRect(mid, y + 1, n, 4);
  else if (n < 0) lcdDrawSolidFilledRect(mid + n, y + 1, -n, 4);
  lcdDrawSolidVerticalLine(mid, y - 1, 8);
}

// the answers side by side, the roller picks one (inverted); closer
// together when long
static void wizAnswers(coord_t y, const char * const * names, uint8_t count, int dir)
{
  if (dir) wizChoice = limit<int>(0, wizChoice + dir, count - 1);
  coord_t width = 0;
  for (uint8_t i = 0; i < count; i++) width += getTextWidth(names[i], 0, 0);
  const coord_t gap = count > 1 ? limit<coord_t>(4, (LCD_W - 6 - width) / (count - 1), 10) : 0;
  coord_t x = 4;
  for (uint8_t i = 0; i < count; i++) {
    lcdDrawText(x, y, names[i], wizChoice == i ? INVERS : 0);
    x = lcdNextPos + gap;
  }
}

static int wizTrigger() { return getValue(MIXSRC_FIRST_STICK + ADC_MAIN_TH) * 100 / RESX; }

static void wizTriggerLine(coord_t y)
{
  char buf[20];
  snprintf(buf, sizeof(buf), "Trigger %d%%", wizTrigger());
  lcdDrawText(LCD_W / 2, y, buf, CENTERED);
}

// the RF module the wizard can bind from here (ExpressLRS 3.4 or later), -1: none
static int8_t wizBindModule()
{
#if defined(CROSSFIRE)
  for (uint8_t m = 0; m < NUM_MODULES; m++)
    if (isModuleCrossfire(m) && isModuleBindRangeAvailable(m)) return m;
#endif
  return -1;
}

// the link as the radio sees it: link quality (ExpressLRS, Crossfire) or RSSI
static void wizDrawLink(coord_t y)
{
  bool crsf = false;
#if defined(CROSSFIRE)
  for (uint8_t m = 0; m < NUM_MODULES; m++) crsf = crsf || isModuleCrossfire(m);
#endif
  char buf[16];
  snprintf(buf, sizeof(buf), crsf ? "LQ %d%%" : "RSSI %d", TELEMETRY_RSSI());
  lcdDrawText(LCD_W / 2, y, buf, MIDSIZE | CENTERED);
}

// coming back: every step with its state, the cursor on the first one to do
static void wizardOverview(event_t event)
{
  static uint8_t tab[HEADER_LINE + WZ_STEPS + 1];   // all zero: one column each
  const bool entry = event == EVT_ENTRY;
  check(event, 0, nullptr, 0, tab, DIM(tab) - 1, HEADER_LINE + WZ_STEPS + 1);
  if (entry) {
    const uint8_t s = wizNextFrom(WZ_FIRST);
    menuVerticalPosition = HEADER_LINE + (s == WZ_DONE ? 0 : s - WZ_FIRST);
    menuVerticalOffset = 0;
    if (menuVerticalPosition - HEADER_LINE >= NUM_BODY_LINES)
      menuVerticalOffset = menuVerticalPosition - HEADER_LINE - NUM_BODY_LINES + 1;
  }

  char t[8];
  snprintf(t, sizeof(t), "%d/%d", wizVerified(), (int)WZ_STEPS);
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, "SETUP WIZARD", INVERS);
  lcdDrawText(LCD_W - 1, 0, t, INVERS | RIGHT);

  const int sub = menuVerticalPosition - HEADER_LINE;
  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    const int k = i + menuVerticalOffset;
    if (k > WZ_STEPS) break;
    const coord_t y = MENU_HEADER_HEIGHT + 1 + i * FH;
    const LcdFlags attr = sub == k ? INVERS : 0;
    const bool enter = sub == k && event == EVT_KEY_BREAK(KEY_ENTER);
    if (k < WZ_STEPS) {
      const uint8_t step = WZ_FIRST + k;
      lcdDrawText(0, y, wizStepNames[k], attr);
      lcdDrawText(LCD_W - 1, y + 1, wizStateNames[wizStateOf(step)], SMLSIZE | RIGHT);
      if (enter) {   // this step, then the ones still to do
        s_editMode = 0;
        wizOverview = false;
        wizGo(step);
        wizSetFlags(carSettings.wizFlags | WZF_RUNNING);
      }
    } else {
      lcdDrawText(0, y, "Start over", attr);
      lcdDrawText(LCD_W - 1, y + 1, wizArmed ? "SURE? ENTER" : "ENTER",
                  SMLSIZE | RIGHT | (wizArmed ? BLINK : 0));
      if (enter) {
        s_editMode = 0;
        if (!wizArmed) {
          wizArmed = true;
        } else {   // every step pending again; the settings stay as they are
          wizArmed = false;
          carWizardRestart();
          wizOverview = false;
          wizGo(WZ_INTRO);
        }
      }
    }
  }
}

// ---- the receiver: connected (the radio gets its telemetry), else binding
static void wizReceiver(bool next, int dir)
{
  if (TELEMETRY_STREAMING()) {
    // connected: verified (carPeriodic does it too); on after a moment
    wizSetState(WZ_RECEIVER, WS_VERIFIED);
    if (!wizLinkShown) {
      wizLinkShown = true;
      wizLinkAt = carClockMs();
    }
    wizText(10, "Receiver connected: the radio gets its telemetry.");
    wizDrawLink(26);
    lcdDrawText(1, 56, "ENTER: next", SMLSIZE);
    if (next || carClockMs() - wizLinkAt >= 1500) wizAdvance();
    return;
  }
  wizLinkShown = false;

  // not seen: switched off, not bound, or telemetry off (Wheels move). No
  // Later here: every other step needs the receiver (EXIT leaves for later)
  const int8_t bindModule = wizBindModule();
  static const char * const bindAnswers[] = {"Bind", "Wheels move"};
  const uint8_t first = bindModule >= 0 ? 0 : 1;   // no Bind: Wheels move only
  if (wizBindSent)
    wizText(10, "Bind sent: once bound, the receiver's LED stays on and this moves on. "
                "Not yet? Bind mode again, then Bind.");
  else if (bindModule >= 0)
    wizText(10, "No receiver yet: switch the car on. Not bound? Power it on and off 3 times "
                "(LED blinks twice), then Bind.");
  else
    wizText(10, "No receiver yet: switch the car on. Not bound? Bind it in Model setup or "
                "the ExpressLRS Lua.");
  wizAnswers(46, bindAnswers + first, 2 - first, dir);
  if (next) {
    if (wizChoice + first == 0) {   // ExpressLRS: one bind frame
      moduleState[bindModule].mode = MODULE_MODE_BIND;
      AUDIO_PLAY(AU_SPECIAL_SOUND_CHEEP);
      wizBindSent = true;
    } else {                        // the wheels respond: the radio gets no telemetry
      wizSetFlags(carSettings.wizFlags | WZF_RX_BY_HAND);
      wizSetState(WZ_RECEIVER, WS_VERIFIED);
      wizAdvance();
    }
  }
}

// ---- the failsafe check: the signal off for 5 s, the wheels must stop
static void fsTo(uint8_t phase)
{
  fsPhase = phase;
  fsAt = carClockMs();
  wizChoice = 0;
}

static void wizFailsafe(bool next, int dir)
{
  static const char * const checkAnswers[] = {"Check now", "Later"};
  static const char * const rxAnswers[] = {"Receiver", "Later"};
  static const char * const againAnswers[] = {"Check again", "Later"};
  static const char * const stopAnswers[] = {"Yes", "No", "Later"};
  const uint32_t since = carClockMs() - fsAt;
  char buf[20];

  switch (fsPhase) {
    case FS_ARM:   // the driver pulls a little throttle: the wheels spin
      wizText(10, "Pull a little throttle and hold it: the wheels spin.");
      snprintf(buf, sizeof(buf), "Signal off in %d",
               (int)((FS_ARM_MS - min(since, FS_ARM_MS) + 999) / 1000));
      lcdDrawText(LCD_W / 2, 27, buf, CENTERED);
      wizTriggerLine(42);
      if (since >= FS_ARM_MS) {
        fsThrottle = min(100, abs(wizTrigger()));
        fsLink = TELEMETRY_STREAMING();
        fsDropped = false;
        carRfOff();
        fsTo(FS_OFF);
      }
      break;

    case FS_OFF:   // no signal: the receiver must go to its failsafe
      if (fsLink && !TELEMETRY_STREAMING()) fsDropped = true;
      lcdDrawSolidFilledRect(0, 10, LCD_W, 16);
      lcdDrawText(4, 12, "NO SIGNAL", MIDSIZE | INVERS);
      snprintf(buf, sizeof(buf), "%d", (int)((FS_OFF_MS - min(since, FS_OFF_MS) + 999) / 1000));
      lcdDrawText(LCD_W - 5, 12, buf, MIDSIZE | INVERS | RIGHT);
      wizText(30, "Watch the wheels: they must stop now.");
      lcdDrawText(1, 56, fsLink ? (fsDropped ? "Link lost" : "Link still up...") : "",
                  SMLSIZE);
      if (since >= FS_OFF_MS) {
        carRfReturn();   // back now if the trigger is at rest
        fsTo(FS_RETURN);
      }
      break;

    case FS_RETURN:   // the signal waits for the trigger at neutral
      if (carRfState() == CAR_RF_ON) {
        fsTo(fsLink && !fsDropped ? FS_NO_DROP
             : fsThrottle < FS_MIN_THROTTLE ? FS_NO_THROTTLE : FS_RECONNECT);
        break;
      }
      wizText(10, "Let go of the trigger: the signal comes back once it is at neutral.");
      wizTriggerLine(36);
      break;

    case FS_RECONNECT:   // the receiver connects again
      if (fsLink ? (TELEMETRY_STREAMING() || since >= FS_RECONNECT_MS) : since >= FS_SETTLE_MS) {
        fsTo(FS_QUESTION);
        break;
      }
      wizText(10, "Signal on again. Waiting for the receiver...");
      break;

    case FS_QUESTION:
      wizText(10, "Did the wheels stop while there was no signal?");
      if (fsLink && !TELEMETRY_STREAMING())
        lcdDrawText(1, 36, "(the receiver has no link yet)", SMLSIZE);
      wizAnswers(46, stopAnswers, 3, dir);
      if (next) {
        if (wizChoice == 1) {   // they did not: set the receiver's failsafe
          fsTo(FS_FIX);
        } else {
          if (wizChoice == 0) wizSetState(WZ_FAILSAFE, WS_VERIFIED);
          wizAdvance();
        }
      }
      break;

    case FS_NO_THROTTLE:
    case FS_NO_DROP:
    case FS_FIX:
      wizText(10, fsPhase == FS_NO_THROTTLE
                    ? "No throttle when the signal went off, so the check showed nothing. "
                      "Pull a little throttle during the countdown."
                  : fsPhase == FS_NO_DROP
                    ? "The receiver kept its link, so the check did not work. Check again."
                    : "Set the receiver's failsafe so the motor stops (ExpressLRS: its web "
                      "page or Lua), then check again.");
      wizAnswers(46, againAnswers, 2, dir);
      if (next) {
        if (wizChoice == 0) {
          if (fsPhase == FS_FIX) wizSetState(WZ_FAILSAFE, WS_CONFIGURED);   // set: to check
          fsTo(FS_ASK);
        } else {
          wizAdvance();
        }
      }
      break;

    default:   // FS_ASK
      if (!wizRxOk()) {   // nothing to cut yet: the receiver first
        wizText(10, "The failsafe check needs the receiver: switch the car on. Not bound "
                    "yet? Pick Receiver.");
        wizAnswers(46, rxAnswers, 2, dir);
        if (next) {
          if (wizChoice == 0) wizGo(WZ_RECEIVER);
          else wizAdvance();
        }
        break;
      }
      wizText(10, "Failsafe: with no signal the motor must stop. Wheels up, motor on: Check "
                  "now, then pull a little throttle.");
      wizAnswers(46, checkAnswers, 2, dir);
      if (next) {
        if (wizChoice == 0) fsTo(FS_ARM);
        else wizAdvance();
      }
      break;
  }
}

void menuCarWizard(event_t event)
{
  if (event == EVT_ENTRY) {
    if (fsChecking()) carRfReturn();
    wizChoice = 0;
    wizArmed = false;
    wizRecheck = false;
    wizLinkShown = false;
    wizBindSent = false;
    fsPhase = FS_ASK;
    wizOverview = carSettings.wizState != 0 || carSettings.wizFlags != 0;
    wizStep = WZ_INTRO;
  }
  if (event == EVT_KEY_BREAK(KEY_EXIT)) {   // later: what is set and verified stays
    if (fsChecking()) carRfReturn();        // the check stops: the signal back at neutral
    fsPhase = FS_ASK;
    popMenu();
    return;
  }
  if (event == EVT_KEY_LONG(KEY_ENTER)) {   // help (not during the failsafe check)
    killEvents(event);
    if (!(wizStep == WZ_FAILSAFE && fsChecking())) openHelp("SETUP WIZARD", wizardHelp);
    return;
  }
  if (wizOverview) {
    wizardOverview(event);
    return;
  }

  const int16_t st = carSettings.stCh, th = carSettings.thCh;
  LimitData * stLim = limOf(st);
  LimitData * thLim = limOf(th);
  const bool next = event == EVT_KEY_BREAK(KEY_ENTER);
  const int dir = IS_NEXT_EVENT(event) ? 1 : (IS_PREVIOUS_EVENT(event) ? -1 : 0);

  // title: the page; right, EXIT (or no receiver: the wheels can't move)
  char title[20];
  snprintf(title, sizeof(title), "SETUP %d/%d", wizStep + 1, (int)WZ_COUNT);
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, title, INVERS);
  if (wizStep == WZ_FAILSAFE && fsChecking())
    lcdDrawText(LCD_W - 1, 0, "EXIT=stop", INVERS | RIGHT);
  else if (wizStep >= WZ_ST_DIR && wizStep <= WZ_ESC && !wizRxOk())
    lcdDrawText(LCD_W - 1, 1, "NO RECEIVER", SMLSIZE | INVERS | RIGHT);
  else
    lcdDrawText(LCD_W - 1, 0, "EXIT=later", INVERS | RIGHT);

  static const char * const reverseAnswers[] = {"Yes", "No, reverse"};
  char buf[120];
  switch (wizStep) {
    case WZ_INTRO:
      wizText(10, "Let's set up the receiver, steering, throttle and failsafe. Wheels off "
                  "the ground, car on.");
      lcdDrawText(1, 49, "ENTER: start", SMLSIZE);
      lcdDrawText(LCD_W - 1, 49, carTypeNames[g_model.carType], SMLSIZE | RIGHT);
      if (next) {
        wizSetFlags(carSettings.wizFlags | WZF_RUNNING);
        wizGo(wizNextFrom(WZ_FIRST));
      }
      break;

    case WZ_RECEIVER:
      wizReceiver(next, dir);
      break;

    case WZ_ST_DIR:
    case WZ_TH_DIR: {
      const bool steer = wizStep == WZ_ST_DIR;
      LimitData * lim = steer ? stLim : thLim;
      const char * text;
      if (steer) text = wizRecheck ? "Reversed. Turn the wheel RIGHT again: do the front wheels "
                                     "turn right now?"
                                   : "Turn the wheel RIGHT. Do the front wheels turn right?";
      else text = wizRecheck ? "Reversed. Pull the trigger again: do the wheels go forward now?"
                             : "Pull the trigger: wheels go forward?";
      const uint8_t lines = wizText(10, text);
      wizBar(lines > 2 ? 34 : 30, steer ? st : th);
      wizAnswers(46, reverseAnswers, 2, dir);
      if (next) {
        if (wizChoice == 0) {          // the driver saw it right
          wizSetState(wizStep, WS_VERIFIED);
          wizAdvance();
        } else if (lim) {              // reversed: configured, to check again
          lim->revert = !lim->revert;
          storageDirty(EE_MODEL);
          wizSetState(wizStep, WS_CONFIGURED);
          wizRecheck = true;
          wizChoice = 0;
        }
      }
      break;
    }

    case WZ_ST_CENTRE: {
      wizText(10, "Let go of the wheel. Roller: centre the front wheels.");
      int ofs = stLim && !limIsSource(stLim->offset) ? LIMIT_OFS(stLim) : 0;
      if (dir && stLim && !limIsSource(stLim->offset)) {
        ofs = limit(-1000, ofs + dir * 5, 1000);   // 0.5 % a click
        stLim->offset = makeLimitNumVal(ofs);
        storageDirty(EE_MODEL);
        wizSetState(wizStep, WS_CONFIGURED);
      }
      wizBar(30, st);
      snprintf(buf, sizeof(buf), "Sub-trim %s%d.%d%%", ofs < 0 ? "-" : "+", abs(ofs) / 10, abs(ofs) % 10);
      lcdDrawText(LCD_W / 2, 42, buf, CENTERED);
      lcdDrawText(1, 56, "ENTER: centred", SMLSIZE);
      if (next) {
        wizSetState(wizStep, WS_VERIFIED);
        wizAdvance();
      }
      break;
    }

    case WZ_ST_LEFT:
    case WZ_ST_RIGHT: {
      const int side = wizStep == WZ_ST_LEFT ? -1 : +1;
      wizText(10, side < 0 ? "Hold the wheel full LEFT. Roller: stop the servo before it binds."
                           : "Hold the wheel full RIGHT. Roller: stop the servo before it binds.");
      int pv = stLim ? limEndPercent(stLim, side) : 100;
      if (dir && stLim && !limIsSource(side < 0 ? stLim->min : stLim->max)) {
        pv = limit(0, pv + dir, g_model.extendedLimits ? LIMIT_EXT_PERCENT : LIMIT_STD_PERCENT);
        limSetEnd(stLim, side, pv);
        storageDirty(EE_MODEL);
        wizSetState(wizStep, WS_CONFIGURED);
      }
      wizBar(35, st);   // under the three lines of text
      snprintf(buf, sizeof(buf), "End %s %d%%", side < 0 ? "left" : "right", pv);
      lcdDrawText(LCD_W / 2, 44, buf, CENTERED);
      lcdDrawText(1, 56, "ENTER: no binding", SMLSIZE);
      if (next) {
        wizSetState(wizStep, WS_VERIFIED);
        wizAdvance();
      }
      break;
    }

    case WZ_ESC: {
      static const char * const escAnswers[] = {"Done", "No need", "Later"};
      wizText(10, "Calibrate the ESC now if its manual asks (neutral, full, brake).");
      snprintf(buf, sizeof(buf), "Trigger %d%%", wizTrigger());
      lcdDrawText(LCD_W / 2, 34, buf, CENTERED);
      wizAnswers(46, escAnswers, 3, dir);
      if (next) {
        if (wizChoice < 2) wizSetState(wizStep, WS_VERIFIED);   // Later: as it was
        wizAdvance();
      }
      break;
    }

    case WZ_FAILSAFE:
      wizFailsafe(next, dir);
      break;

    default: {   // the end: what is verified, what is still to do
      const uint8_t ok = wizVerified();
      if (ok == WZ_STEPS) {
        wizText(10, "Done, every step verified! Fine-tune everything in CAR SETUP. ENTER on the "
                    "Drive page: quick adjust.");
      } else {
        size_t len = snprintf(buf, sizeof(buf), "%d of %d verified. Still to do:", ok, (int)WZ_STEPS);
        bool first = true;
        for (uint8_t s = WZ_FIRST; s <= WZ_FAILSAFE && len < sizeof(buf); s++) {
          if (wizStateOf(s) == WS_VERIFIED) continue;
          len += snprintf(buf + len, sizeof(buf) - len, "%s %s", first ? "" : ",", wizStepNames[s - WZ_FIRST]);
          first = false;
        }
        if (len < sizeof(buf)) snprintf(buf + len, sizeof(buf) - len, ". Setup wizard (Model tools) comes back to them.");
        wizText(10, buf);
      }
      lcdDrawText(1, 56, "ENTER: finish", SMLSIZE);
      if (next) popMenu();
      break;
    }
  }
}

#if defined(SIMU)
// unit tests: a step's state by the car layer's number (CAR_WIZ_...)
const char * carWizardStateText(int step)
{
  return wizStateNames[carWizardState(step)];
}
int carWizardStep() { return wizOverview ? -1 : wizStep; }
#endif

// ================================================================ copy from model
//
// Copies another model's car type and car settings (not its channels,
// output limits or mixes).

// reads model idx's file: its car type and its "car" user data text
static bool readCarData(uint8_t idx, std::string & value, uint8_t & type)
{
  char model_idx[MODELIDX_STRLEN + sizeof(YAML_EXT)];
  getModelNumberStr(idx, model_idx);
  // "/MODELS" "/" model_idx ".yml": room for the longest model_idx
  char path[sizeof(MODELS_PATH) + 1 + sizeof(model_idx) + sizeof(YAML_EXT)];
  snprintf(path, sizeof(path), MODELS_PATH "/%s" YAML_EXT, model_idx);
  FIL file;
  if (f_open(&file, path, FA_READ) != FR_OK) return false;

  std::string line;
  bool inCar = false;
  value.clear();
  type = 0;
  char buf[128];
  UINT got;
  bool done = false;
  while (!done && f_read(&file, buf, sizeof(buf), &got) == FR_OK && got > 0) {
    for (UINT i = 0; i < got && !done; i++) {
      char c = buf[i];
      if (c != '\n') {
        if (line.size() < 1200) line += c;
        continue;
      }
      // one line
      size_t lead = line.find_first_not_of(' ');
      std::string t = lead == std::string::npos ? "" : line.substr(lead);
      if (lead == 0 && t.compare(0, 8, "carType:") == 0) {
        size_t d = t.find_first_of("0123");
        if (d != std::string::npos) type = t[d] - '0';
      } else if (t.compare(0, 4, "key:") == 0) {
        inCar = t.find("\"car\"") != std::string::npos || t == "key: car";
      } else if (inCar && t.compare(0, 6, "value:") == 0) {
        size_t a = t.find('"');
        size_t b = t.rfind('"');
        if (a != std::string::npos && b > a) value = t.substr(a + 1, b - a - 1);
        inCar = false;
      }
      line.clear();
    }
  }
  f_close(&file);
  return true;
}

static int8_t copyArmed = -1;

void menuCarCopy(event_t event)
{
  // the models other than this one
  static uint8_t slots[MAX_MODELS];
  static uint8_t tab[HEADER_LINE + MAX_MODELS];
  uint8_t n = 0;
  for (uint8_t k = 0; k < MAX_MODELS; k++)
    if (modelExists(k) && k != g_eeGeneral.currModel) slots[n++] = k;
  if (event == EVT_ENTRY) copyArmed = -1;

  check(event, 0, nullptr, 0, tab, HEADER_LINE + (n ? n : 1) - 1, HEADER_LINE + (n ? n : 1));
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, "COPY CAR SETUP FROM", INVERS);
  if (!n) {
    lcdDrawText(LCD_W / 2, 28, "No other models", CENTERED);
    return;
  }
  const int sub = menuVerticalPosition - HEADER_LINE;
  if (copyArmed != sub) copyArmed = -1;
  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= n) break;
    coord_t y = MENU_HEADER_HEIGHT + 1 + i * FH;
    LcdFlags attr = (sub == k) ? INVERS : 0;
    if (copyArmed == k) {
      lcdDrawText(0, y, "ENTER again: copy", attr | BLINK);
    } else {
      lcdDrawSizedText(0, y, modelHeaders[slots[k]].name, LEN_MODEL_NAME, attr);
      lcdDrawText(LCD_W - 1, y + 1, carTypeNames[modelCarType(slots[k]) & 3], SMLSIZE | RIGHT);
    }
    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      s_editMode = 0;
      if (copyArmed != k) {
        copyArmed = k;
      } else {
        std::string value;
        uint8_t type = 0;
        if (readCarData(slots[k], value, type)) {
          // the other car's settings; this car's setup checks start over
          carSettingsCopyFrom(type, value.c_str());
          storageDirty(EE_MODEL);
          carShowPopup("COPIED", carTypeNames[g_model.carType]);
        }
        copyArmed = -1;
        popMenu();
        return;
      }
    }
  }
}

// ================================================================ hub summaries
//
// Each line of the hub says, in a few words, what the function does now.
// "standard" = nothing changed from the defaults.

static void sumSteering(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (c.stDr != 100 || c.stExpo) snprintf(b, n, "DR%d Exp%+d", c.stDr, c.stExpo);
  else if (c.stTurnSpd || c.stRetSpd) snprintf(b, n, "Slow servo");
  else snprintf(b, n, "standard");
}

static void sumServos(char * b, size_t n)
{
  // channels with something set: reversed, sub-trim or end points
  int set = 0;
  for (uint8_t k = 0; k < SERVO_LIST_CHANNELS && k < MAX_OUTPUT_CHANNELS; k++) {
    const LimitData * ld = limitAddress(k);
    if (ld->revert || ld->offset || ld->min || ld->max) set++;
  }
  if (set) snprintf(b, n, "%d set", set);
  else snprintf(b, n, "standard");
}

static void sumRacing(char * b, size_t n)
{
  if (carSettings.raceSw == SWSRC_NONE) { snprintf(b, n, "no switch"); return; }
  int locks = 0;
  for (int i = 0; i < 5; i++) locks += (carSettings.raceLockT >> i) & 1;
  for (int i = 0; i < 4; i++) locks += (carKnobUsable(i) && ((carSettings.raceLockS >> i) & 1));
  snprintf(b, n, "%s +%d lock", swText(carSettings.raceSw), locks);
}

static void sumThrottle(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (c.thFwdRate != 100 || c.thBrkRate != 100) snprintf(b, n, "Fwd%d Brk%d", c.thFwdRate, c.thBrkRate);
  else if (c.thPunch) snprintf(b, n, "Punch %d%%", c.thPunch);
  else if (c.thFwdFull != 100 || c.thBrkFull != 100) snprintf(b, n, "Full at %d%%", c.thFwdFull);
  else if (c.thFwdExpo || c.thBrkExpo) snprintf(b, n, "Exp%+d/%+d", c.thFwdExpo, c.thBrkExpo);
  else snprintf(b, n, "standard");
}

static void sumEngine(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  size_t len = 0;
  b[0] = '\0';
  if (c.thNeutBrk) len += snprintf(b + len, n - len, "Drag%d ", c.thNeutBrk);
  if (c.thIdleUp && len < n) len += snprintf(b + len, n - len, "Idle ");
  if (c.thCutSw != SWSRC_NONE && len < n) len += snprintf(b + len, n - len, "Cut");
  if (!len) snprintf(b, n, "OFF");
}

static void sumLaunch(char * b, size_t n)
{
  if (!carSettings.thLaunch) snprintf(b, n, "OFF");
  else snprintf(b, n, "%d%% %s", carSettings.thLaunch, swText(carSettings.thLaunchSw));
}

static void sumAbs(char * b, size_t n)
{
  if (!carSettings.absOn) snprintf(b, n, "OFF");
  else snprintf(b, n, "ON %dHz", carSettings.absRate);
}

static void sumTraction(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (!c.tcOn) snprintf(b, n, "OFF");
  else if (c.tcMode == 1) snprintf(b, n, "Ramp %d.%02ds", c.tcRise / 100, c.tcRise % 100);
  else snprintf(b, n, "Pulse %d%%", c.tcCut);
}

// "CH3 busy: Gyro" when the channel is taken by a function that comes first
static bool sumBusy(char * b, size_t n, const int16_t * chField)
{
  if (!carChannelValid(*chField) || carChannelOwned(carSettings, chField)) return false;
  snprintf(b, n, "CH%d busy", *chField);
  return true;
}

static void sumChMode(char * b, size_t n, const int16_t * chField, const char * mode)
{
  if (*chField <= 0) snprintf(b, n, "OFF");
  else if (!sumBusy(b, n, chField)) snprintf(b, n, "CH%d %s", *chField, mode);
}

static void sum4ws(char * b, size_t n) { sumChMode(b, n, &carSettings.ws4Ch, car4wsModeNames[carSettings.ws4Mode]); }
static void sumEsc(char * b, size_t n) { sumChMode(b, n, &carSettings.escCh, carEscModeNames[carSettings.escMode]); }

static void sumGyro(char * b, size_t n)
{
  if (carSettings.gyroCh <= 0) snprintf(b, n, "OFF");
  else if (!sumBusy(b, n, &carSettings.gyroCh))
    snprintf(b, n, "CH%d %d/%d%%", carSettings.gyroCh, carSettings.gyroGain1, carSettings.gyroGain2);
}

static void sumBrakeMix(char * b, size_t n)
{
  if (carSettings.bmixCh <= 0 && carSettings.bmix2Ch <= 0) snprintf(b, n, "OFF");
  else if (carSettings.bmixCh > 0 && carSettings.bmix2Ch > 0) snprintf(b, n, "CH%d+CH%d", carSettings.bmixCh, carSettings.bmix2Ch);
  else if (carSettings.bmixCh > 0 && !sumBusy(b, n, &carSettings.bmixCh)) snprintf(b, n, "CH%d %d%%", carSettings.bmixCh, carSettings.bmixRate);
  else if (carSettings.bmix2Ch > 0 && !sumBusy(b, n, &carSettings.bmix2Ch)) snprintf(b, n, "CH%d %d%%", carSettings.bmix2Ch, carSettings.bmix2Rate);
}

static void sumProfiles(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (c.profSrc) snprintf(b, n, "P%d by %s", carProfile() + 1, carAuxSourceName(c.profSrc));
  else if (carProfilesUsed()) snprintf(b, n, "P%d", carProfile() + 1);
  else snprintf(b, n, "one");
}

static void sumTelemetry(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  if (c.tempAlarm) snprintf(b, n, "alarm %dC", c.tempAlarm);
  else if (c.speakSw != SWSRC_NONE) snprintf(b, n, "speak %s", swText(c.speakSw));
  else snprintf(b, n, "page");
}

static void sumTank(char * b, size_t n)
{
  if (carSettings.tankCh <= 0) snprintf(b, n, "OFF");
  else if (!sumBusy(b, n, &carSettings.tankCh)) snprintf(b, n, "CH%d %d%%", carSettings.tankCh, carSettings.tankMix);
}

static void sumAux(char * b, size_t n)
{
  int used = 0;
  for (uint8_t k = 0; k < 4; k++) used += *carAux(k).ch ? 1 : 0;
  if (used) snprintf(b, n, "%d in use", used);
  else snprintf(b, n, "none");
}

static void sumLights(char * b, size_t n)
{
  const CarSettings & c = carSettings;
  int used = (c.lFrCh > 0) + (c.lRrCh > 0) + (c.lBrCh > 0) + (c.lRvCh > 0) + (c.lTlCh > 0) + (c.lTrCh > 0);
  if (used) snprintf(b, n, "%d lights", used);
  else snprintf(b, n, "none");
}

// one assignment: "T3 ABS"; several: "T1 T3 T5"
static void sumKeys(char * b, size_t n)
{
  const int16_t k[5] = {carSettings.key1, carSettings.key2, carSettings.key3, carSettings.key4, carSettings.key5};
  int count = 0, last = -1;
  for (int i = 0; i < 5; i++)
    if (k[i] != CAR_KEY_TRIM) count++, last = i;
  if (count == 0) { snprintf(b, n, "all trims"); return; }
  if (count == 1) { snprintf(b, n, "T%d %s", last + 1, carKeyNames[k[last]]); return; }
  size_t len = 0;
  for (int i = 0; i < 5 && len + 4 < n; i++)
    if (k[i] != CAR_KEY_TRIM) len += snprintf(b + len, n - len, "T%d ", i + 1);
}

static void sumKnobs(char * b, size_t n)
{
  const int16_t k[4] = {carKnobJob(0), carKnobJob(1), carKnobJob(2), carKnobJob(3)};
  int count = 0, last = -1;
  for (int i = 0; i < 4; i++)
    if (k[i]) count++, last = i;
  if (count == 0) { snprintf(b, n, "none"); return; }
  if (count == 1) { snprintf(b, n, "S%d %s", last + 1, carKnobNames[k[last]]); return; }
  size_t len = 0;
  for (int i = 0; i < 4 && len + 4 < n; i++)
    if (k[i]) len += snprintf(b + len, n - len, "S%d ", i + 1);
}

// the lap source when it is not Auto, then the target (or the lap switch)
static void sumLaps(char * b, size_t n)
{
  static const char * const src[] = {"", "AUX ", "FM ", ""};
  const int t = carSettings.lapTarget;
  const char * pre = src[carSettings.lapSrc & 3];
  if (t) snprintf(b, n, "%sTgt %d.%02ds", pre, t / 100, t % 100);
  else if (carSettings.lapSrc == CAR_LAPS_AUX) snprintf(b, n, "AUX port");
  else if (carSettings.lapSrc == CAR_LAPS_TELEM) snprintf(b, n, "telemetry");
  else if (carSettings.lapSw != SWSRC_NONE) snprintf(b, n, "Sw %s", swText(carSettings.lapSw));
  else if (carSettings.lapSrc == CAR_LAPS_BUTTON) snprintf(b, n, "lap button");
  else snprintf(b, n, "no target");
}

static void sumRace(char * b, size_t n)
{
  int v = carSettings.raceLen * 15;
  if (v) snprintf(b, n, "%d:%02d", v / 60, v % 60);
  else snprintf(b, n, "OFF");
}

static void sumSafety(char * b, size_t n)
{
  int a = carSettings.cellAlarm;
  if (a && carCellCount() == 0 && carBatteryCentivolts() >= 0) snprintf(b, n, "cells?");
  else if (a) snprintf(b, n, "%d.%02dV/cell", a / 100, a % 100);
  else if (carSettings.rxAlarm) snprintf(b, n, "RX %d.%dV", carSettings.rxAlarm / 10, carSettings.rxAlarm % 10);
  else snprintf(b, n, "no alarm");
}

static void sumChannels(char * b, size_t n)
{
  snprintf(b, n, "ST%d TH%d", carSettings.stCh, carSettings.thCh);
}

static void sumTemplate(char * b, size_t n)
{
  snprintf(b, n, "for %s", carTypeNames[g_model.carType]);
}

struct HubItem {
  const char * label;
  void (*summary)(char *, size_t);
  void (*menu)(event_t);
  const CarScreen * screen;   // its help on long ENTER
  const char * help;          // help when there is no screen
};

enum HubId {
  H_TYPE, H_STEER, H_THR, H_ENGINE, H_LAUNCH, H_ABS, H_TC, H_4WS, H_ESC, H_GYRO,
  H_BMIX, H_KEYS, H_KNOBS, H_LAPS, H_SAFETY, H_CH, H_TEMPLATE, H_SERVOS, H_RACING,
  H_QUICK, H_WIZARD, H_COPY, H_RACE, H_TANK, H_AUX, H_LIGHTS, H_PROFILES, H_TELEM,
  H_CHPAGE, H_EQSHOW, H_PAGES, H_COUNT
};

// "CH1-6" (one run of channels), "9 shown", "none"
static void sumChannelsPage(char * b, size_t n)
{
  const uint8_t count = carChannelsShownCount(carSettings);
  int first = 0, last = 0;
  for (int16_t ch = 1; ch <= MAX_OUTPUT_CHANNELS; ch++) {
    if (!carChannelShown(carSettings, ch)) continue;
    if (!first) first = ch;
    last = ch;
  }
  if (!count) snprintf(b, n, "none");
  else if (last - first + 1 == count && count > 1) snprintf(b, n, "CH%d-%d", first, last);
  else if (count == 1) snprintf(b, n, "CH%d", first);
  else snprintf(b, n, "%d shown", count);
}

static void sumQuick(char * b, size_t n)
{
  int16_t q[6] = {carSettings.quick1, carSettings.quick2, carSettings.quick3,
                  carSettings.quick4, carSettings.quick5, carSettings.quick6};
  int count = 0;
  for (int16_t v : q) count += v ? 1 : 0;
  if (count) snprintf(b, n, "%d items", count);
  else snprintf(b, n, "car type");
}

// the setup wizard: how many steps the driver verified
static void sumWizard(char * b, size_t n)
{
  const uint8_t ok = wizVerified();
  if (ok == WZ_STEPS) snprintf(b, n, "verified");
  else if (carSettings.wizState || carSettings.wizFlags) snprintf(b, n, "%d/%d verified", ok, (int)WZ_STEPS);
  else snprintf(b, n, "ENTER");
}

static void sumCopy(char * b, size_t n) { snprintf(b, n, "ENTER"); }

// ---------------------------------------------------------------- equipment
//
// What the car has besides steering and throttle. Equipment the car doesn't
// have can leave the Equipment list; while in use it always shows (and
// hidden equipment keeps its settings).

static const uint8_t equipIds[] = {H_4WS, H_ESC, H_GYRO, H_BMIX, H_TANK, H_LIGHTS, H_AUX};
#define EQUIP_COUNT ((uint8_t)DIM(equipIds))   // bit e of eqHide: equipIds[e] hidden

static bool equipInUse(uint8_t e)
{
  const CarSettings & c = carSettings;
  switch (equipIds[e]) {
    case H_4WS: return c.ws4Ch > 0;
    case H_ESC: return c.escCh > 0;
    case H_GYRO: return c.gyroCh > 0;
    case H_BMIX: return c.bmixCh > 0 || c.bmix2Ch > 0;
    case H_TANK: return c.tankCh > 0;
    case H_LIGHTS:
      return c.lFrCh > 0 || c.lRrCh > 0 || c.lBrCh > 0 || c.lRvCh > 0 || c.lTlCh > 0 || c.lTrCh > 0;
    default:
      for (uint8_t k = 0; k < 4; k++)
        if (*carAux(k).ch > 0) return true;
      return false;
  }
}

static bool equipHidden(uint8_t e)
{
  return ((carSettings.eqHide >> e) & 1) && !equipInUse(e);
}

// in the Equipment list (everything that is not equipment: always)
static bool equipListed(uint8_t id)
{
  for (uint8_t e = 0; e < EQUIP_COUNT; e++)
    if (equipIds[e] == id) return !equipHidden(e);
  return true;
}

static void sumEquipShown(char * b, size_t n)
{
  uint8_t hidden = 0;
  for (uint8_t e = 0; e < EQUIP_COUNT; e++) hidden += equipHidden(e);
  if (hidden) snprintf(b, n, "%d hidden", hidden);
  else snprintf(b, n, "all shown");
}

// the Show/hide rows: "in use" can't be hidden
#define EQUIP_USE(e) \
  static const char * equipUse##e() { return equipInUse(e) ? "in use" : nullptr; }
EQUIP_USE(0) EQUIP_USE(1) EQUIP_USE(2) EQUIP_USE(3) EQUIP_USE(4) EQUIP_USE(5) EQUIP_USE(6)

static void equipHideUnused()
{
  int16_t mask = 0;
  for (uint8_t e = 0; e < EQUIP_COUNT; e++)
    if (!equipInUse(e)) mask |= 1 << e;
  carSettings.eqHide = mask;
  carSettingsChanged();
}

static void equipShowAll()
{
  carSettings.eqHide = 0;
  carSettingsChanged();
}

static const char * const equipNames[] = {"shown", "hidden"};

static const CarRow rowsEquip[] = {
  {ROW_BIT, "4WS", C(eqHide), 0, 0, 0, nullptr, nullptr, equipNames, equipUse0},
  {ROW_BIT, "Dual ESC", C(eqHide), 1, 0, 0, nullptr, nullptr, equipNames, equipUse1},
  {ROW_BIT, "Gyro", C(eqHide), 2, 0, 0, nullptr, nullptr, equipNames, equipUse2},
  {ROW_BIT, "Brake mix", C(eqHide), 3, 0, 0, nullptr, nullptr, equipNames, equipUse3},
  {ROW_BIT, "Tank mix", C(eqHide), 4, 0, 0, nullptr, nullptr, equipNames, equipUse4},
  {ROW_BIT, "Lights", C(eqHide), 5, 0, 0, nullptr, nullptr, equipNames, equipUse5},
  {ROW_BIT, "Aux channels", C(eqHide), 6, 0, 0, nullptr, nullptr, equipNames, equipUse6},
  {ROW_ACTION, "Hide unused", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, nullptr, nullptr,
   equipHideUnused},
  {ROW_ACTION, "Show all", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, nullptr, nullptr,
   equipShowAll},
};

static const CarScreen scrEquip = {
  "SHOW / HIDE", rowsEquip, (uint8_t)DIM(rowsEquip), false, nullptr, nullptr, nullptr, nullptr,
  "Hide the equipment this car doesn't have (rear steering, a second ESC, tank mix, "
  "lights...): it leaves the Equipment list, its settings stay. Equipment in use always "
  "shows (\"in use\"). Hide unused (ENTER twice): everything not in use. Show all: the whole "
  "list again.",
  true};

SCREEN_MENU(menuCarEquip, scrEquip)

// ---- the main screen's pages: the roller skips the hidden ones
static const char * livePageAlways() { return "always"; }

static const CarRow rowsPages[] = {
  {ROW_LIVE, "Drive page", nullptr, 0, 0, 0, nullptr, nullptr, nullptr, livePageAlways},
  {ROW_BIT, "Laps page", C(pageHide), 0, 0, 0, nullptr, nullptr, equipNames},
  {ROW_BIT, "Telemetry page", C(pageHide), 1, 0, 0, nullptr, nullptr, equipNames},
  {ROW_BIT, "Channels page", C(pageHide), 2, 0, 0, nullptr, nullptr, equipNames},
};

SCREEN(scrPages, "PAGES", rowsPages, false, nullptr, nullptr, nullptr, nullptr,
       "The pages of the main screen the roller (and PAGE) goes through on this model. Hide "
       "the ones you don't need, for example the Channels page or, on a basher, Laps: the "
       "roller skips them and the dots at the top show only the others. Their settings stay. "
       "The Drive page always shows: it has the warnings and quick adjust, and racing mode "
       "keeps it.");
SCREEN_MENU(menuCarPages, scrPages)

// "all 4", "3 of 4", "Drive only"
static void sumPages(char * b, size_t n)
{
  uint8_t shown = 0;
  for (uint8_t i = 0; i < CAR_VIEW_COUNT; i++) shown += carPageShown(i);
  if (shown == CAR_VIEW_COUNT) snprintf(b, n, "all %d", (int)CAR_VIEW_COUNT);
  else if (shown == 1) snprintf(b, n, "Drive only");
  else snprintf(b, n, "%d of %d", shown, (int)CAR_VIEW_COUNT);
}

// ---------------------------------------------------------------- the items

static const HubItem hubItems[H_COUNT] = {
  {"Car type", nullptr, nullptr, nullptr},
  {"Steering", sumSteering, menuCarSteering, &scrSteering},
  {"Throttle", sumThrottle, menuCarThrottle, &scrThrottle},
  {"Neutral/idle", sumEngine, menuCarEngine, &scrEngine},
  {"Launch", sumLaunch, menuCarLaunch, &scrLaunch},
  {"ABS", sumAbs, menuCarAbs, &scrAbs},
  {"Traction", sumTraction, menuCarTraction, &scrTraction},
  {"4WS", sum4ws, menuCar4ws, &scr4ws},
  {"Dual ESC", sumEsc, menuCarEsc, &scrEsc},
  {"Gyro", sumGyro, menuCarGyro, &scrGyro},
  {"Brake mix", sumBrakeMix, menuCarBrakeMix, &scrBrakeMix},
  {"Track keys", sumKeys, menuCarKeys, &scrKeys},
  {"Knobs", sumKnobs, menuCarKnobs, &scrKnobs},
  {"Laps", sumLaps, menuCarLaps, &scrLaps},
  {"Safety", sumSafety, menuCarSafety, &scrSafety},
  {"Channels", sumChannels, menuCarChannels, &scrChannels},
  {"Template", sumTemplate, menuCarTemplate, &scrTemplate},
  {"Servos", sumServos, menuCarServos, &scrServo},
  {"Racing mode", sumRacing, menuCarRacing, &scrRacing},
  {"Quick adjust", sumQuick, menuCarQuickSetup, &scrQuickSetup},
  {"Setup wizard", sumWizard, menuCarWizard, nullptr, wizardHelp},
  {"Copy from model", sumCopy, menuCarCopy, nullptr,
   "Copies another model's car type and CAR SETUP settings to this model (not its servo "
   "reverse, sub-trim, end points or mixes). ENTER twice on the model to copy from. The "
   "setup checks were the other car's: the setup wizard's steps start over as pending, and "
   "CAR SETUP offers Continue setup to check this car's receiver, steering, throttle, ESC "
   "and failsafe."},
  {"Race timer", sumRace, menuCarRace, &scrRace},
  {"Tank mix", sumTank, menuCarTank, &scrTank},
  {"Aux channels", sumAux, menuCarAuxList, nullptr,
   "Four spare channels driven by a switch, a knob or the trims (winch, gearbox, horn, "
   "servo-switched lights...). ENTER opens the list."},
  {"Lights", sumLights, menuCarLights, &scrLights},
  {"Profiles", sumProfiles, menuCarProfiles, &scrProfiles},
  {"Telemetry", sumTelemetry, menuCarTelemetry, &scrTelemetry},
  {"Channels page", sumChannelsPage, menuCarChannelsPage, nullptr, channelsPageHelp},
  {"Show/hide", sumEquipShown, menuCarEquip, &scrEquip},
  {"Pages", sumPages, menuCarPages, &scrPages},
};

// order of the items for each car type: what that kind of car uses most
// first (each group lists its items in this order)
static const uint8_t hubOrder[CAR_TYPE_COUNT][H_COUNT] = {
  // race
  {H_TYPE, H_SERVOS, H_STEER, H_THR, H_PROFILES, H_LAPS, H_RACE, H_QUICK, H_RACING, H_ABS,
   H_TC, H_LAUNCH, H_ENGINE, H_KEYS, H_KNOBS, H_TELEM, H_4WS, H_ESC, H_GYRO, H_BMIX,
   H_LIGHTS, H_AUX, H_TANK, H_PAGES, H_CHPAGE, H_SAFETY, H_CH, H_TEMPLATE, H_WIZARD,
   H_COPY, H_EQSHOW},
  // bash
  {H_TYPE, H_SERVOS, H_STEER, H_THR, H_ENGINE, H_TC, H_ABS, H_QUICK, H_TELEM, H_LIGHTS,
   H_LAUNCH, H_KEYS, H_KNOBS, H_SAFETY, H_AUX, H_PAGES, H_CHPAGE, H_PROFILES, H_4WS, H_ESC,
   H_BMIX, H_GYRO, H_TANK, H_LAPS, H_RACE, H_RACING, H_CH, H_TEMPLATE, H_WIZARD, H_COPY,
   H_EQSHOW},
  // crawler: many channels (lights, winch, dig, 2-speed), so the pages come early
  {H_TYPE, H_SERVOS, H_STEER, H_4WS, H_THR, H_ENGINE, H_ESC, H_LIGHTS, H_AUX, H_PAGES,
   H_CHPAGE, H_QUICK, H_KEYS, H_KNOBS, H_SAFETY, H_TELEM, H_PROFILES, H_TANK, H_TC, H_BMIX,
   H_GYRO, H_ABS, H_LAUNCH, H_LAPS, H_RACE, H_RACING, H_CH, H_TEMPLATE, H_WIZARD, H_COPY,
   H_EQSHOW},
  // drift
  {H_TYPE, H_SERVOS, H_GYRO, H_STEER, H_THR, H_QUICK, H_PROFILES, H_KEYS, H_KNOBS,
   H_LIGHTS, H_ENGINE, H_TC, H_LAUNCH, H_ABS, H_TELEM, H_4WS, H_ESC, H_BMIX, H_AUX, H_TANK,
   H_PAGES, H_CHPAGE, H_LAPS, H_RACE, H_RACING, H_SAFETY, H_CH, H_TEMPLATE, H_WIZARD,
   H_COPY, H_EQSHOW},
};

// ---------------------------------------------------------------- groups

enum HubGroup { G_DRIVE, G_EQUIP, G_DRIVER, G_RACE, G_TOOLS, G_COUNT };

static uint8_t hubGroupOf(uint8_t id)
{
  switch (id) {
    case H_STEER: case H_THR: case H_ENGINE: case H_LAUNCH: case H_ABS: case H_TC:
      return G_DRIVE;
    case H_4WS: case H_ESC: case H_GYRO: case H_BMIX: case H_TANK: case H_LIGHTS: case H_AUX:
    case H_EQSHOW:
      return G_EQUIP;
    case H_KEYS: case H_KNOBS: case H_QUICK: case H_PROFILES: case H_RACING: case H_CHPAGE:
    case H_PAGES:
      return G_DRIVER;
    case H_LAPS: case H_RACE: case H_TELEM: case H_SAFETY:
      return G_RACE;
    default:   // servos, channels, template, setup wizard, copy from model
      return G_TOOLS;
  }
}

// "3 in use", "none"
static void sumGroupEquip(char * b, size_t n)
{
  uint8_t used = 0;
  for (uint8_t e = 0; e < EQUIP_COUNT; e++) used += equipInUse(e);
  if (used) snprintf(b, n, "%d in use", used);
  else snprintf(b, n, "none");
}

// the profile the screens edit, when there are profiles
static void sumGroupDriver(char * b, size_t n)
{
  if (carProfilesUsed() || carSettings.profSrc) snprintf(b, n, "P%d", carProfile() + 1);
  else b[0] = '\0';
}

// the lap target or the race timer
static void sumGroupRace(char * b, size_t n)
{
  const int race = carSettings.raceLen * 15;
  if (carSettings.lapTarget) sumLaps(b, n);
  else if (race) snprintf(b, n, "timer %d:%02d", race / 60, race % 60);
  else b[0] = '\0';
}

// the setup wizard until every step is verified, then the channels
static void sumGroupTools(char * b, size_t n)
{
  const uint8_t ok = wizVerified();
  if ((carSettings.wizState || carSettings.wizFlags) && ok < WZ_STEPS)
    snprintf(b, n, "setup %d/%d", ok, (int)WZ_STEPS);
  else sumChannels(b, n);
}

struct HubGroupInfo {
  const char * label;
  const char * title;
  void (*summary)(char *, size_t);   // nullptr: the label takes the line
  const char * help;
};

static const HubGroupInfo hubGroups[G_COUNT] = {
  {"Steering & throttle", "STEERING & THROTTLE", nullptr,
   "How the car drives: steering, throttle and brake, neutral and idle, launch, ABS and "
   "traction. Each line says what the item does now; long ENTER on it shows its help."},
  {"Equipment", "EQUIPMENT", sumGroupEquip,
   "What the car has besides steering and throttle: rear steering (4WS), a second ESC, "
   "gyro, brake mix, tank mix, lights and aux channels. Show/hide (last line) takes away "
   "what this car doesn't have; equipment in use always shows."},
  {"Driver controls", "DRIVER CONTROLS", sumGroupDriver,
   "What you use while driving: trims as track keys, knobs, quick adjust (with the "
   "baseline), the three profiles, racing mode, the main screen's pages and the Channels "
   "page."},
  {"Race & runs", "RACE & RUNS", sumGroupRace,
   "Laps (EasyLap or a lap switch), the race timer, the telemetry page and its "
   "temperature alarm, and the car battery and receiver alarms (Safety)."},
  {"Model tools", "MODEL TOOLS", sumGroupTools,
   "Servos: direction, centre and travel of every channel (kept apart from the tuning). "
   "Channels, templates, the setup wizard and copying another model's setup."},
};

// a group's items, in the car type's order (equipment: what is listed)
static uint8_t groupItems(uint8_t g, uint8_t * items)
{
  const uint8_t * order = hubOrder[g_model.carType < CAR_TYPE_COUNT ? g_model.carType : 0];
  uint8_t n = 0;
  for (uint8_t i = 0; i < H_COUNT; i++) {
    const uint8_t id = order[i];
    if (id == H_TYPE || hubGroupOf(id) != g) continue;
    if (g == G_EQUIP && !equipListed(id)) continue;
    items[n++] = id;
  }
  return n;
}

static const char * const carTypeHelp =
  "The car type picks the Drive page and the order in each group: what that kind of car "
  "uses most comes first. Race: laps and timer. Bash: timer, car battery and trims. "
  "Crawler: wheel angles and channels. Drift: gyro gain and steering. Long ENTER on any "
  "line shows its help.";

// summary right-aligned, shortened so it never runs into the label
static void drawSummary(coord_t y, const char * label, char * buf)
{
  coord_t room = LCD_W - 1 - getTextWidth(label) - 4;
  size_t len = strlen(buf);
  while (len > 1 && getTextWidth(buf, len, SMLSIZE) > room) len--;
  if (len < strlen(buf) && len > 1) buf[len - 1] = '.';
  buf[len] = '\0';
  lcdDrawText(LCD_W - 1, y + 1, buf, SMLSIZE | RIGHT);
}

// the list moved under the cursor (a line went away): stay on the list
static void keepOnList(uint8_t rows)
{
  if (menuVerticalPosition >= HEADER_LINE + rows) menuVerticalPosition = HEADER_LINE + rows - 1;
  if (menuVerticalOffset > 0 && menuVerticalOffset + NUM_BODY_LINES > rows)
    menuVerticalOffset = rows > NUM_BODY_LINES ? rows - NUM_BODY_LINES : 0;
}

static uint8_t groupOpen = G_DRIVE;

// one group: its items with what each does now
static void menuCarGroup(event_t event)
{
  static uint8_t tab[HEADER_LINE + H_COUNT];   // all zero: one column each
  uint8_t items[H_COUNT];
  const uint8_t n = groupItems(groupOpen, items);
  keepOnList(n);
  const int sub0 = menuVerticalPosition - HEADER_LINE;

  // long ENTER: help for the line
  if (event == EVT_KEY_LONG(KEY_ENTER) && sub0 >= 0 && sub0 < n) {
    killEvents(event);
    const HubItem & it = hubItems[items[sub0]];
    if (it.screen) openHelp(it.screen->title, it.screen->help);
    else if (it.help) openHelp(it.label, it.help);
    return;
  }

  check(event, 0, nullptr, 0, tab, DIM(tab) - 1, HEADER_LINE + n);
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  lcdDrawText(1, 0, hubGroups[groupOpen].title, INVERS);

  const int sub = menuVerticalPosition - HEADER_LINE;
  coord_t y = MENU_HEADER_HEIGHT + 1;
  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    const int k = i + menuVerticalOffset;
    if (k >= n) break;
    const HubItem & it = hubItems[items[k]];
    lcdDrawText(0, y, it.label, sub == k ? INVERS : 0);
    char buf[24];
    it.summary(buf, sizeof(buf));
    drawSummary(y, it.label, buf);
    if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
      s_editMode = 0;
      pushMenu(it.menu);
    }
    y += FH;
  }
}

// ================================================================ hub page
//
// CAR SETUP: the car type, "Continue setup" while the setup wizard is
// unfinished, then the five groups.

enum HubTopRow { TOP_TYPE, TOP_CONTINUE, TOP_GROUP };   // TOP_GROUP + group

static uint8_t hubTopRows(uint8_t * rows)
{
  uint8_t n = 0;
  rows[n++] = TOP_TYPE;
  if (carSettings.wizFlags & WZF_RUNNING) rows[n++] = TOP_CONTINUE;
  for (uint8_t g = 0; g < G_COUNT; g++) rows[n++] = TOP_GROUP + g;
  return n;
}

// "4/8"
static void sumContinue(char * b, size_t n)
{
  snprintf(b, n, "%d/%d", wizVerified(), (int)WZ_STEPS);
}

void menuModelCarSetup(event_t event)
{
  static uint8_t mstate_tab[HEADER_LINE + G_COUNT + 2];  // all zero: one column each
  uint8_t rows[G_COUNT + 2];
  const uint8_t n = hubTopRows(rows);
  keepOnList(n);
  const int sub0 = menuVerticalPosition - HEADER_LINE;

  // long ENTER: help for the line (not while editing the car type)
  if (event == EVT_KEY_LONG(KEY_ENTER) && s_editMode <= 0 && sub0 >= 0 && sub0 < n) {
    killEvents(event);
    const uint8_t r = rows[sub0];
    if (r == TOP_TYPE) openHelp("CAR TYPE", carTypeHelp);
    else if (r == TOP_CONTINUE) openHelp("SETUP WIZARD", wizardHelp);
    else openHelp(hubGroups[r - TOP_GROUP].title, hubGroups[r - TOP_GROUP].help);
    event = 0;
  }

  MENU_CHECK(menuTabModel, MENU_MODEL_CAR_SETUP, HEADER_LINE + n);
  title("CAR SETUP");

  const int sub = menuVerticalPosition - HEADER_LINE;
  coord_t y = MENU_HEADER_HEIGHT + 1;

  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= n) break;
    const uint8_t r = rows[k];
    LcdFlags blink = (s_editMode > 0 ? BLINK | INVERS : INVERS);
    LcdFlags attr = (sub == k ? blink : 0);
    const bool enter = sub == k && event == EVT_KEY_BREAK(KEY_ENTER);
    char buf[24];

    if (r == TOP_TYPE) {
      // car type, edited here (also in Model Setup); the groups re-order after
      lcdDrawText(0, y, "Car type");
      int t = g_model.carType;
      lcdDrawText(LCD_W - 1, y, carTypeNames[t], RIGHT | attr);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, t, 0, CAR_TYPE_COUNT - 1);
      g_model.carType = t;
    } else if (r == TOP_CONTINUE) {
      lcdDrawText(0, y, "Continue setup", attr);
      sumContinue(buf, sizeof(buf));
      drawSummary(y, "Continue setup", buf);
      if (enter) {
        s_editMode = 0;
        pushMenu(menuCarWizard);
      }
    } else {
      const HubGroupInfo & g = hubGroups[r - TOP_GROUP];
      lcdDrawText(0, y, g.label, attr);
      if (g.summary) {
        g.summary(buf, sizeof(buf));
        drawSummary(y, g.label, buf);
      }
      if (enter) {
        s_editMode = 0;
        groupOpen = r - TOP_GROUP;
        pushMenu(menuCarGroup);
      }
    }
    y += FH;
  }
}

#if defined(SIMU)
// unit tests: draw the hub or one of its screens
int carSetupItemCount() { return H_COUNT; }
// every car type lists each item exactly once, and each item is in a group
bool carSetupHubOrdersComplete()
{
  for (uint8_t t = 0; t < CAR_TYPE_COUNT; t++) {
    uint8_t seen[H_COUNT] = {};
    for (uint8_t i = 0; i < H_COUNT; i++)
      if (hubOrder[t][i] < H_COUNT) seen[hubOrder[t][i]]++;
    for (uint8_t i = 0; i < H_COUNT; i++)
      if (seen[i] != 1) return false;
  }
  uint8_t inGroups = 0, items[H_COUNT];
  const int16_t hide = carSettings.eqHide;
  carSettings.eqHide = 0;
  for (uint8_t g = 0; g < G_COUNT; g++) inGroups += groupItems(g, items);
  carSettings.eqHide = hide;
  return inGroups == H_COUNT - 1;   // all but the car type
}
const char * carSetupItemLabel(int k) { return hubItems[k].label; }
void carSetupDrawHelp(int k)
{
  if (hubItems[k].screen) {
    helpTitle = hubItems[k].screen->title;
    helpBody = hubItems[k].screen->help;
  } else if (hubItems[k].help) {
    helpTitle = hubItems[k].label;
    helpBody = hubItems[k].help;
  } else {
    helpTitle = "CAR TYPE";
    helpBody = carTypeHelp;
  }
  menuCarHelp(EVT_ENTRY);
}
void carSetupRunAux(int n, event_t event)
{
  if (n < 0) menuCarAuxList(event);
  else auxMenus[n](event);
}
void carSetupRunServo(int ch, event_t event)
{
  servoCh = ch;
  menuCarServo(event);
}
void carSetupRunItem(int k, event_t event)
{
  if (k < 0) menuModelCarSetup(event);
  else if (hubItems[k].menu) hubItems[k].menu(event);
}
int carSetupGroupCount() { return G_COUNT; }
void carSetupRunGroup(int g, event_t event)
{
  groupOpen = g;
  menuCarGroup(event);
}
const char * carSetupGroupLabel(int g) { return hubGroups[g].label; }
// the label of line i of group g ("" past the last one)
const char * carSetupGroupItem(int g, int i)
{
  uint8_t items[H_COUNT];
  const uint8_t n = groupItems(g, items);
  return i < n ? hubItems[items[i]].label : "";
}
// line i of the top level ("" past the last one)
const char * carSetupTopLabel(int i)
{
  uint8_t rows[G_COUNT + 2];
  const uint8_t n = hubTopRows(rows);
  if (i >= n) return "";
  if (rows[i] == TOP_TYPE) return "Car type";
  if (rows[i] == TOP_CONTINUE) return "Continue setup";
  return hubGroups[rows[i] - TOP_GROUP].label;
}
void carSetupDrawGroupHelp(int g)
{
  helpTitle = hubGroups[g].title;
  helpBody = hubGroups[g].help;
  menuCarHelp(EVT_ENTRY);
}
// the rows the last setup screen showed, Reset screen included ("" past the last one)
const char * carSetupRowLabel(int i)
{
  return i >= 0 && i < visibleCount ? visibleRows[i]->label : "";
}
// the rows Quick adjust shows now ("" past the last one)
const char * carQuickLabel(int i)
{
  buildQuickRows();
  followGyroGain();
  collectRows(scrQuick);
  return i < visibleCount ? visibleRows[i]->label : "";
}
#endif

#endif  // CAR_FORK
