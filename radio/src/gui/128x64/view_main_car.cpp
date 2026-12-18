/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 */

// MT12 Surface: driving screens for the RadioMaster MT12 (128x64).
//
//  Page 1 "Drive":    layout from the model's car type (Race, Bash,
//                     Crawler, Drift).
//  Page 2 "Laps":     EasyLap lap list, best, average, lap navigate.
//  Page 3 "Telemetry": temperatures, rpm, speed, current, capacity.
//  Page 4 "Channels": the outputs picked in CAR SETUP > Channels page, with
//                     channel names (ENTER: pick them; the roller scrolls
//                     through more than eight).
//  A track-key popup is drawn over any page.
//
// Only built when CAR_FORK is defined.

#include "edgetx.h"
#include "hal/adc_driver.h"
#include "hal/key_driver.h"
#include "input_mapping.h"
#include "telemetry/sensor_names.h"
#include "mixes.h"
#include "view_main_car.h"
#include "car/car.h"
#include "os/time.h"

#if defined(CAR_FORK)

const char * const carTypeNames[CAR_TYPE_COUNT] = {
  "Race", "Bash", "Crawler", "Drift",
};

extern int32_t getSourceNumFieldValue(int16_t val, int16_t min, int16_t max);

// Inputs used for the rates strip. EdgeTX's surface default model puts
// steering on input 1 and throttle on input 2.
static constexpr uint8_t CAR_INPUT_ST = 0;
static constexpr uint8_t CAR_INPUT_TH = 1;

// ---------------------------------------------------------------- helpers

// First input line of 'chn' that the mixer would use right now for a stick
// on the given side (side: +1 forward/right, -1 brake/left). Same rules as
// applyExpos(): first matching line wins, flight mode and switch must allow it.
static ExpoData * activeExpoLine(uint8_t chn, int8_t side)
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

// Line weight in whole percent (absolute), or -1 if there is no line.
static int lineWeight(ExpoData * ed)
{
  if (!ed) return -1;
  return abs(getSourceNumFieldValue(ed->weight, -100, 100)) / 10;
}

// Steering dual rate the car gets now: CAR SETUP's D/R (knobs applied)
// times the steering input line's weight (100 % unless changed in Inputs).
static int carSteerDr()
{
  int line = lineWeight(activeExpoLine(CAR_INPUT_ST, +1));
  if (line < 0) line = 100;
  return carEffectiveSettings().stDr * line / 100;
}

// Steering expo the car gets now: CAR SETUP's expo, or else the input line's.
static int carSteerExpo()
{
  int e = carEffectiveSettings().stExpo;
  if (e) return e;
  ExpoData * st = activeExpoLine(CAR_INPUT_ST, +1);
  if (st && st->curve.type == CURVE_REF_EXPO && st->curve.value)
    return getSourceNumFieldValue(st->curve.value, -100, 100) / 10;
  return 0;
}

// Trim index driving a given surface control (ST or TH).
static uint8_t trimIndexFor(uint8_t control)
{
  for (uint8_t i = 0; i < keysGetMaxTrims(); i++) {
    if (inputMappingConvertMode(i) == control) return i;
  }
  return control;
}

static bool modelUsesDriveModes()
{
  for (uint8_t i = 1; i < MAX_FLIGHT_MODES; i++) {
    if (g_model.flightModeData[i].swtch != SWSRC_NONE) return true;
  }
  return false;
}

// ---------------------------------------------------------------- top line

static void drawCarBattery(coord_t x, coord_t y)  // radio (TX) battery
{
  if (IS_TXBATT_WARNING() && !BLINK_ON_PHASE) return;
  lcdDrawRect(x, y, 12, 6);
  lcdDrawSolidVerticalLine(x + 12, y + 2, 2);
  uint8_t bars = GET_TXBATT_BARS(4);
  for (uint8_t i = 0; i < bars; i++) {
    lcdDrawSolidVerticalLine(x + 2 + i * 2, y + 2, 2);
  }
}

static void drawCarLinkBars(coord_t x, coord_t y)
{
  uint8_t bars = 0;
  if (TELEMETRY_STREAMING()) {
    uint8_t rssi = TELEMETRY_RSSI();
    bars = rssi >= 80 ? 4 : rssi >= 60 ? 3 : rssi >= 40 ? 2 : rssi > 0 ? 1 : 0;
  }
  for (uint8_t i = 0; i < 4; i++) {
    coord_t h = 2 + i * 2;
    if (i < bars)
      lcdDrawSolidFilledRect(x + i * 3, y + 7 - h, 2, h);
    else
      lcdDrawPoint(x + i * 3, y + 6);
  }
}

static void drawCarVoltage(coord_t xr, coord_t y)  // car battery (Car Setup > Safety)
{
  int idx = carBatterySensor();
  if (idx >= 0 && telemetryItems[idx].isAvailable()) {
    const TelemetrySensor & s = g_model.telemetrySensors[idx];
    LcdFlags flags = RIGHT;
    if (s.prec == 2) flags |= PREC2;
    else if (s.prec == 1) flags |= PREC1;
    if (telemetryItems[idx].isOld()) flags |= BLINK;
    lcdDrawNumber(xr, y, telemetryItems[idx].value, flags);
  } else {
    lcdDrawText(xr, y, "---", RIGHT);
  }
  lcdDrawChar(xr + 1, y, 'V');  // same spacing as the stock voltage + unit
}

static void drawCarTopLine(uint8_t page, bool showVoltage)
{
  // a warning (car battery, receiver supply, temperature) takes the top line
  // for as long as it holds; passing feedback never covers it
  if (const char * warn = carWarningText()) {
    lcdDrawSolidFilledRect(0, 0, LCD_W, 9);
    lcdDrawText(LCD_W / 2, 1, warn, CENTERED | INVERS);
    lcdDrawSolidHorizontalLine(0, 9, LCD_W);
    return;
  }

  // model name, first 6 characters in small text (the clock follows);
  // shown inverted while racing mode locks the menus
  LcdFlags nameFlags = carRacingMode() ? INVERS : 0;
  if (g_model.header.name[0]) {
    lcdDrawSizedText(1, 2, g_model.header.name, 6, SMLSIZE | nameFlags);
  } else {
    lcdDrawText(1, 1, "MOD", nameFlags);
    lcdDrawNumber(lcdNextPos, 1, g_eeGeneral.currModel + 1, LEADING0 | nameFlags, 2);
  }

#if defined(RTCLOCK)
  if (rtcIsValid()) drawRtcTime(33, 1, LEFT | TIMEBLINK);
#endif

  if (showVoltage) drawCarVoltage(80, 1);
  drawCarLinkBars(89, 1);
  drawCarBattery(101, 2);

  // a dot for each page shown (none for the Drive page alone), the last one
  // at the right edge
  uint8_t shown = 0;
  for (uint8_t i = 0; i < CAR_VIEW_COUNT; i++) shown += carPageShown(i);
  if (shown > 1) {
    uint8_t n = 0;
    for (uint8_t i = 0; i < CAR_VIEW_COUNT; i++) {
      if (!carPageShown(i)) continue;
      coord_t x = LCD_W - 3 - (shown - 1 - n++) * 4;
      if (i == page)
        lcdDrawSolidFilledRect(x, 3, 3, 3);
      else
        lcdDrawPoint(x + 1, 4);
    }
  }
  lcdDrawSolidHorizontalLine(0, 9, LCD_W);
}

bool carPageShown(uint8_t page)
{
  if (page == CAR_VIEW_DRIVE) return true;
  return page < CAR_VIEW_COUNT && !(carSettings.pageHide & (1 << (page - 1)));
}

uint8_t carNextPage(uint8_t page, int8_t dir)
{
  for (uint8_t i = 0; i < CAR_VIEW_COUNT; i++) {
    page = (page + (dir < 0 ? CAR_VIEW_COUNT - 1 : 1)) % CAR_VIEW_COUNT;
    if (carPageShown(page)) break;
  }
  return page;
}

// ---------------------------------------------------------------- page 1

// Horizontal trim bar: line, centre tick, square marker (EdgeTX style).
static void drawCarTrim(coord_t y, const char * label, uint8_t control)
{
  const coord_t x = 14, w = 91, cx = x + w / 2;
  uint8_t idx = trimIndexFor(control);
  int16_t val = getTrimValue(mixerCurrentFlightMode, idx);
  int16_t vmax = g_model.extendedTrims ? TRIM_EXTENDED_MAX : TRIM_MAX;

  lcdDrawText(1, y - 2, label, SMLSIZE);
  lcdDrawSolidHorizontalLine(x, y, w);
  lcdDrawSolidVerticalLine(cx, y - 2, 5);
  coord_t pos = cx + (int32_t)limit<int16_t>(-vmax, val, vmax) * (w / 2 - 3) / vmax;
  lcdDrawFilledRect(pos - 2, y - 2, 5, 5, SOLID, ERASE);
  lcdDrawRect(pos - 2, y - 2, 5, 5);
  lcdDrawNumber(LCD_W - 2, y - 2, val, RIGHT | SMLSIZE);
}

// m:ss in big digits, tenths after it
static void drawBigTime(coord_t x, coord_t y, uint32_t ms, LcdFlags flags)
{
  char buf[12];
  snprintf(buf, sizeof(buf), "%u:%02u", (unsigned)(ms / 60000), (unsigned)(ms / 1000 % 60));
  lcdDrawText(x, y, buf, DBLSIZE | flags);
  snprintf(buf, sizeof(buf), ".%u", (unsigned)(ms / 100 % 10));
  lcdDrawText(lcdNextPos, y + 7, buf, MIDSIZE | flags);
}

// big timer: Timer 1, the lap running now, the run since the first
// crossing, or the race time left
static void drawBigTimer(coord_t x, coord_t y)
{
  switch (carSettings.bigTimer) {
    case 3:  // race: counts down; at time up 0:00 blinks until the last lap
      if (!carSettings.raceLen) {
        lcdDrawText(x, y, "-:--", DBLSIZE);
      } else if (carRace.finished) {
        lcdDrawText(x, y, "0:00", DBLSIZE);
      } else if (carRace.timeUp) {
        lcdDrawText(x, y, "0:00", DBLSIZE | BLINK);
      } else {
        int32_t left = carRaceRemainingMs();
        if (left < 0) left = 0;
        drawBigTime(x, y, (uint32_t)left + 99, 0);   // rounded up to a tenth
      }
      break;
    case 1:  // lap
    case 2:  // run
      if (carLaps.lastCrossMs) {
        uint32_t now = carClockMs();
        uint32_t ms = now - carLaps.lastCrossMs;
        if (carSettings.bigTimer == 2) {
          // run: from "L0 START"; without it, the laps received so far
          ms = carLaps.runStartMs ? now - carLaps.runStartMs : ms + carLaps.sumMs;
        }
        drawBigTime(x, y, ms, 0);   // mm:ss up to 10 min, then mmm:ss
      } else {
        lcdDrawText(x, y, "-:--", DBLSIZE);
      }
      break;
    default:
      drawTimer(x, y, timersStates[0].val, DBLSIZE);
      break;
  }
}

// launch control state tag; returns true when drawn
static bool drawLaunchTag(coord_t x, coord_t y)
{
  switch (carLaunchState()) {
    case CAR_LAUNCH_READY:
      lcdDrawText(x, y, "LAUNCH", SMLSIZE | INVERS);
      return true;
    case CAR_LAUNCH_ACTIVE:
      lcdDrawText(x, y, "LAUNCH", SMLSIZE | INVERS | BLINK);
      return true;
    default:
      return false;
  }
}

// race timer state tag; returns true when drawn
static bool drawRaceTag(coord_t x, coord_t y)
{
  if (!carSettings.raceLen) return false;
  if (carRace.finished) lcdDrawText(x, y, "FINISH", SMLSIZE | INVERS);
  else if (carRace.timeUp) lcdDrawText(x, y, "LAST LAP", SMLSIZE | INVERS | BLINK);
  else if (!carRace.running) lcdDrawText(x, y, "READY", SMLSIZE | INVERS);
  else return false;
  return true;
}

static void drawLapLine(coord_t y, const char * label, const char * value)
{
  lcdDrawText(73, y, label, SMLSIZE);
  lcdDrawText(LCD_W - 1, y, value, RIGHT | SMLSIZE);
}

static void drawCarRacePage()
{
  drawBigTimer(4, 12);

  // under the timer: launch state first, then the race state, the track
  // profile, else the drive mode name
  if (drawLaunchTag(3, 30) || drawRaceTag(3, 30)) {
  } else if (carProfilesUsed()) {
    char buf[8];
    snprintf(buf, sizeof(buf), "P%d", carProfile() + 1);
    lcdDrawText(3, 30, buf, SMLSIZE | INVERS);
  } else if (modelUsesDriveModes()) {
    const FlightModeData & fm = g_model.flightModeData[mixerCurrentFlightMode];
    if (fm.name[0]) {
      lcdDrawSizedText(3, 30, fm.name, sizeof(fm.name), SMLSIZE | INVERS);
    } else {
      lcdDrawText(3, 30, "DM", SMLSIZE | INVERS);
      lcdDrawNumber(lcdNextPos, 30, mixerCurrentFlightMode, SMLSIZE | INVERS);
    }
  }

  // lap block: EasyLap laps
  lcdDrawSolidVerticalLine(70, 11, 25);
  char buf[16];
  if (carLaps.count) {
    carFormatLap(buf, carLaps.laps[carLaps.count - 1].ms);
    drawLapLine(12, "LAST", buf);
    carFormatLap(buf, carLaps.bestMs);
    drawLapLine(20, "BEST", buf);
  } else {
    drawLapLine(12, "LAST", carLapsNoLink() ? "NOLINK" : carLaps.waiting ? "WAIT" : "--.---");
    drawLapLine(20, "BEST", "--.---");
  }
  if (carLapsNoLink() && carLaps.count) {
    // the AUX port's ESP32 hears no trackside: no laps come in
    lcdDrawText(73, 28, "NO LINK", SMLSIZE | INVERS);
  } else if (carSettings.lapTarget > 0 && carLaps.count) {
    // last lap against the target (+ slower, - faster)
    int32_t d = (int32_t)(carLaps.laps[carLaps.count - 1].ms / 10) - carSettings.lapTarget;
    snprintf(buf, sizeof(buf), "%c%d.%02d", d < 0 ? '-' : '+', (int)(abs(d) / 100), (int)(abs(d) % 100));
    drawLapLine(28, "TGT", buf);
  } else if (carLaps.total) {
    snprintf(buf, sizeof(buf), "%u", (unsigned)carLaps.total);
    drawLapLine(28, "LAP", buf);
  } else {
    drawLapLine(28, "LAP", "--");
  }
  lcdDrawHorizontalLine(0, 37, LCD_W, DOTTED);

  drawCarTrim(42, "ST", ADC_MAIN_ST);
  drawCarTrim(50, "TH", ADC_MAIN_TH);
  lcdDrawHorizontalLine(0, 56, LCD_W, DOTTED);

  // rates strip: steering dual rate, steering expo, brake (what the car gets)
  ExpoData * br = activeExpoLine(CAR_INPUT_TH, -1);

  lcdDrawText(1, 58, "D/R", SMLSIZE);
  lcdDrawNumber(lcdNextPos + 3, 58, carSteerDr(), SMLSIZE);
  lcdDrawChar(lcdNextPos, 58, '%', SMLSIZE);

  if (carEffectiveSettings().stCurve) {
    // the 5-point curve shapes the steering (CAR SETUP's expo is not used)
    lcdDrawText(46, 58, "CRV 5-PT", SMLSIZE);
  } else {
    lcdDrawText(46, 58, "EXP", SMLSIZE);
    int ex = carSteerExpo();
    if (ex > 0) lcdDrawChar(lcdNextPos + 3, 58, '+', SMLSIZE);
    lcdDrawNumber(lcdNextPos + (ex > 0 ? 0 : 3), 58, ex, SMLSIZE);
    lcdDrawChar(lcdNextPos, 58, '%', SMLSIZE);
  }

  int brk = lineWeight(br);
  if (brk >= 0) brk = brk * carEffectiveSettings().thBrkRate / 100;
  lcdDrawText(LCD_W - 2, 58, "%", RIGHT | SMLSIZE);
  if (brk >= 0)
    lcdDrawNumber(lcdLastLeftPos, 58, brk, RIGHT | SMLSIZE);
  else
    lcdDrawText(lcdLastLeftPos, 58, "--", RIGHT | SMLSIZE);
  lcdDrawText(lcdLastLeftPos - 3, 58, "BRK", RIGHT | SMLSIZE);
}


// ---------------------------------------------------------------- bash page

// Car battery in big digits (RxBt), "---" when no receiver telemetry.
static void drawCarVoltageBig(coord_t x, coord_t y)
{
  int idx = carBatterySensor();
  if (idx >= 0 && telemetryItems[idx].isAvailable()) {
    const TelemetrySensor & s = g_model.telemetrySensors[idx];
    LcdFlags flags = DBLSIZE;
    if (s.prec == 2) flags |= PREC2;
    else if (s.prec == 1) flags |= PREC1;
    if (telemetryItems[idx].isOld()) flags |= BLINK;
    lcdDrawNumber(x, y, telemetryItems[idx].value, flags);
  } else {
    lcdDrawText(x, y, "---", DBLSIZE);
  }
  lcdDrawChar(lcdNextPos + 2, y + 7, 'V', MIDSIZE);
}

static void drawCarBashPage()
{
  // launch tag (then the race state) replaces the timer name
  if (!drawLaunchTag(2, 12) && !drawRaceTag(2, 12))
    lcdDrawText(2, 12, carBigTimerNames[carSettings.bigTimer], SMLSIZE);
  drawBigTimer(4, 19);
  lcdDrawSolidVerticalLine(66, 11, 26);
  lcdDrawText(71, 12, "CAR", SMLSIZE);
  // cell count and volts per cell, blinking under the alarm level
  int32_t cell = carCellCentivolts();
  if (cell >= 0) {
    char buf[32];
    snprintf(buf, sizeof(buf), "%dS %d.%02d", carCellCount(), (int)(cell / 100), (int)(cell % 100));
    bool low = carSettings.cellAlarm && cell < carSettings.cellAlarm;
    lcdDrawText(LCD_W - 1, 12, buf, SMLSIZE | RIGHT | (low ? INVERS | BLINK : 0));
  }
  drawCarVoltageBig(71, 19);
  lcdDrawHorizontalLine(0, 38, LCD_W, DOTTED);
  drawCarTrim(44, "ST", ADC_MAIN_ST);
  drawCarTrim(54, "TH", ADC_MAIN_TH);
}

// ---------------------------------------------------------------- crawler page

// sin(deg) * 1024 for 0..30 degrees (wheel angles are limited to +-30)
static const int16_t sin1024[31] = {
  0, 18, 36, 54, 71, 89, 107, 125, 143, 160, 178, 195, 213, 230, 248, 265,
  282, 299, 316, 333, 350, 367, 384, 400, 416, 433, 449, 465, 481, 496, 512,
};

static void sinCos1024(int deg, int32_t & sn, int32_t & cs)
{
  int a = limit(-30, deg, 30);
  sn = a >= 0 ? sin1024[a] : -sin1024[-a];
  // cos(a) ~ 1 - a^2/2 (a in rad) -> 1024 - deg^2 * 0.156, within 1 % up to 30 deg
  cs = 1024 - (a * a * 156) / 1000;
}

// Filled tyre seen from above, rotated by 'deg' (positive = towards the right)
void carDrawTyre(int cx, int cy, int deg)
{
  const int halfW = 2, halfH = 6;  // 5 x 13 pixels
  int32_t sn, cs;
  sinCos1024(deg, sn, cs);
  for (int dy = -halfH - 1; dy <= halfH + 1; dy++) {
    for (int dx = -halfH - 1; dx <= halfH + 1; dx++) {
      int32_t u = (dx * cs + dy * sn) / 1024;   // across the tyre
      int32_t v = (-dx * sn + dy * cs) / 1024;  // along the tyre
      if (abs(u) <= halfW && abs(v) <= halfH) lcdDrawPoint(cx + dx, cy + dy, FORCE);
    }
  }
}

// Output channel mixed from the steering wheel, other than CH1 = rear steering.
// the front steering servo: the steering channel set in CAR SETUP
static int frontSteerChannel()
{
  return carChannelValid(carSettings.stCh) ? carSettings.stCh - 1 : 0;
}

// rear steering without 4WS set up: a mix from the steering on a channel
// that is not a front steering servo (the steering channel, the second
// servo)
static int findRearSteerChannel()
{
  const mixsrc_t stInput = MIXSRC_FIRST_INPUT + CAR_INPUT_ST;
  const mixsrc_t stStick = MIXSRC_FIRST_STICK + ADC_MAIN_ST;
  const int front = frontSteerChannel();
  const int front2 = carChannelValid(carSettings.st2Ch) ? carSettings.st2Ch - 1 : -1;
  for (uint8_t i = 0; i < MAX_MIXERS; i++) {
    MixData * md = mixAddress(i);
    if (md->srcRaw == 0) break;
    mixsrc_t src = abs(md->srcRaw);
    if (md->destCh == front || md->destCh == front2) continue;
    if (src == stInput || src == stStick) return md->destCh;
  }
  return -1;
}

// the rear wheels: the 4WS channel, else a steering mix on another channel
static int rearSteerChannel()
{
  return carChannelValid(carSettings.ws4Ch) ? carSettings.ws4Ch - 1 : findRearSteerChannel();
}

#if defined(SIMU)
// the channels the crawler page's front and rear wheels follow (-1 = none)
void carCrawlerWheelChannels(int & front, int & rear)
{
  front = frontSteerChannel();
  rear = rearSteerChannel();
  if (rear == front) rear = -1;
}
#endif

static int channelPercent(uint8_t ch)
{
  return limit(-100, calcRESXto100(channelOutputs[ch]), 100);
}

static void drawChannelLabel(coord_t x, coord_t y, uint8_t ch)
{
  if (g_model.limitData[ch].name[0]) {
    lcdDrawSizedText(x, y, g_model.limitData[ch].name,
                     sizeof(g_model.limitData[ch].name), SMLSIZE);
  } else {
    lcdDrawText(x, y, "CH", SMLSIZE);
    lcdDrawNumber(lcdNextPos, y, ch + 1, SMLSIZE);
  }
}

static void drawCarCrawlerPage()
{
  const int frontCh = frontSteerChannel();
  int rear = rearSteerChannel();
  if (rear == frontCh) rear = -1;   // 4WS on the steering channel: busy, no rear wheels
  const int front = channelPercent(frontCh);
  const int rearPct = rear >= 0 ? channelPercent(rear) : 0;

  // chassis, top view, front at the top. Wheel angle: +-100 % -> +-30 deg
  const coord_t cx = 26, fy = 22, ry = 42;
  lcdDrawRect(cx - 8, 15, 17, 34);
  lcdDrawSolidHorizontalLine(cx - 17, fy, 9);
  lcdDrawSolidHorizontalLine(cx + 9, fy, 9);
  lcdDrawSolidHorizontalLine(cx - 17, ry, 9);
  lcdDrawSolidHorizontalLine(cx + 9, ry, 9);
  carDrawTyre(cx - 19, fy, front * 30 / 100);
  carDrawTyre(cx + 19, fy, front * 30 / 100);
  carDrawTyre(cx - 19, ry, rearPct * 30 / 100);
  carDrawTyre(cx + 19, ry, rearPct * 30 / 100);
  lcdDrawText(1, 12, "F", SMLSIZE);
  lcdDrawText(1, 46, "R", SMLSIZE);
  lcdDrawText(cx - 5, 29, rear >= 0 ? "4WS" : "2WS", SMLSIZE);

  // channel values: the steering, rear steer
  lcdDrawVerticalLine(50, 11, 44, DOTTED);
  uint8_t row = 0;
  auto drawRow = [&](uint8_t ch) {
    coord_t y = 11 + row * 7;
    drawChannelLabel(54, y, ch);
    int v = channelPercent(ch);
    lcdDrawText(LCD_W - 2, y, "%", RIGHT | SMLSIZE);
    lcdDrawNumber(lcdLastLeftPos, y, v, RIGHT | SMLSIZE);
    if (v > 0) lcdDrawChar(lcdLastLeftPos - 4, y, '+', SMLSIZE);
    row++;
  };
  drawRow(frontCh);
  if (rear >= 0) drawRow(rear);
  // then the channels picked for the Channels page
  for (uint8_t ch = 0; ch < MAX_OUTPUT_CHANNELS && row < 6; ch++) {
    if ((int)ch != frontCh && (int)ch != rear && carChannelShown(carSettings, ch + 1)) drawRow(ch);
  }

  // strip: steering D/R, 4WS mode, brake
  lcdDrawHorizontalLine(0, 55, LCD_W, DOTTED);
  ExpoData * br = activeExpoLine(CAR_INPUT_TH, -1);
  lcdDrawText(1, 58, "D/R", SMLSIZE);
  lcdDrawNumber(lcdNextPos + 3, 58, carSteerDr(), SMLSIZE);
  lcdDrawChar(lcdNextPos, 58, '%', SMLSIZE);

  const char * mode = "2WS";
  if (carChannelValid(carSettings.ws4Ch)) {
    mode = car4wsModeNames[carSettings.ws4Mode];
  } else if (rear >= 0) {
    if (abs(front) < 5)
      mode = "4WS";
    else if (abs(rearPct) < 5)
      mode = "FRONT";
    else if ((front > 0) == (rearPct > 0))
      mode = "CRAB";
    else
      mode = "COUNTER";
  }
  lcdDrawText(46, 58, mode, SMLSIZE);

  int brk = lineWeight(br);
  if (brk >= 0) brk = brk * carEffectiveSettings().thBrkRate / 100;
  lcdDrawText(LCD_W - 2, 58, "%", RIGHT | SMLSIZE);
  if (brk >= 0)
    lcdDrawNumber(lcdLastLeftPos, 58, brk, RIGHT | SMLSIZE);
  else
    lcdDrawText(lcdLastLeftPos, 58, "--", RIGHT | SMLSIZE);
  lcdDrawText(lcdLastLeftPos - 3, 58, "BRK", RIGHT | SMLSIZE);
}

// ---------------------------------------------------------------- channels page

// the channels picked in CAR SETUP > Channels page: up to 6 with room, 7 or
// 8 in closer rows with the small font (like EdgeTX's channel monitor), more
// in screens of 8 that the roller scrolls through. ENTER always opens the
// picker.
static uint8_t channelsScreen = 0;

static uint8_t shownChannels(uint8_t * list)
{
  uint8_t n = 0;
  for (uint8_t ch = 1; ch <= MAX_OUTPUT_CHANNELS; ch++)
    if (carChannelShown(carSettings, ch)) list[n++] = ch - 1;
  return n;
}

static uint8_t channelsScreens()
{
  const uint8_t n = carChannelsShownCount(carSettings);
  return n > 8 ? (n + 7) / 8 : 1;
}

void carChannelsPageEnter()
{
  pushMenu(menuCarChannelsPage);
}

bool carChannelsScroll(int8_t dir)
{
  const uint8_t screens = channelsScreens();
  if (channelsScreen >= screens) channelsScreen = 0;
  if (dir > 0 && channelsScreen + 1 < screens) {
    channelsScreen++;
    return true;
  }
  if (dir < 0 && channelsScreen > 0) {
    channelsScreen--;
    return true;
  }
  return false;   // past the first or last eight: the roller goes on to the next page
}

void carChannelsArrive(int8_t dir)
{
  channelsScreen = dir < 0 ? channelsScreens() - 1 : 0;
}

static void drawCarChannelsPage()
{
  uint8_t list[MAX_OUTPUT_CHANNELS];
  const uint8_t n = shownChannels(list);
  if (n == 0) {
    lcdDrawText(LCD_W / 2, 22, "No channels picked", CENTERED);
    lcdDrawText(LCD_W / 2, 36, "ENTER: pick channels", CENTERED | SMLSIZE);
    return;
  }
  const bool close = n > 6;
  const uint8_t perScreen = close ? 8 : 6;
  const uint8_t screens = (n + perScreen - 1) / perScreen;
  if (channelsScreen >= screens) channelsScreen = 0;
  const uint8_t first = channelsScreen * perScreen;
  const coord_t top = 11, pitch = close ? 6 : 9, barH = close ? 5 : 6;
  const LcdFlags font = close ? TINSIZE : SMLSIZE;
  const coord_t right = screens > 1 ? LCD_W - 4 : LCD_W - 2;   // room for the scrollbar

  for (uint8_t i = 0; i < perScreen && first + i < n; i++) {
    const uint8_t ch = list[first + i];
    const coord_t y = top + i * pitch;
    lcdDrawNumber(1, y, ch + 1, font);
    if (g_model.limitData[ch].name[0])
      lcdDrawSizedText(11, y, g_model.limitData[ch].name, sizeof(g_model.limitData[ch].name),
                       font);

    // centred bar: -100..+100 %
    const coord_t bx = 36, bw = 62, inner = bw - 2, mid = bx + 1 + inner / 2;
    const int val = limit(-100, calcRESXto100(channelOutputs[ch]), 100);
    lcdDrawRect(bx, y, bw, barH);
    const coord_t len = val * (inner / 2) / 100;
    if (len > 0)
      lcdDrawSolidFilledRect(mid, y + 1, len, barH - 2);
    else if (len < 0)
      lcdDrawSolidFilledRect(mid + len, y + 1, -len, barH - 2);
    lcdDrawSolidVerticalLine(mid, y - 1, barH + (close ? 1 : 2));

    lcdDrawNumber(right, y, val, RIGHT | font);
  }
  if (screens > 1) drawVerticalScrollbar(LCD_W - 1, 10, LCD_H - 10, first, n, perScreen);
}

// ---------------------------------------------------------------- entry

// ---------------------------------------------------------------- drift page

static void drawCarDriftPage()
{
  // the values the mixer uses now (knobs applied)
  const CarSettings & c = carEffectiveSettings();
  char buf[24];

  // gyro gain, big ("BUSY" when its channel is taken by another function)
  lcdDrawText(2, 12, "GYRO", SMLSIZE);
  if (carChannelValid(c.gyroCh) && !carChannelOwned(c, &c.gyroCh)) {
    lcdDrawText(2, 19, "BUSY", DBLSIZE);
  } else if (carChannelValid(c.gyroCh)) {
    const bool g2 = carGyroGain2(c);
    snprintf(buf, sizeof(buf), "%d", g2 ? c.gyroGain2 : c.gyroGain1);
    lcdDrawText(2, 19, buf, DBLSIZE);
    lcdDrawChar(lcdNextPos + 1, 26, '%', SMLSIZE);
    lcdDrawText(26, 12, g2 ? "G2" : "G1", SMLSIZE | INVERS);
  } else {
    lcdDrawText(2, 19, "--", DBLSIZE);
  }
  lcdDrawSolidVerticalLine(66, 11, 26);

  // steering expo, big (or the 5-point curve, which replaces it)
  if (c.stCurve) {
    lcdDrawText(71, 12, "ST CURVE", SMLSIZE);
    lcdDrawText(71, 19, "5-PT", DBLSIZE);
  } else {
    lcdDrawText(71, 12, "ST EXP", SMLSIZE);
    int ex = carSteerExpo();
    if (ex) snprintf(buf, sizeof(buf), "%+d", ex);
    else snprintf(buf, sizeof(buf), "0");
    lcdDrawText(71, 19, buf, DBLSIZE);
  }
  lcdDrawHorizontalLine(0, 38, LCD_W, DOTTED);

  drawCarTrim(44, "ST", ADC_MAIN_ST);
  lcdDrawHorizontalLine(0, 50, LCD_W, DOTTED);

  // strip: steering output (counter-steer shows as the opposite sign),
  // steering D/R, throttle output
  int stOut = carChannelValid(c.stCh) ? channelPercent(c.stCh - 1) : 0;
  int thOut = carChannelValid(c.thCh) ? channelPercent(c.thCh - 1) : 0;
  snprintf(buf, sizeof(buf), "ST %+d%%", stOut);
  lcdDrawText(1, 55, buf, SMLSIZE);
  snprintf(buf, sizeof(buf), "D/R %d%%", carSteerDr());
  lcdDrawText(46, 55, buf, SMLSIZE);
  snprintf(buf, sizeof(buf), "TH %d%%", thOut);
  lcdDrawText(LCD_W - 2, 55, buf, RIGHT | SMLSIZE);
}

// ---------------------------------------------------------------- laps page

// lap time in at most 6 characters: 17.105, then 1:51.4 from 100 s
static void formatLapShort(char * buf, size_t len, uint32_t ms)
{
  if (ms < 100000) carFormatLap(buf, ms);
  else snprintf(buf, len, "%u:%02u.%u", (unsigned)(ms / 60000), (unsigned)(ms / 1000 % 60), (unsigned)(ms / 100 % 10));
}

// difference in 0.01 s in at most 5 characters: +0.10, +21.4, +214
static void formatDeltaShort(char * buf, size_t len, int32_t d)
{
  char sign = d < 0 ? '-' : '+';
  int32_t a = abs(d);
  if (a < 1000) snprintf(buf, len, "%c%d.%02d", sign, (int)(a / 100), (int)(a % 100));
  else if (a < 10000) snprintf(buf, len, "%c%d.%d", sign, (int)(a / 100), (int)(a / 10 % 10));
  else snprintf(buf, len, "%c%d", sign, (int)min<int32_t>(a / 100, 9999));
}

static void drawCarLapsPage()
{
  char buf[16];
  const CarLapState & L = carLaps;

  // newest first, 6 rows, best lap inverted
  for (uint8_t r = 0; r < 6; r++) {
    coord_t y = 11 + r * 8;
    if (r >= L.count) {
      if (r == 0) {
        // nothing yet: why, as the lap source sees it
        const uint8_t src = carSettings.lapSrc;
        const bool easyLap = src != CAR_LAPS_BUTTON;
        const bool button = (src == CAR_LAPS_AUTO || src == CAR_LAPS_BUTTON) &&
                            (carSettings.lapSw != SWSRC_NONE || carKeyFor(CAR_KEY_LAP) >= 0);
        const char * text = "NO LAPS";
        if (carLapsNoLink()) text = "NO TRACKSIDE";
        else if (easyLap && L.seen) text = L.waiting ? "WAITING" : "NO LAPS";
        else if (easyLap && !button) text = src == CAR_LAPS_AUX ? "NO AUX LAPS" : "NO EASYLAP";
        lcdDrawText(2, y, text, SMLSIZE);
        if (carLapsNoLink()) lcdDrawText(2, y + 8, "trackside off?", SMLSIZE);
        else if (!L.seen && button) lcdDrawText(2, y + 8, "lap key: start", SMLSIZE);
        else if (src == CAR_LAPS_BUTTON) lcdDrawText(2, y + 8, "no lap key set", SMLSIZE);
        else if (!L.seen && src == CAR_LAPS_AUX) lcdDrawText(2, y + 8, carLapInputText(), SMLSIZE);
      }
      break;
    }
    const CarLap & lap = L.laps[L.count - 1 - r];
    snprintf(buf, sizeof(buf), "%u", (unsigned)lap.number);
    lcdDrawText(16, y, buf, RIGHT | SMLSIZE);
    formatLapShort(buf, sizeof(buf), lap.ms);
    lcdDrawText(20, y, buf, (lap.number == L.bestLap && lap.ms == L.bestMs) ? SMLSIZE | INVERS : SMLSIZE);
    if (carSettings.lapTarget > 0) {
      formatDeltaShort(buf, sizeof(buf), (int32_t)(lap.ms / 10) - carSettings.lapTarget);
      lcdDrawText(72, y, buf, RIGHT | SMLSIZE);
    }
  }

  lcdDrawSolidVerticalLine(75, 11, 52);
  lcdDrawText(79, 11, "BEST", SMLSIZE);
  if (L.bestMs) {
    snprintf(buf, sizeof(buf), "L%u", (unsigned)L.bestLap);
    lcdDrawText(LCD_W - 2, 11, buf, RIGHT | SMLSIZE);
    carFormatLap(buf, L.bestMs);
    lcdDrawText(79, 18, buf, SMLSIZE);
  } else {
    lcdDrawText(79, 18, "--.---", SMLSIZE);
  }
  lcdDrawText(79, 27, "AVG", SMLSIZE);
  if (L.received) {
    snprintf(buf, sizeof(buf), "of %u", (unsigned)L.total);
    lcdDrawText(LCD_W - 2, 27, buf, RIGHT | SMLSIZE);
    carFormatLap(buf, L.sumMs / L.received);
    lcdDrawText(79, 34, buf, SMLSIZE);
  } else {
    lcdDrawText(79, 34, "--.---", SMLSIZE);
  }
  if (carLapsNoLink() && L.count) {
    // the AUX port's ESP32 hears no trackside: laps can't come in
    lcdDrawText(79, 43, "NO LINK", SMLSIZE | INVERS | BLINK);
  } else if (L.missed) {
    // lap messages lost on the way: the run has gaps
    snprintf(buf, sizeof(buf), "%u MISSED", (unsigned)L.missed);
    lcdDrawText(79, 43, buf, SMLSIZE | INVERS);
  } else if (carSettings.lapTarget > 0) {
    snprintf(buf, sizeof(buf), "T %d.%02d", carSettings.lapTarget / 100, carSettings.lapTarget % 100);
    lcdDrawText(79, 43, buf, SMLSIZE);
  }
  // the chassis setup in use (Chassis Setup tool), else the voice state
  const char * setup = carSetupName();
  if (carLapsMuted()) lcdDrawText(79, 50, "MUTED", SMLSIZE | INVERS);
  else if (setup[0]) lcdDrawSizedText(79, 50, setup, 12, SMLSIZE);
  else lcdDrawText(79, 50, "VOICE ON", SMLSIZE);
  lcdDrawText(79, 57, "ENTER:menu", SMLSIZE);
}

// ---------------------------------------------------------------- telemetry page

// one box of the telemetry grid: label and highest value on top, the value
static void drawTelemBox(coord_t x, coord_t y, const char * label, const char * value,
                         const char * maxText, bool alarm)
{
  lcdDrawText(x + 2, y + 1, label, SMLSIZE);
  if (maxText && maxText[0]) lcdDrawText(x + 62, y + 1, maxText, SMLSIZE | RIGHT);
  lcdDrawText(x + 2, y + 8, value, alarm ? INVERS | BLINK : 0);
}

static void sensorLabel(char * buf, size_t len, int8_t idx, const char * fallback)
{
  if (idx < 0) {
    snprintf(buf, len, "%s", fallback);
    return;
  }
  snprintf(buf, len, "%.*s", TELEM_LABEL_LEN, g_model.telemetrySensors[idx].label);
}

static void drawCarTelemetryPage()
{
  const CarTelemetry & t = carTelemetry();
  char label[16], value[24], maxText[24];
  lcdDrawSolidVerticalLine(64, 10, 54, DOTTED);
  lcdDrawHorizontalLine(0, 28, LCD_W, DOTTED);
  lcdDrawHorizontalLine(0, 46, LCD_W, DOTTED);

  // temperatures (the first two temperature sensors)
  for (int k = 0; k < 2; k++) {
    sensorLabel(label, sizeof(label), t.tempIdx[k], k ? "TEMP 2" : "TEMP 1");
    if (t.tempIdx[k] >= 0)
      snprintf(value, sizeof(value), "%d.%dC", t.temp10[k] / 10, abs(t.temp10[k] % 10));
    else
      snprintf(value, sizeof(value), "---");
    maxText[0] = '\0';
    if (k == 0 && t.maxTemp10 != INT16_MIN) snprintf(maxText, sizeof(maxText), "max %d", t.maxTemp10 / 10);
    bool hot = carSettings.tempAlarm && t.tempIdx[k] >= 0 && t.temp10[k] >= carSettings.tempAlarm * 10;
    drawTelemBox(k * 64, 10, label, value, maxText, hot);
  }

  // motor rpm and speed (sensor, or from the rpm and the gearing)
  sensorLabel(label, sizeof(label), t.rpmIdx, "RPM");
  if (t.rpm >= 0) snprintf(value, sizeof(value), "%ld", (long)t.rpm);
  else snprintf(value, sizeof(value), "---");
  maxText[0] = '\0';
  if (t.maxRpm > 0) snprintf(maxText, sizeof(maxText), "%ldk", (long)(t.maxRpm / 1000));
  drawTelemBox(0, 28, label, value, maxText, false);

  const bool mph = g_eeGeneral.imperial;
  auto speedText = [mph](char * b, size_t n, int32_t s10) {
    if (mph) s10 = s10 * 1000 / 1609;
    snprintf(b, n, "%ld.%ld%s", (long)(s10 / 10), (long)(s10 % 10), mph ? "mph" : "km/h");
  };
  snprintf(label, sizeof(label), "%s", t.speedFromRpm ? "SPEED*" : "SPEED");
  if (t.speed10 >= 0) speedText(value, sizeof(value), t.speed10);
  else snprintf(value, sizeof(value), "---");
  maxText[0] = '\0';
  if (t.maxSpeed10 > 0) snprintf(maxText, sizeof(maxText), "%ld", (long)((mph ? t.maxSpeed10 * 1000 / 1609 : t.maxSpeed10) / 10));
  drawTelemBox(64, 28, label, value, maxText, false);

  // current and capacity used
  sensorLabel(label, sizeof(label), t.currIdx, "CURR");
  if (t.current10 >= 0) snprintf(value, sizeof(value), "%ld.%ldA", (long)(t.current10 / 10), (long)(t.current10 % 10));
  else snprintf(value, sizeof(value), "---");
  maxText[0] = '\0';
  if (t.maxCurrent10 > 0) snprintf(maxText, sizeof(maxText), "max %ld", (long)(t.maxCurrent10 / 10));
  drawTelemBox(0, 46, label, value, maxText, false);

  sensorLabel(label, sizeof(label), t.usedIdx, "USED");
  if (t.used >= 0) snprintf(value, sizeof(value), "%ldmAh", (long)t.used);
  else snprintf(value, sizeof(value), "---");
  drawTelemBox(64, 46, label, value, nullptr, false);
}

// ---------------------------------------------------------------- run summary

static void drawSummaryLine(coord_t y, const char * label, const char * value, LcdFlags flags = 0)
{
  lcdDrawText(1, y, label);
  lcdDrawText(LCD_W - 1, y, value, RIGHT | flags);
}

void menuCarRunSummary(event_t event)
{
  if (event == EVT_KEY_BREAK(KEY_EXIT) || event == EVT_KEY_BREAK(KEY_ENTER)) {
    killEvents(event);
    popMenu();
    return;
  }

  CarRunSummary r;
  carRunSummaryGet(r);
  char buf[40];

  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  const char * setup = carSetupName();
  lcdDrawText(1, 0, setup[0] ? "RUN" : "RUN SUMMARY", INVERS);
  if (setup[0]) lcdDrawSizedText(LCD_W - 1, 0, setup, 14, INVERS | RIGHT);
  if (!r.valid) {
    lcdDrawText(LCD_W / 2, 28, "No run yet", CENTERED);
    return;
  }

  // laps (lost ones), run time
  if (r.missed) snprintf(buf, sizeof(buf), "%u (%u lost)", (unsigned)r.total, (unsigned)r.missed);
  else snprintf(buf, sizeof(buf), "%u", (unsigned)r.total);
  lcdDrawText(1, 9, "Laps");
  lcdDrawText(30, 9, buf);
  snprintf(buf, sizeof(buf), "%u:%02u", (unsigned)(r.durationMs / 60000), (unsigned)(r.durationMs / 1000 % 60));
  lcdDrawText(LCD_W - 1, 9, buf, RIGHT);

  if (r.bestMs) {
    char t[16];
    carFormatLap(t, r.bestMs);
    snprintf(buf, sizeof(buf), "%s L%u", t, (unsigned)r.bestLap);
    drawSummaryLine(18, "Best", buf);
    carFormatLap(buf, r.avgMs);
    drawSummaryLine(27, "Average", buf);
  } else {
    drawSummaryLine(18, "Best", "--.---");
    drawSummaryLine(27, "Average", "--.---");
  }

  if (r.minCv >= 0) {
    int cells = carCellCount();
    if (cells > 0)
      snprintf(buf, sizeof(buf), "%d.%02dV %d.%02d/c", (int)(r.minCv / 100), (int)(r.minCv % 100),
               (int)(r.minCv / cells / 100), (int)(r.minCv / cells % 100));
    else
      snprintf(buf, sizeof(buf), "%d.%02dV", (int)(r.minCv / 100), (int)(r.minCv % 100));
  } else {
    snprintf(buf, sizeof(buf), "---");
  }
  drawSummaryLine(36, "Batt min", buf);

  if (r.maxTemp10 != INT32_MIN)
    snprintf(buf, sizeof(buf), "%s%d.%dC", r.maxTemp10 < 0 ? "-" : "", (int)(abs(r.maxTemp10) / 10), (int)(abs(r.maxTemp10) % 10));
  else
    snprintf(buf, sizeof(buf), "---");
  drawSummaryLine(45, "Temp max", buf);

  if (r.topSpeed10 >= 0) {
    if (g_eeGeneral.imperial) {
      int32_t mph = r.topSpeed10 * 1000 / 1609;
      snprintf(buf, sizeof(buf), "%d.%dmph", (int)(mph / 10), (int)(mph % 10));
    } else {
      snprintf(buf, sizeof(buf), "%d.%dkm/h", (int)(r.topSpeed10 / 10), (int)(r.topSpeed10 % 10));
    }
  } else {
    snprintf(buf, sizeof(buf), "---");
  }
  drawSummaryLine(54, "Top speed", buf);
}

// ---------------------------------------------------------------- all laps

void menuCarAllLaps(event_t event)
{
  const CarLapState & L = carLaps;
  static uint8_t tab[HEADER_LINE + CAR_MAX_LAPS + 1];
  const uint8_t rows = L.count ? L.count : 1;
  check(event, 0, nullptr, 0, tab, HEADER_LINE + rows - 1, HEADER_LINE + rows);

  char buf[24];
  lcdDrawSolidFilledRect(0, 0, LCD_W, FH - 1);
  if (L.missed) snprintf(buf, sizeof(buf), "LAPS %u (%u lost)", (unsigned)L.total, (unsigned)L.missed);
  else snprintf(buf, sizeof(buf), "LAPS %u", (unsigned)L.total);
  lcdDrawText(1, 0, buf, INVERS);
  if (L.bestMs) {
    carFormatLap(buf, L.bestMs);
    lcdDrawText(LCD_W - 1, 0, buf, INVERS | RIGHT);
  }
  if (!L.count) {
    lcdDrawText(LCD_W / 2, 28, "No laps yet", CENTERED);
    return;
  }

  // newest first; columns: lap, time, vs best, vs target
  lcdDrawText(1, 9, "LAP", SMLSIZE);
  lcdDrawText(52, 9, "TIME", SMLSIZE | RIGHT);
  lcdDrawText(88, 9, "+BEST", SMLSIZE | RIGHT);
  if (carSettings.lapTarget) lcdDrawText(LCD_W - 1, 9, "+TGT", SMLSIZE | RIGHT);
  const int sub = menuVerticalPosition - HEADER_LINE;
  for (uint8_t i = 0; i < 6; i++) {
    int k = i + menuVerticalOffset;
    if (k >= L.count) break;
    const CarLap & lap = L.laps[L.count - 1 - k];
    coord_t y = 17 + i * 8;
    LcdFlags attr = (sub == k) ? INVERS : 0;
    snprintf(buf, sizeof(buf), "%u", (unsigned)lap.number);
    lcdDrawText(1, y, buf, SMLSIZE | attr);
    carFormatLap(buf, lap.ms);
    bool best = lap.ms == L.bestMs;
    lcdDrawText(52, y, buf, SMLSIZE | RIGHT | (best ? INVERS : 0));
    int32_t d = (int32_t)(lap.ms - L.bestMs) / 10;
    snprintf(buf, sizeof(buf), best ? "best" : "+%d.%02d", (int)(d / 100), (int)(d % 100));
    lcdDrawText(88, y, buf, SMLSIZE | RIGHT);
    if (carSettings.lapTarget) {
      int32_t t = (int32_t)(lap.ms / 10) - carSettings.lapTarget;
      snprintf(buf, sizeof(buf), "%c%d.%02d", t < 0 ? '-' : '+', (int)(abs(t) / 100), (int)(abs(t) % 100));
      lcdDrawText(LCD_W - 1, y, buf, SMLSIZE | RIGHT);
    }
  }
}

// ---------------------------------------------------------------- racing lock

// Racing mode locks the menus. When it comes on while a menu, a popup menu
// or a Lua tool is open, they close and the Drive page shows, so nothing is
// left to edit. The run summary only shows: it may stay.
void carRacingLockMenus()
{
  if (!carRacingMode()) return;
  bool lua = false;
#if defined(LUA)
  lua = scriptInternalData[0].reference == SCRIPT_STANDALONE;
#endif
  const bool menus = menuLevel > 0 && !(menuLevel == 1 && menuHandlers[1] == menuCarRunSummary);
  if (!menus && !lua && popupMenuItemsCount == 0) return;

#if defined(LUA)
  if (lua) {                          // as a long EXIT does
    luaEmptyEventBuffer();
    luaState = INTERPRETER_RELOAD_PERMANENT_SCRIPTS;
  }
#endif
  CLEAR_POPUP();                      // popup menus and the menus' questions
  warningResult = 0;
  s_editMode = 0;
  if (menus)
    while (menuLevel > 0) popMenu();
  killAllEvents();
  carShowPopup("RACING MODE", "LOCKED");
}

// ---------------------------------------------------------------- popup

// passing feedback (a trim key, a knob, a lap, a profile change): a strip
// over the bottom line for 2 s, so the page stays readable
static void drawCarFeedback()
{
  if (!carPopupActive()) return;
  const coord_t y = LCD_H - 10;
  lcdDrawFilledRect(0, y, LCD_W, 10, SOLID, ERASE);
  lcdDrawSolidHorizontalLine(0, y, LCD_W);
  lcdDrawText(1, y + 2, carPopupLabel());
  lcdDrawText(LCD_W - 1, y + 2, carPopupValue(), RIGHT);
}

// ---------------------------------------------------------------- entry

void drawCarMainView(uint8_t page)
{
  const uint8_t type = g_model.carType;
  drawCarTopLine(page, type != CAR_TYPE_BASH || page != CAR_VIEW_DRIVE);
  if (page == CAR_VIEW_CHANNELS) {
    drawCarChannelsPage();
  } else if (page == CAR_VIEW_LAPS) {
    drawCarLapsPage();
  } else if (page == CAR_VIEW_TELEMETRY) {
    drawCarTelemetryPage();
  } else {
    switch (type) {
      case CAR_TYPE_BASH:
        drawCarBashPage();
        break;
      case CAR_TYPE_CRAWLER:
        drawCarCrawlerPage();
        break;
      case CAR_TYPE_DRIFT:
        drawCarDriftPage();
        break;
      default:
        drawCarRacePage();
        break;
    }
  }
  drawCarFeedback();
}

#endif  // CAR_FORK
