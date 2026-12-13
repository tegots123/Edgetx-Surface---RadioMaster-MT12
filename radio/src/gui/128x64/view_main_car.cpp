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

// edgetx-car: driving screens for the RadioMaster MT12 (128x64).
//
//  Page 1 "Drive":    top line, race timer + lap block, ST/TH trims,
//                     steering D/R, steering expo and brake.
//  Page 2 "Channels": what the car receives, with channel names.
//
// Only built when CAR_FORK is defined.

#include "edgetx.h"
#include "hal/adc_driver.h"
#include "hal/key_driver.h"
#include "input_mapping.h"
#include "telemetry/sensor_names.h"
#include "view_main_car.h"

#if defined(CAR_FORK)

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

// Trim index driving a given surface control (ST or TH).
static uint8_t trimIndexFor(uint8_t control)
{
  for (uint8_t i = 0; i < keysGetMaxTrims(); i++) {
    if (inputMappingConvertMode(i) == control) return i;
  }
  return control;
}

// Telemetry sensor slot whose label is 'label', or -1.
static int findSensor(const char * label)
{
  for (int i = 0; i < MAX_TELEMETRY_SENSORS; i++) {
    const TelemetrySensor & s = g_model.telemetrySensors[i];
    if (s.isAvailable() && strncmp(s.label, label, TELEM_LABEL_LEN) == 0)
      return i;
  }
  return -1;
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

static void drawCarVoltage(coord_t xr, coord_t y)  // car battery, from RxBt
{
  int idx = findSensor(STR_SENSOR_BATT);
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

static void drawCarTopLine(uint8_t page)
{
  // model name, first 5 characters (the rest of the line is busy)
  if (g_model.header.name[0]) {
    lcdDrawSizedText(1, 1, g_model.header.name, 5);
  } else {
    lcdDrawText(1, 1, "MOD");
    lcdDrawNumber(lcdNextPos, 1, g_eeGeneral.currModel + 1, LEADING0, 2);
  }

#if defined(RTCLOCK)
  if (rtcIsValid()) drawRtcTime(33, 1, LEFT | TIMEBLINK);
#endif

  drawCarVoltage(80, 1);
  drawCarLinkBars(88, 1);
  drawCarBattery(101, 2);

  for (uint8_t i = 0; i < CAR_VIEW_COUNT; i++) {
    if (i == page)
      lcdDrawSolidFilledRect(119 + i * 4, 3, 3, 3);
    else
      lcdDrawPoint(120 + i * 4, 4);
  }
  lcdDrawSolidHorizontalLine(0, 9, LCD_W);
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

static void drawLapLine(coord_t y, const char * label, const char * value)
{
  lcdDrawText(80, y, label, SMLSIZE);
  lcdDrawText(LCD_W - 2, y, value, RIGHT | SMLSIZE);
}

static void drawCarDrivePage()
{
  // race timer (Timer 1)
  drawTimer(2, 12, timersStates[0].val, DBLSIZE);

  // drive mode name under the timer, only when the model uses drive modes
  if (modelUsesDriveModes()) {
    const FlightModeData & fm = g_model.flightModeData[mixerCurrentFlightMode];
    if (fm.name[0]) {
      lcdDrawSizedText(3, 30, fm.name, sizeof(fm.name), SMLSIZE | INVERS);
    } else {
      lcdDrawText(3, 30, "DM", SMLSIZE | INVERS);
      lcdDrawNumber(lcdNextPos, 30, mixerCurrentFlightMode, SMLSIZE | INVERS);
    }
  }

  // lap block: filled by EasyLap in a later step
  lcdDrawSolidVerticalLine(76, 11, 25);
  drawLapLine(12, "LAST", "--.---");
  drawLapLine(20, "BEST", "--.---");
  drawLapLine(28, "LAP", "--");
  lcdDrawHorizontalLine(0, 37, LCD_W, DOTTED);

  drawCarTrim(42, "ST", ADC_MAIN_ST);
  drawCarTrim(50, "TH", ADC_MAIN_TH);
  lcdDrawHorizontalLine(0, 56, LCD_W, DOTTED);

  // rates strip: steering dual rate, steering expo, brake
  ExpoData * st = activeExpoLine(CAR_INPUT_ST, +1);
  ExpoData * br = activeExpoLine(CAR_INPUT_TH, -1);

  lcdDrawText(1, 58, "D/R", SMLSIZE);
  int dr = lineWeight(st);
  if (dr >= 0) {
    lcdDrawNumber(lcdNextPos + 3, 58, dr, SMLSIZE);
    lcdDrawChar(lcdNextPos, 58, '%', SMLSIZE);
  } else {
    lcdDrawText(lcdNextPos + 3, 58, "--", SMLSIZE);
  }

  lcdDrawText(46, 58, "EXP", SMLSIZE);
  if (st && st->curve.type == CURVE_REF_EXPO && st->curve.value) {
    int ex = getSourceNumFieldValue(st->curve.value, -100, 100) / 10;
    if (ex > 0) lcdDrawChar(lcdNextPos + 3, 58, '+', SMLSIZE);
    lcdDrawNumber(lcdNextPos + (ex > 0 ? 0 : 3), 58, ex, SMLSIZE);
    lcdDrawChar(lcdNextPos, 58, '%', SMLSIZE);
  } else if (st && st->curve.value) {
    lcdDrawText(lcdNextPos + 3, 58, "CRV", SMLSIZE);  // a curve, not expo
  } else {
    lcdDrawText(lcdNextPos + 3, 58, "0%", SMLSIZE);
  }

  int brk = lineWeight(br);
  lcdDrawText(LCD_W - 2, 58, "%", RIGHT | SMLSIZE);
  if (brk >= 0)
    lcdDrawNumber(lcdLastLeftPos, 58, brk, RIGHT | SMLSIZE);
  else
    lcdDrawText(lcdLastLeftPos, 58, "--", RIGHT | SMLSIZE);
  lcdDrawText(lcdLastLeftPos - 3, 58, "BRK", RIGHT | SMLSIZE);
}

// ---------------------------------------------------------------- page 2

static void drawCarChannelsPage()
{
  const uint8_t rows = min<uint8_t>(6, MAX_OUTPUT_CHANNELS);
  for (uint8_t i = 0; i < rows; i++) {
    coord_t y = 11 + i * 9;
    lcdDrawNumber(1, y, i + 1, SMLSIZE);
    if (g_model.limitData[i].name[0])
      lcdDrawSizedText(8, y, g_model.limitData[i].name,
                       sizeof(g_model.limitData[i].name), SMLSIZE);

    // centred bar: -100..+100 %
    const coord_t bx = 36, bw = 62, inner = bw - 2, mid = bx + 1 + inner / 2;
    int val = limit(-100, calcRESXto100(channelOutputs[i]), 100);
    lcdDrawRect(bx, y, bw, 6);
    coord_t n = val * (inner / 2) / 100;
    if (n > 0)
      lcdDrawSolidFilledRect(mid, y + 1, n, 4);
    else if (n < 0)
      lcdDrawSolidFilledRect(mid + n, y + 1, -n, 4);
    lcdDrawSolidVerticalLine(mid, y - 1, 8);

    lcdDrawNumber(LCD_W - 2, y, val, RIGHT | SMLSIZE);
  }
}

// ---------------------------------------------------------------- entry

void drawCarMainView(uint8_t page)
{
  drawCarTopLine(page);
  if (page == CAR_VIEW_CHANNELS)
    drawCarChannelsPage();
  else
    drawCarDrivePage();
}

#endif  // CAR_FORK
