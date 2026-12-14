/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

// edgetx-car: CAR SETUP page of the model menu (MT12, CAR_FORK only).
// One scrolling list, grouped by function. Values live in carSettings
// (saved in the model file as User Data "car"); ST D/R and ST expo edit the
// active steering input line directly.

#include "edgetx.h"
#include "car/car.h"
#include "view_main_car.h"

#if defined(CAR_FORK)

extern int32_t getSourceNumFieldValue(int16_t val, int16_t min, int16_t max);

#define CAR_COL2 (14 * FW)

enum CarRowType : uint8_t {
  ROW_HEADER,   // section title, not selectable
  ROW_NUM,      // number, optional zero text, optional decimals (prec)
  ROW_CH,       // output channel (0 = OFF when allowed)
  ROW_SW,       // switch (--- = none)
  ROW_ONOFF,    // 0/1
  ROW_CHOICE,   // text choice
  ROW_ST_DR,    // active steering line weight
  ROW_ST_EXPO,  // active steering line expo
  ROW_TEMPLATE, // apply car-type template
};

struct CarRow {
  CarRowType type;
  const char * label;
  int16_t * field;
  int16_t min, max;
  uint8_t prec;               // 0, 1 (x.x) or 2 (x.xx)
  const char * unit;          // drawn after the value
  const char * zero;          // text for 0 (OFF ...), or null
  const char * const * names; // ROW_CHOICE
};

#define C(f) &carSettings.f
static const CarRow carRows[] = {
  {ROW_HEADER, "STEERING"},
  {ROW_CH,     "Steering ch", C(stCh), 1, 16},
  {ROW_ST_DR,  "Dual rate"},
  {ROW_ST_EXPO,"Expo"},
  {ROW_NUM,    "Left end", C(stLeft), 0, 100, 0, "%"},
  {ROW_NUM,    "Right end", C(stRight), 0, 100, 0, "%"},
  {ROW_NUM,    "Turn speed", C(stTurnSpd), 0, 100, 2, "s", "OFF"},
  {ROW_NUM,    "Return speed", C(stRetSpd), 0, 100, 2, "s", "OFF"},

  {ROW_HEADER, "THROTTLE"},
  {ROW_CH,     "Throttle ch", C(thCh), 1, 16},
  {ROW_NUM,    "Fwd rate", C(thFwdRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Brake rate", C(thBrkRate), 0, 100, 0, "%"},
  {ROW_NUM,    "Fwd expo", C(thFwdExpo), -100, 100, 0, "%"},
  {ROW_NUM,    "Brake expo", C(thBrkExpo), -100, 100, 0, "%"},
  {ROW_NUM,    "Punch", C(thPunch), 0, 30, 0, "%", "OFF"},
  {ROW_NUM,    "Neutral brake", C(thNeutBrk), 0, 50, 0, "%", "OFF"},
  {ROW_SW,     " NB switch", C(thNeutSw)},
  {ROW_NUM,    "Idle up", C(thIdleUp), 0, 50, 0, "%", "OFF"},
  {ROW_SW,     " Idle switch", C(thIdleSw)},
  {ROW_SW,     "Engine cut sw", C(thCutSw)},
  {ROW_NUM,    " Cut position", C(thCutPos), -100, 0, 0, "%"},
  {ROW_NUM,    "Launch limit", C(thLaunch), 0, 100, 0, "%", "OFF"},
  {ROW_SW,     " Launch sw", C(thLaunchSw)},

  {ROW_HEADER, "ABS"},
  {ROW_ONOFF,  "ABS", C(absOn), 0, 1},
  {ROW_SW,     " Switch", C(absSw)},
  {ROW_NUM,    " Trigger point", C(absPoint), 0, 100, 0, "%"},
  {ROW_NUM,    " Release", C(absRelease), 0, 100, 0, "%"},
  {ROW_NUM,    " Pulse rate", C(absRate), 1, 30, 0, "Hz"},
  {ROW_NUM,    " Duty", C(absDuty), 10, 90, 0, "%"},
  {ROW_NUM,    " Start delay", C(absDelay), 0, 100, 2, "s"},

  {ROW_HEADER, "TRACTION"},
  {ROW_ONOFF,  "Traction", C(tcOn), 0, 1},
  {ROW_SW,     " Switch", C(tcSw)},
  {ROW_CHOICE, " Mode", C(tcMode), 0, 1, 0, nullptr, nullptr, nullptr},
  {ROW_NUM,    " Trigger point", C(tcPoint), 0, 100, 0, "%"},
  {ROW_NUM,    " Cut", C(tcCut), 0, 100, 0, "%"},
  {ROW_NUM,    " Pulse rate", C(tcRate), 1, 30, 0, "Hz"},
  {ROW_NUM,    " Duty", C(tcDuty), 10, 90, 0, "%"},
  {ROW_NUM,    " Rise time", C(tcRise), 1, 200, 2, "s"},

  {ROW_HEADER, "4WS"},
  {ROW_CH,     "Rear steer ch", C(ws4Ch), 0, 16},
  {ROW_CHOICE, " Mode", C(ws4Mode), 0, 3, 0, nullptr, nullptr, car4wsModeNames},
  {ROW_NUM,    " Rear rate", C(ws4Rate), 0, 100, 0, "%"},

  {ROW_HEADER, "DUAL ESC"},
  {ROW_CH,     "Front ESC ch", C(escCh), 0, 16},
  {ROW_CHOICE, " Mode", C(escMode), 0, 2, 0, nullptr, nullptr, carEscModeNames},
  {ROW_NUM,    " Front rate", C(escRate), 0, 100, 0, "%"},

  {ROW_HEADER, "GYRO"},
  {ROW_CH,     "Gyro gain ch", C(gyroCh), 0, 16},
  {ROW_NUM,    " Gain 1", C(gyroGain1), 0, 100, 0, "%"},
  {ROW_NUM,    " Gain 2", C(gyroGain2), 0, 100, 0, "%"},
  {ROW_SW,     " Gain 2 sw", C(gyroSw)},

  {ROW_HEADER, "BRAKE MIX"},
  {ROW_CH,     "Brake ch", C(bmixCh), 0, 16},
  {ROW_NUM,    " Rate", C(bmixRate), -100, 100, 0, "%"},

  {ROW_HEADER, "TRACK KEYS"},
  {ROW_CHOICE, "T1", C(key1), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T2", C(key2), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T3", C(key3), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T4", C(key4), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},
  {ROW_CHOICE, "T5", C(key5), 0, CAR_KEY_COUNT - 1, 0, nullptr, nullptr, carKeyNames},

  {ROW_HEADER, "LAPS"},
  {ROW_NUM,    "Lap target", C(lapTarget), 0, 9999, 2, "s", "OFF"},
  {ROW_ONOFF,  "Lap voice", C(lapVoice), 0, 1},
  {ROW_ONOFF,  "Lap beeps", C(lapBeep), 0, 1},

  {ROW_HEADER, "RACING / ALARMS"},
  {ROW_SW,     "Racing mode sw", C(raceSw)},
  {ROW_NUM,    "Car batt low", C(voltAlarm), 0, 250, 1, "V", "OFF"},

  {ROW_HEADER, "TEMPLATE"},
  {ROW_TEMPLATE, "Apply car type"},
};
#undef C

static const char * const tcModeNames[] = {"Pulse", "Ramp"};

#define CAR_ROWS ((int)DIM(carRows))

// ---------------------------------------------------------------- template

static void setChannelName(uint8_t ch, const char * name)
{
  if (ch >= MAX_OUTPUT_CHANNELS) return;
  char * dst = g_model.limitData[ch].name;
  memset(dst, 0, sizeof(g_model.limitData[ch].name));
  strncpy(dst, name, sizeof(g_model.limitData[ch].name));
}

// Names the channels and sets the presets for the model's car type.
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
}

// ---------------------------------------------------------------- drawing helpers

static void drawValue(coord_t y, int v, const CarRow & r, LcdFlags attr)
{
  if (r.zero && v == 0) {
    lcdDrawText(CAR_COL2, y, r.zero, attr);
    return;
  }
  LcdFlags f = LEFT | attr;
  if (r.prec == 1) f |= PREC1;
  if (r.prec == 2) f |= PREC2;
  lcdDrawNumber(CAR_COL2, y, v, f);
  if (r.unit) lcdDrawText(lcdNextPos, y, r.unit);
}

static int16_t editRow(const CarRow & r, coord_t y, LcdFlags attr, event_t event)
{
  int v = *r.field;
  switch (r.type) {
    case ROW_NUM:
      lcdDrawText(0, y, r.label);
      drawValue(y, v, r, attr);
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, r.max);
      break;

    case ROW_CH:
      lcdDrawText(0, y, r.label);
      if (v == 0) {
        lcdDrawText(CAR_COL2, y, "OFF", attr);
      } else {
        lcdDrawText(CAR_COL2, y, "CH", attr);
        lcdDrawNumber(lcdNextPos, y, v, attr);
      }
      if (attr & INVERS) CHECK_INCDEC_MODELVAR(event, v, r.min, min<int>(r.max, MAX_OUTPUT_CHANNELS));
      break;

    case ROW_SW:
      lcdDrawText(0, y, r.label);
      drawSwitch(CAR_COL2, y, v, attr);
      if (attr & INVERS)
        CHECK_INCDEC_MODELSWITCH(event, v, SWSRC_FIRST_IN_MIXES, SWSRC_LAST_IN_MIXES,
                                 isSwitchAvailableInMixes);
      break;

    case ROW_ONOFF:
      v = editCheckBox(v, CAR_COL2, y, r.label, attr, event);
      break;

    case ROW_CHOICE:
      v = editChoice(CAR_COL2, y, r.label, r.names ? r.names : tcModeNames, v,
                     r.min, r.max, attr, event);
      break;

    default:
      break;
  }
  return (int16_t)v;
}

static void editSteeringLine(const CarRow & r, coord_t y, LcdFlags attr, event_t event)
{
  lcdDrawText(0, y, r.label);
  ExpoData * ed = carActiveExpoLine(0, +1);
  if (!ed) {
    lcdDrawText(CAR_COL2, y, "no line", attr);
    return;
  }

  if (r.type == ROW_ST_DR) {
    SourceNumVal w;
    w.rawValue = ed->weight;
    if (w.isSource) {
      lcdDrawText(CAR_COL2, y, "source", attr);
      return;
    }
    int v = w.value;
    lcdDrawNumber(CAR_COL2, y, v, LEFT | attr);
    lcdDrawChar(lcdNextPos, y, '%');
    if (attr & INVERS) {
      CHECK_INCDEC_MODELVAR(event, v, 0, 100);
      if (v != w.value) {
        w.value = v;
        ed->weight = w.rawValue;
      }
    }
    return;
  }

  // expo
  if (ed->curve.type != CURVE_REF_EXPO && ed->curve.value != 0) {
    lcdDrawText(CAR_COL2, y, "curve", attr);
    return;
  }
  SourceNumVal e;
  e.rawValue = ed->curve.value;
  if (e.isSource) {
    lcdDrawText(CAR_COL2, y, "source", attr);
    return;
  }
  int v = e.value;
  lcdDrawNumber(CAR_COL2, y, v, LEFT | attr);
  lcdDrawChar(lcdNextPos, y, '%');
  if (attr & INVERS) {
    CHECK_INCDEC_MODELVAR(event, v, -100, 100);
    if (v != e.value) {
      e.value = v;
      ed->curve.type = CURVE_REF_EXPO;
      ed->curve.value = e.rawValue;
    }
  }
}

// ---------------------------------------------------------------- menu

void menuModelCarSetup(event_t event)
{
  static uint8_t mstate_tab[HEADER_LINE + CAR_ROWS];
  static bool tabReady = false;
  static bool templateArmed = false;

  if (!tabReady) {
    uint8_t n = 0;
    for (int i = 0; i < HEADER_LINE; i++) mstate_tab[n++] = 0;
    for (int i = 0; i < CAR_ROWS; i++)
      mstate_tab[n++] = (carRows[i].type == ROW_HEADER) ? READONLY_ROW : 0;
    tabReady = true;
  }

  MENU_CHECK(menuTabModel, MENU_MODEL_CAR_SETUP, HEADER_LINE + CAR_ROWS);
  title("CAR SETUP");

  if (event == EVT_ENTRY) templateArmed = false;

  int sub = menuVerticalPosition - HEADER_LINE;
  coord_t y = MENU_HEADER_HEIGHT + 1;

  for (uint8_t i = 0; i < NUM_BODY_LINES; i++) {
    int k = i + menuVerticalOffset;
    if (k >= CAR_ROWS) break;
    const CarRow & r = carRows[k];
    LcdFlags blink = (s_editMode > 0 ? BLINK | INVERS : INVERS);
    LcdFlags attr = (sub == k ? blink : 0);

    switch (r.type) {
      case ROW_HEADER:
        lcdDrawText(0, y, r.label, BOLD);
        break;

      case ROW_ST_DR:
      case ROW_ST_EXPO:
        editSteeringLine(r, y, attr, event);
        break;

      case ROW_TEMPLATE:
        lcdDrawText(0, y, r.label);
        lcdDrawText(CAR_COL2, y, templateArmed ? "SURE?" : carTypeNames[g_model.carType],
                    attr | (templateArmed ? BLINK : 0));
        if (sub == k && event == EVT_KEY_BREAK(KEY_ENTER)) {
          s_editMode = 0;
          if (templateArmed) {
            applyCarTemplate();
            templateArmed = false;
            AUDIO_KEY_PRESS();
          } else {
            templateArmed = true;
          }
        }
        if (sub != k) templateArmed = false;
        break;

      default: {
        int16_t before = *r.field;
        int16_t after = editRow(r, y, attr, event);
        if (after != before) {
          *r.field = after;
          carSettingsChanged();
        }
        break;
      }
    }
    y += FH;
  }
}

#endif  // CAR_FORK
