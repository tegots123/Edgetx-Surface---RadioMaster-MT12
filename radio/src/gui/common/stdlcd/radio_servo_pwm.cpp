/*
 * Copyright (C) EdgeTX
 *
 * Based on code named
 *   opentx - https://github.com/opentx/opentx
 *   th9x - http://code.google.com/p/th9x
 *   er9x - http://code.google.com/p/er9x
 *   gruvin9x - http://code.google.com/p/gruvin9x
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

#include "edgetx.h"
#include "os/sleep.h"

#if defined(SERVO_PWM)

#if LCD_W >= 212
  #define HW_SETTINGS_COLUMN1            12*FW
  #define HW_SETTINGS_COLUMN2            (20*FW - 3)
  #define HW_SETTINGS_COLUMN3            HW_SETTINGS_COLUMN2
#else
  #define HW_SETTINGS_COLUMN1            30
  #define HW_SETTINGS_COLUMN2            (HW_SETTINGS_COLUMN1 + 5*FW)
  #define HW_SETTINGS_COLUMN3            HW_SETTINGS_COLUMN2 + FW
#endif

#if !defined(SIMU)
extern void pwmOutputDisable();
extern void pwmOutputInit();
extern void pwmOutputEnable(uint16_t pulse_width_us);
#else
void pwmOutputDisable() {}
void pwmOutputInit() {}
void pwmOutputEnable(uint16_t) {}
#endif

// 1-based output channel number, not a mixsrc_t
static constexpr uint8_t PWM_SOURCE_NONE = 0;
static uint8_t pwmOutputSource;

#if defined(CAR_FORK)
#include "car/car.h"
// MT12 Surface: SYS > HARDWARE > AUX socket says what the socket does. The
// tool only drives it when that is Servo and nothing sends on it (a lap
// receiver would fight the same wire).
static uint8_t pwmBlocked = 0;   // 0 free, 1 the socket isn't set to Servo, 2 something sends on it

static void pwmTake()
{
  if (g_eeGeneral.carAuxSocket != CAR_SOCKET_SERVO)
    pwmBlocked = 1;
  else
    pwmBlocked = carAuxSocketPwm(true) ? 0 : 2;
  if (!pwmBlocked) pwmOutputInit();
}
#endif

enum {
  ITEM_PWM_SOURCE,
  ITEM_SERVO_PWM_MAX,
};

void menuServoPwmTool(event_t event)
{
  SUBMENU(STR_PWM_OUTPUT, 0, {0});

  if (menuEvent == EVT_ENTRY_UP) {
    TRACE("stopping servo pwm...");
    pwmOutputDisable();
#if defined(CAR_FORK)
    carAuxSocketPwm(false);   // lap times may use the socket again
#endif
    return;
  }

  if (event == EVT_ENTRY) {
    TRACE("starting servo pwm...");
    pwmOutputSource = PWM_SOURCE_NONE;
#if defined(CAR_FORK)
    pwmTake();
#else
    pwmOutputInit();
#endif
  }

#if defined(CAR_FORK)
  if (pwmBlocked == 1) {   // ENTER: set the socket to Servo
    if (event == EVT_KEY_BREAK(KEY_ENTER)) {
      g_eeGeneral.carAuxSocket = CAR_SOCKET_SERVO;
      storageDirty(EE_GENERAL);
      pwmTake();
    }
  }
  if (pwmBlocked) {
    coord_t y = MENU_HEADER_HEIGHT + 4;
    if (pwmBlocked == 1) {
      lcdDrawText(0, y, "AUX socket: ");
      lcdDrawText(lcdNextPos, y, carAuxSocketNames[g_eeGeneral.carAuxSocket < 3 ? g_eeGeneral.carAuxSocket : 2]);
      lcdDrawText(0, y + FH, "(SYS > HARDWARE)");
      lcdDrawText(0, y + 2 * FH + 4, "ENTER: use it for");
      lcdDrawText(0, y + 3 * FH + 4, "servos instead");
    } else {
      lcdDrawText(0, y, "Something sends on");
      lcdDrawText(0, y + FH, "the AUX socket.");
      lcdDrawText(0, y + 2 * FH + 4, "Unplug it to drive a");
      lcdDrawText(0, y + 3 * FH + 4, "servo from here.");
    }
    return;
  }
#endif

  if (pwmOutputSource != PWM_SOURCE_NONE) {
    mixsrc_t chan = pwmOutputSource - 1;
    pwmOutputEnable(PPM_CH_CENTER(chan) + channelOutputs[chan] / 2);
  } else {
    pwmOutputDisable();
  }

  for (int i = 0; i < ITEM_SERVO_PWM_MAX; i++) {
    LcdFlags attr = (menuVerticalPosition == i ? (s_editMode > 0 ? INVERS | BLINK : INVERS) : 0);
    coord_t y = MENU_HEADER_HEIGHT + 12 + i * FH;

    switch (i) {
      case ITEM_PWM_SOURCE: {
        lcdDrawTextAlignedLeft(y, STR_SOURCE);
        mixsrc_t src = (pwmOutputSource != PWM_SOURCE_NONE)
                            ? MIXSRC_FIRST_CH + pwmOutputSource - 1
                            : MIXSRC_NONE;
        drawSource(HW_SETTINGS_COLUMN2, y, src, attr);
        if (attr & BLINK)
          CHECK_INCDEC_GENVAR(event, pwmOutputSource, PWM_SOURCE_NONE,
                               MAX_OUTPUT_CHANNELS);
        break;
      }
    }
  }
}

#endif

