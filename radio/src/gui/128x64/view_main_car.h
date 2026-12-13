/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 */

#pragma once

#include <stdint.h>

// edgetx-car driving screens (MT12, CAR_FORK only)
enum CarMainViews {
  CAR_VIEW_DRIVE,
  CAR_VIEW_CHANNELS,
  CAR_VIEW_COUNT
};

// Per-model car type (g_model.carType, 2 bits): picks the Drive page layout
enum CarType {
  CAR_TYPE_RACE,
  CAR_TYPE_BASH,
  CAR_TYPE_CRAWLER,
  CAR_TYPE_DRIFT,  // uses the Race layout until the drift screen exists
  CAR_TYPE_COUNT
};

extern const char * const carTypeNames[CAR_TYPE_COUNT];

void drawCarMainView(uint8_t page);
