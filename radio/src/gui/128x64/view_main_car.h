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

void drawCarMainView(uint8_t page);
