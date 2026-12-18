/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 */

#pragma once

#include <stdint.h>

// MT12 Surface driving screens (MT12, CAR_FORK only)
enum CarMainViews {
  CAR_VIEW_DRIVE,
  CAR_VIEW_LAPS,
  CAR_VIEW_TELEMETRY,
  CAR_VIEW_CHANNELS,
  CAR_VIEW_COUNT
};

// Per-model car type (g_model.carType, 2 bits): picks the Drive page layout
enum CarType {
  CAR_TYPE_RACE,
  CAR_TYPE_BASH,
  CAR_TYPE_CRAWLER,
  CAR_TYPE_DRIFT,
  CAR_TYPE_COUNT
};

extern const char * const carTypeNames[CAR_TYPE_COUNT];

// the main screen's pages this model shows (CAR SETUP > Driver controls >
// Pages): the Drive page always, the others unless hidden. carNextPage: the
// next one shown, one way or the other (dir -1 / +1).
bool carPageShown(uint8_t page);
uint8_t carNextPage(uint8_t page, int8_t dir);

void drawCarMainView(uint8_t page);

// tyre seen from above, rotated by deg (positive = right), shared with Car Setup
void carDrawTyre(int cx, int cy, int deg);

// names the channels and sets the presets for the car type (Car Setup > Template)
void carApplyTemplate();

// after "Create model": asks the car type and applies its template
void carNewModelWizard();

// full lap list (Laps page menu); include after edgetx.h
void menuCarAllLaps(event_t event);
// run summary: laps, best, average, lowest battery, highest temperature, top speed
void menuCarRunSummary(event_t event);

// Channels page: ENTER opens the picker (CAR SETUP > Channels page). With
// more than eight channels the roller scrolls through them: carChannelsScroll
// moves one screen of eight (false past the first or last: the roller then
// changes page) and carChannelsArrive starts at the first or, coming back
// from the next page, the last screen.
void carChannelsPageEnter();
bool carChannelsScroll(int8_t dir);
void carChannelsArrive(int8_t dir);
void menuCarChannelsPage(event_t event);

// racing mode came on: close the menus, popup menus and Lua tools that are
// open (Drive page only). Called by the GUI loop before each frame.
void carRacingLockMenus();

// Drive page ENTER: quick adjust; setup wizard; copy from another model
void menuCarQuick(event_t event);
void menuCarWizard(event_t event);
void menuCarCopy(event_t event);
