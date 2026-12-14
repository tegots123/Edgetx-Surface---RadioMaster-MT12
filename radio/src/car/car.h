/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

// edgetx-car: car functions for the RadioMaster MT12 (CAR_FORK only).
//
//  - CarSettings: every car setting of the current model, kept in RAM and
//    saved in the model file as one User Data entry (key "car"), so the
//    model layout stays standard EdgeTX.
//  - Car function layer: applied to the mixer outputs just before the
//    output limits (steering speed and end points, throttle shaping, ABS,
//    traction control, 4WS, dual ESC, gyro gain, brake mixing).
//    With default settings it changes nothing.
//  - Track keys: trims T1..T5 can be mapped to car functions; the new
//    value pops up on the main screen.
//  - EasyLap: lap times from the trackside CRSF "flight mode" text.

#pragma once

#include <stdint.h>

#if defined(CAR_FORK)

// X(field, key, min, max, default)  -- all values are int16_t
#define CAR_SETTINGS(X)                         \
  /* channels (1-based output channel numbers, 0 = off) */ \
  X(stCh,       "stc", 1, 16, 1)                \
  X(thCh,       "thc", 1, 16, 2)                \
  /* steering (end points are the channel's output limits: Servos) */ \
  X(stDr,       "sdr", 0, 100, 100)             \
  X(stExpo,     "sex", -100, 100, 0)            \
  X(stTurnSpd,  "sts", 0, 100, 0)               \
  X(stRetSpd,   "srs", 0, 100, 0)               \
  /* throttle */                                \
  X(thFwdRate,  "tfr", 0, 100, 100)             \
  X(thBrkRate,  "tbr", 0, 100, 100)             \
  X(thFwdExpo,  "tfe", -100, 100, 0)            \
  X(thBrkExpo,  "tbe", -100, 100, 0)            \
  X(thPunch,    "tpu", 0, 30, 0)                \
  X(thNeutBrk,  "tnb", 0, 50, 0)                \
  X(thNeutSw,   "tns", -512, 512, 0)            \
  X(thIdleUp,   "tiu", 0, 50, 0)                \
  X(thIdleSw,   "tis", -512, 512, 0)            \
  X(thCutPos,   "tcp", -100, 0, -100)           \
  X(thCutSw,    "tcs", -512, 512, 0)            \
  X(thFwdFull,  "tff", 50, 100, 100)            \
  X(thBrkFull,  "tbf", 50, 100, 100)            \
  /* launch control */                          \
  X(thLaunch,   "tla", 0, 100, 0)               \
  X(thLaunchSw, "tls", -512, 512, 0)            \
  X(lcHold,     "lch", 0, 300, 50)              \
  X(lcRamp,     "lcr", 0, 300, 30)              \
  /* ABS */                                     \
  X(absOn,      "abo", 0, 1, 0)                 \
  X(absSw,      "abs", -512, 512, 0)            \
  X(absPoint,   "abp", 0, 100, 60)              \
  X(absRelease, "abr", 0, 100, 40)              \
  X(absRate,    "abh", 1, 30, 12)               \
  X(absDuty,    "abd", 10, 90, 50)              \
  X(absDelay,   "abt", 0, 100, 10)              \
  /* traction control */                        \
  X(tcOn,       "tco", 0, 1, 0)                 \
  X(tcSw,       "tcw", -512, 512, 0)            \
  X(tcMode,     "tcm", 0, 1, 0)                 \
  X(tcPoint,    "tct", 0, 100, 30)              \
  X(tcCut,      "tcc", 0, 100, 30)              \
  X(tcRate,     "tch", 1, 30, 15)               \
  X(tcDuty,     "tcd", 10, 90, 50)              \
  X(tcRise,     "tcr", 1, 200, 20)              \
  /* mixing presets */                          \
  X(ws4Ch,      "w4c", 0, 16, 0)                \
  X(ws4Mode,    "w4m", 0, 3, 1)                 \
  X(ws4Rate,    "w4r", 0, 100, 100)             \
  X(escCh,      "ecc", 0, 16, 0)                \
  X(escMode,    "ecm", 0, 2, 0)                 \
  X(escRate,    "ecr", 0, 100, 100)             \
  X(gyroCh,     "gyc", 0, 16, 0)                \
  X(gyroGain1,  "gy1", 0, 100, 50)              \
  X(gyroGain2,  "gy2", 0, 100, 70)              \
  X(gyroSw,     "gys", -512, 512, 0)            \
  X(bmixCh,     "bmc", 0, 16, 0)                \
  X(bmixRate,   "bmr", -100, 100, 100)          \
  /* track keys: function for trims T1..T5 (0 = normal trim) */ \
  X(key1,       "k1", 0, 13, 0)                 \
  X(key2,       "k2", 0, 13, 0)                 \
  X(key3,       "k3", 0, 13, 0)                 \
  X(key4,       "k4", 0, 13, 0)                 \
  X(key5,       "k5", 0, 13, 0)                 \
  /* knobs S1..S4: function, value at knob min and max */ \
  X(kn1Fn,      "n1f", 0, 9, 0)                 \
  X(kn1Min,     "n1a", -100, 100, 0)            \
  X(kn1Max,     "n1b", -100, 100, 100)          \
  X(kn2Fn,      "n2f", 0, 9, 0)                 \
  X(kn2Min,     "n2a", -100, 100, 0)            \
  X(kn2Max,     "n2b", -100, 100, 100)          \
  X(kn3Fn,      "n3f", 0, 9, 0)                 \
  X(kn3Min,     "n3a", -100, 100, 0)            \
  X(kn3Max,     "n3b", -100, 100, 100)          \
  X(kn4Fn,      "n4f", 0, 9, 0)                 \
  X(kn4Min,     "n4a", -100, 100, 0)            \
  X(kn4Max,     "n4b", -100, 100, 100)          \
  /* laps, racing mode, alarms */               \
  X(bigTimer,   "btm", 0, 3, 0)                 \
  /* lap key / switch (laps without EasyLap), shortest lap (0.1 s) */ \
  X(lapSw,      "lsw", -512, 512, 0)            \
  X(lapMin,     "lmn", 10, 600, 30)             \
  /* race timer: length (15 s units, 0 = off), start (0 throttle, 1 run */ \
  /* start / first lap, 2 switch), its switch, racing mode while running */ \
  X(raceLen,    "rln", 0, 240, 0)               \
  X(raceStart,  "rst", 0, 2, 0)                 \
  X(raceStartSw,"rss", -512, 512, 0)            \
  X(raceAuto,   "ral", 0, 1, 0)                 \
  X(lapTarget,  "lpt", 0, 9999, 0)              \
  X(lapVoice,   "lpv", 0, 1, 1)                 \
  X(lapBeep,    "lpb", 0, 1, 1)                 \
  X(raceSw,     "rcs", -512, 512, 0)            \
  X(cellAlarm,  "vca", 0, 420, 0)               \
  X(cells,      "vcn", 0, 8, 0)                 \
  X(battSensor, "vbs", 0, MAX_TELEMETRY_SENSORS, 0) \
  /* feedback when a track key changes a value: 0 off, 1 beeps, 2 voice */ \
  X(keyVoice,   "kvo", 0, 2, 1)                 \
  /* quick adjust (Drive page ENTER): up to 6 items, all 0 = car type list */ \
  X(quick1,     "q1", 0, 30, 0)                 \
  X(quick2,     "q2", 0, 30, 0)                 \
  X(quick3,     "q3", 0, 30, 0)                 \
  X(quick4,     "q4", 0, 30, 0)                 \
  X(quick5,     "q5", 0, 30, 0)                 \
  X(quick6,     "q6", 0, 30, 0)                 \
  /* racing mode: trims (bits T1..T5) and knobs (bits S1..S4) it locks */ \
  X(raceLockT,  "rlt", 0, 31, 0)                \
  X(raceLockS,  "rls", 0, 15, 0)                \
  X(rxSensor,   "vrs", 0, MAX_TELEMETRY_SENSORS, 0) \
  X(rxAlarm,    "vra", 0, 120, 0)

struct CarSettings {
#define CAR_FIELD(f, k, mn, mx, d) int16_t f;
  CAR_SETTINGS(CAR_FIELD)
#undef CAR_FIELD
};

extern CarSettings carSettings;

void carPopupHide();

// default values of all car settings
const CarSettings & carDefaults();

// ---- racing mode locks
// a trim switch (0..4) locked while racing mode is on
bool carTrimLocked(uint8_t trimIdx);
void carTrimLockedFeedback(uint8_t trimIdx);   // popup on a locked trim press
// mixer, after the pots are read: pots locked while racing hold the value
// they had when racing mode came on
void carFreezeKnobs(int16_t * pots, uint8_t count);

// ---- servo test: sweep a channel (1-based) slowly while the Servos screen
// asks for it (call at least every 200 ms); never on throttle / ESC channels
bool carServoTestAllowed(int16_t ch);
void carServoTest(int16_t ch);

// car battery: pack in 0.01 V (-1 = no fresh telemetry), cell count in use
// (manual, or detected from the first reading; 0 = not known yet), and the
// voltage per cell in 0.01 V (-1 = unknown)
int32_t carBatteryCentivolts();
uint8_t carCellCount();
int32_t carCellCentivolts();
// telemetry sensor used for the car battery (chosen, or the one named RxBt),
// -1 = none
int carBatterySensor();
// receiver supply in 0.01 V from the chosen sensor, -1 = none / no value
int32_t carReceiverCentivolts();
// cell count that fits a pack voltage read when the battery is connected
// (Li cells: 3.30..4.35 V each), 0 = no count fits (not a pack reading,
// e.g. a 6.0 V receiver supply)
uint8_t carCellsFromVoltage(int32_t centivolts);
// a knob (S1..S4) that is a pot or slider on this radio (not a switch or
// multi-position input)
bool carKnobUsable(uint8_t i);

// ---- channel ownership
// Each output channel can be driven by one car function. Steering and
// throttle come first, then 4WS, dual ESC, gyro and brake mix in that order;
// a function whose channel is already taken is switched off (not applied).
enum CarChannelUser : uint8_t {
  CAR_CH_FREE, CAR_CH_STEERING, CAR_CH_THROTTLE, CAR_CH_4WS, CAR_CH_ESC,
  CAR_CH_GYRO, CAR_CH_BRAKEMIX
};
extern const char * const carChannelUserNames[];
// which function owns channel ch (1-based), ignoring the setting 'except'
CarChannelUser carChannelUser(const CarSettings & c, int16_t ch, const int16_t * except = nullptr);
// a function's channel is set and it owns it (it will be applied)
bool carChannelOwned(const CarSettings & c, const int16_t * chField);

// which knob (0..3) or trim switch (0..4) sets a car setting, -1 = none.
// Two knobs on the same function: the first one (lowest S number) wins.
int8_t carKnobFor(const int16_t * field);
int8_t carKeyFor(uint8_t keyFunction);

// lap target = best lap of the run (rounded to 0.01 s); false if no laps
bool carSetTargetFromBest();

enum CarKeyFunction {
  CAR_KEY_TRIM,
  CAR_KEY_ST_DR,
  CAR_KEY_ST_EXPO,
  CAR_KEY_TH_FWD,
  CAR_KEY_TH_BRAKE,
  CAR_KEY_PUNCH,
  CAR_KEY_NEUT_BRAKE,
  CAR_KEY_ABS,
  CAR_KEY_TC,
  CAR_KEY_GYRO,
  CAR_KEY_4WS_MODE,
  CAR_KEY_ESC_MODE,
  CAR_KEY_LAP_TARGET,
  CAR_KEY_LAP,          // a lap (laps without EasyLap)
  CAR_KEY_COUNT
};
extern const char * const carKeyNames[CAR_KEY_COUNT];

// knob functions: the knob sets the value live (between the knob's min and
// max); the stored setting is used again when the knob is unassigned
enum CarKnobFunction {
  CAR_KNOB_NONE,
  CAR_KNOB_FWD_RATE,
  CAR_KNOB_BRK_RATE,
  CAR_KNOB_PUNCH,
  CAR_KNOB_NEUT_BRAKE,
  CAR_KNOB_GYRO,
  CAR_KNOB_4WS_RATE,
  CAR_KNOB_ESC_RATE,
  CAR_KNOB_ABS_RELEASE,
  CAR_KNOB_TC_CUT,
  CAR_KNOB_ST_DR,
  CAR_KNOB_ST_EXPO,
  CAR_KNOB_COUNT
};
extern const char * const carKnobNames[CAR_KNOB_COUNT];
extern const char * const carBigTimerNames[4];

// launch control state, for the main screen
enum CarLaunchState { CAR_LAUNCH_OFF, CAR_LAUNCH_READY, CAR_LAUNCH_ACTIVE };
CarLaunchState carLaunchState();

// settings as the mixer uses them right now (knob overrides applied)
const CarSettings & carEffectiveSettings();
// knob value for knob i (0..3) as -100..100, for the knob screens
int carKnobPercent(uint8_t i);

extern const char * const car4wsModeNames[4];
extern const char * const carEscModeNames[3];

// settings
void carSettingsDefaults();
void carSettingsLoad();       // after a model load
void carSettingsChanged();    // after an edit: saved by carPeriodic()

// mixer: q[] = channel values before limits, RESX*256 scale
void carApplyFunctions(int32_t * q, uint8_t count);
// same with an explicit clock and controls (unit tests). wheel and trigger
// are the physical steering wheel and throttle trigger (-1024..1024, no
// trims): they decide where neutral is. The channel values in q may include
// trims; those are kept as an offset, so a trim never looks like a pulled
// trigger.
void carApplyFunctionsAt(int32_t * q, uint8_t count, uint32_t nowMs, int32_t wheel, int32_t trigger);
void carResetState();

// the pure shaping functions (used by the mixer layer and the preview graphs)
// x = -1024..1024; nowMs/startMs only matter for ABS / traction pulses
int32_t carShapeThrottleStatic(const CarSettings & c, int32_t x);
int32_t carShapeSteeringStatic(const CarSettings & c, int32_t x);

// trims: returns true when the trim press was used by a track key
bool carTrackKey(uint8_t trimIdx, bool up, bool first);

// UI task: saving settings, lap voice/log, alarms
void carPeriodic();

// popup shown on the main screen after a track key change
void carShowPopup(const char * label, const char * value);
bool carPopupActive();
const char * carPopupLabel();
const char * carPopupValue();

// racing mode: menus locked, only the Drive page and track keys work
bool carRacingMode();

// active steering line weight helpers (shared with the main view)
struct ExpoData;
ExpoData * carActiveExpoLine(uint8_t chn, int8_t side);

// ---------------------------------------------------------------- laps
#define CAR_MAX_LAPS 80

struct CarLap {
  uint16_t number;
  uint32_t ms;
};

struct CarLapState {
  CarLap laps[CAR_MAX_LAPS];   // oldest first
  uint8_t count;               // laps stored (max CAR_MAX_LAPS)
  uint16_t total;              // laps done in this run (the trackside's lap number)
  uint16_t received;           // laps received (total minus missed ones)
  uint16_t missed;             // lap messages lost on the way (gaps in lap numbers)
  uint32_t bestMs;
  uint16_t bestLap;
  uint32_t sumMs;              // sum of the received laps
  uint32_t lastCrossMs;        // time_get_ms() of the last crossing (0 = none)
  uint32_t runStartMs;         // time_get_ms() of "L0 START" (0 = not seen)
  bool waiting;                // trackside says EZ WAIT
  bool seen;                   // any EasyLap text received
};
extern CarLapState carLaps;

// called from the CRSF telemetry parser with the flight mode text
void carLapText(uint8_t module, const char * text);
void carLapsClear();
// laps, pending lap events and the "first text" state (model load, tests)
void carLapsReset();
// a lap from the lap key or lap switch: the first press starts the run,
// then each press is a lap (presses closer than the shortest lap are ignored)
void carManualLap();

// ---- race timer (Car Setup > Laps & race)
struct CarRaceState {
  bool running;        // counting down
  bool timeUp;         // time is over: the next lap finishes the race
  bool finished;       // done; Reset race (Laps menu) arms it again
  uint32_t startMs;
  uint32_t endMs;
};
extern CarRaceState carRace;
void carRaceReset();
void carRaceStart();
// lap switch, race timer calls and run statistics: carPeriodic runs it
void carTimingTick();
int32_t carRaceRemainingMs();   // < 0 = over time

// ---- run statistics: from the start of a run (start message, first lap
// key press, race start) to its end (race finished, new run, Clear run)
struct CarRunStats {
  bool active;
  uint32_t startMs;
  uint32_t endMs;      // 0 while running
  int32_t minCv;       // lowest car battery, 0.01 V (-1 = none)
  int32_t maxTemp10;   // highest temperature sensor, 0.1 degC (INT32_MIN = none)
  int32_t topSpeed10;  // highest speed, 0.1 km/h (-1 = none)
};
extern CarRunStats carRun;

// what the run summary shows: the run going on now, else the last one
struct CarRunSummary {
  bool valid;
  uint16_t total, received, missed;
  uint32_t bestMs;
  uint16_t bestLap;
  uint32_t avgMs;
  uint32_t durationMs;
  int32_t minCv, maxTemp10, topSpeed10;   // as in CarRunStats
};
void carRunSummaryGet(CarRunSummary & s);
// a race finished: the main screen shows the run summary
extern bool carRunSummaryPending;
// Laps page > Clear run: the run ends (logged), laps cleared, race reset
void carRunClear();

// the clock of laps, race timer and run statistics (time_get_ms; tests can
// set carTestClockMs)
uint32_t carClockMs();
#if defined(SIMU)
extern uint32_t carTestClockMs;
#endif

// current setup of the Chassis Setup sheet /CARSETUP/<model name>.yml
// ("" = no sheet). Reads the file again when it changes (UI task).
const char * carSetupName();
#if defined(SIMU)
const char * carSetupNameFromText(const char * text);   // tests
#endif
bool carLapsMuted();
void carLapsToggleMute();

// lap time text "17.069" (buf >= 16)
void carFormatLap(char * buf, uint32_t ms);

// ENTER held at power-on: open the model list on the first main screen
extern bool carQuickPick;

// car type helper for the main view
bool carChannelValid(int16_t ch);

#endif  // CAR_FORK
