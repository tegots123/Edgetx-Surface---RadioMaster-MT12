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
//  - EasyLap: lap times from the trackside, as CRSF "flight mode" text
//    (telemetry) or "EZ <text>" lines on the AUX port; or a lap button.

#pragma once

#include <stddef.h>
#include <stdint.h>

#if defined(CAR_FORK)

// aux channel n (1..4): channel, source (CarAuxSource), mode (CarAuxMode),
// positions 1..3 (%), speed (0.1 s for full travel, 0 = instant)
#define CAR_AUX(X, n)                                     \
  X(a##n##Ch,   "a" #n "c", 0, 16, 0)                     \
  X(a##n##Src,  "a" #n "s", 0, CAR_AUX_SRC_MAX, 0)        \
  X(a##n##Mode, "a" #n "m", 0, 2, 0)                      \
  X(a##n##P1,   "a" #n "1", -100, 100, -100)              \
  X(a##n##P2,   "a" #n "2", -100, 100, 0)                 \
  X(a##n##P3,   "a" #n "3", -100, 100, 100)               \
  X(a##n##Spd,  "a" #n "v", 0, 100, 0)

// X(field, key, min, max, default)  -- all values are int16_t. Ranges may use
// the enums below: the table is only expanded with ranges after this header.
#define CAR_SETTINGS(X)                         \
  /* channels (1-based output channel numbers, 0 = off) */ \
  X(stCh,       "stc", 1, 16, 1)                \
  X(thCh,       "thc", 1, 16, 2)                \
  /* steering (end points are the channel's output limits: Servos) */ \
  X(stDr,       "sdr", 0, 100, 100)             \
  X(stExpo,     "sex", -100, 100, 0)            \
  X(stTurnSpd,  "sts", 0, 100, 0)               \
  X(stRetSpd,   "srs", 0, 100, 0)               \
  /* steering curve: 0 expo, 1 points (output % at 25/50/75 % wheel) */ \
  X(stCurve,    "scv", 0, 1, 0)                 \
  X(stP1,       "sp1", 0, 100, 25)              \
  X(stP2,       "sp2", 0, 100, 50)              \
  X(stP3,       "sp3", 0, 100, 75)              \
  /* second steering servo: channel, rate, Ackermann (+/- %) */ \
  X(st2Ch,      "s2c", 0, 16, 0)                \
  X(st2Rate,    "s2r", -100, 100, 100)          \
  X(st2Ack,     "s2a", -50, 50, 0)              \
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
  /* throttle curves: 0 expo, 1 points (output % at 25/50/75 % trigger) */ \
  X(thFwdCurve, "tfc", 0, 1, 0)                 \
  X(thF1,       "tf1", 0, 100, 25)              \
  X(thF2,       "tf2", 0, 100, 50)              \
  X(thF3,       "tf3", 0, 100, 75)              \
  X(thBrkCurve, "tbc", 0, 1, 0)                 \
  X(thB1,       "tb1", 0, 100, 25)              \
  X(thB2,       "tb2", 0, 100, 50)              \
  X(thB3,       "tb3", 0, 100, 75)              \
  /* brake speed: time to full brake (0.01 s, 0 = off) */ \
  X(thBrkSpd,   "tbs", 0, 100, 0)               \
  /* launch control */                          \
  X(thLaunch,   "tla", 0, 100, 0)               \
  X(thLaunchSw, "tls", -512, 512, 0)            \
  X(lcHold,     "lch", 0, 300, 50)              \
  X(lcRamp,     "lcr", 0, 300, 30)              \
  /* launch profile: power at 1/3, 2/3 and the end of the hold (0 = flat) */ \
  X(lp1,        "lp1", 0, 100, 0)               \
  X(lp2,        "lp2", 0, 100, 0)               \
  X(lp3,        "lp3", 0, 100, 0)               \
  /* trans brake: held = throttle at the hold position, release launches */ \
  X(transSw,    "trs", -512, 512, 0)            \
  X(transPos,   "trp", -100, 0, 0)              \
  /* ABS */                                     \
  X(absOn,      "abo", 0, 1, 0)                 \
  X(absSw,      "abs", -512, 512, 0)            \
  X(absPoint,   "abp", 0, 100, 60)              \
  X(absRelease, "abr", 0, 100, 40)              \
  X(absRate,    "abh", 1, 30, 12)               \
  X(absDuty,    "abd", 10, 90, 50)              \
  X(absDelay,   "abt", 0, 100, 10)              \
  /* ABS only with the steering beyond this (%; 0 = always) */ \
  X(absSteer,   "abx", 0, 100, 0)               \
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
  /* brake mix: delay (0.01 s), ABS pulses on it; a second brake channel */ \
  X(bmixDelay,  "bmd", 0, 100, 0)               \
  X(bmixAbs,    "bma", 0, 1, 1)                 \
  X(bmix2Ch,    "b2c", 0, 16, 0)                \
  X(bmix2Rate,  "b2r", -100, 100, 100)          \
  X(bmix2Delay, "b2d", 0, 100, 0)               \
  X(bmix2Abs,   "b2a", 0, 1, 1)                 \
  /* tank / skid steer: right track channel, steering mix % */ \
  X(tankCh,     "tkc", 0, 16, 0)                \
  X(tankMix,    "tkm", 0, 100, 100)             \
  /* aux channels A1..A4 */                     \
  CAR_AUX(X, 1)                                 \
  CAR_AUX(X, 2)                                 \
  CAR_AUX(X, 3)                                 \
  CAR_AUX(X, 4)                                 \
  /* lights: front and rear (switch, blink 0 no / 1 yes / 2 by switch), */ \
  /* rear level, brake, reverse (0 brake twice, 1 direct), turn signals */ \
  /* (steering beyond %, enable switch), hazard, blink period (0.1 s), */ \
  /* output for on and off */                   \
  X(lFrCh,      "lfc", 0, 16, 0)                \
  X(lFrSw,      "lfs", -512, 512, 0)            \
  X(lFrBlink,   "lfb", 0, 2, 0)                 \
  X(lFrBlSw,    "lfw", -512, 512, 0)            \
  X(lRrCh,      "lrc", 0, 16, 0)                \
  X(lRrSw,      "lrs", -512, 512, 0)            \
  X(lRrBlink,   "lrb", 0, 2, 0)                 \
  X(lRrBlSw,    "lrw", -512, 512, 0)            \
  X(lRrLvl,     "lrl", 0, 100, 100)             \
  X(lBrCh,      "lbc", 0, 16, 0)                \
  X(lRvCh,      "lvc", 0, 16, 0)                \
  X(lRvMode,    "lvm", 0, 1, 0)                 \
  X(lTlCh,      "ltl", 0, 16, 0)                \
  X(lTrCh,      "ltr", 0, 16, 0)                \
  X(lTurnPt,    "ltp", 5, 100, 40)              \
  X(lTurnSw,    "lts", -512, 512, 0)            \
  X(lHzSw,      "lhz", -512, 512, 0)            \
  X(lBlink,     "lbr", 1, 20, 5)                \
  X(lOn,        "lon", -100, 100, 100)          \
  X(lOff,       "lof", -100, 100, -100)         \
  /* track keys: function for trims T1..T5 (0 = normal trim) */ \
  X(key1,       "k1", 0, CAR_KEY_COUNT - 1, 0) \
  X(key2,       "k2", 0, CAR_KEY_COUNT - 1, 0) \
  X(key3,       "k3", 0, CAR_KEY_COUNT - 1, 0) \
  X(key4,       "k4", 0, CAR_KEY_COUNT - 1, 0) \
  X(key5,       "k5", 0, CAR_KEY_COUNT - 1, 0) \
  /* knobs S1..S4: function, value at knob min and max */ \
  X(kn1Fn,      "n1f", 0, CAR_KNOB_COUNT - 1, 0) \
  X(kn1Min,     "n1a", -100, 100, 0)            \
  X(kn1Max,     "n1b", -100, 100, 100)          \
  X(kn2Fn,      "n2f", 0, CAR_KNOB_COUNT - 1, 0) \
  X(kn2Min,     "n2a", -100, 100, 0)            \
  X(kn2Max,     "n2b", -100, 100, 100)          \
  X(kn3Fn,      "n3f", 0, CAR_KNOB_COUNT - 1, 0) \
  X(kn3Min,     "n3a", -100, 100, 0)            \
  X(kn3Max,     "n3b", -100, 100, 100)          \
  X(kn4Fn,      "n4f", 0, CAR_KNOB_COUNT - 1, 0) \
  X(kn4Min,     "n4a", -100, 100, 0)            \
  X(kn4Max,     "n4b", -100, 100, 100)          \
  /* laps, racing mode, alarms */               \
  X(bigTimer,   "btm", 0, 3, 0)                 \
  /* where laps come from (CarLapSource); lap key / switch (laps */ \
  /* without EasyLap), shortest lap (0.1 s) */  \
  X(lapSrc,     "lsr", 0, 3, 0)                 \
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
  X(rxAlarm,    "vra", 0, 120, 0)               \
  /* track profiles: a switch picks P1..P3 by its position (0 = the */ \
  /* profile chosen in the menu or with a trim) */ \
  X(profSrc,    "prs", 0, CAR_AUX_SRC_POT - 1, 0) \
  X(profSel,    "psl", 0, 2, 0)                 \
  /* telemetry: temperature alarm (C, 0 = off); speed from motor rpm: */ \
  /* final drive ratio (x100), tyre diameter (mm), motor poles (0 = rpm) */ \
  X(tempAlarm,  "tma", 0, 150, 0)               \
  X(gearFdr,    "fdr", 0, 9999, 0)              \
  X(tireDia,    "tdi", 0, 300, 0)               \
  X(motorPoles, "mpl", 0, 24, 0)                \
  /* speak on a switch (or a trim set to Speak): bits battery, cell, */ \
  /* temperature, speed, last lap */ \
  X(speakSw,    "spw", -512, 512, 0)            \
  X(speakWhat,  "spk", 0, 31, 5)                \
  /* spoken car messages (wav files in SOUNDS/<lang>/car) on or off */ \
  X(sayOn,      "svo", 0, 1, 1)                 \
  /* Channels page: the channels it shows, a bit each: CH1-8, CH9-16, */ \
  /* CH17-24, CH25-32 (CH1-6 to start with) */ \
  X(chShow1,    "cs1", 0, 255, 63)              \
  X(chShow2,    "cs2", 0, 255, 0)               \
  X(chShow3,    "cs3", 0, 255, 0)               \
  X(chShow4,    "cs4", 0, 255, 0)               \
  /* knob pickup: a knob takes over only once it reaches the saved value */ \
  X(knobPick,   "kpu", 0, 1, 0)                 \
  /* CAR SETUP > Equipment: the items hidden from the list, a bit each: */ \
  /* 4WS, dual ESC, gyro, brake mix, tank mix, lights, aux (in use: shown) */ \
  X(eqHide,     "eqh", 0, 255, 0)               \
  /* main screen: the pages the roller skips, a bit each: 1 Laps, */ \
  /* 2 Telemetry, 4 Channels (the Drive page always shows) */ \
  X(pageHide,   "pgh", 0, 7, 0)                 \
  /* setup wizard: 2 bits a step (0 pending, 1 configured, 2 verified), */ \
  /* the receiver step on its own; flags: 1 left half way, 4 receiver */ \
  /* confirmed by the driver (no telemetry) */ \
  X(wizState,   "wzs", 0, 16383, 0)             \
  X(wizRx,      "wzr", 0, 2, 0)                 \
  X(wizFlags,   "wzf", 0, 7, 0)                 \
  /* what each verified step checked, as a number (0 = not verified); */ \
  /* when the channel or its output changes, the step is undone */ \
  X(wizSig1,    "wg1", 0, 32767, 0)             \
  X(wizSig2,    "wg2", 0, 32767, 0)             \
  X(wizSig3,    "wg3", 0, 32767, 0)             \
  X(wizSig4,    "wg4", 0, 32767, 0)             \
  X(wizSig5,    "wg5", 0, 32767, 0)             \
  X(wizSig6,    "wg6", 0, 32767, 0)             \
  X(wizSig7,    "wg7", 0, 32767, 0)             \
  X(wizSig8,    "wg8", 0, 32767, 0)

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
// asks for it (call at least every 200 ms); never on a motor channel
// (throttle, front ESC, the tank's right track)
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
// throttle come first, then 4WS, dual ESC, gyro, brake mixes, second
// steering servo, tank, aux A1..A4 and lights, in that order; a function
// whose channel is already taken is switched off (not applied). Lights can
// share a channel with each other (the brightest one wins).
enum CarChannelUser : uint8_t {
  CAR_CH_FREE, CAR_CH_STEERING, CAR_CH_THROTTLE, CAR_CH_4WS, CAR_CH_ESC,
  CAR_CH_GYRO, CAR_CH_BRAKEMIX, CAR_CH_BRAKEMIX2, CAR_CH_STEER2, CAR_CH_TANK,
  CAR_CH_AUX1, CAR_CH_AUX2, CAR_CH_AUX3, CAR_CH_AUX4, CAR_CH_LIGHTS
};
// a light channel setting (lights may share their channels)
bool carIsLightChannel(const CarSettings & c, const int16_t * chField);
extern const char * const carChannelUserNames[];
// which function owns channel ch (1-based), ignoring the setting 'except'
CarChannelUser carChannelUser(const CarSettings & c, int16_t ch, const int16_t * except = nullptr);
// a function's channel is set and it owns it (it will be applied)
bool carChannelOwned(const CarSettings & c, const int16_t * chField);

// ---- knob pickup (setting knobPick): after a model load, a profile change
// or racing mode letting a knob go, the knob leaves the saved value alone
// until it reaches it; from then on it sets the value, saved with the model.
// carKnobPickupDir: 0 = the knob sets the value now, +1 / -1 = turn the knob
// up (clockwise) / down to reach the saved value.
int8_t carKnobPickupDir(uint8_t knob);
int16_t carKnobPickupValue(uint8_t knob);   // the saved value it waits for

// ---- warnings: the car battery, the receiver supply and the temperatures.
// A warning stays up while its alarm holds (and 3 s after); ordinary
// feedback (keys, knobs, laps: carShowPopup) never covers it. Several at once
// take turns every 2 s.
const char * carWarningText();   // nullptr = no warning
void carWarningsClear();

// ---- baselines: a snapshot of a track profile's tuning (the settings
// that P1-P3 can differ in; not servo reverse, centre or end points, which
// are the channels' own). One per profile, with the time it was saved.
// A baseline holds the values the car uses: where a knob sets a value, the
// knob's. Restoring brings those back too and holds them until the knob
// reaches them (as with pickup, whatever the Pickup setting); the changes
// count against what the car uses now, so a knob turned away shows as one.
bool carBaselineSaved(uint8_t profile);
uint32_t carBaselineStamp(uint8_t profile);   // MMDDhhmm, 0 = no clock
uint8_t carBaselineChanges(uint8_t profile);  // settings that differ from it
void carBaselineSave();                       // the active profile
bool carBaselineRestore();                    // the active profile

// ---- setup wizard progress (settings wizState / wizRx / wizFlags / wizSig1..8)
enum CarWizardFlag {
  CAR_WIZ_RUNNING = 1,      // left half way: CAR SETUP offers Continue setup
  CAR_WIZ_OLD_FAILSAFE = 2, // earlier builds (failsafe check by a power cycle): dropped at load
  CAR_WIZ_RX_BY_HAND = 4,   // the receiver confirmed by the driver: the radio sees no telemetry
};
// the steps that keep a state: the first seven in the order of wizState,
// the receiver (the wizard's first step) in wizRx
enum CarWizardStep {
  CAR_WIZ_ST_DIR, CAR_WIZ_ST_CENTRE, CAR_WIZ_ST_LEFT, CAR_WIZ_ST_RIGHT,
  CAR_WIZ_TH_DIR, CAR_WIZ_ESC, CAR_WIZ_FAILSAFE_CHECK, CAR_WIZ_RECEIVER, CAR_WIZ_STEPS
};
enum CarWizardState { CAR_WIZ_PENDING, CAR_WIZ_CONFIGURED, CAR_WIZ_VERIFIED };
uint8_t carWizardState(uint8_t step);
// Verified also remembers what the driver checked: the step's channel and
// what its output depends on (reverse, sub-trim, end points, PPM centre,
// output curve; for the failsafe the throttle's neutral and the radio's own
// failsafe settings; for the receiver the RF modules' type, protocol and
// receiver number). When that changes later, wherever it is changed
// (Servos, Outputs, Model setup, Companion, another channel in Channels),
// the step is configured again and CAR SETUP offers Continue setup
// (carPeriodic). The receiver step is also verified by itself whenever the
// radio gets telemetry from the receiver.
void carWizardSetState(uint8_t step, uint8_t state);
void carWizardRestart();   // every step pending, nothing remembered or offered

// ---- the signal off, for the setup wizard's failsafe check (RAM only)
// The RF modules stop sending and are powered down, as with Internal RF OFF
// in Model setup, so the receiver loses the link and goes to its failsafe.
// Off for at most 15 s; the signal comes back only with the trigger at
// neutral, so the car does not drive off when the link returns.
enum CarRfState { CAR_RF_ON, CAR_RF_OFF, CAR_RF_RETURN };
void carRfOff();
void carRfReturn();          // back on now if the trigger is at neutral, else once it is
uint8_t carRfState();
bool carRfSilenced();        // pulses: no protocol (modules off) while true
bool carTriggerAtNeutral();  // the trigger at rest (the car's neutral band)
#if defined(SIMU)
void carRfReset();           // unit tests: the signal on
#endif

// another model's car setup copied in (CAR SETUP > Copy from model): its car
// type and its settings text. Its setup checks belonged to that car, so this
// car's start over (all pending, Continue setup offered).
void carSettingsCopyFrom(uint8_t carType, const char * text);

// ---- the Channels page (main screen): the output channels (1..32) it
// shows, picked in CAR SETUP > Channels page; the crawler's Drive page lists
// them under the steering too
bool carChannelShown(const CarSettings & c, int16_t ch);
void carChannelSetShown(CarSettings & c, int16_t ch, bool shown);
uint8_t carChannelsShownCount(const CarSettings & c);

// the gyro gain in use: gain 2 while its switch is on, else gain 1 (the
// mixer, the Drift page, a gyro knob or trim and quick adjust all follow it)
bool carGyroGain2(const CarSettings & c);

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
  CAR_KEY_AUX1,         // aux A1..A4 with source Keys: up/down steps
  CAR_KEY_AUX2,         // through positions 1..3 (toggle mode: 1 <-> 3)
  CAR_KEY_AUX3,
  CAR_KEY_AUX4,
  CAR_KEY_PROFILE,      // up / down: next / previous track profile
  CAR_KEY_SPEAK,        // says the telemetry chosen in Telemetry
  CAR_KEY_COUNT
};

// ---- track profiles P1..P3: each holds its own driving settings (steering,
// throttle, brake, ABS, traction, gyro gains, lap target); the profile switch
// (or the menu / a trim) picks one. carSettings holds the active profile's
// values, so every screen edits the profile in use.
uint8_t carProfile();                          // 0..2
bool carProfilesUsed();                        // a switch or P2/P3 in use
bool carProfileField(const int16_t * field);   // the setting is per profile
void carProfileSelect(uint8_t p);              // UI task
uint8_t carProfileDiffers(uint8_t p);          // settings where P(p+1) differs from P1
void carProfileCopy(uint8_t from, uint8_t to);
// a model-wide change (template): set as an edit in P1 would be, so P2 / P3
// follow only where they held P1's value and keep their own values; the
// active profile shows its value. Settings that are not per profile: set.
void carSetForProfiles(int16_t * field, int16_t value);

// ---- settings that change nothing as things are set now: expo while the
// 5-point curve is in use, a function's values without its channel (or with
// the channel taken by another function), gain 2 without its switch, ABS /
// traction values with the function off, the other traction mode's values,
// launch without a way to arm it. Returns why ("5-pt curve", "no channel",
// ...), or nullptr when the setting is in use. Quick adjust leaves these
// out; track keys and knobs show the reason instead of a value.
const char * carSettingUnused(const CarSettings & c, const int16_t * field);

// ---- telemetry for the Telemetry page, the run summary and the alarm
struct CarTelemetry {
  int8_t tempIdx[2];                // the first two temperature sensors (-1 none)
  int16_t temp10[2];                // 0.1 C
  int8_t rpmIdx, speedIdx, currIdx, usedIdx;   // sensors (-1 none)
  int32_t rpm;                      // motor rpm (eRPM / pole pairs), -1 = none
  int32_t speed10;                  // 0.1 km/h (sensor, else from rpm), -1 = none
  bool speedFromRpm;
  int32_t current10;                // 0.1 A, -1 = none
  int32_t used;                     // mAh, -1 = none
  int16_t maxTemp10;                // highest since the model was loaded
  int32_t maxRpm, maxSpeed10, maxCurrent10;
};
const CarTelemetry & carTelemetry();
// speed from motor rpm with the gearing (0.1 km/h), -1 when not set up
int32_t carSpeedFromRpm(int32_t rpm);
void carSpeak();                               // says the chosen telemetry

// ---- spoken car messages: /SOUNDS/<lang>/car/<name>.wav. The edgetx-car SD
// card has them (English); without a file the radio beeps as before.
enum CarPrompt : uint8_t {
  CAR_SAY_ABS_ON, CAR_SAY_ABS_OFF, CAR_SAY_TC_ON, CAR_SAY_TC_OFF,
  CAR_SAY_RACE_START, CAR_SAY_LAST_LAP, CAR_SAY_RACE_OVER, CAR_SAY_BEST_LAP,
  CAR_SAY_LAUNCH_READY, CAR_SAY_PROFILE_1, CAR_SAY_PROFILE_2, CAR_SAY_PROFILE_3,
  CAR_SAY_RACING_ON, CAR_SAY_RACING_OFF, CAR_SAY_BATT_LOW, CAR_SAY_RX_LOW,
  CAR_SAY_TEMP_HIGH, CAR_SAY_COUNT
};
extern const char * const carPromptNames[CAR_SAY_COUNT];   // file names, no .wav
// plays the message now if its file is on the SD card (and messages are on)
bool carSay(uint8_t prompt);
// queues it for the UI task (from the mixer or telemetry), with its beeps
// when the file is missing
void carSayLater(uint8_t prompt);
// the SD card was checked for the message files (UI task, once per language)
uint32_t carPromptsOnCard();
void carPromptsRescan();

// ---- aux channels A1..A4
// source: a switch (its position), a knob (proportional), or trim keys set
// to "Aux n" in Track keys
enum CarAuxSource {
  CAR_AUX_SRC_NONE = 0,
  CAR_AUX_SRC_SW = 1,         // + switch index (SA = 1, SB = 2, ...)
  CAR_AUX_SRC_POT = 33,       // + pot index (S1 = 33, S2 = 34, ...)
  CAR_AUX_SRC_KEY = 41,       // trim keys
  CAR_AUX_SRC_MAX = CAR_AUX_SRC_KEY
};
// mode: position (switch position / knob / key steps choose position 1..3),
// toggle (each flip or press: position 1 <-> 3), momentary (position 3
// while the switch is away from its first position)
enum CarAuxMode { CAR_AUX_POSITION, CAR_AUX_TOGGLE, CAR_AUX_MOMENTARY };
struct CarAuxRef {           // the settings of one aux channel
  int16_t * ch, * src, * mode, * p1, * p2, * p3, * spd;
};
CarAuxRef carAux(uint8_t n);   // n 0..3
// source name for the screens ("SA", "S1", "Keys", "---")
const char * carAuxSourceName(int16_t src);
bool carAuxSourceAvailable(int16_t src);
// output of aux n (0..3) now, -100..100 (0 when off)
int carAuxOutput(uint8_t n);

// ---- lights: which lights are on now (bits), for the screens
enum CarLightBits {
  CAR_LIGHT_FRONT = 1, CAR_LIGHT_REAR = 2, CAR_LIGHT_BRAKE = 4, CAR_LIGHT_REVERSE = 8,
  CAR_LIGHT_LEFT = 16, CAR_LIGHT_RIGHT = 32
};
uint8_t carLightsOn();
extern const char * const carKeyNames[CAR_KEY_COUNT];

// knob functions: the knob sets the value live (between the knob's min and
// max); the stored setting is used again when the knob is unassigned.
// Steering D/R and expo, forward and brake rate are jobs on EdgeTX's inputs
// instead (see carKnobJobSet).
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

// ---- knob jobs on EdgeTX's inputs: steering D/R and expo, forward and
// brake rate. The knob becomes the source of the steering input's weight or
// expo, or of the throttle input's forward or brake line weight (MDL >
// Inputs), as set by hand there: the whole knob travel, -100 % to +100 %
// (below the middle a weight is negative: reversed). The inputs are what
// counts, so a knob set there by hand shows as its job too. While a knob has
// such a job, the car setting behind it (D/R, expo, rate) stays neutral and
// its rows show the knob's value; no Min/Max, pickup or baseline for it.
bool carKnobIsInputJob(int16_t fn);
// the job a knob has: its car function, else its job on the inputs
int16_t carKnobJob(uint8_t knob);
// gives a knob a job (CAR_KNOB_NONE: none). Car jobs are car settings; an
// input job sets the input's lines (the throttle input is split into a
// forward and a brake line for it, and joined again when both are plain).
// What the knob did before is undone: the input's own weight or expo comes
// back (the one before the knob took it, else 100 % / no expo).
bool carKnobJobSet(uint8_t knob, int16_t fn);
bool carKnobInputJobPossible(int16_t fn);   // the model has that input
int16_t carKnobInputJobValue(int16_t fn);   // what the knob gives on it now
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
// after a model load; settings copied from another model (fromModelFile
// false) leave this model's output limits alone
void carSettingsLoad(bool fromModelFile = true);
void carSettingsChanged();    // after an edit: saved by carPeriodic()
// longest text the settings can take in the model file (every setting at
// its longest value, P2 and P3 all different): the save buffer holds it
size_t carSettingsTextMax();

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
// launch power (%) t ms after the launch, during the hold (profile)
int32_t carLaunchPowerStatic(const CarSettings & c, uint32_t t);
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

// where laps come from (CAR SETUP > Laps > Lap source)
enum CarLapSource {
  CAR_LAPS_AUTO,     // EasyLap from either link (the AUX port first), and the lap button
  CAR_LAPS_AUX,      // EasyLap lines on the AUX port only
  CAR_LAPS_TELEM,    // EasyLap text in telemetry (the FM sensor) only
  CAR_LAPS_BUTTON,   // the lap switch or a trim set to Lap only
};

// called from the CRSF telemetry parser with the flight mode text
void carLapText(uint8_t module, const char * text);
// EasyLap on the AUX port: an ESP32 next to the radio writes "EZ <text>"
// lines at 115200 baud, the same texts as the FM sensor; "EZ NOLINK" when it
// hears no trackside. It plugs into the AUX socket on the side (S pin, read
// in software; a line counts the second time in a row) or the internal AUX1
// header (SYS > Hardware > Serial port: AUX1 = LUA). The radio reads them
// itself (carPeriodic) while the lap source takes the AUX port; in Auto, FM
// text is only noted while AUX lap text came in the last 3 s.
bool carLapsNoLink();            // the AUX port says: no trackside link
const char * carLapInputText();  // what the lap input gets now (setup screen)
bool carAuxSocketBusy();         // something drives the AUX socket (a lap receiver)
bool carAuxSocketPwm(bool on);   // the PWM output tool takes the socket / gives it back
// SYS > HARDWARE > AUX socket (g_eeGeneral.carAuxSocket): what the socket on
// the side does. Laps: EasyLap lines (the default). Servo: the servo tools
// (PWM output, PN servo) may drive it. Off: nothing touches it.
enum CarAuxSocket : uint8_t { CAR_SOCKET_LAPS, CAR_SOCKET_SERVO, CAR_SOCKET_OFF };
extern const char * const carAuxSocketNames[];   // "Laps", "Servo", "Off"
// TEST BUILD: a PN Racing servo on the AUX socket (SYS > TOOLS > PN servo test)
struct CarPnTest {
  uint16_t polls, echoes, replies, bad, bytes;
  uint8_t raw[14];    // what came after the last poll's own echo
  uint8_t rawLen;
  char version[8];    // "031201": firmware V031201
};
extern CarPnTest carPnTest;
uint8_t carPnTestStart();   // 0 started, 1 the socket isn't set to Servo, 2 something sends on it
void carPnTestStop();
void carPnTestRun();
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
