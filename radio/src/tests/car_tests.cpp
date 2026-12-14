/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 */

// edgetx-car: tests for the car function layer, and (with CAR_SHOTS set to a
// folder) PNG screenshots of the car screens for UX review.

#include "gtests.h"

#if defined(CAR_FORK)

#include "car/car.h"
#include "os/time.h"
#include "gui/128x64/view_main_car.h"
#include "telemetry/telemetry.h"
#include "telemetry/crossfire.h"
#include "crc.h"
#include "simulcd.h"
#include "stb/stb_image_write.h"
#include "location.h"

#include <stdlib.h>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

static constexpr uint8_t NCH = 6;

class CarTest : public EdgeTxTest
{
 protected:
  void SetUp() override
  {
    EdgeTxTest::SetUp();
    carPopupHide();
    carSettingsDefaults();
    carResetState();
    carLapsReset();
  }

  // the car settings are global: put back the power-on state (all zero,
  // no car channel) so the other test suites see the plain mixer
  void TearDown() override
  {
    memset(&carSettings, 0, sizeof(carSettings));
    carResetState();
    carLapsClear();
    carPopupHide();
    g_model.carType = 0;
    EdgeTxTest::TearDown();
  }

  // runs the car layer on one frame: wheel st and trigger th in -1024..1024,
  // channels = controls + trims, other channels 0
  void run(uint32_t now, int32_t st, int32_t th, int32_t stTrim = 0, int32_t thTrim = 0)
  {
    for (auto & v : q) v = 0;
    q[0] = (st + stTrim) * 256;
    q[1] = (th + thTrim) * 256;
    carApplyFunctionsAt(q, NCH, now, st, th);
  }

  int32_t out(uint8_t ch) const { return q[ch] / 256; }

  int32_t q[NCH];
};

TEST_F(CarTest, DefaultsChangeNothing)
{
  int32_t in[NCH] = {123457, -98765, 4321, -1, 262144, -262144};
  int32_t v[NCH];
  for (uint32_t t = 1000; t < 1500; t += 10) {
    memcpy(v, in, sizeof(v));
    carApplyFunctionsAt(v, NCH, t, in[0] / 256, in[1] / 256);
    for (uint8_t i = 0; i < NCH; i++) EXPECT_EQ(v[i], in[i]) << "ch " << (int)i;
  }
}

TEST_F(CarTest, ThrottleRates)
{
  carSettings.thFwdRate = 50;
  carSettings.thBrkRate = 40;
  run(1000, 0, 1024);
  EXPECT_EQ(out(1), 512);
  run(1010, 0, -1024);
  EXPECT_EQ(out(1), -409);
  run(1020, 0, 0);
  EXPECT_EQ(out(1), 0);
}

TEST_F(CarTest, FullThrottlePoint)
{
  carSettings.thFwdFull = 80;
  carSettings.thBrkFull = 50;
  run(1000, 0, 820);
  EXPECT_EQ(out(1), 1024);
  run(1010, 0, 410);
  EXPECT_EQ(out(1), 512);
  run(1020, 0, -512);
  EXPECT_EQ(out(1), -1024);
}

TEST_F(CarTest, ThrottleExpoKeepsEnds)
{
  carSettings.thFwdExpo = 50;
  run(1000, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  run(1010, 0, 512);
  EXPECT_LT(out(1), 512);   // softer around neutral
  EXPECT_GT(out(1), 0);
}

TEST_F(CarTest, Punch)
{
  carSettings.thPunch = 10;
  run(1000, 0, 100);
  EXPECT_EQ(out(1), 102 + 90);
  run(1010, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  run(1020, 0, 0);
  EXPECT_EQ(out(1), 0);     // no punch at neutral
}

TEST_F(CarTest, NeutralBrakeAndIdleUp)
{
  carSettings.thNeutBrk = 20;
  run(1000, 0, 0);
  EXPECT_EQ(out(1), -204);
  run(1010, 0, 1024);
  EXPECT_EQ(out(1), 1024);

  carSettings.thIdleUp = 10;
  carSettings.thIdleSw = SWSRC_ON;
  run(1020, 0, 0);
  EXPECT_EQ(out(1), 102);   // idle up wins over neutral brake
}

TEST_F(CarTest, EngineCut)
{
  carSettings.thCutSw = SWSRC_ON;
  carSettings.thCutPos = -100;
  run(1000, 0, 1024);
  EXPECT_EQ(out(1), -1024);
}

TEST_F(CarTest, AbsPulses)
{
  CarSettings & c = carSettings;
  c.absOn = 1;
  c.absPoint = 50;
  c.absRelease = 50;
  c.absRate = 10;   // 100 ms period
  c.absDuty = 50;
  c.absDelay = 10;  // 100 ms
  run(1000, 0, -1024);
  EXPECT_EQ(out(1), -1024);          // starts
  run(1060, 0, -1024);
  EXPECT_EQ(out(1), -1024);          // still in the delay
  run(1110, 0, -1024);
  EXPECT_EQ(out(1), -1024);          // pulse on
  run(1160, 0, -1024);
  EXPECT_EQ(out(1), -512);           // released
  run(1210, 0, -1024);
  EXPECT_EQ(out(1), -1024);          // on again

  // below the ABS point: no pulses
  carResetState();
  run(2000, 0, -400);
  run(2160, 0, -400);
  EXPECT_EQ(out(1), -400);
}

TEST_F(CarTest, TractionRamp)
{
  carSettings.tcOn = 1;
  carSettings.tcMode = 1;
  carSettings.tcRise = 100;  // 1 s from neutral to full
  run(1000, 0, 0);
  run(1010, 0, 1024);
  EXPECT_EQ(out(1), 10);
  int32_t last = out(1);
  uint32_t t = 1010;
  while (t < 2200) {
    t += 10;
    run(t, 0, 1024);
    EXPECT_GE(out(1), last);
    last = out(1);
  }
  EXPECT_EQ(out(1), 1024);
  // back to neutral and again: the ramp restarts
  run(t + 10, 0, 0);
  run(t + 20, 0, 1024);
  EXPECT_EQ(out(1), 10);
}

TEST_F(CarTest, TractionPulses)
{
  carSettings.tcOn = 1;
  carSettings.tcMode = 0;
  carSettings.tcPoint = 50;
  carSettings.tcCut = 50;
  carSettings.tcRate = 10;
  carSettings.tcDuty = 50;
  run(2000, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  run(2060, 0, 1024);
  EXPECT_EQ(out(1), 512);
  run(2110, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  // under the point: untouched
  run(2160, 0, 300);
  EXPECT_EQ(out(1), 300);
}

TEST_F(CarTest, SteeringDualRateAndSpeed)
{
  carSettings.stDr = 80;
  run(1000, -1024, 0);
  EXPECT_EQ(out(0), -819);

  carSettings.stDr = 100;
  carSettings.stTurnSpd = 100;  // 1 s for a full sweep (2048)
  carResetState();
  run(1000, 0, 0);
  run(1010, 1024, 0);
  EXPECT_EQ(out(0), 20);
  uint32_t t = 1010;
  while (t < 1600) {
    t += 10;
    run(t, 1024, 0);
  }
  EXPECT_EQ(out(0), 1024);
  // return speed OFF: back to centre at once
  run(t + 10, 0, 0);
  EXPECT_EQ(out(0), 0);
}

TEST_F(CarTest, FourWheelSteering)
{
  carSettings.ws4Ch = 3;
  carSettings.ws4Rate = 50;
  carSettings.ws4Mode = 0;
  run(1000, 1024, 0);
  EXPECT_EQ(out(2), 0);
  EXPECT_EQ(out(0), 1024);
  carSettings.ws4Mode = 1;
  run(1010, 1024, 0);
  EXPECT_EQ(out(2), -512);
  carSettings.ws4Mode = 2;
  run(1020, 1024, 0);
  EXPECT_EQ(out(2), 512);
  carSettings.ws4Mode = 3;
  run(1030, 1024, 0);
  EXPECT_EQ(out(2), -512);
  EXPECT_EQ(out(0), 0);
}

TEST_F(CarTest, DualEsc)
{
  carSettings.escCh = 4;
  carSettings.escRate = 100;
  carSettings.escMode = 0;
  run(1000, 0, 1024);
  EXPECT_EQ(out(3), 1024);
  EXPECT_EQ(out(1), 1024);
  carSettings.escMode = 1;
  run(1010, 0, 1024);
  EXPECT_EQ(out(3), 1024);
  EXPECT_EQ(out(1), 0);
  carSettings.escMode = 2;
  run(1020, 0, 1024);
  EXPECT_EQ(out(3), 0);
  EXPECT_EQ(out(1), 1024);
}

TEST_F(CarTest, GyroGain)
{
  carSettings.gyroCh = 3;
  carSettings.gyroGain1 = 40;
  carSettings.gyroGain2 = 80;
  run(1000, 0, 0);
  EXPECT_EQ(out(2), 409);
  carSettings.gyroSw = SWSRC_ON;
  run(1010, 0, 0);
  EXPECT_EQ(out(2), 819);
}

TEST_F(CarTest, BrakeMix)
{
  carSettings.bmixCh = 3;
  carSettings.bmixRate = 100;
  run(1000, 0, -1024);
  EXPECT_EQ(out(2), -1024);
  run(1010, 0, 1024);
  EXPECT_EQ(out(2), 0);
  carSettings.bmixRate = -50;
  run(1020, 0, -1024);
  EXPECT_EQ(out(2), 512);
}

TEST_F(CarTest, LaunchControl)
{
  CarSettings & c = carSettings;
  c.thLaunch = 30;
  c.thLaunchSw = SWSRC_ON;
  c.lcHold = 50;   // 500 ms
  c.lcRamp = 30;   // 300 ms
  run(1000, 0, 0);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_READY);
  run(1010, 0, 1024);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_ACTIVE);
  EXPECT_EQ(out(1), 307);
  run(1400, 0, 1024);
  EXPECT_EQ(out(1), 307);
  run(1660, 0, 1024);
  EXPECT_EQ(out(1), 307 + (1024 - 307) * 150 / 300);
  run(1900, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  // part throttle under the launch level is not raised
  run(1910, 0, 0);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_READY);
  run(1920, 0, 200);
  EXPECT_EQ(out(1), 200);
}

TEST_F(CarTest, LaunchWaitsForNeutral)
{
  carSettings.thLaunch = 30;
  carSettings.thLaunchSw = SWSRC_ON;
  run(1000, 0, 1024);   // armed with the trigger pulled
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_OFF);
  EXPECT_EQ(out(1), 1024);
}

TEST_F(CarTest, StaticShapeMatchesMixer)
{
  carSettings.thFwdRate = 70;
  carSettings.thBrkRate = 60;
  carSettings.thFwdExpo = 30;
  carSettings.thBrkExpo = -20;
  carSettings.thPunch = 5;
  carSettings.thNeutBrk = 10;
  uint32_t t = 1000;
  for (int32_t x = -1024; x <= 1024; x += 64) {
    run(t += 10, 0, x);
    EXPECT_EQ(out(1), carShapeThrottleStatic(carSettings, x)) << "x " << x;
  }
}

TEST_F(CarTest, SettingsSaveAndLoad)
{
  // every setting at a non-default value goes through the model's User Data
  carSettings.thFwdRate = 77;
  carSettings.thPunch = 12;
  carSettings.cellAlarm = 355;
  carSettings.cells = 2;
  carSettings.kn2Fn = CAR_KNOB_GYRO;
  carSettings.kn2Min = -40;
  carSettings.raceSw = SWSRC_ON;
  carSettings.lapTarget = 1695;
  CarSettings saved = carSettings;
  carSettingsChanged();
  carPeriodic();                       // writes User Data "car"
  ASSERT_NE(g_model.getUserData("car"), nullptr);

  carSettingsDefaults();
  EXPECT_EQ(carSettings.thFwdRate, 100);
  carSettingsLoad();
  EXPECT_EQ(memcmp(&saved, &carSettings, sizeof(saved)), 0);

  // all defaults: the entry is removed
  carSettingsDefaults();
  carSettingsChanged();
  carPeriodic();
  EXPECT_EQ(g_model.getUserData("car"), nullptr);
}

TEST_F(CarTest, LoadClampsAndIgnoresUnknown)
{
  g_model.setUserData("car", "tfr=500;zzz=3;tpu=-9;lpt=1700;");
  carSettingsLoad();
  EXPECT_EQ(carSettings.thFwdRate, 100);
  EXPECT_EQ(carSettings.thPunch, 0);
  EXPECT_EQ(carSettings.lapTarget, 1700);
  g_model.deleteUserData("car");
}

TEST_F(CarTest, TargetFromBestLap)
{
  EXPECT_FALSE(carSetTargetFromBest());
  carLaps.count = 2;
  carLaps.laps[0] = {1, 17412};
  carLaps.laps[1] = {2, 16956};
  carLaps.bestMs = 16956;
  carLaps.bestLap = 2;
  EXPECT_TRUE(carSetTargetFromBest());
  EXPECT_EQ(carSettings.lapTarget, 1696);
}

TEST_F(CarTest, KnobAndKeyLookup)
{
  EXPECT_EQ(carKnobFor(&carSettings.thPunch), -1);
  carSettings.kn2Fn = CAR_KNOB_PUNCH;
  EXPECT_EQ(carKnobFor(&carSettings.thPunch), 1);
  // S3 is not a pot on the MT12 (nothing fitted): it sets nothing
  carSettings.kn3Fn = CAR_KNOB_BRK_RATE;
  EXPECT_FALSE(carKnobUsable(2));
  EXPECT_EQ(carKnobFor(&carSettings.thBrkRate), -1);
  carSettings.kn1Fn = CAR_KNOB_GYRO;
  EXPECT_EQ(carKnobFor(&carSettings.gyroGain2), 0);
  EXPECT_EQ(carKeyFor(CAR_KEY_ABS), -1);
  carSettings.key4 = CAR_KEY_ABS;
  EXPECT_EQ(carKeyFor(CAR_KEY_ABS), 3);
}

TEST_F(CarTest, ManualCellCount)
{
  carSettings.cells = 3;
  EXPECT_EQ(carCellCount(), 3);
  EXPECT_EQ(carCellCentivolts(), -1);   // no telemetry in the test
}

// ---- channel ownership: one function per channel

TEST_F(CarTest, GyroCantTakeTheThrottleChannel)
{
  carSettings.gyroCh = 2;          // the throttle channel
  carSettings.gyroGain1 = 40;
  run(1000, 0, 700);
  EXPECT_EQ(out(1), 700);          // throttle untouched, gyro is off
  EXPECT_FALSE(carChannelOwned(carSettings, &carSettings.gyroCh));
  EXPECT_EQ(carChannelUser(carSettings, 2, &carSettings.gyroCh), CAR_CH_THROTTLE);
}

TEST_F(CarTest, SharedAuxChannelFirstFunctionWins)
{
  carSettings.ws4Ch = 3;
  carSettings.ws4Mode = 1;
  carSettings.ws4Rate = 50;
  carSettings.escCh = 3;           // same channel as 4WS
  carSettings.bmixCh = 3;
  run(1000, 1024, 1024);
  EXPECT_EQ(out(2), -512);         // 4WS output, not ESC or brake mix
  EXPECT_TRUE(carChannelOwned(carSettings, &carSettings.ws4Ch));
  EXPECT_FALSE(carChannelOwned(carSettings, &carSettings.escCh));
  EXPECT_FALSE(carChannelOwned(carSettings, &carSettings.bmixCh));
}

TEST_F(CarTest, SteeringAndThrottleOnOneChannel)
{
  carSettings.thCh = 1;            // same as steering
  carSettings.thFwdRate = 50;
  run(1000, 1024, 0);
  EXPECT_EQ(out(0), 1024);         // the throttle shaping is not applied to it
}

TEST_F(CarTest, TwoKnobsOnOneFunctionFirstWins)
{
  carSettings.kn1Fn = CAR_KNOB_PUNCH;
  carSettings.kn1Min = 5;
  carSettings.kn1Max = 5;
  carSettings.kn2Fn = CAR_KNOB_PUNCH;
  carSettings.kn2Min = 25;
  carSettings.kn2Max = 25;
  run(1000, 0, 0);
  EXPECT_EQ(carEffectiveSettings().thPunch, 5);
  EXPECT_EQ(carKnobFor(&carSettings.thPunch), 0);
}

TEST_F(CarTest, TrimKeyDoesNotFightAKnob)
{
  carSettings.kn1Fn = CAR_KNOB_PUNCH;
  carSettings.key1 = CAR_KEY_PUNCH;
  int16_t before = carSettings.thPunch;
  EXPECT_TRUE(carTrackKey(0, true, true));
  EXPECT_EQ(carSettings.thPunch, before);
  EXPECT_STREQ(carPopupValue(), "KNOB S1");
}

TEST_F(CarTest, TemplateClearsTheLastTemplate)
{
  g_model.carType = CAR_TYPE_CRAWLER;
  carApplyTemplate();
  EXPECT_EQ(carSettings.ws4Ch, 3);
  strcpy(g_model.limitData[6].name, "MYLT");    // a name you typed
  g_model.carType = CAR_TYPE_DRIFT;
  carApplyTemplate();
  EXPECT_EQ(carSettings.ws4Ch, 0);                 // rear steering removed
  EXPECT_EQ(carSettings.gyroCh, 3);
  EXPECT_EQ(carSettings.thNeutBrk, 0);
  EXPECT_TRUE(carChannelOwned(carSettings, &carSettings.gyroCh));
  EXPECT_EQ(g_model.limitData[3].name[0], '\0');   // "2SPD" from the crawler cleared
  EXPECT_STREQ(g_model.limitData[6].name, "MYLT");
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
}

// ---- A1: trims are an offset, never a pulled trigger

TEST_F(CarTest, ThrottleTrimIsNotAPulledTrigger)
{
  carSettings.thPunch = 10;
  run(1000, 0, 0, 0, 40);          // trigger at rest, throttle trim +40
  EXPECT_EQ(out(1), 40);           // no punch: the car doesn't creep
  run(1010, 0, 100, 0, 40);
  EXPECT_EQ(out(1), 40 + 102 + 90);   // punch on the movement, trim added
  run(1020, 0, 0, 0, 40);
  EXPECT_EQ(out(1), 40);
}

TEST_F(CarTest, NegativeTrimKeepsNeutralBrakeAndLaunch)
{
  carSettings.thNeutBrk = 20;
  carSettings.thLaunch = 30;
  carSettings.thLaunchSw = SWSRC_ON;
  run(1000, 0, 0, 0, -40);
  EXPECT_EQ(out(1), -40 - 204);    // drag brake from the trimmed neutral
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_READY);
  run(1010, 0, 1024, 0, -40);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_ACTIVE);
  EXPECT_EQ(out(1), -40 + 307);
}

TEST_F(CarTest, BrakeFromTrimmedNeutral)
{
  carSettings.thBrkRate = 50;
  run(1000, 0, 0, 0, 30);
  run(1010, 0, -1024, 0, 30);
  EXPECT_EQ(out(1), 30 - 512);
}

TEST_F(CarTest, ChannelNotFollowingTheTriggerIsLeftAlone)
{
  carSettings.thPunch = 10;
  carSettings.thFwdRate = 50;
  for (auto & v : q) v = 0;
  q[1] = -600 * 256;               // reversed in a mix: trigger forward, channel negative
  carApplyFunctionsAt(q, NCH, 1000, 0, 600);
  EXPECT_EQ(out(1), -600);
}

TEST_F(CarTest, SteeringTrimKeptWithDualRate)
{
  carSettings.stDr = 50;
  run(1000, 0, 0, 40, 0);
  EXPECT_EQ(out(0), 40);           // centre stays where the trim put it
  run(1010, 1024, 0, 40, 0);
  EXPECT_EQ(out(0), 40 + 512);     // dual rate scales the movement only
}

TEST_F(CarTest, SteeringExpoSoftensCentre)
{
  carSettings.stExpo = 50;
  run(1000, 512, 0);
  EXPECT_LT(out(0), 512);
  EXPECT_GT(out(0), 0);
  run(1010, -1024, 0);
  EXPECT_EQ(out(0), -1024);        // ends stay
}

TEST_F(CarTest, KnobSetsSteeringDualRate)
{
  carSettings.kn1Fn = CAR_KNOB_ST_DR;
  carSettings.kn1Min = 60;
  carSettings.kn1Max = 60;         // the knob's whole travel gives 60 %
  run(1000, 1024, 0);
  EXPECT_EQ(carEffectiveSettings().stDr, 60);
  EXPECT_EQ(out(0), 614);
  EXPECT_EQ(carKnobFor(&carSettings.stDr), 0);
}

TEST_F(CarTest, TrackKeyStepsSteeringDualRate)
{
  carSettings.key3 = CAR_KEY_ST_DR;
  EXPECT_TRUE(carTrackKey(2, false, true));
  EXPECT_EQ(carSettings.stDr, 99);
}

// ---- racing mode locks

TEST_F(CarTest, RacingModeLocksChosenTrims)
{
  carSettings.raceLockT = (1 << 2);           // T3
  EXPECT_FALSE(carTrimLocked(2));             // racing mode off
  carSettings.raceSw = SWSRC_ON;
  EXPECT_TRUE(carTrimLocked(2));
  EXPECT_FALSE(carTrimLocked(1));             // T2 stays free
}

TEST_F(CarTest, RacingModeHoldsChosenKnobs)
{
  carSettings.raceSw = SWSRC_ON;
  carSettings.raceLockS = (1 << 0);           // S1 locked, S2 free
  int16_t pots[2] = {300, 500};
  carFreezeKnobs(pots, 2);
  EXPECT_EQ(pots[0], 300);
  pots[0] = -700;                             // knob turned while racing
  pots[1] = -200;
  carFreezeKnobs(pots, 2);
  EXPECT_EQ(pots[0], 300);                    // held
  EXPECT_EQ(pots[1], -200);                   // free
  carSettings.raceSw = SWSRC_NONE;            // racing mode off: live again
  pots[0] = -700;
  carFreezeKnobs(pots, 2);
  EXPECT_EQ(pots[0], -700);
}

// ---- servo test

TEST_F(CarTest, ServoTestSweepsOnlyServos)
{
  EXPECT_FALSE(carServoTestAllowed(2));       // the throttle channel
  EXPECT_TRUE(carServoTestAllowed(1));
  carServoTest(3);
  uint32_t now = time_get_ms() + 50;          // within the 200 ms the screen keeps it on
  for (auto & v : q) v = 0;
  carApplyFunctionsAt(q, NCH, now, 0, 0);
  uint32_t phase = now % 4000;
  int32_t expected = phase < 2000 ? -1024 + (int32_t)(2048 * phase / 2000)
                                  : 1024 - (int32_t)(2048 * (phase - 2000) / 2000);
  EXPECT_EQ(out(2), expected);
  carServoTest(2);                            // throttle: refused, nothing moves
  for (auto & v : q) v = 0;
  carApplyFunctionsAt(q, NCH, now + 10, 0, 0);
  EXPECT_EQ(out(1), 0);
}

TEST_F(CarTest, DefaultsTable)
{
  EXPECT_EQ(carDefaults().stDr, 100);
  EXPECT_EQ(carDefaults().thBrkFull, 100);
  EXPECT_EQ(carDefaults().raceLockT, 0);
}

TEST_F(CarTest, AuxChannelsFollowTheMovementNotTheTrim)
{
  carSettings.ws4Ch = 3;
  carSettings.ws4Mode = 1;
  carSettings.ws4Rate = 100;
  carSettings.escCh = 4;
  run(1000, 0, 0, 50, 30);
  EXPECT_EQ(out(2), 0);            // rear steering centred: front trim not copied
  EXPECT_EQ(out(3), 0);            // front ESC at neutral: rear trim not copied
  carSettings.escMode = 1;         // front only: rear ESC at its trimmed neutral
  run(1010, 0, 1024, 50, 30);
  EXPECT_EQ(out(1), 30);
  EXPECT_EQ(out(3), 1024);
}

// ---- A2: slow settings keep their time at 1 ms mixer cycles

TEST_F(CarTest, TractionRampTimeAt1msCycles)
{
  carSettings.tcOn = 1;
  carSettings.tcMode = 1;
  carSettings.tcRise = 200;        // 2.00 s from neutral to full
  run(1000, 0, 0);
  uint32_t t = 1000;
  do {
    run(++t, 0, 1024);
  } while (out(1) < 1024 && t < 5000);
  EXPECT_NEAR((int)(t - 1000), 2000, 10);
}

TEST_F(CarTest, SteeringSpeedTimeAt1msCycles)
{
  carSettings.stTurnSpd = 30;      // 0.30 s for a full sweep (2048)
  run(1000, 0, 0);
  uint32_t t = 1000;
  do {
    run(++t, 1024, 0);
  } while (out(0) < 1024 && t < 5000);
  EXPECT_NEAR((int)(t - 1000), 150, 3);   // centre to full = half a sweep
}

TEST_F(CarTest, TractionRampAfterLaunch)
{
  carSettings.thLaunch = 30;
  carSettings.thLaunchSw = SWSRC_ON;
  carSettings.lcHold = 10;         // 0.10 s
  carSettings.lcRamp = 0;
  carSettings.tcOn = 1;
  carSettings.tcMode = 1;
  carSettings.tcRise = 100;        // 1.00 s for the full range
  run(1000, 0, 0);
  uint32_t t = 1000;
  for (int i = 0; i < 120; i++) run(++t, 0, 1024);   // hold ends at 1100
  // from the launch level the traction ramp still limits the rise:
  // 20 ms after the hold, about 307 + 20 ms x 1.024 / ms, not full throttle
  EXPECT_LT(out(1), 400);
  EXPECT_GT(out(1), 300);
}

// ---- A3: cell count only from a believable pack voltage

TEST_F(CarTest, CellsFromVoltage)
{
  EXPECT_EQ(carCellsFromVoltage(420), 1);
  EXPECT_EQ(carCellsFromVoltage(840), 2);
  EXPECT_EQ(carCellsFromVoltage(760), 2);
  EXPECT_EQ(carCellsFromVoltage(1260), 3);
  EXPECT_EQ(carCellsFromVoltage(1110), 3);
  EXPECT_EQ(carCellsFromVoltage(2520), 6);
  EXPECT_EQ(carCellsFromVoltage(660), 2);    // LiFe 2S at 3.30 V
  EXPECT_EQ(carCellsFromVoltage(600), 0);    // 6.0 V receiver supply: no pack fits
  EXPECT_EQ(carCellsFromVoltage(500), 0);
  EXPECT_EQ(carCellsFromVoltage(0), 0);
}

TEST_F(CarTest, BatterySensorChoice)
{
  MODEL_RESET();
  carSettingsDefaults();
  EXPECT_EQ(carBatterySensor(), -1);         // no sensors
  g_model.telemetrySensors[3].init("RxBt", UNIT_VOLTS, 2);
  g_model.telemetrySensors[5].init("Vbat", UNIT_VOLTS, 2);
  EXPECT_EQ(carBatterySensor(), 3);          // RxBt by default
  carSettings.battSensor = 6;                // sensor 5 chosen
  EXPECT_EQ(carBatterySensor(), 5);
  carSettings.battSensor = 9;                // a deleted sensor: none
  EXPECT_EQ(carBatterySensor(), -1);
  carSettings.rxSensor = 0;
  EXPECT_EQ(carReceiverCentivolts(), -1);
  MODEL_RESET();
}

// ---- A4: EasyLap text

TEST_F(CarTest, EasyLapRunAndMissedLaps)
{
  carLapText(EXTERNAL_MODULE, "EZ WAIT");    // first text: only primes
  EXPECT_TRUE(carLaps.waiting);
  carLapText(EXTERNAL_MODULE, "L0 START");
  EXPECT_EQ(carLaps.runStartMs, carLaps.lastCrossMs);
  carLapText(EXTERNAL_MODULE, "L1 17.123");
  carLapText(EXTERNAL_MODULE, "L1 17.123");  // repeated by the trackside: once
  carLapText(EXTERNAL_MODULE, "L2 16.9");
  EXPECT_EQ(carLaps.received, 2);
  EXPECT_EQ(carLaps.bestMs, 16900u);
  carLapText(EXTERNAL_MODULE, "L4 17.000");  // L3 was lost
  EXPECT_EQ(carLaps.total, 4);
  EXPECT_EQ(carLaps.received, 3);
  EXPECT_EQ(carLaps.missed, 1);
  EXPECT_EQ(carLaps.sumMs, 17123u + 16900u + 17000u);
  // lap numbers go back without "L0 START": a new run
  carLapText(EXTERNAL_MODULE, "L1 18.000");
  EXPECT_EQ(carLaps.total, 1);
  EXPECT_EQ(carLaps.received, 1);
  EXPECT_EQ(carLaps.missed, 0);
  EXPECT_EQ(carLaps.bestMs, 18000u);
}

TEST_F(CarTest, EasyLapIgnoresBadText)
{
  carLapText(EXTERNAL_MODULE, "EZ WAIT");
  carLapText(EXTERNAL_MODULE, "ACRO");
  carLapText(EXTERNAL_MODULE, "L5");
  carLapText(EXTERNAL_MODULE, "L5 abc");
  carLapText(EXTERNAL_MODULE, "Lx 17.0");
  carLapText(EXTERNAL_MODULE, "L6 0.000");
  EXPECT_EQ(carLaps.received, 0);
}

TEST_F(CarTest, EasyLapOnlyFromTheTracksideModule)
{
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
  g_model.moduleData[EXTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
  carLapText(EXTERNAL_MODULE, "EZ WAIT");
  carLapText(INTERNAL_MODULE, "L1 17.000");  // the car's own link: not a lap
  EXPECT_EQ(carLaps.received, 0);
  carLapText(EXTERNAL_MODULE, "L1 17.000");
  EXPECT_EQ(carLaps.received, 1);
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_NONE;
  g_model.moduleData[EXTERNAL_MODULE].type = MODULE_TYPE_NONE;
}

// ---- the trackside (external) module's sensors don't replace the car's

static int sensorIndex(const char * label)
{
  for (int i = 0; i < MAX_TELEMETRY_SENSORS; i++)
    if (!strncmp(g_model.telemetrySensors[i].label, label, TELEM_LABEL_LEN)) return i;
  return -1;
}

TEST_F(CarTest, TracksideModuleSensorsIgnored)
{
  allowNewSensors = true;
  MODEL_RESET();
  for (auto & item : telemetryItems) item.clear();
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;   // values are only taken while streaming
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
  g_model.moduleData[EXTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;

  // CRSF battery frame: 12.6 V, 1.0 A, 500 mAh, 80 %
  uint8_t frame[] = {0xEA, 10, BATTERY_ID, 0x00, 126, 0x00, 10, 0x00, 0x01, 0xF4, 80, 0x00};
  frame[11] = crc8(&frame[2], frame[1] - 1);

  processCrossfireTelemetryFrame(EXTERNAL_MODULE, frame, sizeof(frame));
  EXPECT_LT(sensorIndex("RxBt"), 0);           // trackside: ignored
  processCrossfireTelemetryFrame(INTERNAL_MODULE, frame, sizeof(frame));
  EXPECT_GE(sensorIndex("RxBt"), 0);           // the car: used

  allowNewSensors = false;
  telemetryStreaming = 0;
  MODEL_RESET();
  for (auto & item : telemetryItems) item.clear();
}

TEST_F(CarTest, LapFormat)
{
  char buf[16];
  carFormatLap(buf, 17069);
  EXPECT_STREQ(buf, "17.069");
}

// ================================================================ screenshots

extern int carSetupItemCount();
extern const char * carSetupItemLabel(int k);
extern void carSetupRunItem(int k, event_t event);
extern void carSetupDrawHelp(int k);
extern void carSetupRunServo(int ch, event_t event);

// editing on a setup screen with the real key handling
// ---- laps without EasyLap, race timer, run summary, setup name

class CarTimingTest : public CarTest
{
 protected:
  void TearDown() override
  {
    carTestClockMs = 0;
    carLapsReset();
    CarTest::TearDown();
  }
};

TEST_F(CarTimingTest, ManualLapsFromTheLapKey)
{
  carSettings.lapMin = 30;                    // 3.0 s
  carTestClockMs = 1000;
  carManualLap();                             // first press: the run starts
  EXPECT_EQ(carLaps.lastCrossMs, 1000u);
  EXPECT_EQ(carLaps.total, 0);
  EXPECT_TRUE(carRun.active);
  carTestClockMs = 2000;
  carManualLap();                             // too soon: ignored
  EXPECT_EQ(carLaps.total, 0);
  carTestClockMs = 16000;
  carManualLap();
  carTestClockMs = 30500;
  carManualLap();
  EXPECT_EQ(carLaps.total, 2);
  EXPECT_EQ(carLaps.received, 2);
  EXPECT_EQ(carLaps.laps[0].ms, 15000u);
  EXPECT_EQ(carLaps.bestMs, 14500u);
  EXPECT_EQ(carLaps.bestLap, 2);
}

TEST_F(CarTimingTest, LapKeyWorksInRacingMode)
{
  carSettings.key3 = CAR_KEY_LAP;
  carSettings.raceLockT = 0x1f;               // every trim locked
  carSettings.raceSw = SWSRC_ON;
  EXPECT_FALSE(carTrimLocked(2));             // but not the lap key
  EXPECT_TRUE(carTrimLocked(1));
  carTestClockMs = 5000;
  EXPECT_TRUE(carTrackKey(2, true, true));
  EXPECT_EQ(carLaps.lastCrossMs, 5000u);      // the run started
}

TEST_F(CarTimingTest, LapSwitchCountsEachTimeItComesOn)
{
  carSettings.lapMin = 10;
  carSettings.lapSw = SWSRC_ON;               // on when the model loads: no lap
  carTestClockMs = 1000;
  carTimingTick();
  EXPECT_EQ(carLaps.lastCrossMs, 0u);
  carSettings.lapSw = SWSRC_NONE;             // off...
  carTimingTick();
  carSettings.lapSw = SWSRC_ON;               // ...on: the run starts
  carTestClockMs = 2000;
  carTimingTick();
  EXPECT_EQ(carLaps.lastCrossMs, 2000u);
  carTestClockMs = 3000;
  carTimingTick();                            // still on: nothing
  carSettings.lapSw = SWSRC_NONE;
  carTimingTick();
  carSettings.lapSw = SWSRC_ON;
  carTestClockMs = 21000;
  carTimingTick();
  EXPECT_EQ(carLaps.total, 1);
  EXPECT_EQ(carLaps.bestMs, 19000u);
}

TEST_F(CarTimingTest, RaceTimerFinishesOnTheLapAfterTimeUp)
{
  carSettings.raceLen = 4;                    // 1:00
  carSettings.raceStart = 1;                  // at the start line
  carSettings.raceAuto = 1;
  carSettings.lapMin = 10;
  EXPECT_EQ(carRaceRemainingMs(), 60000);     // not started: the full length
  carTestClockMs = 1000;
  carManualLap();                             // start line: run and race start
  EXPECT_TRUE(carRace.running);
  EXPECT_TRUE(carRacingMode());               // racing mode while it runs
  carTestClockMs = 21000;
  carManualLap();
  carTestClockMs = 31000;
  EXPECT_EQ(carRaceRemainingMs(), 30000);
  carTestClockMs = 41000;
  carManualLap();
  carTestClockMs = 61500;
  carTimingTick();
  EXPECT_TRUE(carRace.timeUp);
  EXPECT_FALSE(carRace.finished);             // the lap being driven ends it
  carTestClockMs = 75000;
  carManualLap();
  EXPECT_TRUE(carRace.finished);
  EXPECT_FALSE(carRacingMode());
  EXPECT_TRUE(carRunSummaryPending);
  CarRunSummary r;
  carRunSummaryGet(r);
  EXPECT_TRUE(r.valid);
  EXPECT_EQ(r.total, 3);
  EXPECT_EQ(r.bestMs, 20000u);
  EXPECT_EQ(r.avgMs, (20000u + 20000u + 34000u) / 3);
  EXPECT_EQ(r.durationMs, 74000u);
  // the next start line press arms a new race
  carTestClockMs = 90000;
  carManualLap();
  EXPECT_TRUE(carRace.running);
  EXPECT_FALSE(carRace.finished);
}

TEST_F(CarTimingTest, RaceTimerStartsOnTheSwitch)
{
  carSettings.raceLen = 8;
  carSettings.raceStart = 2;
  carSettings.raceStartSw = SWSRC_ON;         // on at load: no start
  carTestClockMs = 1000;
  carTimingTick();
  EXPECT_FALSE(carRace.running);
  carSettings.raceStartSw = SWSRC_NONE;
  carTimingTick();
  carSettings.raceStartSw = SWSRC_ON;
  carTestClockMs = 5000;
  carTimingTick();
  EXPECT_TRUE(carRace.running);
  EXPECT_EQ(carRace.endMs, 5000u + 120000u);
  carTestClockMs = 125000;                    // time up without laps: race over
  carTimingTick();
  EXPECT_TRUE(carRace.finished);
  EXPECT_TRUE(carRunSummaryPending);
}

TEST_F(CarTimingTest, ClearRunEndsTheRunAndResetsTheRace)
{
  carSettings.raceLen = 4;
  carSettings.raceStart = 1;
  carSettings.lapMin = 10;
  carTestClockMs = 1000;
  carManualLap();
  carTestClockMs = 16000;
  carManualLap();
  carTestClockMs = 20000;
  carRunClear();
  EXPECT_FALSE(carRun.active);
  EXPECT_FALSE(carRace.running);
  EXPECT_EQ(carLaps.total, 0);
  CarRunSummary r;
  carRunSummaryGet(r);                        // the run that just ended
  EXPECT_EQ(r.total, 1);
  EXPECT_EQ(r.durationMs, 19000u);
}

TEST_F(CarTimingTest, EasyLapStartBeginsTheRace)
{
  carSettings.raceLen = 4;
  carSettings.raceStart = 1;
  carTestClockMs = 1000;
  carLapText(EXTERNAL_MODULE, "EZ WAIT");     // first text: only primes
  carLapText(EXTERNAL_MODULE, "L0 START");
  EXPECT_TRUE(carRace.running);
  EXPECT_EQ(carRace.startMs, 1000u);
  carTestClockMs = 18000;
  carLapText(EXTERNAL_MODULE, "L1 17.000");
  EXPECT_EQ(carLaps.total, 1);
  CarRunSummary r;
  carRunSummaryGet(r);
  EXPECT_EQ(r.durationMs, 17000u);
}

// a scratch SD card with the chassis sheet of "MRX ME"
static std::filesystem::path carScratchSd(const char * setup)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path dir = fs::temp_directory_path() / "car_sd_test";
  fs::remove_all(dir, ec);
  fs::create_directories(dir / "CARSETUP", ec);
  std::ofstream f(dir / "CARSETUP" / "MRX ME.yml");
  f << "setups:\n  - name: Base\n    current: false\n  - name: " << setup
    << "\n    current: true\n";
  f.close();
  simuFatfsSetPaths(dir.string().c_str(), nullptr);
  return dir;
}

TEST_F(CarTimingTest, LapLogHasTheSetupAndRunsAreLogged)
{
  auto dir = carScratchSd("Wet track");
  strcpy(g_model.header.name, "MRX ME");
  carLapsReset();                             // model load: the sheet is read again
  EXPECT_STREQ(carSetupName(), "Wet track");

  carSettings.lapMin = 10;
  carTestClockMs = 1000;
  carManualLap();
  carTestClockMs = 18000;
  carManualLap();
  carPeriodic();                              // logs the lap
  carRunClear();
  carPeriodic();                              // logs the run

  std::string line;
  std::ifstream laps(dir / "LOGS" / "ezlap.csv");
  std::getline(laps, line);
  EXPECT_NE(line.find(",MRX ME,1,17000,,Wet track"), std::string::npos) << line;
  std::ifstream runs(dir / "LOGS" / "carruns.csv");
  std::getline(runs, line);
  EXPECT_NE(line.find(",MRX ME,Wet track,1,17000,17000,17,,,"), std::string::npos) << line;

  simuFatfsSetPaths(TESTS_PATH, nullptr);
  std::error_code ec;
  std::filesystem::remove_all(dir, ec);
  carLapsReset();
}

TEST_F(CarTimingTest, ChassisSetupNameFromTheSheet)
{
  const char * sheet =
      "# edgetx-car chassis setup sheet - MRX ME\n"
      "params:\n"
      "  - {name: Spring, side: F+R, type: list, options: [\"Soft\", \"Hard\"]}\n"
      "\n"
      "setups:\n"
      "  - name: Base\n"
      "    current: false\n"
      "    values:\n"
      "      Spring: Soft\n"
      "  - name: Wet track\n"
      "    current: true\n"
      "    date: 2026-12-14\n"
      "\n"
      "history: []\n";
  EXPECT_STREQ(carSetupNameFromText(sheet), "Wet track");
  EXPECT_STREQ(carSetupNameFromText("setups:\n  - name: \"Dry\"\n    current: true"), "Dry");
  EXPECT_STREQ(carSetupNameFromText("setups:\n  - name: A\n    current: false\n"), "");
  EXPECT_STREQ(carSetupNameFromText("history:\n  - name: A\n    current: true\n"), "");
}

TEST_F(CarTest, SetupScreenEditing)
{
#if defined(ROTARY_ENCODER_NAVIGATION)
  const int THR = 2;   // hub item "Throttle", first row "Fwd rate"
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  s_editMode = 0;
  carSetupRunItem(THR, EVT_ENTRY);
  carSetupRunItem(THR, EVT_KEY_BREAK(KEY_ENTER));   // edit
  EXPECT_GT(s_editMode, 0);
  for (int i = 0; i < 5; i++) carSetupRunItem(THR, EVT_ROTARY_LEFT);
  carSetupRunItem(THR, EVT_KEY_BREAK(KEY_ENTER));   // done
  EXPECT_LT(carSettings.thFwdRate, 100);
  EXPECT_GE(carSettings.thFwdRate, 50);

  // a row set by a knob can't be edited: the knob decides
  carSettingsDefaults();
  carSettings.kn1Fn = CAR_KNOB_FWD_RATE;
  menuVerticalPosition = 0;
  s_editMode = 0;
  carSetupRunItem(THR, EVT_ENTRY);
  carSetupRunItem(THR, EVT_KEY_BREAK(KEY_ENTER));
  for (int i = 0; i < 5; i++) carSetupRunItem(THR, EVT_ROTARY_LEFT);
  carSetupRunItem(THR, EVT_KEY_BREAK(KEY_ENTER));
  EXPECT_EQ(carSettings.thFwdRate, 100);
  s_editMode = 0;
#else
  GTEST_SKIP() << "no rotary encoder";
#endif
}

static void shot(const std::string & dir, const std::string & name)
{
  lcdRefresh();
  std::vector<uint8_t> img(LCD_W * LCD_H);
  for (int y = 0; y < LCD_H; y++)
    for (int x = 0; x < LCD_W; x++)
      img[y * LCD_W + x] = (simuLcdBuf[x + (y / 8) * LCD_W] & (1 << (y % 8))) ? 0 : 200;
  std::string path = dir + "/" + name + ".png";
  stbi_write_png(path.c_str(), LCD_W, LCD_H, 1, img.data(), LCD_W);
}

static std::string fileName(const char * label)
{
  std::string s;
  for (const char * p = label; *p; p++) {
    char c = *p;
    if ((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) s += c;
    else if (!s.empty() && s.back() != '_') s += '_';
  }
  return s;
}

static void addLap(uint16_t n, uint32_t ms)
{
  CarLapState & L = carLaps;
  if (L.count < CAR_MAX_LAPS) L.laps[L.count++] = {n, ms};
  L.total = n;
  L.received++;
  L.sumMs += ms;
  if (!L.bestMs || ms < L.bestMs) {
    L.bestMs = ms;
    L.bestLap = n;
  }
  L.seen = true;
}

TEST_F(CarTest, Screenshots)
{
  const char * dirEnv = getenv("CAR_SHOTS");
  if (!dirEnv) GTEST_SKIP() << "set CAR_SHOTS=<folder> to write the screens";
  std::string dir = dirEnv;

  strcpy(g_model.header.name, "MRX ME");
  carSettings.lapTarget = 1700;
  carSettings.thNeutBrk = 10;
  carSettings.absOn = 1;
  carSettings.thLaunch = 40;
  carSettings.thLaunchSw = SWSRC_ON;
  carSettings.ws4Ch = 3;
  carSettings.ws4Mode = 1;
  carSettings.gyroCh = 4;
  carSettings.key3 = CAR_KEY_ABS;
  carSettings.kn1Fn = CAR_KNOB_PUNCH;
  carSettings.kn1Max = 20;
  carSettings.cellAlarm = 350;
  carLapsClear();
  const uint32_t laps[] = {17412, 17069, 16988, 17230, 17105, 16950, 17320, 17001};
  for (uint16_t i = 0; i < DIM(laps); i++) addLap(i + 1, laps[i]);

  // one mixer pass: the screens read the settings the mixer uses
  carResetState();
  run(5000, 0, 0);

  // main screen, each car type and page
  for (uint8_t type = 0; type < CAR_TYPE_COUNT; type++) {
    g_model.carType = type;
    for (uint8_t page = 0; page < CAR_VIEW_COUNT; page++) {
      lcdClear();
      drawCarMainView(page);
      shot(dir, std::string("main_") + carTypeNames[type] + "_" + std::to_string(page));
    }
  }
  g_model.carType = 0;

  // launch armed (READY) on the race page, and a track key popup
  run(5020, 0, 0);
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_launch");
  carShowPopup("ABS", "ON");
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_popup");

  lcdClear();
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  menuCarAllLaps(EVT_ENTRY);
  shot(dir, "all_laps");

  // setup hub, top and scrolled
  for (int pos : {0, 3, 10, carSetupItemCount() - 1}) {
    lcdClear();
    menuVerticalPosition = pos;
    menuVerticalOffset = max(0, pos - (NUM_BODY_LINES - 1));
    s_editMode = 0;
    carSetupRunItem(-1, 0);
    shot(dir, "hub_" + std::to_string(pos));
  }

  // every setup screen, first row selected
  for (int k = 1; k < carSetupItemCount(); k++) {
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    s_editMode = 0;
    carSetupRunItem(k, EVT_ENTRY);
    lcdClear();
    carSetupRunItem(k, 0);
    shot(dir, "setup_" + std::to_string(k) + "_" + fileName(carSetupItemLabel(k)));
  }

  // hub order for each car type
  for (uint8_t type = 0; type < CAR_TYPE_COUNT; type++) {
    g_model.carType = type;
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    carSetupRunItem(-1, 0);
    shot(dir, std::string("hub_type_") + carTypeNames[type]);
  }
  g_model.carType = 0;

  // help pages
  for (int k : {0, 4, 14}) {
    lcdClear();
    carSetupDrawHelp(k);
    shot(dir, "help_" + fileName(carSetupItemLabel(k)));
  }

  // value being edited (blinks), a knob-set row (S1) and a trim-set row (T2)
  carSettings.kn1Fn = CAR_KNOB_PUNCH;
  carSettings.key2 = CAR_KEY_TH_FWD;
  run(5005, 0, 0);
  lcdClear();
  menuVerticalPosition = 1;
  menuVerticalOffset = 0;
  s_editMode = 1;
  carSetupRunItem(2, 0);
  shot(dir, "setup_throttle_editing");
  s_editMode = 0;
  carSettings.kn1Fn = 0;
  carSettings.key2 = 0;

  // servo screen of the steering channel, with a sub-trim and an end point set
  {
    LimitData * ld = limitAddress(0);
    ld->offset = makeLimitNumVal(25);
    ld->min = makeLimitNumVal(1000 - 850);   // left end 85 %
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    s_editMode = 0;
    carSetupRunServo(1, EVT_ENTRY);
    lcdClear();
    carSetupRunServo(1, 0);
    shot(dir, "servo_ch1");
    memset(ld, 0, sizeof(LimitData));
  }

  // quick adjust (Drive page ENTER), for each car type's default list
  for (uint8_t type = 0; type < CAR_TYPE_COUNT; type++) {
    g_model.carType = type;
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    s_editMode = 0;
    menuCarQuick(EVT_ENTRY);
    lcdClear();
    menuCarQuick(0);
    shot(dir, std::string("quick_") + carTypeNames[type]);
  }
  g_model.carType = 0;

  // setup wizard pages (ENTER moves on; the last page is not left)
  lcdClear();
  menuCarWizard(EVT_ENTRY);
  shot(dir, "wizard_1");
  for (int step = 2; step <= 9; step++) {
    lcdClear();
    menuCarWizard(EVT_KEY_BREAK(KEY_ENTER));   // goes to the next page
    lcdClear();
    menuCarWizard(0);
    shot(dir, "wizard_" + std::to_string(step));
  }

  // race timer: setup screen, Drive pages while it runs and after time up,
  // the run summary, and laps from the lap key (chassis sheet on the SD card)
  {
    auto sd = carScratchSd("Wet track");
    carSettings.raceLen = 20;                 // 5:00
    carSettings.raceStart = 1;
    carSettings.bigTimer = 3;                 // big timer shows the race
    carSettings.key5 = CAR_KEY_LAP;
    carSettings.thLaunch = 0;                 // launch tag off: the race tags show
    carSettings.thLaunchSw = SWSRC_NONE;
    carPopupHide();
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Race timer")) continue;
      lcdClear();
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
      s_editMode = 0;
      carSetupRunItem(k, 0);
      shot(dir, "setup_race_timer_on");
    }
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Laps")) continue;
      lcdClear();
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
      carSetupRunItem(k, 0);
      shot(dir, "setup_laps_manual");
    }

    carLapsReset();
    carResetState();
    run(6000, 0, 0);
    carSettings.lapMin = 100;
    lcdClear();
    drawCarMainView(CAR_VIEW_LAPS);
    shot(dir, "main_Race_1_lapkey");          // no laps yet, lap key set
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_ready");             // race armed: READY

    // a 5 minute heat of ~17 s laps
    const uint32_t start = 100000, end = start + 300000;
    carTestClockMs = start;
    carManualLap();                           // start line: run and race
    const uint32_t lapsMs[] = {17412, 17069, 16988, 17230, 17105, 16950, 17320, 17001, 16890};
    uint32_t t = start;
    for (int i = 0; t + 17500 < end; i++) {
      t += lapsMs[i % DIM(lapsMs)];
      carTestClockMs = t;
      carManualLap();
      if (t > start + 120000 && t < start + 140000) {
        carPopupHide();
        carTestClockMs = t + 6300;
        lcdClear();
        drawCarMainView(CAR_VIEW_DRIVE);
        shot(dir, "main_Race_race");
        g_model.carType = CAR_TYPE_BASH;
        lcdClear();
        drawCarMainView(CAR_VIEW_DRIVE);
        shot(dir, "main_Bash_race");
        g_model.carType = 0;
      }
    }
    carRun.minCv = 742;                       // as telemetry would give
    carRun.maxTemp10 = 685;
    carRun.topSpeed10 = 523;

    carTestClockMs = end + 1500;              // time up during a lap
    carTimingTick();
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_timeup");            // with the TIME UP popup
    carPopupHide();
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_lastlap");
    carTestClockMs = t + 17150;
    carManualLap();                           // the last lap: race finished
    carPopupHide();
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_finish");
    lcdClear();
    menuCarRunSummary(0);
    shot(dir, "run_summary");
    lcdClear();
    drawCarMainView(CAR_VIEW_LAPS);
    shot(dir, "main_Race_1_after");

    // a crawler course: laps over 100 s fit the list
    carLapsReset();
    carSettings.lapTarget = 15000;            // 150 s
    carSettings.lapMin = 10;
    carTestClockMs = 1000;
    carManualLap();
    for (uint32_t ms : {151234u, 139870u, 212480u, 98760u}) {
      carTestClockMs += ms;
      carManualLap();
    }
    carPopupHide();
    lcdClear();
    drawCarMainView(CAR_VIEW_LAPS);
    shot(dir, "main_Race_1_long");
    carSettings.lapTarget = 1700;

    carTestClockMs = 0;
    carLapsReset();
    carSettings.raceLen = 0;
    carSettings.bigTimer = 0;
    carSettings.key5 = 0;
    simuFatfsSetPaths(TESTS_PATH, nullptr);
    std::error_code ec;
    std::filesystem::remove_all(sd, ec);
  }

  // traction in ramp mode (rows change)
  carSettings.tcOn = 1;
  carSettings.tcMode = 1;
  run(5010, 0, 0);
  for (int k = 1; k < carSetupItemCount(); k++) {
    if (strcmp(carSetupItemLabel(k), "Traction")) continue;
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    carSetupRunItem(k, 0);
    shot(dir, "setup_traction_ramp");
  }
}

#endif  // CAR_FORK
