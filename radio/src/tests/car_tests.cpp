/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 */

// MT12 Surface: tests for the car function layer, and (with CAR_SHOTS set to a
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
#include "mixes.h"
#include <algorithm>
#include <set>
#include "hal/adc_driver.h"

#include <stdlib.h>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

static constexpr uint8_t NCH = 16;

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
    carRfReset();
    telemetryStreaming = 0;
  }

  // the car settings are global: put back the power-on state (all zero,
  // no car channel) so the other test suites see the plain mixer
  void TearDown() override
  {
    memset(&carSettings, 0, sizeof(carSettings));
    carResetState();
    carLapsClear();
    carPopupHide();
    carRfReset();
    telemetryStreaming = 0;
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
  carSettings.kn3Fn = CAR_KNOB_TC_CUT;
  EXPECT_FALSE(carKnobUsable(2));
  EXPECT_EQ(carKnobFor(&carSettings.tcCut), -1);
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

// ---- knobs on EdgeTX's inputs: steering D/R and expo, forward and brake rate

static std::vector<ExpoData *> inputLinesOf(mixsrc_t src)
{
  std::vector<ExpoData *> v;
  for (uint8_t i = 0; i < MAX_EXPOS; i++) {
    ExpoData * ed = expoAddress(i);
    if (!EXPO_VALID(ed)) break;
    if ((mixsrc_t)abs(ed->srcRaw) == src) v.push_back(ed);
  }
  return v;
}
static const mixsrc_t WHEEL_SRC = MIXSRC_FIRST_STICK + ADC_MAIN_ST;
static const mixsrc_t TRIGGER_SRC = MIXSRC_FIRST_STICK + ADC_MAIN_TH;
static uint16_t knobSource(int k) { return makeSourceNumVal(MIXSRC_FIRST_POT + k, true); }

TEST_F(CarTest, KnobOnSteeringDualRateIsTheInputWeight)
{
  ASSERT_TRUE(carKnobUsable(1));
  auto st = inputLinesOf(WHEEL_SRC);
  ASSERT_EQ(st.size(), 1u);
  st[0]->weight = makeSourceNumVal(80);           // the input's own weight
  carSettings.stDr = 60;                          // and the car's D/R
  ASSERT_TRUE(carKnobInputJobPossible(CAR_KNOB_ST_DR));
  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_ST_DR));   // Knobs: S2 = ST D/R
  EXPECT_EQ(st[0]->weight, knobSource(1));         // MDL > Inputs: the weight is S2
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_ST_DR);
  EXPECT_EQ(carSettings.kn2Fn, CAR_KNOB_NONE);     // it lives on the input
  EXPECT_EQ(carKnobFor(&carSettings.stDr), 1);     // the D/R row: S2, read-only

  // after the mixer the car's D/R stays neutral: the knob alone decides
  int16_t & pot2 = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX) + 1];
  pot2 = 512;                                     // S2 at 50 %
  carPeriodic();
  run(1000, 1024, 0);
  EXPECT_EQ(out(0), 1024);
  EXPECT_EQ(carEffectiveSettings().stDr, 50);      // the screens show the knob's 50 %
  EXPECT_EQ(carKnobInputJobValue(CAR_KNOB_ST_DR), 50);
  carPopupHide();
  pot2 = 1024;                                    // turned: on the strip
  carPeriodic();
  EXPECT_STREQ(carPopupLabel(), "ST D/R");
  EXPECT_STREQ(carPopupValue(), "100%");
  pot2 = -410;                                    // below the middle: the whole knob counts
  carPeriodic();
  EXPECT_EQ(carKnobInputJobValue(CAR_KNOB_ST_DR), -40);

  // a track key on the D/R: the knob decides
  carSettings.key3 = CAR_KEY_ST_DR;
  carTrackKey(2, true, true);
  EXPECT_STREQ(carPopupValue(), "KNOB S2");
  EXPECT_EQ(carSettings.stDr, 60);

  // the job off again: the input's own weight comes back, the car's D/R counts
  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_NONE));
  EXPECT_EQ(st[0]->weight, makeSourceNumVal(80));
  EXPECT_EQ(carKnobFor(&carSettings.stDr), -1);
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_NONE);
  run(1010, 1024, 0);
  EXPECT_EQ(out(0), 614);                         // 60 %
  pot2 = 0;
}

TEST_F(CarTest, KnobOnTheSteeringInputScalesTheWheel)
{
  // the whole way: wheel -> steering input (weight S2) -> CH1
  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_ST_DR));
  carSettings.stDr = 60;                          // neutral while S2 has the job
  anaSetFiltered(ADC_MAIN_ST, 1024);
  anaSetFiltered(adcGetInputOffset(ADC_INPUT_FLEX) + 1, 512);   // S2 at 50 %
  evalMixes(1);
  carPeriodic();
  evalMixes(1);
  EXPECT_NEAR(channelOutputs[0], 512, 6);
  anaSetFiltered(adcGetInputOffset(ADC_INPUT_FLEX) + 1, -512);  // below the middle
  evalMixes(1);
  EXPECT_NEAR(channelOutputs[0], -512, 6);        // reversed, as EdgeTX does
  anaSetFiltered(ADC_MAIN_ST, 0);
  anaSetFiltered(adcGetInputOffset(ADC_INPUT_FLEX) + 1, 0);
}

TEST_F(CarTest, KnobSetByHandOnTheInputsShows)
{
  // S2 put on the steering input's weight on MDL > Inputs, by hand
  auto st = inputLinesOf(WHEEL_SRC);
  ASSERT_EQ(st.size(), 1u);
  st[0]->weight = knobSource(1);
  carPeriodic();
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_ST_DR);       // the Knobs page shows it
  EXPECT_EQ(carKnobFor(&carSettings.stDr), 1);
  // an inverted source (-S1) on the expo counts too
  st[0]->curve.type = CURVE_REF_EXPO;
  st[0]->curve.value = makeSourceNumVal(-(MIXSRC_FIRST_POT + 0), true);
  carPeriodic();
  EXPECT_EQ(carKnobJob(0), CAR_KNOB_ST_EXPO);
  EXPECT_EQ(carKnobFor(&carSettings.stExpo), 0);
  // gone from the input: gone here
  st[0]->weight = makeSourceNumVal(100);
  carPeriodic();
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_NONE);
  EXPECT_EQ(carKnobFor(&carSettings.stDr), -1);
}

TEST_F(CarTest, KnobOnSteeringExpoIsTheInputExpo)
{
  auto st = inputLinesOf(WHEEL_SRC);
  ASSERT_EQ(st.size(), 1u);
  ASSERT_TRUE(carKnobJobSet(0, CAR_KNOB_ST_EXPO));
  EXPECT_EQ(st[0]->curve.type, CURVE_REF_EXPO);
  EXPECT_EQ(st[0]->curve.value, knobSource(0));
  EXPECT_EQ(carKnobFor(&carSettings.stExpo), 0);
  carSettings.stExpo = 30;                        // neutral while S1 has the job
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  pot = 205;                                      // 20 %
  carPeriodic();
  run(1000, 512, 0);
  EXPECT_EQ(out(0), 512);                         // no car expo on top
  EXPECT_EQ(carEffectiveSettings().stExpo, 20);
  ASSERT_TRUE(carKnobJobSet(0, CAR_KNOB_NONE));
  EXPECT_EQ(st[0]->curve.value, makeSourceNumVal(0));   // no expo (it had none)
  pot = 0;
}

TEST_F(CarTest, KnobsOnForwardAndBrakeSplitTheThrottleInput)
{
  auto th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 1u);
  const ExpoData before = *th[0];
  const auto st = inputLinesOf(WHEEL_SRC);
  ASSERT_EQ(st.size(), 1u);
  const ExpoData steer = *st[0];

  ASSERT_TRUE(carKnobJobSet(0, CAR_KNOB_FWD_RATE));
  th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 2u);                       // a forward and a brake line
  EXPECT_EQ(th[0]->mode, 2);                      // x > 0: trigger pulled
  EXPECT_EQ(th[0]->weight, knobSource(0));
  EXPECT_EQ(th[1]->mode, 1);                      // x < 0: brake
  EXPECT_EQ(th[1]->weight, makeSourceNumVal(100));
  EXPECT_EQ(th[0]->chn, th[1]->chn);
  EXPECT_EQ(carKnobFor(&carSettings.thFwdRate), 0);
  EXPECT_EQ(carKnobFor(&carSettings.thBrkRate), -1);
  EXPECT_EQ(memcmp(inputLinesOf(WHEEL_SRC)[0], &steer, sizeof(ExpoData)), 0);  // untouched

  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_BRK_RATE));
  th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 2u);                       // still two
  EXPECT_EQ(th[1]->weight, knobSource(1));
  EXPECT_EQ(carKnobFor(&carSettings.thBrkRate), 1);
  carSettings.thFwdRate = 70;                     // both neutral while knobs have them
  carSettings.thBrkRate = 70;
  carPeriodic();
  run(1000, 0, 1024);
  EXPECT_EQ(out(1), 1024);
  run(1010, 0, -1024);
  EXPECT_EQ(out(1), -1024);

  // the forward job to S2: S1 has nothing, the brake line is back to 100 %
  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_FWD_RATE));
  th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 2u);
  EXPECT_EQ(th[0]->weight, knobSource(1));
  EXPECT_EQ(th[1]->weight, makeSourceNumVal(100));
  EXPECT_EQ(carKnobJob(0), CAR_KNOB_NONE);
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_FWD_RATE);

  // off: one line for both sides again, as it was
  ASSERT_TRUE(carKnobJobSet(1, CAR_KNOB_NONE));
  th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 1u);
  EXPECT_EQ(memcmp(th[0], &before, sizeof(ExpoData)), 0);
}

TEST_F(CarTest, EarlierKnobJobsMoveToTheInputs)
{
  // S1 on ST D/R and S2 on the brake rate, kept as car settings by an earlier
  // version (or Companion's Car tab)
  g_model.setUserData("car", "n1f=10;n1a=50;n2f=2;");
  carSettingsLoad();
  EXPECT_EQ(carSettings.kn1Fn, CAR_KNOB_NONE);
  EXPECT_EQ(carSettings.kn2Fn, CAR_KNOB_NONE);
  EXPECT_EQ(inputLinesOf(WHEEL_SRC)[0]->weight, knobSource(0));
  const auto th = inputLinesOf(TRIGGER_SRC);
  ASSERT_EQ(th.size(), 2u);
  EXPECT_EQ(th[1]->weight, knobSource(1));
  EXPECT_EQ(carKnobJob(0), CAR_KNOB_ST_DR);
  EXPECT_EQ(carKnobJob(1), CAR_KNOB_BRK_RATE);
  carPeriodic();                                  // saved without them
  UserData * ud = g_model.getUserData("car");
  ASSERT_NE(ud, nullptr);
  EXPECT_EQ(ud->value.find("n1f="), std::string::npos);
  EXPECT_EQ(ud->value.find("n2f="), std::string::npos);
  g_model.deleteUserData("car");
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

// ---- EasyLap on the AUX port, and where laps come from (Lap source)

extern void carAuxLapBytes(const char * bytes);

TEST_F(CarTest, EasyLapOnTheAuxPort)
{
  g_eeGeneral.serialPort = UART_MODE_LUA;          // AUX1 = LUA
  carTestClockMs = 10000;
  EXPECT_STREQ(carLapInputText(), "nothing yet");
  carAuxLapBytes("EZ EZ WAIT\n");                  // first line: only primes
  EXPECT_TRUE(carLaps.seen);
  EXPECT_TRUE(carLaps.waiting);
  EXPECT_STREQ(carLapInputText(), "AUX EZ WAIT");
  carAuxLapBytes("EZ L0 ST");                       // a line in pieces, CR LF ends
  carAuxLapBytes("ART\r\n");
  EXPECT_EQ(carLaps.runStartMs, carLaps.lastCrossMs);
  carTestClockMs += 17000;
  carAuxLapBytes("EZ L1 17.123\nEZ L1 17.123\n");   // repeated 4 times a second: once
  EXPECT_EQ(carLaps.received, 1);
  EXPECT_EQ(carLaps.bestMs, 17123u);
  // not EasyLap, too long, or broken: nothing
  carAuxLapBytes("hello\nEZ\nEZL2 1.0\nEZ L2 16.900 and a much longer line\n");
  EXPECT_EQ(carLaps.received, 1);

  // Auto: the same laps by telemetry (the FM sensor) only count without AUX laps
  carLapText(EXTERNAL_MODULE, "L1 17.123");         // first FM text: noted
  carLapText(EXTERNAL_MODULE, "L2 16.900");         // AUX laps came 0 s ago: noted
  EXPECT_EQ(carLaps.received, 1);
  carAuxLapBytes("EZ L2 16.900\n");                // the AUX port brings it
  EXPECT_EQ(carLaps.received, 2);
  carTestClockMs += 3100;                           // 3 s without AUX laps: FM counts
  carLapText(EXTERNAL_MODULE, "L3 17.500");
  EXPECT_EQ(carLaps.received, 3);
  carAuxLapBytes("EZ L3 17.500\n");                // late from the AUX port: the same lap
  EXPECT_EQ(carLaps.received, 3);
  EXPECT_EQ(carLaps.total, 3);

  // the ESP32 hears no trackside: said on the screens, laps stay
  carAuxLapBytes("EZ NOLINK\n");
  EXPECT_TRUE(carLapsNoLink());
  EXPECT_STREQ(carLapInputText(), "AUX: no trackside");
  EXPECT_EQ(carLaps.received, 3);
  carAuxLapBytes("EZ L3 17.500\n");                // heard again
  EXPECT_FALSE(carLapsNoLink());
  carAuxLapBytes("EZ NOLINK\n");
  carTestClockMs += 3100;                           // the ESP32 went quiet (unplugged)
  EXPECT_FALSE(carLapsNoLink());

  // AUX port only: telemetry text and the lap button don't make laps
  carSettings.lapSrc = CAR_LAPS_AUX;
  carTimingTick();
  carLapText(EXTERNAL_MODULE, "L4 17.000");
  EXPECT_EQ(carLaps.received, 3);
  carManualLap();
  EXPECT_EQ(carLaps.received, 3);
  EXPECT_STREQ(carPopupValue(), "AUX PORT");
  carPopupHide();
  carAuxLapBytes("EZ L3 17.500\n");                // primes again after the change
  carAuxLapBytes("EZ L4 16.800\n");
  EXPECT_EQ(carLaps.received, 4);

  // telemetry only: the AUX port is left to Lua scripts
  carSettings.lapSrc = CAR_LAPS_TELEM;
  carTimingTick();
  carAuxLapBytes("EZ L5 16.700\n");
  EXPECT_EQ(carLaps.received, 4);
  EXPECT_STREQ(carLapInputText(), "FM: nothing");
  carLapText(EXTERNAL_MODULE, "L4 16.800");         // primes
  carLapText(EXTERNAL_MODULE, "L5 16.700");
  EXPECT_EQ(carLaps.received, 5);

  // the lap button only: no EasyLap at all
  carSettings.lapSrc = CAR_LAPS_BUTTON;
  carTimingTick();
  carLapText(EXTERNAL_MODULE, "L6 16.600");
  carLapText(EXTERNAL_MODULE, "L7 16.500");
  EXPECT_EQ(carLaps.received, 5);
  EXPECT_STREQ(carLapInputText(), "lap button");
  carTestClockMs += 17000;
  carManualLap();                                   // a press: a lap
  EXPECT_EQ(carLaps.received, 6);

  // nothing on the AUX port: said where AUX is the source (no setting needed:
  // the socket on the side is always read)
  carSettings.lapSrc = CAR_LAPS_AUX;
  g_eeGeneral.serialPort = 0;
  EXPECT_STREQ(carLapInputText(), "AUX: nothing");
  carSettings.lapSrc = CAR_LAPS_AUTO;
  carPopupHide();
  carTestClockMs = 0;
}

extern void carAuxSocketBytes(const char * bytes);

TEST_F(CarTest, EasyLapOnTheAuxSocket)
{
  // the ESP32 in the AUX socket (S pin, software serial): no setting needed
  carSettings.lapSrc = CAR_LAPS_AUX;
  carTestClockMs = 10000;
  carTimingTick();
  EXPECT_STREQ(carLapInputText(), "AUX: nothing");
  carAuxSocketBytes("EZ EZ WAIT\n");             // once: could be a damaged line
  EXPECT_FALSE(carLaps.seen);
  carAuxSocketBytes("EZ EZ WAIT\n");             // twice in a row: it counts
  EXPECT_TRUE(carLaps.waiting);
  EXPECT_STREQ(carLapInputText(), "AUX EZ WAIT");
  carAuxSocketBytes("EZ L0 START\nEZ L0 START\n");
  EXPECT_EQ(carLaps.runStartMs, carLaps.lastCrossMs);
  carTestClockMs += 17000;
  carAuxSocketBytes("EZ L1 17.123\n");
  carAuxSocketBytes("EZ L1 17.723\n");           // a bit lost on the way: never twice
  carAuxSocketBytes("EZ L1 17.123\n");
  EXPECT_EQ(carLaps.received, 0);
  carAuxSocketBytes("EZ L1 17.123\n");
  EXPECT_EQ(carLaps.received, 1);
  EXPECT_EQ(carLaps.bestMs, 17123u);
  carAuxSocketBytes("EZ L1 17.123\nEZ L1 17.123\n");   // the repeats: still one lap
  EXPECT_EQ(carLaps.received, 1);

  // SYS > TOOLS > PWM output: only with SYS > HARDWARE > AUX socket set to
  // Servo, and never while something sends on it
  EXPECT_TRUE(carAuxSocketBusy());
  EXPECT_FALSE(carAuxSocketPwm(true));             // set to Laps
  g_eeGeneral.carAuxSocket = CAR_SOCKET_SERVO;
  EXPECT_FALSE(carAuxSocketPwm(true));             // the lap receiver still sends
  carAuxSocketBytes("EZ L2 16.900\nEZ L2 16.900\n");   // Servo: no laps from the socket
  EXPECT_EQ(carLaps.received, 1);
  carTestClockMs += 3100;                          // unplugged: quiet
  carTimingTick();                                 // the second with the edges
  carTestClockMs += 1000;
  carTimingTick();                                 // a quiet second
  EXPECT_FALSE(carAuxSocketBusy());
  EXPECT_STREQ(carLapInputText(), "AUX socket: Servo");
  EXPECT_TRUE(carAuxSocketPwm(true));              // a servo on the socket: fine
  EXPECT_TRUE(carAuxSocketPwm(false));
  g_eeGeneral.carAuxSocket = CAR_SOCKET_OFF;       // Off: no tool either
  EXPECT_FALSE(carAuxSocketPwm(true));
  EXPECT_STREQ(carLapInputText(), "AUX socket: Off");
  g_eeGeneral.carAuxSocket = CAR_SOCKET_LAPS;
  EXPECT_STREQ(carLapInputText(), "AUX: nothing");

  // something on the socket, but no line twice: a bad signal
  carAuxSocketBytes("EZ L2 1x.000\n");
  carAuxSocketBytes("EZ L2 1y.000\n");
  EXPECT_STREQ(carLapInputText(), "AUX: bad signal");
  EXPECT_EQ(carLaps.received, 1);

  // telemetry only: the socket is still heard (for the PWM tool), no laps
  carSettings.lapSrc = CAR_LAPS_TELEM;
  carTimingTick();
  carAuxSocketBytes("EZ L2 16.900\nEZ L2 16.900\n");
  EXPECT_EQ(carLaps.received, 1);
  EXPECT_TRUE(carAuxSocketBusy());

  carSettings.lapSrc = CAR_LAPS_AUTO;
  carTestClockMs += 5000;
  carTimingTick();
  carTestClockMs += 1000;
  carTimingTick();
  carTestClockMs = 0;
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
extern void carSetupRunAux(int n, event_t event);

// editing on a setup screen with the real key handling
// ---- curves, brake speed, trans brake, second servo, brake channels,
// tank, aux channels, lights

TEST_F(CarTest, KnobAndKeyFunctionsSurviveSaveAndLoad)
{
  carSettings.kn1Fn = CAR_KNOB_TC_CUT;         // the last car knob function
  carSettings.key1 = CAR_KEY_COUNT - 1;        // the last key function
  carSettings.a1Src = CAR_AUX_SRC_KEY;
  carSettings.lFrSw = SWSRC_ON;
  CarSettings saved = carSettings;
  carSettingsChanged();
  carPeriodic();
  carSettingsLoad();
  EXPECT_EQ(carSettings.kn1Fn, CAR_KNOB_TC_CUT);
  EXPECT_EQ(carSettings.key1, CAR_KEY_COUNT - 1);
  EXPECT_EQ(memcmp(&saved, &carSettings, sizeof(saved)), 0);
}

TEST_F(CarTest, EverySettingChangedStillSaves)
{
  // all settings away from their defaults: nothing is dropped on save
#define CAR_SET(f, k, mn, mx, d) carSettings.f = (d) != (mx) ? (mx) : (mn);
  CAR_SETTINGS(CAR_SET)
#undef CAR_SET
  // switch settings: a switch the loader can name back
#define CAR_SW(f, k, mn, mx, d) if ((mn) == -512 && (mx) == 512) carSettings.f = SWSRC_ON;
  CAR_SETTINGS(CAR_SW)
#undef CAR_SW
  // knobs on car functions (a job on EdgeTX's inputs moves to the inputs)
  carSettings.kn1Fn = carSettings.kn2Fn = carSettings.kn3Fn = carSettings.kn4Fn = CAR_KNOB_TC_CUT;
  // the wizard: the receiver step configured (verified, with no signature of
  // its own here, would be undone), no flag of earlier builds
  carSettings.wizRx = CAR_WIZ_CONFIGURED;
  carSettings.wizFlags = CAR_WIZ_RUNNING | CAR_WIZ_RX_BY_HAND;
  CarSettings saved = carSettings;
  carSettingsChanged();
  carPeriodic();
  carSettingsLoad();
  EXPECT_EQ(memcmp(&saved, &carSettings, sizeof(saved)), 0);
}

TEST_F(CarTest, SteeringPointCurve)
{
  carSettings.stCurve = 1;
  carSettings.stP1 = 10;
  carSettings.stP2 = 30;
  carSettings.stP3 = 60;
  run(1000, 0, 0);
  run(1001, 256, 0);
  EXPECT_EQ(out(0), 102);                     // 25 % wheel: 10 %
  run(1002, -512, 0);
  EXPECT_EQ(out(0), -307);                    // 50 % the other way: -30 %
  run(1003, 1024, 0);
  EXPECT_EQ(out(0), 1024);
  carSettings.stDr = 50;                      // dual rate after the curve
  run(1004, 768, 0);
  EXPECT_EQ(out(0), 307);
}

TEST_F(CarTest, ThrottlePointCurves)
{
  carSettings.thFwdCurve = 1;
  carSettings.thF1 = 10;
  carSettings.thF2 = 30;
  carSettings.thF3 = 60;
  carSettings.thBrkCurve = 1;
  carSettings.thB1 = 50;
  carSettings.thB2 = 80;
  carSettings.thB3 = 90;
  run(1000, 0, 0);
  run(1001, 0, 512);
  EXPECT_EQ(out(1), 307);
  run(1002, 0, -256);
  EXPECT_EQ(out(1), -512);
  EXPECT_EQ(carShapeThrottleStatic(carSettings, 512), 307);
}

TEST_F(CarTest, BrakeSpeedSlowsTheBrakeOnly)
{
  carSettings.thBrkSpd = 20;                  // 0.20 s to full brake
  uint32_t t = 1000;
  run(t, 0, 0);
  for (int i = 0; i < 100; i++) run(++t, 0, -1024);
  EXPECT_NEAR(out(1), -512, 6);               // half way after 0.1 s
  do {
    run(++t, 0, -1024);
  } while (out(1) > -1024 && t < 3000);
  EXPECT_NEAR((int)(t - 1000), 200, 3);       // full brake after 0.2 s
  run(++t, 0, 0);                             // released at once
  EXPECT_EQ(out(1), 0);
}

TEST_F(CarTest, AbsOnlyWithTheSteeringTurned)
{
  carSettings.absOn = 1;
  carSettings.absDelay = 0;
  carSettings.absSteer = 50;
  uint32_t t = 1000;
  run(t, 0, 0);
  int pulses = 0;
  for (int i = 0; i < 300; i++) {
    run(++t, 0, -1024);                       // straight: full brake
    if (out(1) != -1024) pulses++;
  }
  EXPECT_EQ(pulses, 0);
  for (int i = 0; i < 300; i++) {
    run(++t, 700, -1024);                     // turned 68 %: ABS pulses
    if (out(1) != -1024) pulses++;
  }
  EXPECT_GT(pulses, 50);
}

TEST_F(CarTest, TransBrakeHoldsThenLaunches)
{
  carSettings.transSw = SWSRC_ON;
  carSettings.transPos = -20;
  carSettings.thLaunch = 40;
  carSettings.lcHold = 50;                    // 0.5 s
  carSettings.lcRamp = 0;
  uint32_t t = 1000;
  run(t, 0, 0);
  run(++t, 0, 1024);                          // trigger pulled, trans brake held
  EXPECT_EQ(out(1), -204);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_READY);
  carSettings.transSw = SWSRC_NONE;           // released: the launch
  run(++t, 0, 1024);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_ACTIVE);
  EXPECT_EQ(out(1), 409);
  for (int i = 0; i < 510; i++) run(++t, 0, 1024);
  EXPECT_EQ(out(1), 1024);                    // after the hold: the trigger
  run(++t, 0, 0);                             // back to neutral: launch done
  run(++t, 0, 0);
  EXPECT_EQ(carLaunchState(), CAR_LAUNCH_OFF);
}

TEST_F(CarTest, LaunchProfile)
{
  carSettings.thLaunch = 40;
  carSettings.lp1 = 60;
  carSettings.lp2 = 80;
  carSettings.lp3 = 100;
  carSettings.lcHold = 30;                    // 0.3 s
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 0), 40);
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 50), 50);
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 100), 60);
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 200), 80);
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 300), 100);
  carSettings.lp2 = 0;                        // 0: keeps the level before
  EXPECT_EQ(carLaunchPowerStatic(carSettings, 200), 60);
}

TEST_F(CarTest, SecondSteeringServoWithAckermann)
{
  carSettings.st2Ch = 3;
  carSettings.st2Ack = 20;
  run(1000, 0, 0);
  run(1001, 512, 0);
  EXPECT_EQ(out(0), 409);                     // its wheel is the outer one
  EXPECT_EQ(out(2), 512);
  run(1002, -512, 0);
  EXPECT_EQ(out(0), -512);
  EXPECT_EQ(out(2), -409);
}

TEST_F(CarTest, BrakeMixDelayAndAbs)
{
  carSettings.bmixCh = 3;
  carSettings.bmixDelay = 10;                 // 0.10 s
  carSettings.bmixAbs = 0;                    // no ABS pulses on it
  carSettings.bmix2Ch = 4;
  carSettings.bmix2Rate = -50;
  carSettings.absOn = 1;
  carSettings.absDelay = 0;
  uint32_t t = 1000;
  run(t, 0, 0);
  run(++t, 0, -1024);
  EXPECT_EQ(out(2), 0);                       // waits
  EXPECT_EQ(out(3), 512);                     // the second one has no delay
  bool mixPulsed = false, mainPulsed = false;
  for (int i = 0; i < 300; i++) {
    run(++t, 0, -1024);
    if (i > 100 && out(2) != -1024) mixPulsed = true;
    if (out(1) != -1024) mainPulsed = true;
  }
  EXPECT_TRUE(mainPulsed);
  EXPECT_FALSE(mixPulsed);
  EXPECT_EQ(out(2), -1024);
}

TEST_F(CarTest, TankMixing)
{
  carSettings.tankCh = 3;
  run(1000, 0, 0);
  run(1001, 0, 512);
  EXPECT_EQ(out(1), 512);
  EXPECT_EQ(out(2), 512);
  run(1002, 256, 512);
  EXPECT_EQ(out(1), 768);
  EXPECT_EQ(out(2), 256);
  run(1003, 512, 0);                          // turn on the spot
  EXPECT_EQ(out(1), 512);
  EXPECT_EQ(out(2), -512);
}

TEST_F(CarTest, AuxFollowsASwitchAtItsSpeed)
{
  carSettings.a1Ch = 5;
  carSettings.a1Src = CAR_AUX_SRC_SW + 0;     // SA (3 positions)
  carSettings.a1P2 = 20;
  simuSetSwitch(0, -1);
  run(1000, 0, 0);
  EXPECT_EQ(out(4), -1024);
  simuSetSwitch(0, 0);
  run(1001, 0, 0);
  EXPECT_EQ(out(4), 204);
  simuSetSwitch(0, 1);
  run(1002, 0, 0);
  EXPECT_EQ(out(4), 1024);
  carSettings.a1Spd = 10;                     // 1.0 s end to end
  simuSetSwitch(0, -1);
  uint32_t t = 1002;
  const uint32_t t0 = t;
  for (int i = 0; i < 500; i++) run(++t, 0, 0);
  EXPECT_NEAR(out(4), 0, 4);
  do {
    run(++t, 0, 0);
  } while (out(4) > -1024 && t < 5000);
  EXPECT_NEAR((int)(t - t0), 1000, 5);
  simuSetSwitch(0, -1);
}

TEST_F(CarTest, AuxToggleAndKeys)
{
  carSettings.a1Ch = 5;
  carSettings.a1Src = CAR_AUX_SRC_SW + 1;     // SB
  carSettings.a1Mode = CAR_AUX_TOGGLE;
  simuSetSwitch(1, -1);
  run(1000, 0, 0);
  EXPECT_EQ(out(4), -1024);
  simuSetSwitch(1, 1);                        // pressed: on
  run(1001, 0, 0);
  EXPECT_EQ(out(4), 1024);
  simuSetSwitch(1, -1);                       // let go: stays on
  run(1002, 0, 0);
  EXPECT_EQ(out(4), 1024);
  simuSetSwitch(1, 1);                        // again: off
  run(1003, 0, 0);
  EXPECT_EQ(out(4), -1024);
  simuSetSwitch(1, -1);

  carSettings.a2Ch = 6;
  carSettings.a2Src = CAR_AUX_SRC_KEY;
  carSettings.key4 = CAR_KEY_AUX2;
  run(1004, 0, 0);
  EXPECT_EQ(out(5), -1024);
  EXPECT_TRUE(carTrackKey(3, true, true));    // up: position 2
  run(1005, 0, 0);
  EXPECT_EQ(out(5), 0);
  carTrackKey(3, true, true);                 // up: position 3
  carTrackKey(3, true, true);                 // stays at 3
  run(1006, 0, 0);
  EXPECT_EQ(out(5), 1024);
  carTrackKey(3, false, true);
  run(1007, 0, 0);
  EXPECT_EQ(out(5), 0);
}

TEST_F(CarTest, AuxFromAKnob)
{
  ASSERT_TRUE(carKnobUsable(0));
  carSettings.a1Ch = 5;
  carSettings.a1Src = CAR_AUX_SRC_POT + 0;    // S1
  carSettings.a1P1 = -50;
  carSettings.a1P2 = 0;
  carSettings.a1P3 = 100;
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  pot = -1024;
  run(1000, 0, 0);
  EXPECT_EQ(out(4), -512);
  pot = 512;
  run(1001, 0, 0);
  EXPECT_EQ(out(4), 512);
  pot = 0;
}

TEST_F(CarTest, FrontLightsSteadyOrBlinking)
{
  carSettings.lFrCh = 6;
  carSettings.lFrSw = SWSRC_ON;
  run(1000, 0, 0);
  EXPECT_EQ(out(5), 1024);
  EXPECT_TRUE(carLightsOn() & CAR_LIGHT_FRONT);
  carSettings.lFrBlink = 1;                   // 0.5 s on, 0.5 s off
  run(2100, 0, 0);
  EXPECT_EQ(out(5), 1024);
  run(2600, 0, 0);
  EXPECT_EQ(out(5), -1024);
  carSettings.lFrBlink = 2;                   // blinks only by its switch
  carSettings.lFrBlSw = SWSRC_NONE;
  run(2601, 0, 0);
  EXPECT_EQ(out(5), 1024);
  carSettings.lFrSw = SWSRC_NONE;             // no switch: always on
  carSettings.lFrBlink = 0;
  run(2602, 0, 0);
  EXPECT_EQ(out(5), 1024);
}

TEST_F(CarTest, BrakeAndReverseLights)
{
  carSettings.lBrCh = 7;
  carSettings.lRvCh = 8;
  run(1000, 0, 0);
  EXPECT_EQ(out(6), -1024);
  run(1001, 0, -500);                         // brake
  EXPECT_EQ(out(6), 1024);
  EXPECT_EQ(out(7), -1024);
  run(1002, 0, 0);
  run(1003, 0, -500);                         // brake again: reverse
  EXPECT_EQ(out(6), -1024);
  EXPECT_EQ(out(7), 1024);
  run(1004, 0, 300);                          // forward: no more reverse
  run(1005, 0, -500);
  EXPECT_EQ(out(6), 1024);
  EXPECT_EQ(out(7), -1024);
}

TEST_F(CarTest, DimTailLightBrightWhenBraking)
{
  carSettings.lRrCh = 7;
  carSettings.lRrLvl = 30;
  carSettings.lBrCh = 7;                      // the same channel
  run(1000, 0, 0);
  EXPECT_EQ(out(6), -410);                    // 30 %
  run(1001, 0, -500);
  EXPECT_EQ(out(6), 1024);
  EXPECT_TRUE(carChannelOwned(carSettings, &carSettings.lBrCh));
}

TEST_F(CarTest, TurnSignalsAndHazard)
{
  carSettings.lTlCh = 9;
  carSettings.lTrCh = 10;
  run(1000, -600, 0);                         // turned left beyond 40 %
  EXPECT_EQ(out(8), 1024);
  EXPECT_EQ(out(9), -1024);
  run(1600, -600, 0);                         // blink off phase
  EXPECT_EQ(out(8), -1024);
  run(2000, 0, 0);
  EXPECT_EQ(out(8), -1024);
  carSettings.lHzSw = SWSRC_ON;
  run(2001, 0, 0);
  EXPECT_EQ(out(8), 1024);
  EXPECT_EQ(out(9), 1024);
}

TEST_F(CarTest, LightsGiveWayToOtherFunctions)
{
  carSettings.gyroCh = 6;
  carSettings.lFrCh = 6;
  EXPECT_FALSE(carChannelOwned(carSettings, &carSettings.lFrCh));
  EXPECT_EQ(carChannelUser(carSettings, 6), CAR_CH_GYRO);
}

// tests on the lap / race / telemetry clock: put back the real clock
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

// ---- track profiles, telemetry page, speak

TEST_F(CarTest, ProfilesKeepTheirOwnValues)
{
  carSettings.stDr = 90;                      // P1
  carProfileSelect(1);
  EXPECT_EQ(carProfile(), 1);
  EXPECT_EQ(carSettings.stDr, 90);            // P2 starts as P1
  carSettings.stDr = 70;                      // edited in P2
  carSettings.thPunch = 8;
  carSettings.stCh = 3;                       // not per profile: shared
  carProfileSelect(0);
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carSettings.thPunch, 0);
  EXPECT_EQ(carSettings.stCh, 3);
  carProfileSelect(1);
  EXPECT_EQ(carSettings.stDr, 70);
  EXPECT_EQ(carProfileDiffers(1), 2);
  EXPECT_EQ(carProfileDiffers(2), 0);
  EXPECT_TRUE(carProfileField(&carSettings.stDr));
  EXPECT_FALSE(carProfileField(&carSettings.stCh));

  // saved with P2 active: P1 under the plain keys, P2 under "2" + key
  carSettingsChanged();
  carPeriodic();
  UserData * ud = g_model.getUserData("car");
  ASSERT_NE(ud, nullptr);
  EXPECT_NE(ud->value.find("sdr=90;"), std::string::npos) << ud->value;
  EXPECT_NE(ud->value.find("2sdr=70;"), std::string::npos) << ud->value;
  EXPECT_NE(ud->value.find("2tpu=8;"), std::string::npos) << ud->value;
  carSettingsLoad();
  EXPECT_EQ(carProfile(), 0);
  EXPECT_EQ(carSettings.stDr, 90);
  carProfileSelect(1);
  EXPECT_EQ(carSettings.stDr, 70);
  EXPECT_EQ(carSettings.thPunch, 8);

  carProfileCopy(0, 1);                       // "Same as P1"
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carProfileDiffers(1), 0);
  carSettingsDefaults();
}

TEST_F(CarTest, ProfileSwitchAndKey)
{
  carSettings.profSrc = CAR_AUX_SRC_SW + 0;   // SA: up / middle / down
  carSettings.stDr = 100;
  carProfileSelect(2);
  carSettings.stDr = 50;
  carProfileSelect(0);
  simuSetSwitch(0, 1);
  carTimingTick();
  EXPECT_EQ(carProfile(), 2);
  EXPECT_EQ(carSettings.stDr, 50);
  simuSetSwitch(0, 0);
  carTimingTick();
  EXPECT_EQ(carProfile(), 1);
  simuSetSwitch(0, -1);
  carTimingTick();
  EXPECT_EQ(carProfile(), 0);
  EXPECT_EQ(carSettings.stDr, 100);

  carSettings.profSrc = 0;                    // no switch: a trim steps them
  carSettings.key2 = CAR_KEY_PROFILE;
  carTrackKey(1, true, true);
  carTimingTick();
  EXPECT_EQ(carProfile(), 1);
  carTrackKey(1, true, true);
  carTimingTick();
  EXPECT_EQ(carProfile(), 2);
  EXPECT_EQ(carSettings.stDr, 50);
  carTrackKey(1, true, true);                 // stays at P3
  EXPECT_EQ(carSettings.profSel, 2);
  carSettingsDefaults();
}

TEST_F(CarTest, SpeedFromMotorRpm)
{
  EXPECT_EQ(carSpeedFromRpm(30000), -1);      // no gearing
  carSettings.gearFdr = 800;                  // 8.00:1
  carSettings.tireDia = 60;                   // 60 mm
  EXPECT_EQ(carSpeedFromRpm(30000), 424);     // 42.4 km/h
  EXPECT_EQ(carSpeedFromRpm(0), 0);
}

TEST_F(CarTimingTest, TelemetryPageAndTemperatureAlarm)
{
  MODEL_RESET();
  carSettingsDefaults();
  carLapsReset();
  g_model.telemetrySensors[0].init("EscT", UNIT_CELSIUS, 0);
  g_model.telemetrySensors[1].init("RPM", UNIT_RPMS, 0);
  g_model.telemetrySensors[2].init("Curr", UNIT_AMPS, 1);
  g_model.telemetrySensors[3].init("Capa", UNIT_MAH, 0);
  auto set = [](int i, int32_t v) {
    telemetryItems[i].value = v;
    telemetryItems[i].timeout = 100;          // fresh
  };
  set(0, 92);
  set(1, 30000);
  set(2, 345);
  set(3, 1250);
  carSettings.gearFdr = 800;
  carSettings.tireDia = 60;
  carSettings.tempAlarm = 85;
  carTestClockMs = 50000;
  carTimingTick();
  const CarTelemetry & t = carTelemetry();
  EXPECT_EQ(t.tempIdx[0], 0);
  EXPECT_EQ(t.temp10[0], 920);
  EXPECT_EQ(t.tempIdx[1], -1);
  EXPECT_EQ(t.rpm, 30000);
  EXPECT_EQ(t.speed10, 424);
  EXPECT_TRUE(t.speedFromRpm);
  EXPECT_EQ(t.current10, 345);
  EXPECT_EQ(t.used, 1250);
  EXPECT_EQ(t.maxTemp10, 920);
  carPopupHide();
  carPeriodic();                              // 92 C over the 85 C alarm
  ASSERT_NE(carWarningText(), nullptr);       // a warning, not a passing message
  EXPECT_STREQ(carWarningText(), "EscT HOT 92C");
  EXPECT_FALSE(carPopupActive());
  carShowPopup("ST D/R", "85%");              // a knob or key meanwhile
  EXPECT_STREQ(carWarningText(), "EscT HOT 92C");   // the warning stays up
  carWarningsClear();
  carSettings.speakWhat = 31;
  carSpeak();                                 // queues the voice, no crash
  for (auto & it : telemetryItems) it.clear();
  MODEL_RESET();
}

// ---- laps without EasyLap, race timer, run summary, setup name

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

TEST_F(CarTest, PromptListMatchesTheSdCardList)
{
  // CI makes the voice files from sdcard/car_prompts.csv: same names, same order
  std::ifstream csv(std::string(TESTS_PATH) + "/../../../sdcard/car_prompts.csv");
  ASSERT_TRUE(csv.good());
  std::string line;
  std::getline(csv, line);                    // header
  std::vector<std::string> names;
  while (std::getline(csv, line))
    if (!line.empty()) names.push_back(line.substr(0, line.find(',')));
  ASSERT_EQ(names.size(), (size_t)CAR_SAY_COUNT);
  for (int i = 0; i < CAR_SAY_COUNT; i++) EXPECT_EQ(names[i], carPromptNames[i]) << i;
}

TEST_F(CarTimingTest, MessagesPlayOnlyWithTheirFiles)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path dir = fs::temp_directory_path() / "car_sd_voice";
  fs::remove_all(dir, ec);
  fs::create_directories(dir / "SOUNDS" / "en" / "car", ec);
  std::ofstream(dir / "SOUNDS" / "en" / "car" / "race_start.wav") << "RIFF";
  simuFatfsSetPaths(dir.string().c_str(), nullptr);
  carPromptsRescan();
  EXPECT_EQ(carPromptsOnCard(), 1u << CAR_SAY_RACE_START);
  EXPECT_TRUE(carSay(CAR_SAY_RACE_START));
  EXPECT_FALSE(carSay(CAR_SAY_BEST_LAP));     // no file: the caller beeps
  carSettings.sayOn = 0;
  EXPECT_FALSE(carSay(CAR_SAY_RACE_START));   // messages off
  simuFatfsSetPaths(TESTS_PATH, nullptr);
  carPromptsRescan();
  fs::remove_all(dir, ec);
}

TEST_F(CarTimingTest, ChassisSetupNameFromTheSheet)
{
  const char * sheet =
      "# EdgeTX MT12 Surface chassis setup sheet - MRX ME\n"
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
  ASSERT_TRUE(carKnobJobSet(0, CAR_KNOB_FWD_RATE));   // S1 on the throttle input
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

// ---- December review: reset, templates and profiles, sweep, racing lock,
// settings that do nothing, old end points, the densest setup

TEST_F(CarTest, SteeringResetKeepsServoReverseAndSubTrim)
{
#if defined(ROTARY_ENCODER_NAVIGATION)
  const int STEER = 1;                            // hub item "Steering"
  LimitData * ld = limitAddress(0);               // the steering servo, CH1
  ld->revert = 1;                                 // Servos: reversed,
  ld->offset = makeLimitNumVal(50);               // sub-trim 5.0 %
  ld->min = makeLimitNumVal(1000 - 800);          // end left 80 %
  ld->max = makeLimitNumVal(900 - 1000);          // end right 90 %
  carSettings.stDr = 70;
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  s_editMode = 0;
  carSetupRunItem(STEER, EVT_ENTRY);
  carSetupRunItem(STEER, EVT_ROTARY_LEFT);        // from the top to the last row: Reset
  carSetupRunItem(STEER, EVT_KEY_BREAK(KEY_ENTER));
  carSetupRunItem(STEER, EVT_KEY_BREAK(KEY_ENTER));   // ENTER twice
  EXPECT_EQ(carSettings.stDr, 100);
  EXPECT_EQ(LIMIT_MIN(ld), -1000);                // the end points Steering shows: reset
  EXPECT_EQ(LIMIT_MAX(ld), 1000);
  EXPECT_EQ(ld->revert, 1);                       // reverse and sub-trim (Servos): kept
  EXPECT_EQ(LIMIT_OFS(ld), 50);

  // the Servos screen shows all four: its reset clears them all
  ld->min = makeLimitNumVal(1000 - 800);
  menuVerticalPosition = 0;
  carSetupRunServo(1, EVT_ENTRY);
  carSetupRunServo(1, EVT_ROTARY_LEFT);
  carSetupRunServo(1, EVT_KEY_BREAK(KEY_ENTER));
  carSetupRunServo(1, EVT_KEY_BREAK(KEY_ENTER));
  EXPECT_EQ(LIMIT_MIN(ld), -1000);
  EXPECT_EQ(ld->revert, 0);
  EXPECT_EQ(LIMIT_OFS(ld), 0);
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  menuVerticalPosition = 0;
  s_editMode = 0;
#else
  GTEST_SKIP() << "no rotary encoder";
#endif
}

TEST_F(CarTest, TemplateKeepsTrackProfiles)
{
  carSettings.stDr = 90;                          // P1
  carProfileSelect(1);
  carSettings.stDr = 70;                          // P2
  carProfileSelect(2);
  carSettings.stDr = 55;                          // P3
  carSettings.thNeutBrk = 25;                     // P3's own neutral brake
  carProfileSelect(0);

  g_model.carType = CAR_TYPE_CRAWLER;
  carApplyTemplate();
  EXPECT_EQ(carProfile(), 0);
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carSettings.thNeutBrk, 10);           // the crawler's neutral brake
  EXPECT_EQ(carSettings.ws4Ch, 3);
  carProfileSelect(1);
  EXPECT_EQ(carSettings.stDr, 70);                // not touched by the template
  EXPECT_EQ(carSettings.thNeutBrk, 10);           // P2 had P1's value: follows
  carProfileSelect(2);
  EXPECT_EQ(carSettings.stDr, 55);
  EXPECT_EQ(carSettings.thNeutBrk, 25);           // P3 keeps its own

  // applied while P2 is in use: P2 stays in use, P1 keeps its values
  carProfileSelect(1);
  g_model.carType = CAR_TYPE_DRIFT;
  carApplyTemplate();
  EXPECT_EQ(carProfile(), 1);
  EXPECT_EQ(carSettings.stDr, 70);
  EXPECT_EQ(carSettings.gyroCh, 3);
  carProfileSelect(0);
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carSettings.thNeutBrk, 0);            // drift: no neutral brake
  EXPECT_EQ(carSettings.ws4Ch, 0);

  // and it is all in the model file
  carSettingsChanged();
  carPeriodic();
  carSettingsLoad();
  EXPECT_EQ(carSettings.stDr, 90);
  carProfileSelect(1);
  EXPECT_EQ(carSettings.stDr, 70);
  carProfileSelect(2);
  EXPECT_EQ(carSettings.stDr, 55);
  EXPECT_EQ(carSettings.thNeutBrk, 25);
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
}

TEST_F(CarTest, SweepNeverOnAMotorChannel)
{
  carSettings.escCh = 4;                          // front ESC
  carSettings.tankCh = 5;                         // tank: right track
  EXPECT_FALSE(carServoTestAllowed(2));           // throttle (left track)
  EXPECT_FALSE(carServoTestAllowed(4));
  EXPECT_FALSE(carServoTestAllowed(5));
  EXPECT_TRUE(carServoTestAllowed(1));            // the steering servo
  EXPECT_TRUE(carServoTestAllowed(3));
  carServoTest(5);                                // refused: the track never moves
  run(time_get_ms() + 50, 0, 0);
  EXPECT_EQ(out(4), 0);
}

extern const char * carQuickLabel(int i);

static bool quickShows(const char * label)
{
  for (int i = 0; carQuickLabel(i)[0]; i++)
    if (!strcmp(carQuickLabel(i), label)) return true;
  return false;
}

TEST_F(CarTest, QuickAdjustLeavesOutWhatDoesNothing)
{
  g_model.carType = CAR_TYPE_RACE;    // ST D/R, ST expo, brake rate, punch, ABS, traction
  EXPECT_TRUE(quickShows("ST expo"));
  carSettings.stCurve = 1;            // the 5-point curve replaces the expo
  EXPECT_FALSE(quickShows("ST expo"));
  EXPECT_TRUE(quickShows("ST D/R"));
  EXPECT_TRUE(quickShows("All settings"));

  g_model.carType = CAR_TYPE_CRAWLER; // ... 4WS mode, ESC mode
  carSettings.ws4Ch = 3;
  EXPECT_TRUE(quickShows("4WS mode"));
  EXPECT_FALSE(quickShows("ESC mode"));   // no front ESC channel
  carSettings.escCh = 4;
  EXPECT_TRUE(quickShows("ESC mode"));

  carSettings.quick1 = 10;            // picked: ABS release only
  EXPECT_FALSE(quickShows("ABS release"));
  carSettings.absOn = 1;
  EXPECT_TRUE(quickShows("ABS release"));
  g_model.carType = 0;
}

TEST_F(CarTest, QuickAdjustGyroFollowsTheGainSwitch)
{
#if defined(ROTARY_ENCODER_NAVIGATION)
  g_model.carType = CAR_TYPE_DRIFT;               // the gyro gain in use comes first
  carSettings.gyroCh = 3;
  carSettings.gyroGain1 = 40;
  carSettings.gyroGain2 = 70;
  carSettings.gyroSw = -SWSRC_ON;                 // a gain switch, off: G1
  EXPECT_STREQ(carQuickLabel(0), "Gyro G1");
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  s_editMode = 0;
  menuCarQuick(EVT_ENTRY);
  menuCarQuick(EVT_KEY_BREAK(KEY_ENTER));         // edit the first row
  EXPECT_GT(s_editMode, 0);
  menuCarQuick(EVT_ROTARY_RIGHT);
  const int16_t g1 = carSettings.gyroGain1;
  EXPECT_GT(g1, 40);
  EXPECT_EQ(carSettings.gyroGain2, 70);

  carSettings.gyroSw = SWSRC_ON;                  // the switch now selects G2
  menuCarQuick(EVT_ROTARY_RIGHT);                 // the same row edits G2
  EXPECT_GT(carSettings.gyroGain2, 70);
  EXPECT_EQ(carSettings.gyroGain1, g1);
  EXPECT_STREQ(carQuickLabel(0), "Gyro G2");
  menuCarQuick(EVT_KEY_BREAK(KEY_ENTER));         // done
  s_editMode = 0;

  // a gyro trim and the Drift page follow the same switch
  EXPECT_TRUE(carGyroGain2(carSettings));
  carSettings.key1 = CAR_KEY_GYRO;
  const int16_t g2 = carSettings.gyroGain2;
  carTrackKey(0, true, true);
  EXPECT_EQ(carSettings.gyroGain2, g2 + 1);
  EXPECT_EQ(carSettings.gyroGain1, g1);

  // the fixed items still edit their own gain
  carSettings.quick1 = 14;                        // Gyro gain 1
  EXPECT_STREQ(carQuickLabel(0), "Gyro gain 1");
  carSettings.quick1 = 21;                        // Gyro G1/G2
  EXPECT_STREQ(carQuickLabel(0), "Gyro G2");
  g_model.carType = 0;
  menuVerticalPosition = 0;
#else
  GTEST_SKIP() << "no rotary encoder";
#endif
}

extern bool carSetupHubOrdersComplete();

TEST_F(CarTest, ChannelsPageShowsThePickedChannels)
{
  // CH1-6 to start with, as before
  for (int ch = 1; ch <= 32; ch++) EXPECT_EQ(carChannelShown(carSettings, ch), ch <= 6) << ch;
  EXPECT_EQ(carChannelsShownCount(carSettings), 6);

  // any of the 32: CH2 off, CH12, CH16, CH17 and CH32 on
  carChannelSetShown(carSettings, 2, false);
  for (int ch : {12, 16, 17, 32}) carChannelSetShown(carSettings, ch, true);
  EXPECT_EQ(carChannelsShownCount(carSettings), 9);
  EXPECT_FALSE(carChannelShown(carSettings, 2));
  EXPECT_TRUE(carChannelShown(carSettings, 32));
  EXPECT_FALSE(carChannelShown(carSettings, 33));   // out of range: never

  // kept in the model file
  carSettingsChanged();
  carPeriodic();
  carSettingsLoad();
  EXPECT_EQ(carChannelsShownCount(carSettings), 9);
  for (int ch : {1, 3, 12, 16, 17, 32}) EXPECT_TRUE(carChannelShown(carSettings, ch)) << ch;
  EXPECT_FALSE(carChannelShown(carSettings, 2));

  // ENTER on the page always opens the picker, also with more than eight
  menuLevel = 0;
  carChannelsPageEnter();
  EXPECT_EQ(menuLevel, 1);
  EXPECT_EQ(menuHandlers[menuLevel], menuCarChannelsPage);
  menuLevel = 0;

  // nine channels: two screens of eight; the roller scrolls through them,
  // then (false) turns the page
  carChannelsArrive(1);
  EXPECT_TRUE(carChannelsScroll(1));              // the last one
  EXPECT_FALSE(carChannelsScroll(1));             // on to the next page
  EXPECT_TRUE(carChannelsScroll(-1));             // back to the first eight
  EXPECT_FALSE(carChannelsScroll(-1));            // on to the page before
  carChannelsArrive(-1);                          // coming back: the last eight first
  EXPECT_FALSE(carChannelsScroll(1));
  carChannelSetShown(carSettings, 32, false);     // eight: one screen
  carChannelsArrive(1);
  EXPECT_FALSE(carChannelsScroll(1));
  EXPECT_FALSE(carChannelsScroll(-1));

  // the picker: ENTER on a channel shows or hides it
  menuVerticalPosition = HEADER_LINE + 1;          // CH2
  menuVerticalOffset = 0;
  s_editMode = 0;
  menuCarChannelsPage(EVT_KEY_BREAK(KEY_ENTER));
  EXPECT_TRUE(carChannelShown(carSettings, 2));
  menuCarChannelsPage(EVT_KEY_BREAK(KEY_ENTER));
  EXPECT_FALSE(carChannelShown(carSettings, 2));
  menuVerticalPosition = 0;
  s_editMode = 0;

  EXPECT_TRUE(carSetupHubOrdersComplete());
  g_model.deleteUserData("car");
}

extern void carCrawlerWheelChannels(int & front, int & rear);

TEST_F(CarTest, CrawlerPageFollowsTheSteeringChannel)
{
  // front steering on CH5, no rear steering: a mix from the steering on CH5
  carSettings.stCh = 5;
  MixData * md = mixAddress(0);
  md->destCh = 4;
  md->srcRaw = MIXSRC_FIRST_INPUT;
  md->weight = makeSourceNumVal(100);
  int front = -2, rear = -2;
  carCrawlerWheelChannels(front, rear);
  EXPECT_EQ(front, 4);                            // the front wheels read CH5
  EXPECT_EQ(rear, -1);                            // CH5's mix is not rear steering

  // a second front servo on CH6 with its own steering mix: still front
  carSettings.st2Ch = 6;
  md = mixAddress(1);
  md->destCh = 5;
  md->srcRaw = MIXSRC_FIRST_INPUT;
  md->weight = makeSourceNumVal(100);
  carCrawlerWheelChannels(front, rear);
  EXPECT_EQ(rear, -1);

  // a steering mix on CH3: rear steering
  md = mixAddress(2);
  md->destCh = 2;
  md->srcRaw = MIXSRC_FIRST_INPUT;
  md->weight = makeSourceNumVal(-100);
  carCrawlerWheelChannels(front, rear);
  EXPECT_EQ(front, 4);
  EXPECT_EQ(rear, 2);

  // 4WS set up: its channel, whatever the mixes
  carSettings.ws4Ch = 4;
  carCrawlerWheelChannels(front, rear);
  EXPECT_EQ(rear, 3);
  memset(g_model.mixData, 0, sizeof(g_model.mixData));
}

TEST_F(CarTest, KeysAndKnobsSayWhenASettingDoesNothing)
{
  CarSettings & c = carSettings;
  c.key1 = CAR_KEY_ST_EXPO;
  c.stExpo = 20;
  carTrackKey(0, true, true);
  EXPECT_EQ(c.stExpo, 21);                        // expo in use: it steps
  c.stCurve = 1;                                  // the 5-point curve
  carTrackKey(0, true, true);
  EXPECT_EQ(c.stExpo, 21);                        // nothing changes
  EXPECT_STREQ(carPopupValue(), "5-PT ON");       // and it says why
  c.key2 = CAR_KEY_4WS_MODE;                      // no rear channel
  const int16_t mode = c.ws4Mode;
  carTrackKey(1, true, true);
  EXPECT_EQ(c.ws4Mode, mode);
  EXPECT_STREQ(carPopupValue(), "NO CH");

  // a knob on ABS release with ABS off: the strip says why instead of a value
  ASSERT_TRUE(carKnobUsable(0));
  c.kn1Fn = CAR_KNOB_ABS_RELEASE;
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  pot = 0;
  run(1000, 0, 0);                                // the knob's first position
  carPopupHide();
  pot = 600;                                      // turned
  run(1010, 0, 0);
  EXPECT_STREQ(carPopupValue(), "ABS OFF");
  pot = 0;

  // the reasons
  EXPECT_EQ(carSettingUnused(c, &c.stDr), nullptr);
  EXPECT_EQ(carSettingUnused(c, &c.stP2), nullptr);
  EXPECT_STREQ(carSettingUnused(c, &c.absRelease), "ABS OFF");
  c.gyroCh = 2;                                   // the throttle's channel: taken
  EXPECT_STREQ(carSettingUnused(c, &c.gyroGain1), "CH BUSY");
  c.gyroCh = 3;
  EXPECT_EQ(carSettingUnused(c, &c.gyroGain1), nullptr);
  EXPECT_STREQ(carSettingUnused(c, &c.gyroGain2), "NO SWITCH");
  EXPECT_STREQ(carSettingUnused(c, &c.tcCut), "TC OFF");
  c.tcOn = 1;
  EXPECT_EQ(carSettingUnused(c, &c.tcCut), nullptr);
  EXPECT_STREQ(carSettingUnused(c, &c.tcRise), "PULSE ON");
  c.tcMode = 1;
  EXPECT_STREQ(carSettingUnused(c, &c.tcCut), "RAMP ON");
  EXPECT_EQ(carSettingUnused(c, &c.tcRise), nullptr);
  EXPECT_STREQ(carSettingUnused(c, &c.thLaunch), "NO SWITCH");
  c.transSw = SWSRC_ON;                           // the trans brake arms launch too
  EXPECT_EQ(carSettingUnused(c, &c.thLaunch), nullptr);
}

TEST_F(CarTest, RacingModeClosesOpenMenus)
{
  menuLevel = 0;
  pushMenu(menuCarQuick);                         // quick adjust on the Drive page
  pushMenu(menuCarWizard);                        // and a setup screen on it
  s_editMode = 1;                                 // in the middle of an edit
  carRacingLockMenus();                           // racing mode off: stays open
  EXPECT_EQ(menuLevel, 2);
  carSettings.raceSw = SWSRC_ON;                  // racing mode comes on
  carRacingLockMenus();
  EXPECT_EQ(menuLevel, 0);                        // the Drive page
  EXPECT_EQ(s_editMode, 0);
  EXPECT_STREQ(carPopupLabel(), "RACING MODE");

  // a popup menu on the Drive page (Laps menu) closes too
  POPUP_MENU_ADD_ITEM("Clear run");
  EXPECT_GT(popupMenuItemsCount, 0);
  carRacingLockMenus();
  EXPECT_EQ(popupMenuItemsCount, 0);

  // the run summary only shows: it stays
  pushMenu(menuCarRunSummary);
  carRacingLockMenus();
  EXPECT_EQ(menuLevel, 1);
  menuLevel = 0;
  CLEAR_POPUP();
}

TEST_F(CarTest, FirstVersionSteeringEndsBecomeServoEndPoints)
{
  LimitData * ld = limitAddress(0);
  ld->offset = makeLimitNumVal(50);               // sub-trim 5 %
  // the first version: the steering scaled by stl / str before the limits
  auto before = [](int32_t v) {
    return (int)applyLimits(0, (v > 0 ? v * 90 / 100 : v * 80 / 100) * 256);
  };
  const int right = before(1024), left = before(-1024), half = before(512);
  g_model.setUserData("car", "stl=80;str=90;sdr=95;");
  carSettingsLoad();
  EXPECT_EQ(carSettings.stDr, 95);
  EXPECT_NEAR(applyLimits(0, 1024 * 256), right, 2);
  EXPECT_NEAR(applyLimits(0, -1024 * 256), left, 2);
  EXPECT_NEAR(applyLimits(0, 512 * 256), half, 2);
  EXPECT_EQ(LIMIT_OFS(ld), 50);

  // saved without the old keys: it happens once
  carPeriodic();
  UserData * ud = g_model.getUserData("car");
  ASSERT_NE(ud, nullptr);
  EXPECT_EQ(ud->value.find("stl"), std::string::npos) << ud->value;
  EXPECT_EQ(ud->value.find("str"), std::string::npos) << ud->value;
  carSettingsLoad();
  EXPECT_NEAR(applyLimits(0, 1024 * 256), right, 2);

  // settings copied from another model don't bring its end points
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.setUserData("car", "stl=50;str=50;");
  carSettingsLoad(false);
  EXPECT_EQ(LIMIT_MIN(ld), -1000);
  EXPECT_EQ(LIMIT_MAX(ld), 1000);
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
}

TEST_F(CarTest, DensestSetupSurvivesSaveAndLoad)
{
  // every setting at its longest text (not its default), the longest switch
  // name on every switch, and P2 / P3 different from P1 everywhere
  auto digits = [](int v) { return (int)std::to_string(v).size(); };
  auto longest = [&](int mn, int mx, int d) {
    int v = digits(mn) >= digits(mx) ? mn : mx;
    return v == d ? (v == mn ? mx : mn) : v;
  };
  static_assert(SWSRC_TELEMETRY_STREAMING <= 512, "switch range");
#define CAR_SET(f, k, mn, mx, d) carSettings.f = longest((mn), (mx), (d));
  CAR_SETTINGS(CAR_SET)
#undef CAR_SET
#define CAR_SW(f, k, mn, mx, d) \
  if ((mn) == -512 && (mx) == 512) carSettings.f = -SWSRC_TELEMETRY_STREAMING;
  CAR_SETTINGS(CAR_SW)
#undef CAR_SW
  // the wizard (as long as text): the receiver configured, no earlier build's flag
  carSettings.wizRx = CAR_WIZ_CONFIGURED;
  carSettings.wizFlags = CAR_WIZ_RUNNING | CAR_WIZ_RX_BY_HAND;
  const CarSettings p1 = carSettings;
  carProfileSelect(1);
#define CAR_P2(f, k, mn, mx, d) \
  if (carProfileField(&carSettings.f)) carSettings.f = p1.f == (mn) ? (mx) : (mn);
  CAR_SETTINGS(CAR_P2)
#undef CAR_P2
  const CarSettings p2 = carSettings;
  carProfileSelect(2);
#define CAR_P3(f, k, mn, mx, d)                                      \
  if (carProfileField(&carSettings.f))                               \
    carSettings.f = p1.f != (mn) + ((mx) - (mn)) / 2 ? (mn) + ((mx) - (mn)) / 2 : (mx);
  CAR_SETTINGS(CAR_P3)
#undef CAR_P3
  const CarSettings p3 = carSettings;
  carBaselineSave();                              // a baseline in every profile
  carProfileSelect(1);
  carBaselineSave();
  carProfileSelect(0);
  carBaselineSave();
  EXPECT_EQ(carProfileDiffers(1), carProfileDiffers(2));

  carSettingsChanged();
  carPeriodic();
  UserData * ud = g_model.getUserData("car");
  ASSERT_NE(ud, nullptr);
  EXPECT_GT(ud->value.size(), 2048u);             // more than the old buffer held
  EXPECT_LE(ud->value.size(), carSettingsTextMax());

  carSettingsDefaults();
  carSettingsLoad();
  // the longest knob function is a job on EdgeTX's inputs: it moved there
  auto loaded = [](CarSettings c) {
    c.kn1Fn = c.kn2Fn = c.kn3Fn = c.kn4Fn = CAR_KNOB_NONE;
    return c;
  };
  EXPECT_TRUE(carKnobIsInputJob(p1.kn1Fn));
  EXPECT_EQ(carKnobJob(1), p1.kn2Fn);             // S2 has it now, on the input
  CarSettings e1 = loaded(p1), e2 = loaded(p2), e3 = loaded(p3);
  EXPECT_EQ(memcmp(&e1, &carSettings, sizeof(e1)), 0);
  carProfileSelect(1);
  EXPECT_EQ(memcmp(&e2, &carSettings, sizeof(e2)), 0);
  carProfileSelect(2);
  EXPECT_EQ(memcmp(&e3, &carSettings, sizeof(e3)), 0);
  carProfileSelect(0);
  for (uint8_t p = 0; p < 3; p++) {
    EXPECT_TRUE(carBaselineSaved(p));
    EXPECT_EQ(carBaselineChanges(p), 0) << "P" << p + 1;
  }
  g_model.deleteUserData("car");
}

// ---- baselines: a known-good tuning per profile, one action back to it

TEST_F(CarTest, BaselineBringsBackTheProfileTuningOnly)
{
  EXPECT_FALSE(carBaselineSaved(0));
  EXPECT_FALSE(carBaselineRestore());             // nothing saved yet: no change
  carSettings.stDr = 90;
  carSettings.thBrkRate = 80;
  carBaselineSave();                              // P1's known-good setup
  EXPECT_TRUE(carBaselineSaved(0));
  EXPECT_FALSE(carBaselineSaved(1));
  EXPECT_EQ(carBaselineChanges(0), 0);

  // experiments at the track, and the steering servo calibrated meanwhile
  carSettings.stDr = 70;
  carSettings.thBrkRate = 60;
  carSettings.absOn = 1;
  carSettings.cellAlarm = 340;                    // not tuning: not in the baseline
  g_model.limitData[0].revert = 1;
  g_model.limitData[0].offset = makeLimitNumVal(25);
  g_model.limitData[0].max = makeLimitNumVal(-100);
  EXPECT_EQ(carBaselineChanges(0), 3);

  EXPECT_TRUE(carBaselineRestore());
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carSettings.thBrkRate, 80);
  EXPECT_EQ(carSettings.absOn, 0);
  EXPECT_EQ(carBaselineChanges(0), 0);
  EXPECT_EQ(carSettings.cellAlarm, 340);
  EXPECT_EQ(g_model.limitData[0].revert, 1);      // direction, centre and travel stay
  EXPECT_EQ(LIMIT_OFS(&g_model.limitData[0]), 25);
  EXPECT_EQ(g_model.limitData[0].max, makeLimitNumVal(-100));

  // P2 has its own baseline; P2 following P1 follows P1's restore
  carProfileSelect(1);
  EXPECT_FALSE(carBaselineRestore());
  carSettings.stDr = 50;
  carBaselineSave();
  carSettings.stDr = 45;
  carProfileSelect(0);
  carSettings.thBrkRate = 65;                     // P2 follows P1 (same value)
  carProfileSelect(1);
  EXPECT_EQ(carSettings.thBrkRate, 65);
  carProfileSelect(0);
  EXPECT_TRUE(carBaselineRestore());
  EXPECT_EQ(carSettings.thBrkRate, 80);
  carProfileSelect(1);
  EXPECT_EQ(carSettings.thBrkRate, 80);           // followed P1 back
  EXPECT_EQ(carSettings.stDr, 45);                // its own value, not P1's baseline
  EXPECT_EQ(carBaselineChanges(1), 1);
  EXPECT_TRUE(carBaselineRestore());
  EXPECT_EQ(carSettings.stDr, 50);
  carProfileSelect(0);
  EXPECT_EQ(carSettings.stDr, 90);

  // kept in the model: through save and load
  carSettings.stDr = 75;
  carSettingsChanged();
  carPeriodic();
  carSettingsDefaults();
  carSettingsLoad();
  EXPECT_TRUE(carBaselineSaved(0));
  EXPECT_TRUE(carBaselineSaved(1));
  EXPECT_FALSE(carBaselineSaved(2));
  EXPECT_EQ(carSettings.stDr, 75);
  EXPECT_EQ(carBaselineChanges(0), 1);
  EXPECT_TRUE(carBaselineRestore());
  EXPECT_EQ(carSettings.stDr, 90);
  EXPECT_EQ(carSettings.thBrkRate, 80);

  // the setup screens offer it in the profile in use
  carProfileSelect(2);
  bool restore = false, save = false;
  for (int i = 0; carQuickLabel(i)[0]; i++) {
    restore = restore || !strcmp(carQuickLabel(i), "Restore baseline");
    save = save || !strcmp(carQuickLabel(i), "Save baseline");
  }
  EXPECT_FALSE(restore);                          // P3 has none
  EXPECT_TRUE(save);
  carProfileSelect(0);
  restore = false;
  for (int i = 0; carQuickLabel(i)[0]; i++)
    restore = restore || !strcmp(carQuickLabel(i), "Restore baseline");
  EXPECT_TRUE(restore);

  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
}

// ---- knob pickup: the saved value stays until the knob reaches it

TEST_F(CarTest, KnobPickupWaitsForTheKnob)
{
  ASSERT_TRUE(carKnobUsable(0));
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  carSettings.kn1Fn = CAR_KNOB_GYRO;
  carSettings.kn1Min = 0;
  carSettings.kn1Max = 100;
  carSettings.gyroGain1 = 80;                     // saved
  carSettings.knobPick = 1;
  carSettings.gyroCh = 3;                         // a gyro to set the gain of

  pot = -614;                                     // the knob at 20 %
  run(1000, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  EXPECT_EQ(carKnobPickupDir(0), 1);              // turn it up
  pot = 0;                                        // 50 %: not there yet
  run(1010, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  EXPECT_EQ(carKnobPickupDir(0), 1);
  EXPECT_STREQ(carPopupLabel(), carKnobNames[CAR_KNOB_GYRO]);
  EXPECT_STREQ(carPopupValue(), "80% " CHAR_RIGHT);
  pot = 615;                                      // 80 %: picked up
  run(1020, 0, 0);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  pot = 1024;                                     // the knob sets it now...
  run(1030, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 100);
  EXPECT_EQ(carSettings.gyroGain1, 100);          // ...and the model keeps it

  // passing the saved value in one jump also picks it up
  carSettings.gyroGain1 = 30;
  carProfileSelect(1);                            // another profile: picked up again
  carSettings.gyroGain1 = 40;
  run(1040, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 40);
  EXPECT_EQ(carKnobPickupDir(0), -1);             // turn it down
  pot = -1024;                                    // 0 %: crossed 40
  run(1050, 0, 0);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 0);
  carProfileSelect(0);

  // a saved value out of the knob's range: picked up at the knob's end
  carSettings.kn1Max = 20;
  carSettings.gyroGain1 = 80;
  pot = 0;
  run(1052, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  EXPECT_EQ(carKnobPickupDir(0), 1);
  pot = 1024;                                     // the knob's top: 20 %
  run(1054, 0, 0);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 20);
  carSettings.kn1Max = 100;

  // pickup off: the knob decides at once, the saved value is left alone
  carSettings.knobPick = 0;
  carSettings.gyroGain1 = 80;
  pot = -614;
  run(1060, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 20);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  EXPECT_EQ(carSettings.gyroGain1, 80);
  pot = 0;
}

// ---- warnings stay up while knobs, keys and laps report

TEST_F(CarTimingTest, WarningsStayWhileAdjustmentsReport)
{
  MODEL_RESET();
  carSettingsDefaults();
  carWarningsClear();
  g_model.telemetrySensors[0].init("RxBt", UNIT_VOLTS, 2);
  telemetryItems[0].value = 784;                  // 2S, charged
  telemetryItems[0].timeout = 100;
  carSettings.battSensor = 1;
  carSettings.cellAlarm = 350;
  carTestClockMs = 10000;
  carPeriodic();
  carTestClockMs = 11500;
  carPeriodic();                                  // 2 cells counted
  EXPECT_EQ(carWarningText(), nullptr);

  telemetryItems[0].value = 680;                  // 3.40 V a cell
  carTestClockMs = 12000;
  carPeriodic();
  EXPECT_EQ(carWarningText(), nullptr);           // not for a dip
  carTestClockMs = 14100;
  carPeriodic();
  ASSERT_NE(carWarningText(), nullptr);
  EXPECT_STREQ(carWarningText(), "BATT LOW 3.40V/cell");
  carShowPopup("BRK RATE", "80%");                // a knob turned meanwhile
  EXPECT_STREQ(carWarningText(), "BATT LOW 3.40V/cell");
  EXPECT_TRUE(carPopupActive());                  // its value on the strip

  // back up: the warning goes once nothing raises it for 3 s
  telemetryItems[0].value = 784;
  carTestClockMs = 15000;
  carPeriodic();
  EXPECT_NE(carWarningText(), nullptr);
  carTestClockMs = 17200;
  carPeriodic();
  EXPECT_EQ(carWarningText(), nullptr);

  // the receiver supply too; two warnings take turns
  g_model.telemetrySensors[1].init("RxV", UNIT_VOLTS, 2);
  telemetryItems[1].value = 450;                  // 4.50 V
  telemetryItems[1].timeout = 100;
  carSettings.rxSensor = 2;
  carSettings.rxAlarm = 48;                       // 4.8 V
  telemetryItems[0].value = 680;
  for (uint32_t t = 18000; t <= 21000; t += 500) {
    carTestClockMs = t;
    carPeriodic();
  }
  std::set<std::string> seen;
  for (uint32_t t = 21000; t < 25000; t += 500) {
    carTestClockMs = t;
    carPeriodic();
    ASSERT_NE(carWarningText(), nullptr);
    seen.insert(carWarningText());
  }
  EXPECT_EQ(seen.size(), 2u);
  EXPECT_TRUE(seen.count("RX BATT LOW 4.50V"));

  carWarningsClear();
  carTestClockMs = 0;
  for (auto & it : telemetryItems) it.clear();
  MODEL_RESET();
}

// ---- CAR SETUP in groups; equipment the car doesn't have can be hidden

extern int carSetupGroupCount();
extern const char * carSetupGroupLabel(int g);
extern const char * carSetupGroupItem(int g, int i);
extern const char * carSetupTopLabel(int i);
extern void carSetupRunGroup(int g, event_t event);
extern void carSetupDrawGroupHelp(int g);

static std::vector<std::string> groupList(int g)
{
  std::vector<std::string> v;
  for (int i = 0; carSetupGroupItem(g, i)[0]; i++) v.push_back(carSetupGroupItem(g, i));
  return v;
}

// ---- the main screen's pages: a model can hide Laps, Telemetry, Channels

extern uint8_t carMainPageNow();

TEST_F(CarTest, HiddenPagesAreSkipped)
{
  // all shown: Drive, Laps, Telemetry, Channels, Drive...
  EXPECT_EQ(carNextPage(CAR_VIEW_DRIVE, 1), CAR_VIEW_LAPS);
  EXPECT_EQ(carNextPage(CAR_VIEW_DRIVE, -1), CAR_VIEW_CHANNELS);
  carSettings.pageHide = 4;                        // no Channels page on this model
  EXPECT_FALSE(carPageShown(CAR_VIEW_CHANNELS));
  EXPECT_EQ(carNextPage(CAR_VIEW_TELEMETRY, 1), CAR_VIEW_DRIVE);
  EXPECT_EQ(carNextPage(CAR_VIEW_DRIVE, -1), CAR_VIEW_TELEMETRY);
  carSettings.pageHide = 7;                        // Drive only: it stays there
  EXPECT_TRUE(carPageShown(CAR_VIEW_DRIVE));
  EXPECT_EQ(carNextPage(CAR_VIEW_DRIVE, 1), CAR_VIEW_DRIVE);
  EXPECT_EQ(carNextPage(CAR_VIEW_DRIVE, -1), CAR_VIEW_DRIVE);

  // on the radio: the roller and the PAGE key skip them
  carSettings.pageHide = 1 | 4;                    // no Laps, no Channels
  menuMainView(EVT_ENTRY);
  EXPECT_EQ(carMainPageNow(), CAR_VIEW_DRIVE);
  menuMainView(EVT_KEY_NEXT_PAGE);
  EXPECT_EQ(carMainPageNow(), CAR_VIEW_TELEMETRY);
  menuMainView(EVT_KEY_NEXT_PAGE);
  EXPECT_EQ(carMainPageNow(), CAR_VIEW_DRIVE);
  menuMainView(EVT_KEY_PREVIOUS_PAGE);
  EXPECT_EQ(carMainPageNow(), CAR_VIEW_TELEMETRY);
  carSettings.pageHide = 2;                        // the page shown now gets hidden
  menuMainView(0);
  EXPECT_EQ(carMainPageNow(), CAR_VIEW_DRIVE);
  carSettings.pageHide = 0;
}

TEST_F(CarTest, SetupGroupsAndHiddenEquipment)
{
  g_model.carType = CAR_TYPE_RACE;
  EXPECT_TRUE(carSetupHubOrdersComplete());
  ASSERT_EQ(carSetupGroupCount(), 5);
  const char * const top[] = {"Car type", "Steering & throttle", "Equipment", "Driver controls",
                              "Race & runs", "Model tools", ""};
  for (int i = 0; i < 7; i++) EXPECT_STREQ(carSetupTopLabel(i), top[i]);

  EXPECT_EQ(groupList(0), (std::vector<std::string>{"Steering", "Throttle", "ABS", "Traction",
                                                    "Launch", "Neutral/idle"}));
  EXPECT_EQ(groupList(1), (std::vector<std::string>{"4WS", "Dual ESC", "Gyro", "Brake mix",
                                                    "Lights", "Aux channels", "Tank mix",
                                                    "Show/hide"}));
  EXPECT_EQ(groupList(2), (std::vector<std::string>{"Profiles", "Quick adjust", "Racing mode",
                                                    "Track keys", "Knobs", "Pages",
                                                    "Channels page"}));
  EXPECT_EQ(groupList(3), (std::vector<std::string>{"Laps", "Race timer", "Telemetry", "Safety"}));
  EXPECT_EQ(groupList(4), (std::vector<std::string>{"Servos", "Channels", "Template",
                                                    "Setup wizard", "Copy from model"}));
  g_model.carType = CAR_TYPE_DRIFT;                // what a drift car uses most first
  EXPECT_EQ(groupList(1)[0], "Gyro");
  g_model.carType = CAR_TYPE_CRAWLER;
  EXPECT_EQ(groupList(1)[0], "4WS");
  EXPECT_EQ(groupList(2)[0], "Pages");             // then the Channels page

  // hide what a crawler without lights or tank mix doesn't have
  carSettings.eqHide = (1 << 4) | (1 << 5);        // tank mix, lights
  auto equip = groupList(1);
  EXPECT_EQ(std::count(equip.begin(), equip.end(), "Tank mix"), 0);
  EXPECT_EQ(std::count(equip.begin(), equip.end(), "Lights"), 0);
  EXPECT_EQ(equip.back(), "Show/hide");
  // in use: shown again, hidden or not
  carSettings.lBrCh = 6;
  equip = groupList(1);
  EXPECT_EQ(std::count(equip.begin(), equip.end(), "Lights"), 1);
  EXPECT_EQ(std::count(equip.begin(), equip.end(), "Tank mix"), 0);

  // Show/hide: "Hide unused" keeps what is in use
  int eq = -1;
  for (int k = 1; k < carSetupItemCount(); k++)
    if (!strcmp(carSetupItemLabel(k), "Show/hide")) eq = k;
  ASSERT_GE(eq, 0);
  carSettings.eqHide = 0;
  carSettings.ws4Ch = 3;
  carSetupRunItem(eq, EVT_ENTRY);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 1);  // 4WS is in use: the cursor skips it
  menuVerticalPosition = HEADER_LINE + 7;             // "Hide unused"
  carSetupRunItem(eq, 0);
  carSetupRunItem(eq, EVT_KEY_BREAK(KEY_ENTER));
  carSetupRunItem(eq, EVT_KEY_BREAK(KEY_ENTER));    // ENTER twice
  EXPECT_EQ(groupList(1), (std::vector<std::string>{"4WS", "Lights", "Show/hide"}));
  EXPECT_EQ(carSettings.eqHide & 1, 0);            // 4WS in use: never hidden
  carSettings.ws4Ch = 0;                           // no longer used: still shown (not hidden)
  EXPECT_EQ(groupList(1), (std::vector<std::string>{"4WS", "Lights", "Show/hide"}));
  menuVerticalPosition = HEADER_LINE + 8;          // "Show all"
  carSetupRunItem(eq, 0);
  carSetupRunItem(eq, EVT_KEY_BREAK(KEY_ENTER));
  carSetupRunItem(eq, EVT_KEY_BREAK(KEY_ENTER));
  EXPECT_EQ(carSettings.eqHide, 0);
  EXPECT_EQ(groupList(1).size(), 8u);

  // the group list follows the cursor when a line goes away
  carSettings.eqHide = 0;
  carSetupRunGroup(1, EVT_ENTRY);
  for (int i = 0; i < 7; i++) carSetupRunGroup(1, EVT_ROTARY_RIGHT);  // Show/hide
  carSettings.eqHide = 0x7f;                       // everything hidden but the lights
  carSetupRunGroup(1, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 1);
  menuVerticalPosition = 0;
  carSettings.eqHide = 0;
  carSettings.lBrCh = 0;
  g_model.carType = 0;
}

// ---- the setup wizard remembers its steps

extern const char * carWizardStateText(int step);
extern int carWizardStep();

static int16_t & carTestTrigger()
{
  return calibratedAnalogs[inputMappingConvertMode(ADC_MAIN_TH)];
}

TEST_F(CarTest, SetupWizardRemembersItsSteps)
{
  carSettings.stCh = 1;
  carSettings.thCh = 2;
  carTestClockMs = 1000;
  auto wiz = [](event_t e) { menuCarWizard(e); };
  const event_t enter = EVT_KEY_BREAK(KEY_ENTER);

  wiz(EVT_ENTRY);                                  // a new model: from the start
  EXPECT_EQ(carWizardStep(), 0);
  wiz(enter);                                      // the receiver: the car is off
  EXPECT_EQ(carWizardStep(), 1);
  EXPECT_STREQ(carSetupTopLabel(1), "Continue setup");
  carTestClockMs += 5000;
  wiz(0);
  EXPECT_EQ(carWizardStep(), 1);                   // it waits
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;      // the car on: connected
  wiz(0);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");
  EXPECT_EQ(carWizardStep(), 1);                   // shown a moment...
  carTestClockMs += 1500;
  wiz(0);
  EXPECT_EQ(carWizardStep(), 2);                   // ...then on by itself: steering direction
  wiz(EVT_ROTARY_RIGHT);                           // "No, reverse"
  wiz(enter);
  EXPECT_EQ(g_model.limitData[0].revert, 1);
  EXPECT_STREQ(carWizardStateText(0), "configured");
  EXPECT_EQ(carWizardStep(), 2);                   // check it again
  wiz(enter);                                      // "Yes" now
  EXPECT_STREQ(carWizardStateText(0), "verified");
  EXPECT_EQ(carWizardStep(), 3);                   // centre
  wiz(EVT_ROTARY_RIGHT);                           // a sub-trim click
  EXPECT_STREQ(carWizardStateText(1), "configured");
  // the driver leaves here

  // back later: the steps with their state, the cursor on the first to do
  wiz(EVT_ENTRY);
  EXPECT_EQ(carWizardStep(), -1);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 2);
  EXPECT_STREQ(carWizardStateText(2), "pending");
  wiz(enter);                                      // continue: the centre
  EXPECT_EQ(carWizardStep(), 3);
  wiz(enter);                                      // centred
  wiz(enter);                                      // end left
  wiz(enter);                                      // end right
  EXPECT_EQ(carWizardStep(), 6);                   // throttle direction
  wiz(enter);
  EXPECT_EQ(carWizardStep(), 7);                   // ESC
  wiz(EVT_ROTARY_RIGHT);
  wiz(EVT_ROTARY_RIGHT);                           // "Later"
  wiz(enter);
  EXPECT_STREQ(carWizardStateText(5), "pending");
  EXPECT_EQ(carWizardStep(), 8);                   // failsafe
  wiz(EVT_ROTARY_RIGHT);                           // "Later" too
  wiz(enter);
  EXPECT_EQ(carWizardStep(), 9);                   // the end: two still to do
  EXPECT_EQ(carSettings.wizFlags, 0);
  EXPECT_STREQ(carSetupTopLabel(1), "Steering & throttle");   // no Continue setup now

  // kept by the model
  carSettingsChanged();
  carPeriodic();
  carSettingsDefaults();
  carSettingsLoad();
  EXPECT_STREQ(carWizardStateText(0), "verified");
  EXPECT_STREQ(carWizardStateText(5), "pending");
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");

  // the setup wizard again: on the ESC, the first still pending
  wiz(EVT_ENTRY);
  EXPECT_EQ(carWizardStep(), -1);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 6);
  wiz(enter);
  wiz(enter);                                      // "Done"
  EXPECT_EQ(carWizardStep(), 8);                   // then the failsafe, still to do
  EXPECT_STREQ(carWizardStateText(5), "verified");

  // start over: every step pending, the settings stay
  wiz(EVT_ENTRY);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 7);   // on the failsafe (scrolled)
  EXPECT_EQ(menuVerticalOffset, 1);
  wiz(EVT_ROTARY_RIGHT);                           // Start over
  wiz(0);
  wiz(enter);
  EXPECT_NE(carSettings.wizState, 0);              // ENTER again
  wiz(enter);
  EXPECT_EQ(carSettings.wizState, 0);
  EXPECT_EQ(carSettings.wizRx, 0);
  EXPECT_EQ(carWizardStep(), 0);
  EXPECT_EQ(g_model.limitData[0].revert, 1);
  carPeriodic();                                   // the receiver is still connected
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  carTestClockMs = 0;
}

// ---- the receiver step: the radio sees it, or the driver confirms it

TEST_F(CarTest, SetupWizardReceiverStep)
{
  carSettings.stCh = 1;
  carSettings.thCh = 2;
  carTestClockMs = 1000;
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
  g_model.header.modelId[INTERNAL_MODULE] = 3;
  auto wiz = [](event_t e) { menuCarWizard(e); };
  const event_t enter = EVT_KEY_BREAK(KEY_ENTER);

  // ExpressLRS 3.4 or later: Bind from here
  crossfireModuleStatus[INTERNAL_MODULE].isELRS = true;
  crossfireModuleStatus[INTERNAL_MODULE].major = 3;
  crossfireModuleStatus[INTERNAL_MODULE].minor = 5;
  moduleState[INTERNAL_MODULE].mode = MODULE_MODE_NORMAL;
  wiz(EVT_ENTRY);
  wiz(enter);
  ASSERT_EQ(carWizardStep(), 1);
  wiz(enter);                                      // "Bind": one bind frame
  EXPECT_EQ(moduleState[INTERNAL_MODULE].mode, MODULE_MODE_BIND);
  EXPECT_EQ(carWizardStep(), 1);
  moduleState[INTERNAL_MODULE].mode = MODULE_MODE_NORMAL;

  // telemetry off: the driver sees the wheels respond
  wiz(EVT_ROTARY_RIGHT);                           // "Wheels move"
  wiz(enter);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");
  EXPECT_EQ(carSettings.wizFlags & CAR_WIZ_RX_BY_HAND, CAR_WIZ_RX_BY_HAND);
  EXPECT_EQ(carWizardStep(), 2);
  carPeriodic();                                   // no telemetry: it stays verified
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");

  // another receiver number in Model setup: to check again
  g_model.header.modelId[INTERNAL_MODULE] = 4;
  carPeriodic();
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "configured");
  EXPECT_EQ(carSettings.wizFlags & CAR_WIZ_RX_BY_HAND, 0);
  // module power or telemetry settings are no change of receiver
  carWizardSetState(CAR_WIZ_RECEIVER, CAR_WIZ_VERIFIED);
  g_model.moduleData[INTERNAL_MODULE].crsf.telemetryBaudrate ^= 1;
  g_model.moduleData[INTERNAL_MODULE].failsafeMode = FAILSAFE_HOLD;
  carPeriodic();
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");

  // the radio gets telemetry: verified by itself (wizard open or not), and
  // no longer "by hand"
  carWizardSetState(CAR_WIZ_RECEIVER, CAR_WIZ_PENDING);
  carSettings.wizFlags |= CAR_WIZ_RX_BY_HAND;
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;
  carPeriodic();
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");
  EXPECT_EQ(carSettings.wizFlags & CAR_WIZ_RX_BY_HAND, 0);
  // and a change of the RF setup while it is connected: still verified
  carSettings.wizFlags = 0;
  g_model.header.modelId[INTERNAL_MODULE] = 5;
  carPeriodic();
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");
  EXPECT_EQ(carSettings.wizFlags & CAR_WIZ_RUNNING, 0);

  // an older module: no Bind here (the answers start at Wheels move)
  telemetryStreaming = 0;
  carWizardRestart();
  crossfireModuleStatus[INTERNAL_MODULE].minor = 3;
  wiz(EVT_ENTRY);
  wiz(enter);
  ASSERT_EQ(carWizardStep(), 1);
  wiz(enter);                                      // "Wheels move"
  EXPECT_EQ(moduleState[INTERNAL_MODULE].mode, MODULE_MODE_NORMAL);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "verified");

  // no receiver yet: the page stays until it connects (or EXIT)
  carWizardRestart();
  wiz(EVT_ENTRY);
  wiz(enter);
  wiz(EVT_ROTARY_RIGHT);
  wiz(EVT_ROTARY_RIGHT);
  carTestClockMs += 60000;
  wiz(0);
  EXPECT_EQ(carWizardStep(), 1);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_RECEIVER), "pending");

  // an earlier build's failsafe flag (radio off and on) is dropped
  carSettings.wizFlags = CAR_WIZ_RUNNING | CAR_WIZ_OLD_FAILSAFE;
  carSettingsChanged();
  carPeriodic();
  carSettingsDefaults();
  carSettingsLoad();
  EXPECT_EQ(carSettings.wizFlags, CAR_WIZ_RUNNING);

  crossfireModuleStatus[INTERNAL_MODULE] = {};
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_NONE;
  g_model.moduleData[INTERNAL_MODULE].failsafeMode = 0;
  g_model.header.modelId[INTERNAL_MODULE] = 0;
  g_model.deleteUserData("car");
  carTestClockMs = 0;
}

// ---- the failsafe check takes the signal off; it comes back at neutral

uint8_t getRequiredProtocol(uint8_t module);   // pulses.cpp

TEST_F(CarTest, SetupWizardFailsafeCheckCutsTheSignal)
{
  carSettings.stCh = 1;
  carSettings.thCh = 2;
  carTestClockMs = 1000;
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;      // the receiver connected
  int16_t & trig = carTestTrigger();
  auto wiz = [](event_t e) { menuCarWizard(e); };
  const event_t enter = EVT_KEY_BREAK(KEY_ENTER);
  auto toFailsafe = [&]() {
    menuCarWizard(EVT_ENTRY);
    menuVerticalPosition = HEADER_LINE + 7;         // the overview: Failsafe
    menuCarWizard(0);
    menuCarWizard(enter);
    ASSERT_EQ(carWizardStep(), 8);
  };
  carSettings.wizFlags = CAR_WIZ_RUNNING;          // the overview first
  toFailsafe();

  wiz(enter);                                      // "Check now": pull a little throttle
  EXPECT_EQ(carRfState(), CAR_RF_ON);              // not yet
  trig = 300;                                      // ~30 %: the wheels spin
  carTestClockMs += 3000;
  wiz(0);
  EXPECT_EQ(carRfState(), CAR_RF_OFF);             // the signal off...
  EXPECT_TRUE(carRfSilenced());
  EXPECT_EQ(getRequiredProtocol(INTERNAL_MODULE), PROTOCOL_CHANNELS_NONE);   // ...modules off
  EXPECT_STREQ(carWarningText(), "NO SIGNAL (CHECK)");
  EXPECT_EQ(g_model.moduleData[INTERNAL_MODULE].type, MODULE_TYPE_CROSSFIRE);  // model unchanged
  telemetryStreaming = 0;                          // the receiver lost the link
  carTestClockMs += 2000;
  wiz(0);
  carTestClockMs += 3000;                          // 5 s: still held
  wiz(0);
  carPeriodic();
  EXPECT_EQ(carRfState(), CAR_RF_RETURN);          // waits for the trigger at neutral
  EXPECT_STREQ(carWarningText(), "LET GO OF THE TRIGGER");
  EXPECT_EQ(getRequiredProtocol(INTERNAL_MODULE), PROTOCOL_CHANNELS_NONE);
  trig = 0;                                        // let go
  carPeriodic();
  EXPECT_EQ(carRfState(), CAR_RF_ON);
  EXPECT_EQ(getRequiredProtocol(INTERNAL_MODULE), PROTOCOL_CHANNELS_CROSSFIRE);
  EXPECT_EQ(carWarningText(), nullptr);
  wiz(0);                                          // waiting for the receiver
  carTestClockMs += 1000;
  wiz(0);
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;      // connected again
  wiz(0);
  wiz(EVT_ROTARY_RIGHT);                           // "No": the wheels did not stop
  wiz(enter);
  EXPECT_EQ(carWizardStep(), 8);
  wiz(enter);                                      // set in the receiver: "Check again"
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_FAILSAFE_CHECK), "configured");

  // again, the trigger let go already: the signal back at once
  wiz(enter);                                      // "Check now"
  trig = 250;
  carTestClockMs += 3000;
  wiz(0);
  trig = 0;
  telemetryStreaming = 0;
  carTestClockMs += 5000;
  wiz(0);
  EXPECT_EQ(carRfState(), CAR_RF_ON);
  wiz(0);
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;
  wiz(0);                                          // connected: the question
  wiz(enter);                                      // "Yes"
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_FAILSAFE_CHECK), "verified");
  EXPECT_NE(carWizardStep(), 8);

  // no throttle when the signal went off: the check showed nothing
  carWizardSetState(CAR_WIZ_FAILSAFE_CHECK, CAR_WIZ_PENDING);
  carSettings.wizFlags = CAR_WIZ_RUNNING;
  toFailsafe();
  wiz(enter);
  carTestClockMs += 3000;
  wiz(0);                                          // trigger at rest: off
  telemetryStreaming = 0;
  carTestClockMs += 5000;
  wiz(0);
  wiz(0);
  EXPECT_EQ(carRfState(), CAR_RF_ON);
  wiz(EVT_ROTARY_RIGHT);                           // "Later" of Check again / Later
  wiz(enter);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_FAILSAFE_CHECK), "pending");
  EXPECT_NE(carWizardStep(), 8);

  // the link stayed up meanwhile: the check did not work
  telemetryStreaming = TELEMETRY_TIMEOUT10ms;
  carSettings.wizFlags = CAR_WIZ_RUNNING;
  toFailsafe();
  wiz(enter);
  trig = 300;
  carTestClockMs += 3000;
  wiz(0);
  trig = 0;
  carTestClockMs += 5000;
  wiz(0);                                          // still streaming
  wiz(0);
  wiz(enter);                                      // "Check again": back to the start
  EXPECT_EQ(carWizardStep(), 8);
  EXPECT_STREQ(carWizardStateText(CAR_WIZ_FAILSAFE_CHECK), "pending");

  // EXIT during the check: the signal back once the trigger is at neutral
  wiz(enter);
  trig = 300;
  carTestClockMs += 3000;
  wiz(0);
  ASSERT_EQ(carRfState(), CAR_RF_OFF);
  menuLevel = 1;
  wiz(EVT_KEY_BREAK(KEY_EXIT));
  EXPECT_EQ(carRfState(), CAR_RF_RETURN);
  trig = 0;
  carPeriodic();
  EXPECT_EQ(carRfState(), CAR_RF_ON);

  // whatever happens to the screen, 15 s at most
  carRfOff();
  carTestClockMs += 14000;
  carPeriodic();
  EXPECT_EQ(carRfState(), CAR_RF_OFF);
  carTestClockMs += 1000;
  carPeriodic();
  EXPECT_EQ(carRfState(), CAR_RF_ON);              // at neutral: back

  // no receiver seen (and not confirmed by hand): no check yet
  telemetryStreaming = 0;
  carSettings.wizFlags = CAR_WIZ_RUNNING;
  toFailsafe();
  wiz(enter);                                      // "Receiver"
  EXPECT_EQ(carWizardStep(), 1);
  EXPECT_EQ(carRfState(), CAR_RF_ON);

  menuLevel = 0;
  trig = 0;
  telemetryStreaming = 0;
  g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_NONE;
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  carTestClockMs = 0;
}

// ---- copying another model's setup: this car's setup checks start over

TEST_F(CarTest, CopiedSetupStartsTheChecksOver)
{
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path dir = fs::temp_directory_path() / "car_sd_copy";
  fs::remove_all(dir, ec);
  fs::create_directories(dir / "MODELS", ec);
  {
    // another car, its checks all verified and its failsafe check waiting
    std::ofstream f(dir / "MODELS" / "model05.yml");
    f << "header:\n  name: \"DRIFT\"\ncarType: 3\nusrData:\n  0:\n    key: \"car\"\n"
         "    value: \"tbr=70;gyc=3;wzs=10922;wzf=2;wg1=1234;wg2=77;\"\n";
  }
  simuFatfsSetPaths(dir.string().c_str(), nullptr);

  // this car: its own servos calibrated and its own checks done
  g_model.carType = CAR_TYPE_RACE;
  g_model.limitData[0].revert = 1;
  g_model.limitData[0].offset = makeLimitNumVal(30);
  carSettings.wizState = 0x2aaa;
  carSettings.wizFlags = 0;
  menuLevel = 0;
  menuCarCopy(EVT_ENTRY);
  menuCarCopy(EVT_KEY_BREAK(KEY_ENTER));          // ENTER on the model...
  menuCarCopy(EVT_KEY_BREAK(KEY_ENTER));          // ...again: copied

  EXPECT_EQ(g_model.carType, CAR_TYPE_DRIFT);
  EXPECT_EQ(carSettings.thBrkRate, 70);           // the other car's settings
  EXPECT_EQ(carSettings.gyroCh, 3);
  EXPECT_EQ(g_model.limitData[0].revert, 1);      // this car's calibration stays
  EXPECT_EQ(LIMIT_OFS(&g_model.limitData[0]), 30);
  for (int s = 0; s < CAR_WIZ_STEPS; s++) EXPECT_STREQ(carWizardStateText(s), "pending") << s;
  EXPECT_EQ(carSettings.wizFlags, CAR_WIZ_RUNNING);  // none of the other car's flags
  EXPECT_EQ(carSettings.wizSig1, 0);                  // nor what the other car's checks saw
  EXPECT_STREQ(carSetupTopLabel(1), "Continue setup");

  // saved that way
  carPeriodic();
  carSettingsDefaults();
  carSettingsLoad();
  EXPECT_EQ(carSettings.wizState, 0);
  EXPECT_EQ(carSettings.wizFlags, CAR_WIZ_RUNNING);
  EXPECT_EQ(carSettings.thBrkRate, 70);

  // the wizard: every step to do, from the first
  menuCarWizard(EVT_ENTRY);
  EXPECT_EQ(carWizardStep(), -1);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE);
  menuVerticalPosition = 0;
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
  g_model.carType = 0;
  fs::remove_all(dir, ec);
}

// ---- a verified check is undone when what it checked changes later

TEST_F(CarTest, CalibrationChangesUndoTheChecks)
{
  carSettings.stCh = 1;
  carSettings.thCh = 2;
  LimitData & st = g_model.limitData[0];
  LimitData & th = g_model.limitData[1];
  st.offset = makeLimitNumVal(25);                // steering sub-trim 2.5 %
  st.min = makeLimitNumVal(1000 - 850);           // left end 85 %
  th.max = makeLimitNumVal(900 - 1000);           // throttle end 90 %
  auto verifyAll = []() {
    for (uint8_t s = 0; s < CAR_WIZ_STEPS; s++) carWizardSetState(s, CAR_WIZ_VERIFIED);
    carSettings.wizFlags = 0;
  };
  auto states = []() {
    std::string v;
    for (uint8_t s = 0; s < CAR_WIZ_STEPS; s++) v += "pcv"[carWizardState(s)];
    return v;
  };
  verifyAll();
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvvvv");                 // nothing changed: all stay verified
  EXPECT_EQ(carSettings.wizFlags, 0);

  // the report: the steering sub-trim reset to zero (Servos > Reset)
  st.offset = 0;
  carPeriodic();
  EXPECT_EQ(states(), "vcvvvvvv");                 // the centre is no longer verified
  EXPECT_EQ(carSettings.wizFlags, CAR_WIZ_RUNNING);
  EXPECT_STREQ(carSetupTopLabel(1), "Continue setup");
  menuCarWizard(EVT_ENTRY);                       // the wizard: on the centre
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 2);   // (after the receiver)
  menuVerticalPosition = 0;

  // the steering reversed: its direction and its ends (they swap sides); with
  // no sub-trim the centre stays where it is
  verifyAll();
  st.revert = 1;
  carPeriodic();
  EXPECT_EQ(states(), "cvccvvvv");

  // a throttle end point: the ESC's calibration (not the direction or failsafe)
  verifyAll();
  th.max = makeLimitNumVal(1000 - 1000);
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvcvv");

  // the PPM centre of the throttle: its neutral (ESC and failsafe)
  verifyAll();
  th.ppmCenter = 10;
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvccv");

  // the radio's own failsafe for the throttle channel
  verifyAll();
  g_model.failsafeChannels[1] = -1024;
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvvcv");

  // the throttle moved to another channel: every throttle check
  verifyAll();
  carSettings.thCh = 3;
  carPeriodic();
  EXPECT_EQ(states(), "vvvvcccv");
  carSettings.thCh = 2;

  // kept through save and load; a change made while the model was away
  // (Companion, the Outputs page) shows at the next check
  verifyAll();
  carPeriodic();
  carSettingsChanged();
  carPeriodic();
  carSettingsDefaults();
  carSettingsLoad();
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvvvv");
  carSettingsChanged();
  carPeriodic();
  st.min = makeLimitNumVal(1000 - 900);           // left end 90 % in Companion
  carSettingsDefaults();
  carSettingsLoad();
  carPeriodic();
  EXPECT_EQ(states(), "vvcvvvvv");

  // a trim, a setting or a channel name is no calibration: nothing undone
  verifyAll();
  carSettings.thBrkRate = 70;
  strcpy(st.name, "STR");
  carPeriodic();
  EXPECT_EQ(states(), "vvvvvvvv");

  // start over: nothing remembered
  carWizardRestart();
  EXPECT_EQ(states(), "pppppppp");
  EXPECT_EQ(carSettings.wizSig1, 0);
  EXPECT_EQ(carSettings.wizSig7, 0);
  EXPECT_EQ(carSettings.wizSig8, 0);
  g_model.failsafeChannels[1] = 0;
  memset(g_model.limitData, 0, sizeof(g_model.limitData));
  g_model.deleteUserData("car");
}

// ---- moving a knob selects its line (Knobs, Racing mode); knobs that are no
// pots on this radio (MT12: S3, S4) are not listed

extern const char * carSetupRowLabel(int i);

TEST_F(CarTest, MovingAKnobSelectsItsLine)
{
  ASSERT_TRUE(carKnobUsable(0));
  ASSERT_TRUE(carKnobUsable(1));
  ASSERT_FALSE(carKnobUsable(2));
  ASSERT_FALSE(carKnobUsable(3));
  int16_t & s1 = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  int16_t & s2 = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX) + 1];
  s1 = s2 = 0;
  auto item = [](const char * label) {
    for (int k = 0; k < carSetupItemCount(); k++)
      if (!strcmp(carSetupItemLabel(k), label)) return k;
    return -1;
  };
  const int knobs = item("Knobs"), racing = item("Racing mode");
  ASSERT_GE(knobs, 0);
  ASSERT_GE(racing, 0);
  carSettings.kn1Fn = CAR_KNOB_GYRO;               // S1 on a car job: S1, Min, Max
  menuVerticalPosition = menuVerticalOffset = 0;
  s_editMode = 0;
  carSetupRunItem(knobs, EVT_ENTRY);
  // S1, Min, Max, S2, Pickup, Reset: no S3 / S4
  std::vector<std::string> rows;
  for (int i = 0; i < 8; i++) rows.push_back(carSetupRowLabel(i));
  EXPECT_EQ(rows, (std::vector<std::string>{"S1", " Min", " Max", "S2", "Pickup",
                                            "Reset screen", "", ""}));

  menuVerticalPosition = HEADER_LINE + 4;          // on Pickup
  carSetupRunItem(knobs, 0);
  s2 = 30;                                         // a touch (3 %): jitter
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 4);
  s2 = 110;                                        // S2 turned: its line
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 3);
  s1 = 200;                                        // S1: its job line
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 0);
  menuVerticalPosition = HEADER_LINE + 2;          // on S1's Max: S1 stays there
  s1 = 500;
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 2);
  s_editMode = 1;                                  // editing: no jump
  s2 = -300;
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 2);
  s_editMode = 0;                                  // ...and that move is used up
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 2);
  // the screen opened again: where the knobs are now is the start
  carSetupRunItem(knobs, EVT_ENTRY);
  menuVerticalPosition = HEADER_LINE + 4;
  carSetupRunItem(knobs, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 4);

  // Racing mode: the knob's lock line
  menuVerticalPosition = menuVerticalOffset = 0;
  carSetupRunItem(racing, EVT_ENTRY);
  EXPECT_STREQ(carSetupRowLabel(7), "S2 knob");
  EXPECT_STREQ(carSetupRowLabel(8), "Reset screen");   // no S3 / S4
  s2 = 200;
  carSetupRunItem(racing, 0);
  EXPECT_EQ(menuVerticalPosition, HEADER_LINE + 7);
  EXPECT_EQ(menuVerticalOffset, 1);                // scrolled into view
  s1 = s2 = 0;
  carSettings.kn1Fn = 0;
  menuVerticalPosition = menuVerticalOffset = 0;
}

// ---- restoring a baseline with a knob on one of its values (pickup off)

TEST_F(CarTest, BaselineRestoreHoldsKnobValues)
{
  ASSERT_TRUE(carKnobUsable(0));
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  carSettings.kn1Fn = CAR_KNOB_GYRO;
  carSettings.kn1Min = 0;
  carSettings.kn1Max = 100;
  carSettings.knobPick = 0;                       // the knob decides at once
  carSettings.gyroCh = 3;
  carSettings.gyroGain1 = 60;                     // saved, overridden by the knob
  pot = 615;                                      // 80 %
  run(1000, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  carBaselineSave();                              // what the car uses: the knob's 80
  EXPECT_EQ(carBaselineChanges(0), 0);

  pot = 1024;                                     // 100 %
  run(1010, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 100);
  EXPECT_EQ(carBaselineChanges(0), 1);            // the knob turned away: a change

  EXPECT_TRUE(carBaselineRestore());
  run(1020, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);   // back, and held (pickup off too)
  EXPECT_EQ(carKnobPickupDir(0), -1);             // the knob: turn it down to 80
  EXPECT_EQ(carBaselineChanges(0), 0);            // what is shown is what the car uses
  pot = 820;                                      // 90 %: still held
  run(1030, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  EXPECT_STREQ(carPopupValue(), "80% " CHAR_LEFT);
  pot = 615;                                      // 80 %: the knob takes over
  run(1040, 0, 0);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  pot = 0;                                        // and decides again (pickup off)
  run(1050, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 50);
  EXPECT_EQ(carBaselineChanges(0), 1);

  // the hold belongs to the restore's profile: in another one the knob decides
  EXPECT_TRUE(carBaselineRestore());
  run(1060, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  carProfileSelect(1);
  run(1070, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 50);
  EXPECT_EQ(carKnobPickupDir(0), 0);
  carProfileSelect(0);

  // pickup on: the same hold, then the knob's value is saved with the model
  carSettings.knobPick = 1;
  pot = 1024;
  run(1080, 0, 0);
  EXPECT_TRUE(carBaselineRestore());
  run(1090, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 80);
  EXPECT_EQ(carBaselineChanges(0), 0);
  pot = 0;                                        // crossed 80: taken over
  run(1100, 0, 0);
  EXPECT_EQ(carEffectiveSettings().gyroGain1, 50);
  EXPECT_EQ(carSettings.gyroGain1, 50);
  EXPECT_EQ(carBaselineChanges(0), 1);
  pot = 0;
}

// ---- a knob's value is saved once the knob rests, not on every step

TEST_F(CarTest, KnobValueSavedOnceTheKnobRests)
{
  ASSERT_TRUE(carKnobUsable(0));
  int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
  carSettings.kn1Fn = CAR_KNOB_GYRO;
  carSettings.kn1Min = 0;
  carSettings.kn1Max = 100;
  carSettings.knobPick = 1;
  carSettings.gyroCh = 3;
  carSettings.gyroGain1 = 40;
  pot = -205;                                     // at 40 %: picked up
  run(1000, 0, 0);
  carSettingsChanged();
  carPeriodic();                                  // the model as it is
  auto text = []() {
    UserData * ud = g_model.getUserData("car");
    return ud ? std::string(ud->value) : std::string();
  };
  ASSERT_NE(text().find("gy1=40;"), std::string::npos);

  pot = 820;                                      // 90 %, at an even time
  run(2000, 0, 0);
  EXPECT_EQ(carSettings.gyroGain1, 90);           // the knob sets it...
  carPeriodic();
  EXPECT_NE(text().find("gy1=40;"), std::string::npos);   // ...not saved yet
  run(2001, 0, 0);
  run(2300, 0, 0);
  carPeriodic();
  EXPECT_NE(text().find("gy1=40;"), std::string::npos);
  run(2500, 0, 0);                                // half a second after the last change
  carPeriodic();
  EXPECT_NE(text().find("gy1=90;"), std::string::npos);

  // still turning: the half second starts again at each change
  pot = 1024;                                     // 100 %
  run(3001, 0, 0);
  pot = 615;                                      // 80 %
  run(3400, 0, 0);
  carPeriodic();
  run(3600, 0, 0);                                // 0.6 s after the first, 0.2 s after the last
  carPeriodic();
  EXPECT_NE(text().find("gy1=90;"), std::string::npos);
  run(3900, 0, 0);
  carPeriodic();
  EXPECT_NE(text().find("gy1=80;"), std::string::npos);
  pot = 0;
  g_model.deleteUserData("car");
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

  // a car battery reading (2S, 7.84 V) and Timer 1 running, as at the track
  g_model.telemetrySensors[7].init("RxBt", UNIT_VOLTS, 2);
  telemetryItems[7].value = 784;
  telemetryItems[7].timeout = 100;
  timersStates[0].val = 157;

  // one mixer pass: the screens read the settings the mixer uses (launch
  // not armed for the plain Drive pages)
  carResetState();
  carSettings.thLaunchSw = SWSRC_NONE;
  run(5000, 0, 0);
  carTestClockMs = 5000;
  carPeriodic();                   // cells counted from the reading (after 1 s)
  carTestClockMs = 7000;
  carPeriodic();
  carTestClockMs = 0;
  carPopupHide();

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
  // a model without the Channels page: three page dots, and its Pages screen
  carSettings.pageHide = 4;
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_pages");
  for (int k = 0; k < carSetupItemCount(); k++) {
    if (strcmp(carSetupItemLabel(k), "Pages")) continue;
    lcdClear();
    carSetupRunItem(k, EVT_ENTRY);
    menuVerticalPosition = HEADER_LINE + 3;        // the Channels page line
    menuVerticalOffset = 0;
    lcdClear();
    carSetupRunItem(k, 0);
    shot(dir, "setup_pages_hidden");
  }
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  carSettings.pageHide = 0;

  // EasyLap from the AUX port: the Laps setup (what comes in), the Laps
  // page and the Drive page while the ESP32 hears no trackside
  {
    const CarLapState savedLaps = carLaps;
    g_eeGeneral.serialPort = UART_MODE_LUA;
    carSettings.lapSrc = CAR_LAPS_AUX;
    carTimingTick();
    carAuxLapBytes("EZ L12 17.069\n");              // primes: shown, no lap (no log)
    carLaps = savedLaps;                             // the laps of the other shots
    for (int k = 0; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Laps")) continue;
      lcdClear();
      carSetupRunItem(k, EVT_ENTRY);
      lcdClear();
      carSetupRunItem(k, 0);
      shot(dir, "setup_laps_aux");
    }
    carAuxLapBytes("EZ NOLINK\n");
    lcdClear();
    drawCarMainView(CAR_VIEW_LAPS);
    shot(dir, "laps_nolink");
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_nolink");
    memset(&carLaps, 0, sizeof(carLaps));
    lcdClear();
    drawCarMainView(CAR_VIEW_LAPS);
    shot(dir, "laps_notrackside");
    carAuxLapBytes("EZ L12 17.069\n");             // heard again (for the next shots)
    carLaps = savedLaps;
    carSettings.lapSrc = CAR_LAPS_AUTO;
    g_eeGeneral.serialPort = 0;
    carTimingTick();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
  }

  // the Channels page with channels picked in CAR SETUP > Channels page:
  // eight in closer rows, twelve in screens of eight, the picker, the
  // crawler's Drive page, none picked
  {
    const char * names[] = {"ST", "TH", "R.ST", "2SPD", "DIG", "WINCH", "LIGHT", "GYRO"};
    for (int i = 0; i < 8; i++)
      strncpy(g_model.limitData[i].name, names[i], sizeof(g_model.limitData[i].name));
    const int16_t outs[] = {300, -150, -300, 1024, -1024, 0, 1024, 512, 200, -600, 800, 0};
    for (int i = 0; i < 12; i++) channelOutputs[i] = outs[i];
    carSettings.chShow1 = 0xFF;                   // CH1-8
    lcdClear();
    drawCarMainView(CAR_VIEW_CHANNELS);
    shot(dir, "channels_8");
    carSettings.chShow2 = 0x0F;                   // and CH9-12
    lcdClear();
    drawCarMainView(CAR_VIEW_CHANNELS);
    shot(dir, "channels_12");
    carChannelsScroll(1);                         // the roller: the next eight
    lcdClear();
    drawCarMainView(CAR_VIEW_CHANNELS);
    shot(dir, "channels_12_next");
    carChannelsScroll(-1);                        // back to the first eight
    carSettings.chShow2 = 0;
    carChannelSetShown(carSettings, 5, false);    // DIG off
    lcdClear();
    menuVerticalPosition = HEADER_LINE + 2;
    menuVerticalOffset = 0;
    s_editMode = 0;
    g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;   // ExpressLRS: 16
    menuCarChannelsPage(0);
    shot(dir, "channels_pick");
    g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_NONE;
    menuVerticalPosition = 0;
    g_model.carType = CAR_TYPE_CRAWLER;
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Crawler_picked");
    // front steering on CH5 at full lock, no rear steering: the front
    // wheels turn, the rear stay straight
    {
      const int16_t stCh = carSettings.stCh, ws4 = carSettings.ws4Ch;
      carSettings.stCh = 5;
      carSettings.ws4Ch = 0;
      MixData * md = mixAddress(0);
      md->destCh = 4;
      md->srcRaw = MIXSRC_FIRST_INPUT;
      md->weight = makeSourceNumVal(100);
      channelOutputs[4] = 1024;
      lcdClear();
      drawCarMainView(CAR_VIEW_DRIVE);
      shot(dir, "main_Crawler_st_ch5");
      memset(g_model.mixData, 0, sizeof(g_model.mixData));
      channelOutputs[4] = 0;
      carSettings.stCh = stCh;
      carSettings.ws4Ch = ws4;
    }
    g_model.carType = 0;
    carSettings.chShow1 = carSettings.chShow2 = 0;
    lcdClear();
    drawCarMainView(CAR_VIEW_CHANNELS);
    shot(dir, "channels_none");
    carSettings.chShow1 = 63;
    for (int i = 0; i < 8; i++) memset(g_model.limitData[i].name, 0, sizeof(g_model.limitData[i].name));
    for (int i = 0; i < 12; i++) channelOutputs[i] = 0;
  }

  // launch armed (READY) on the race page, and a track key popup
  carSettings.thLaunchSw = SWSRC_ON;
  run(5020, 0, 0);
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_launch");
  carShowPopup("ABS", "ON");
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_popup");
  {
    // the car battery low while a knob turns: the warning keeps the top line
    carTestClockMs = 30000;
    telemetryItems[7].value = 682;
    carPeriodic();
    carTestClockMs = 32100;
    carPeriodic();
    carShowPopup("BRK RATE", "80%");
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_warning");
    for (uint8_t type = 1; type < CAR_TYPE_COUNT; type++) {
      g_model.carType = type;
      lcdClear();
      drawCarMainView(CAR_VIEW_DRIVE);
      shot(dir, std::string("main_") + carTypeNames[type] + "_warning");
    }
    g_model.carType = 0;
    carWarningsClear();
    telemetryItems[7].value = 784;
    carTestClockMs = 32200;
    carPeriodic();
    carTestClockMs = 0;
    carWarningsClear();
    carPopupHide();
  }

  lcdClear();
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  menuCarAllLaps(EVT_ENTRY);
  shot(dir, "all_laps");

  // setup hub: the car type and the five groups; each group (Race)
  lcdClear();
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  s_editMode = 0;
  carSetupRunItem(-1, 0);
  shot(dir, "hub");
  for (int g = 0; g < carSetupGroupCount(); g++) {
    lcdClear();
    carSetupRunGroup(g, EVT_ENTRY);
    lcdClear();
    carSetupRunGroup(g, 0);
    shot(dir, "group_" + fileName(carSetupGroupLabel(g)));
  }
  // equipment: a crawler without tank mix or gyro, the lights in use
  {
    const CarSettings before = carSettings;
    g_model.carType = CAR_TYPE_CRAWLER;
    carSettings.ws4Ch = 3;
    carSettings.lFrCh = 7;
    carSettings.eqHide = (1 << 2) | (1 << 4);       // gyro, tank mix
    lcdClear();
    carSetupRunGroup(1, EVT_ENTRY);
    lcdClear();
    carSetupRunGroup(1, 0);
    shot(dir, "group_Equipment_hidden");
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Show/hide")) continue;
      lcdClear();
      carSetupRunItem(k, EVT_ENTRY);
      lcdClear();
      carSetupRunItem(k, 0);
      shot(dir, "equip_showhide");
    }
    carSettings = before;
    g_model.carType = 0;
    menuVerticalPosition = 0;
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

  // the order in the groups follows the car type
  for (uint8_t type = 0; type < CAR_TYPE_COUNT; type++) {
    g_model.carType = type;
    for (int g : {1, 2}) {
      lcdClear();
      carSetupRunGroup(g, EVT_ENTRY);
      lcdClear();
      carSetupRunGroup(g, 0);
      shot(dir, "group_" + fileName(carSetupGroupLabel(g)) + "_" + carTypeNames[type]);
    }
  }
  g_model.carType = 0;
  menuVerticalPosition = 0;

  // help pages
  for (int k : {0, 4, 14}) {
    lcdClear();
    carSetupDrawHelp(k);
    shot(dir, "help_" + fileName(carSetupItemLabel(k)));
  }
  lcdClear();
  carSetupDrawGroupHelp(1);
  shot(dir, "help_group_Equipment");

  // knob pickup: S1 on the gyro gain waits for the knob (the arrow: turn it up)
  {
    int16_t & pot = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX)];
    const int16_t gain = carSettings.gyroGain1;
    carSettings.kn1Fn = CAR_KNOB_GYRO;
    carSettings.kn1Min = 0;
    carSettings.kn1Max = 100;
    carSettings.gyroGain1 = 80;
    carSettings.knobPick = 1;
    pot = -614;
    carResetState();
    run(5006, 0, 0);
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Gyro")) continue;
      lcdClear();
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
      s_editMode = 0;
      carSetupRunItem(k, EVT_ENTRY);
      lcdClear();
      carSetupRunItem(k, 0);
      shot(dir, "setup_gyro_pickup");
    }
    pot = 0;
    run(5007, 0, 0);
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_pickup");
    carPopupHide();
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (strcmp(carSetupItemLabel(k), "Knobs")) continue;
      pot = -614;
      run(5007, 0, 0);
      lcdClear();
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
      s_editMode = 0;
      carSetupRunItem(k, 0);
      shot(dir, "setup_knobs_waiting");
      lcdClear();
      menuVerticalPosition = 4;                    // Pickup (S2 without Min / Max; S3, S4 no pots)
      menuVerticalOffset = 0;
      carSetupRunItem(k, 0);
      shot(dir, "setup_knobs_pickup");
    }
    carSettings.kn1Fn = 0;
    carSettings.gyroGain1 = gain;
    carSettings.knobPick = 0;
    carResetState();
    run(5008, 0, 0);
    pot = 0;
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
  }

  // S2 on ST D/R: the steering input's weight (MDL > Inputs), the whole knob
  {
    int16_t & pot2 = calibratedAnalogs[adcGetInputOffset(ADC_INPUT_FLEX) + 1];
    EXPECT_TRUE(carKnobJobSet(1, CAR_KNOB_ST_DR));
    pot2 = 614;                                    // 60 %
    carPeriodic();
    carPopupHide();
    run(5009, 0, 0);
    for (int k = 1; k < carSetupItemCount(); k++) {
      if (!strcmp(carSetupItemLabel(k), "Knobs")) {
        lcdClear();
        menuVerticalPosition = 1;                  // S2 (S1 has no job: no Min / Max)
        menuVerticalOffset = 0;
        s_editMode = 0;
        carSetupRunItem(k, 0);
        shot(dir, "setup_knobs_input");
        pot2 = -410;                               // below the middle: -40 %
        carPeriodic();
        run(5010, 0, 0);
        lcdClear();
        carSetupRunItem(k, 0);
        shot(dir, "setup_knobs_reversed");
        pot2 = 614;
        carPeriodic();
        run(5011, 0, 0);
      }
      if (!strcmp(carSetupItemLabel(k), "Steering")) {
        lcdClear();
        menuVerticalPosition = 0;
        menuVerticalOffset = 0;
        s_editMode = 0;
        carSetupRunItem(k, EVT_ENTRY);
        lcdClear();
        carSetupRunItem(k, 0);
        shot(dir, "setup_steering_input");
      }
    }
    pot2 = 820;                                    // turned to 80 %: on the strip
    carPeriodic();
    run(5012, 0, 0);
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_input");
    carPopupHide();
    EXPECT_TRUE(carKnobJobSet(1, CAR_KNOB_NONE));
    pot2 = 0;
    carPeriodic();
    run(5013, 0, 0);
    menuVerticalPosition = 0;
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
  // drift with the gain switch on: the first row edits gain 2
  {
    const int16_t sw = carSettings.gyroSw;
    carSettings.gyroSw = SWSRC_ON;
    lcdClear();
    menuVerticalPosition = 0;
    menuCarQuick(EVT_ENTRY);
    lcdClear();
    menuCarQuick(0);
    shot(dir, "quick_Drift_G2");
    carSettings.gyroSw = sw;
  }
  g_model.carType = 0;
  // the baseline at the end of quick adjust: saved, then a change since
  {
    carSettings.thBrkRate = 85;
    carBaselineSave();
    carSettings.thBrkRate = 70;
    carSettings.stDr = 90;
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    menuCarQuick(EVT_ENTRY);
    for (int i = 0; i < 6; i++) menuCarQuick(EVT_ROTARY_RIGHT);
    lcdClear();
    menuCarQuick(0);
    shot(dir, "quick_baseline");
    menuCarQuick(EVT_KEY_BREAK(KEY_ENTER));
    lcdClear();
    menuCarQuick(0);
    shot(dir, "quick_baseline_sure");
    menuCarQuick(EVT_KEY_BREAK(KEY_ENTER));          // restored
    EXPECT_EQ(carSettings.thBrkRate, 85);
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_baseline");
    carPopupHide();
    carSettings.thBrkRate = 100;
    carSettings.stDr = 100;
    menuVerticalPosition = 0;
  }

  // setup wizard pages (ENTER moves on; the last page is not left)
  {
    auto wizShot = [&](event_t e, const std::string & name) {
      lcdClear();
      menuCarWizard(e);
      lcdClear();
      menuCarWizard(0);
      shot(dir, name);
    };
    const event_t enter = EVT_KEY_BREAK(KEY_ENTER);
    int16_t & trig = carTestTrigger();
    trig = 0;                                                     // the trigger at rest
    carTestClockMs = 100000;
    g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_CROSSFIRE;
    crossfireModuleStatus[INTERNAL_MODULE].isELRS = true;   // ExpressLRS 3.5: Bind here
    crossfireModuleStatus[INTERNAL_MODULE].major = 3;
    crossfireModuleStatus[INTERNAL_MODULE].minor = 5;
    telemetryData.rssi.reset();
    telemetryData.rssi.set(100);
    telemetryStreaming = 0;
    carSettings.wizState = 0;
    carSettings.wizRx = 0;
    carSettings.wizFlags = 0;
    lcdClear();
    menuCarWizard(EVT_ENTRY);
    shot(dir, "wizard_1");                                        // start
    wizShot(enter, "wizard_2");                                   // receiver: not seen
    wizShot(enter, "wizard_2_bind");                              // Bind sent
    moduleState[INTERNAL_MODULE].mode = MODULE_MODE_NORMAL;
    telemetryStreaming = TELEMETRY_TIMEOUT10ms;                   // the car on: connected
    wizShot(0, "wizard_2_ok");
    carTestClockMs += 1500;
    wizShot(0, "wizard_3");                                       // on by itself: steering direction
    for (int step = 4; step <= 9; step++)
      wizShot(enter, "wizard_" + std::to_string(step));           // the next page
    // the failsafe check: Check now, a little throttle, no signal, let go
    lcdClear();
    menuCarWizard(enter);
    trig = 300;
    carTestClockMs += 1000;
    wizShot(0, "wizard_9_arm");
    carTestClockMs += 2000;
    menuCarWizard(0);                                             // the signal off
    telemetryStreaming = 0;
    carTestClockMs += 1500;
    wizShot(0, "wizard_9_off");
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_nosignal");
    carTestClockMs += 3500;
    wizShot(0, "wizard_9_return");                                // the trigger still held
    trig = 0;
    carPeriodic();                                                // at neutral: the signal on
    wizShot(0, "wizard_9_reconnect");
    telemetryStreaming = TELEMETRY_TIMEOUT10ms;
    wizShot(0, "wizard_9_question");
    menuCarWizard(EVT_ROTARY_RIGHT);                              // "No"
    wizShot(enter, "wizard_9_fix");
    menuCarWizard(enter);                                         // set: check again
    menuCarWizard(enter);
    trig = 300;
    carTestClockMs += 3000;
    menuCarWizard(0);
    trig = 0;
    telemetryStreaming = 0;
    carTestClockMs += 5000;
    menuCarWizard(0);
    menuCarWizard(0);
    telemetryStreaming = TELEMETRY_TIMEOUT10ms;
    menuCarWizard(0);
    wizShot(enter, "wizard_10");                                  // it stopped: all verified
    // no receiver: the steps say so; the failsafe check waits for it
    telemetryStreaming = 0;
    menuCarWizard(EVT_ENTRY);
    menuVerticalPosition = HEADER_LINE + 1;                       // ST direction
    menuCarWizard(0);
    wizShot(enter, "wizard_3_norx");
    menuCarWizard(EVT_ENTRY);
    menuVerticalPosition = HEADER_LINE + 7;                       // Failsafe
    menuVerticalOffset = 1;
    menuCarWizard(0);
    wizShot(enter, "wizard_9_norx");
    // half done: the steps with their state, and Continue setup in the hub
    carSettings.wizState = 2 | (2 << 2) | (1 << 4);                // dir, centre OK; left set
    carSettings.wizRx = 2;
    carSettings.wizFlags = 1;
    wizShot(EVT_ENTRY, "wizard_overview");
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    carSetupRunItem(-1, 0);
    shot(dir, "hub_continue");
    // the end with steps left
    telemetryStreaming = TELEMETRY_TIMEOUT10ms;
    carSettings.wizState = 0x2aaa & ~(3 << 10) & ~(3 << 12);         // ESC, failsafe to do
    carSettings.wizFlags = 1;
    menuCarWizard(EVT_ENTRY);
    menuVerticalPosition = HEADER_LINE + 7;                          // failsafe
    menuVerticalOffset = 1;
    menuCarWizard(0);
    menuCarWizard(enter);
    menuCarWizard(EVT_ROTARY_RIGHT);                                 // "Later"
    wizShot(enter, "wizard_10_left");
    carSettings.wizState = 0;
    carSettings.wizRx = 0;
    carSettings.wizFlags = 0;
    telemetryStreaming = 0;
    telemetryData.rssi.reset();
    crossfireModuleStatus[INTERNAL_MODULE] = {};
    g_model.moduleData[INTERNAL_MODULE].type = MODULE_TYPE_NONE;
    memset(g_model.limitData, 0, sizeof(g_model.limitData));
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    carTestClockMs = 0;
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
      carSettings.lapSrc = CAR_LAPS_BUTTON;    // laps from the lap button only
      lcdClear();
      menuVerticalPosition = 0;
      menuVerticalOffset = 0;
      carSetupRunItem(k, 0);
      shot(dir, "setup_laps_manual");
      carSettings.lapSrc = CAR_LAPS_AUTO;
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

  // stage 4 screens: curves, launch profile and trans brake, brake mix,
  // aux channels and lights
  {
    auto setupShot = [&](const char * label, int pos, const std::string & name) {
      for (int k = 1; k < carSetupItemCount(); k++) {
        if (strcmp(carSetupItemLabel(k), label)) continue;
        lcdClear();
        menuVerticalPosition = pos;
        menuVerticalOffset = max(0, pos - (NUM_BODY_LINES - 1));
        s_editMode = 0;
        carSetupRunItem(k, 0);
        shot(dir, name);
      }
    };
    carPopupHide();
    carSettings.stCurve = 1;
    carSettings.stP1 = 15;
    carSettings.stP2 = 40;
    carSettings.stP3 = 70;
    carSettings.st2Ch = 5;
    carSettings.st2Ack = 15;
    run(7000, 0, 0);
    setupShot("Steering", 0, "setup_steering_points");
    setupShot("Steering", 9, "setup_steering_points_2");
    carSettings.thFwdCurve = 1;
    carSettings.thF1 = 35;
    carSettings.thF2 = 60;
    carSettings.thF3 = 82;
    carSettings.thBrkSpd = 15;
    run(7001, 0, 0);
    setupShot("Throttle", 4, "setup_throttle_points");
    setupShot("Throttle", 11, "setup_throttle_points_2");
    carSettings.thLaunch = 30;
    carSettings.lp1 = 45;
    carSettings.lp2 = 70;
    carSettings.lp3 = 90;
    carSettings.lcHold = 60;
    carSettings.transSw = SWSRC_ON;
    carSettings.transPos = -25;
    run(7002, 0, 0);
    setupShot("Launch", 3, "setup_launch_profile");
    setupShot("Launch", 8, "setup_launch_trans");
    carSettings.transSw = SWSRC_NONE;
    carSettings.thLaunch = 0;
    carSettings.bmixCh = 6;
    carSettings.bmixDelay = 8;
    carSettings.bmix2Ch = 7;
    carSettings.bmix2Rate = -80;
    run(7003, 0, -600);
    setupShot("Brake mix", 0, "setup_brakemix_two");
    carSettings.bmixCh = carSettings.bmix2Ch = 0;
    carSettings.st2Ch = 0;
    carSettings.stCurve = carSettings.thFwdCurve = 0;
    carSettings.thBrkSpd = 0;

    carSettings.tankCh = 3;
    carSettings.ws4Ch = 0;
    run(7004, 300, 400);
    setupShot("Tank mix", 0, "setup_tank_on");
    carSettings.tankCh = 0;

    // aux: a winch on SA (3 positions) and a horn on SB (momentary)
    carSettings.a1Ch = 5;
    carSettings.a1Src = CAR_AUX_SRC_SW + 0;
    carSettings.a1Spd = 20;
    carSettings.a2Ch = 6;
    carSettings.a2Src = CAR_AUX_SRC_SW + 1;
    carSettings.a2Mode = CAR_AUX_MOMENTARY;
    carSettings.a3Ch = 7;
    carSettings.a3Src = CAR_AUX_SRC_KEY;
    carSettings.key4 = CAR_KEY_AUX3;
    simuSetSwitch(0, 1);
    for (uint32_t t = 7005; t < 9100; t++) run(t, 0, 0);
    lcdClear();
    menuVerticalPosition = 0;
    menuVerticalOffset = 0;
    carSetupRunAux(-1, 0);
    shot(dir, "aux_list");
    lcdClear();
    s_editMode = 0;
    carSetupRunAux(0, EVT_ENTRY);
    lcdClear();
    carSetupRunAux(0, 0);
    shot(dir, "aux_1");
    lcdClear();
    carSetupRunAux(1, EVT_ENTRY);
    lcdClear();
    carSetupRunAux(1, 0);
    shot(dir, "aux_2");
    simuSetSwitch(0, -1);
    carSettings.a1Ch = carSettings.a2Ch = carSettings.a3Ch = 0;
    carSettings.key4 = 0;

    // lights: front on SA (blinking with SA down), dim tail + brake on one
    // channel, reverse, turn signals
    carSettings.lFrCh = 8;
    carSettings.lFrSw = SWSRC_ON;
    carSettings.lFrBlink = 2;
    carSettings.lRrCh = 9;
    carSettings.lRrSw = SWSRC_ON;
    carSettings.lRrLvl = 30;
    carSettings.lBrCh = 9;
    carSettings.lRvCh = 10;
    carSettings.lTlCh = 11;
    carSettings.lTrCh = 12;
    run(10000, -700, -500);                   // braking, turned left
    setupShot("Lights", 0, "setup_lights_on");
    setupShot("Lights", 9, "setup_lights_2");
    setupShot("Lights", 17, "setup_lights_3");
    memset(&carSettings.lFrCh, 0, sizeof(int16_t));
    carSettings.lFrCh = carSettings.lRrCh = carSettings.lBrCh = carSettings.lRvCh = 0;
    carSettings.lTlCh = carSettings.lTrCh = 0;
    carSettings.lFrSw = carSettings.lRrSw = SWSRC_NONE;
    carSettings.lFrBlink = 0;
    carSettings.lRrLvl = 100;
    run(10001, 0, 0);
  }

  // stage 5: track profiles, the Telemetry page and its setup
  {
    auto setupShot = [&](const char * label, int pos, const std::string & name) {
      for (int k = 1; k < carSetupItemCount(); k++) {
        if (strcmp(carSetupItemLabel(k), label)) continue;
        lcdClear();
        menuVerticalPosition = pos;
        menuVerticalOffset = max(0, pos - (NUM_BODY_LINES - 1));
        s_editMode = 0;
        carSetupRunItem(k, 0);
        shot(dir, name);
      }
    };
    carPopupHide();
    carSettings.profSrc = CAR_AUX_SRC_SW + 0;  // SA picks the profile
    simuSetSwitch(0, 0);                       // middle: P2
    carTimingTick();
    carSettings.stDr = 80;                     // P2 changes
    carSettings.thPunch = 6;
    carSettings.absRelease = 55;
    carPopupHide();
    run(11000, 0, 0);
    setupShot("Profiles", 0, "setup_profiles");
    carBaselineSave();                         // P2's baseline, then a change
    carSettings.thPunch = 8;
    setupShot("Profiles", 6, "setup_profiles_baseline");
    setupShot("Steering", 0, "setup_steering_p2");
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, "main_Race_profile");

    g_model.telemetrySensors[0].init("EscT", UNIT_CELSIUS, 0);
    g_model.telemetrySensors[1].init("MotT", UNIT_CELSIUS, 0);
    g_model.telemetrySensors[2].init("RPM", UNIT_RPMS, 0);
    g_model.telemetrySensors[3].init("Curr", UNIT_AMPS, 1);
    g_model.telemetrySensors[4].init("Capa", UNIT_MAH, 0);
    auto setT = [](int i, int32_t v) {
      telemetryItems[i].value = v;
      telemetryItems[i].timeout = 100;
    };
    carSettings.gearFdr = 820;
    carSettings.tireDia = 64;
    carSettings.tempAlarm = 90;
    carTestClockMs = 200000;
    setT(0, 71); setT(1, 93); setT(2, 41200); setT(3, 612); setT(4, 1840);
    carTimingTick();
    carTestClockMs = 200400;
    setT(0, 64); setT(1, 92); setT(2, 23450); setT(3, 288);
    carTimingTick();
    lcdClear();
    drawCarMainView(CAR_VIEW_TELEMETRY);
    shot(dir, "main_telemetry");
    setupShot("Telemetry", 0, "setup_telemetry");
    setupShot("Telemetry", 7, "setup_telemetry_2");
    {
      // the EdgeTX MT12 Surface SD card: all voice messages there
      namespace fs = std::filesystem;
      std::error_code ec;
      fs::path voice = fs::temp_directory_path() / "car_sd_voice_shot";
      fs::remove_all(voice, ec);
      fs::create_directories(voice / "SOUNDS" / "en" / "car", ec);
      for (int i = 0; i < CAR_SAY_COUNT; i++)
        std::ofstream(voice / "SOUNDS" / "en" / "car" / (std::string(carPromptNames[i]) + ".wav")) << "RIFF";
      simuFatfsSetPaths(voice.string().c_str(), nullptr);
      carPromptsRescan();
      setupShot("Telemetry", 12, "setup_telemetry_3");
      simuFatfsSetPaths(TESTS_PATH, nullptr);
      carPromptsRescan();
      fs::remove_all(voice, ec);
    }
    for (auto & it : telemetryItems) it.clear();
    memset(&g_model.telemetrySensors[0], 0, 5 * sizeof(TelemetrySensor));
    carTestClockMs = 0;

    simuSetSwitch(0, -1);
    carTimingTick();                           // back to P1
    carSettings.profSrc = 0;
    carProfileCopy(0, 1);
    carSettings.gearFdr = carSettings.tireDia = carSettings.tempAlarm = 0;
    carPopupHide();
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
  carSettings.tcOn = carSettings.tcMode = 0;

  // the 5-point steering curve replaces the expo on the Drive pages, and a
  // trim set to steering expo says why it does nothing
  carSettings.stCurve = 1;
  for (uint8_t type : {(uint8_t)CAR_TYPE_RACE, (uint8_t)CAR_TYPE_DRIFT}) {
    g_model.carType = type;
    carSettings.gyroCh = type == CAR_TYPE_DRIFT ? 3 : 0;
    run(5020, 0, 0);
    lcdClear();
    drawCarMainView(CAR_VIEW_DRIVE);
    shot(dir, std::string("main_") + carTypeNames[type] + "_5pt");
  }
  g_model.carType = 0;
  carSettings.gyroCh = 0;
  carSettings.key1 = CAR_KEY_ST_EXPO;
  carTrackKey(0, true, true);
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_unused_key");
  carPopupHide();
  carSettings.key1 = 0;
  carSettings.stCurve = 0;

  // the Servos screen of the throttle channel: no sweep on a motor
  lcdClear();
  menuVerticalPosition = 0;
  menuVerticalOffset = 0;
  s_editMode = 0;
  carSetupRunServo(2, EVT_ENTRY);
  lcdClear();
  carSetupRunServo(2, 0);
  shot(dir, "servo_ch2_motor");

  // racing mode comes on with quick adjust open: back to the Drive page
  menuLevel = 0;
  pushMenu(menuCarQuick);
  carSettings.raceSw = SWSRC_ON;
  carRacingLockMenus();
  lcdClear();
  drawCarMainView(CAR_VIEW_DRIVE);
  shot(dir, "main_Race_racing_locked");
  carSettings.raceSw = SWSRC_NONE;
  carPopupHide();
  menuLevel = 0;
}

#endif  // CAR_FORK
