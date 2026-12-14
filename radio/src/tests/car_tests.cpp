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
#include "gui/128x64/view_main_car.h"
#include "simulcd.h"
#include "stb/stb_image_write.h"

#include <stdlib.h>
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

  // runs the car layer on one frame: st, th in -1024..1024, other channels 0
  void run(uint32_t now, int32_t st, int32_t th)
  {
    for (auto & v : q) v = 0;
    q[0] = st * 256;
    q[1] = th * 256;
    carApplyFunctionsAt(q, NCH, now);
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
    carApplyFunctionsAt(v, NCH, t);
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

TEST_F(CarTest, SteeringEndsAndSpeed)
{
  carSettings.stLeft = 80;
  run(1000, -1024, 0);
  EXPECT_EQ(out(0), -819);

  carSettings.stLeft = 100;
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
  carSettings.kn3Fn = CAR_KNOB_PUNCH;
  EXPECT_EQ(carKnobFor(&carSettings.thPunch), 2);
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

// editing on a setup screen with the real key handling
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
