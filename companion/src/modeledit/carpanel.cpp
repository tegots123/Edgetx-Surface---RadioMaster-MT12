/*
 * Copyright (C) EdgeTX
 *
 * License GPLv2: http://www.gnu.org/licenses/gpl-2.0.html
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation.
 */

#include "carpanel.h"
#include "eeprominterface.h"
#include "filtereditemmodels.h"
#include "compounditemmodels.h"
#include "firmwares/edgetx/yaml_rawswitch.h"

#include <QPainter>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <QPainterPath>
#include <functional>

#include <QCheckBox>
#include <QComboBox>
#include <QDoubleSpinBox>
#include <QFont>
#include <QFormLayout>
#include <QGridLayout>
#include <QHBoxLayout>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QSpinBox>
#include <QStackedWidget>
#include <QVBoxLayout>

// ---------------------------------------------------------------- table
//
// Keep in step with CAR_SETTINGS in radio/src/car/car.h (keys, ranges and
// defaults). Values the radio stores are int16; prec gives the decimals the
// radio shows (lapTarget 1700 = 17.00 s).

enum CarFieldKind { CF_NUM, CF_CH, CF_SW, CF_ONOFF, CF_CHOICE, CF_SENSOR, CF_BIT, CF_AUXSRC };

static const QStringList keyNames = {
  "Trim", "ST D/R", "ST expo", "TH fwd", "Brake", "Punch", "Neut brk",
  "ABS", "Traction", "Gyro", "4WS mode", "ESC mode", "Lap tgt", "Lap",
  "Aux 1", "Aux 2", "Aux 3", "Aux 4", "Profile", "Speak"};
static const QStringList profileNames = {"P1", "P2", "P3"};
static const QStringList curveNames = {"Expo", "5-point"};
static const QStringList blinkNames = {"No", "Yes", "By the blink switch"};
static const QStringList reverseNames = {"Brake twice (ESC with brake, then reverse)",
                                         "Direct (forward/reverse ESC)"};
static const QStringList auxModeNames = {"Position", "Toggle", "Momentary"};
// "(Inputs)": a job on EdgeTX's inputs (the radio moves it there, see the help)
static const QStringList knobNames = {
  "---", "Fwd rate (Inputs)", "Brake rate (Inputs)", "Punch", "Neut brk", "Gyro gain",
  "4WS rate", "ESC rate", "ABS release", "TC cut", "ST D/R (Inputs)", "ST expo (Inputs)"};
static const QStringList ws4Names = {"Front", "Counter", "Crab", "Rear"};
static const QStringList escNames = {"4WD", "Front", "Rear"};
static const QStringList tcNames = {"Pulse", "Ramp"};
static const QStringList timerNames = {"Timer 1", "Lap", "Run", "Race"};
static const QStringList lapSourceNames = {"Auto (AUX port, telemetry, lap button)",
                                           "AUX port (EasyLap ESP32)",
                                           "Telemetry (EasyLap FM sensor)",
                                           "Lap button (switch or trim)"};
static const QStringList feedbackNames = {"Off", "Beeps", "Voice"};
static const QStringList raceStartNames = {"Throttle", "Start line", "Switch"};
// race length: 15 s steps, OFF then 0:15 .. 60:00
static const QStringList & raceLenNames()
{
  static QStringList names;
  if (names.isEmpty()) {
    names << "OFF";
    for (int i = 1; i <= 240; i++)
      names << QString("%1:%2").arg(i * 15 / 60).arg(i * 15 % 60, 2, 10, QChar('0'));
  }
  return names;
}
// quick adjust items: "---" (the car type's list) then the radio's items
static const QStringList quickNames = {
  "---", "ST D/R", "ST expo", "Fwd rate", "Brake rate", "Fwd expo", "Brake expo", "Punch",
  "Neutral brk", "ABS", "ABS release", "Traction", "TC cut", "TC rise", "Gyro gain 1",
  "Gyro gain 2", "4WS mode", "ESC mode", "Lap target", "Turn speed", "Launch thr",
  "Gyro G1/G2"};
static const QStringList carTypeNames = {"Race", "Bash", "Crawler", "Drift"};
static const QStringList cellNames = {"Auto", "1S", "2S", "3S", "4S", "5S", "6S", "7S", "8S"};

enum CarSection {
  S_SERVOS, S_STEERING, S_THROTTLE, S_ENGINE, S_LAUNCH, S_ABS, S_TRACTION, S_4WS,
  S_ESC, S_GYRO, S_BMIX, S_TANK, S_AUX, S_LIGHTS, S_KEYS, S_KNOBS, S_PROFILES, S_TELEMETRY,
  S_LAPS, S_RACE, S_RACING, S_QUICK, S_CHPAGE, S_SAFETY, S_CHANNELS, S_EQUIP, S_PAGES,
  S_COUNT
};

static const char * const sectionNames[S_COUNT] = {
  "Servos", "Steering", "Throttle", "Neutral / engine", "Launch", "ABS", "Traction",
  "4WS", "Dual ESC", "Gyro", "Brake mix", "Tank mix", "Aux channels", "Lights",
  "Track keys", "Knobs", "Profiles", "Telemetry", "Laps", "Race timer", "Racing mode",
  "Quick adjust", "Channels page", "Safety", "Channels", "Show / hide", "Pages"};

// the radio's CAR SETUP groups, with their sections (-1 ends a group)
static const char * const groupNames[] = {
  "Steering & throttle", "Equipment", "Driver controls", "Race & runs", "Model tools"};
static const int groupSections[][9] = {
  {S_STEERING, S_THROTTLE, S_ENGINE, S_LAUNCH, S_ABS, S_TRACTION, -1},
  {S_4WS, S_ESC, S_GYRO, S_BMIX, S_TANK, S_LIGHTS, S_AUX, S_EQUIP, -1},
  {S_KEYS, S_KNOBS, S_QUICK, S_PROFILES, S_RACING, S_PAGES, S_CHPAGE, -1},
  {S_LAPS, S_RACE, S_TELEMETRY, S_SAFETY, -1},
  {S_SERVOS, S_CHANNELS, -1},
};

static const char * const sectionHelp[S_COUNT] = {
  "Reverse, sub-trim (centre) and end points of each output channel are the "
  "channel's settings in the Outputs tab. On the radio: CAR SETUP > Servos, with "
  "the output shown live and a slow test sweep (never on a motor: throttle, front ESC "
  "or a tank's right track).",
  "Dual rate and the curve shape the steering movement (a knob or a trim switch can "
  "adjust them while driving). Curve: expo, or a 5-point curve (the output at 25, 50 and "
  "75 % of the wheel, the same on both sides). Turn and return speed slow the servo. The "
  "end points are in the Outputs tab (Servos on the radio). Second servo: one servo per "
  "front wheel; Ackermann turns the outer wheel less (+ or - picks which side).",
  "Shape of the throttle channel: rates, the trigger point where full throttle or brake "
  "is reached, expo or a 5-point curve, punch (a jump off neutral) and brake speed (the "
  "time the brake takes to go fully on; it comes off at once).",
  "Drag brake at neutral, idle up for nitro engines, and the engine cut switch.",
  "Arm with the switch, hold the trigger at neutral, then pull: the throttle holds at "
  "the launch value (or the power profile at 1/3, 2/3 and the end of the hold), then "
  "ramps up to the trigger. Trans brake (drag): while its switch is held the throttle "
  "stays at the hold position whatever the trigger does; let go with the trigger pulled "
  "and the launch starts.",
  "Pulses the brake when it is pulled past the trigger point, so the wheels "
  "don't lock. Steering over: ABS only while the steering is turned more than this.",
  "Pulse: cuts throttle in pulses above the trigger point. Ramp: limits how "
  "fast the throttle can rise.",
  "Rear steering servo on its own channel, driven from the steering.",
  "Front ESC on its own channel, driven from the throttle (rear ESC = throttle channel).",
  "Gyro gain on its own channel, two gains chosen by a switch.",
  "Brake side of the trigger on other channels (separate brake servos), each with its "
  "rate, a delay after the brake goes on, and the ABS pulses or not.",
  "Tracked and skid-steer vehicles: the throttle channel drives the left side, this "
  "channel the right side; the steering wheel turns them in opposite directions.",
  "Four spare channels driven by a switch (its position), a knob, or the trims set to "
  "Aux 1..4 in Track keys. Position: switch up / middle / down = position 1 / 2 / 3, "
  "knob min / centre / max = position 1 / 2 / 3, keys step through them. Toggle: each "
  "flip or press swaps positions 1 and 3. Momentary: position 3 while the switch is away "
  "from up. Speed: the time to move end to end.",
  "Each light has its channel; lights can share one (the brightest wins: a dim tail light "
  "with the brake light on the same channel). Front and rear: on by their switch (none = "
  "always), steady or blinking. Brake: while braking. Reverse: an ESC that reverses on "
  "the second push after neutral, or a forward/reverse ESC. Turn signals blink with the "
  "wheel past the turn point; the hazard switch blinks both. Output on / off: the channel "
  "values for a light on and off.",
  "What each trim switch adjusts while driving. The new value pops up on the "
  "main screen. Feedback: Beeps gives a beep per step and on/off tones; Voice also "
  "speaks the value once the key is still. Lap: each press is a lap (laps without "
  "EasyLap).",
  "ST D/R, ST expo, Fwd rate and Brake rate (Inputs) are jobs on EdgeTX's own inputs: the "
  "knob becomes the steering input's weight or expo, or the weight of the throttle input's "
  "forward or brake line, as on the Inputs tab (weight = S1, for example). Picked here, the "
  "radio moves them onto the Inputs when it loads the model; a knob you set on the Inputs "
  "tab shows on the radio's Knobs page too. The whole knob travel counts, -100 % to "
  "+100 %: below the middle the steering or throttle reverses; Min, Max and pickup don't "
  "apply. The other jobs are car functions, set live between Min and Max. Pickup off: the "
  "knob sets the value at once. Pickup on: after a model load, a profile change or racing "
  "mode letting the knob go, the saved value stays until the knob reaches it (the radio "
  "shows an arrow: which way to turn); then the knob sets it, and the model keeps it. Only "
  "the radio's pots are listed (MT12: S1 and S2); on the radio, turning a knob picks its line.",
  "Three track profiles (dry, wet, practice...), each with its own steering, throttle, "
  "brake, ABS, traction, gyro gains and lap target. The switch's position picks P1, P2 or "
  "P3; without a switch, pick it here (or with a trim set to Profile). This tab edits P1; "
  "set P2 and P3 on the radio (they keep only what differs from P1). Baselines are on the "
  "radio: CAR SETUP > Profiles (or quick adjust) saves a profile's tuning and restores it "
  "in one go; servo direction, centre and travel are not part of it.",
  "The radio's Telemetry page shows the first two temperatures, motor rpm, speed, current "
  "and capacity. Temperature alarm: warns when a temperature passes it. Speed without a "
  "speed sensor: from the motor rpm with the final drive ratio and the tyre diameter "
  "(motor poles: for a sensor that sends eRPM). Speak: the switch (or a trim set to Speak) "
  "says the chosen items. Spoken car messages (ABS on, race start, last lap, best lap, "
  "profile 2, battery low...) come from /SOUNDS/<language>/car/ on the SD card (the "
  "EdgeTX MT12 Surface SD card has them in English); without them the radio beeps.",
  "Lap source: where the laps come from. AUX port: EasyLap lines from the ESP32 in the "
  "radio's AUX socket on the side (its TX to S, 5V to +, GND to -; no setting needed), or "
  "on the internal AUX1 header (radio settings: Serial port AUX1 = LUA). The radio reads "
  "them itself, so no ezlap.lua. Telemetry: EasyLap text from a trackside ELRS receiver (the FM "
  "sensor). Lap button: the lap switch, or a trim set to Lap in Track keys: the first "
  "press starts the run, presses closer than the shortest lap are ignored. Auto: all of "
  "them, the AUX port first. The big timer on the Drive page shows Timer 1, the current "
  "lap, the whole run or the race time left.",
  "A count-down for heats and finals: it starts on the first throttle, at the start "
  "line (EasyLap start or the first lap press) or by a switch, and calls each minute, "
  "30 s and the last 10 s. At time up you finish the lap you are on; then the radio "
  "shows the run summary. Racing mode: menus lock while the race runs.",
  "While the racing switch is on, the radio's menus and pages are locked; a menu that is "
  "open when racing mode comes on closes. Choose which trims and knobs are locked too: a "
  "locked knob keeps the value it had when racing mode came on. Leave free the ones you "
  "adjust while driving.",
  "ENTER on the radio's Drive page opens a short list of settings to change at the "
  "track. Pick up to six items; with none picked the list follows the car type. Gyro "
  "G1/G2 edits the gyro gain in use (G2 while the gain switch is on, G1 otherwise); Gyro "
  "gain 1 and 2 always edit that gain. An item that changes nothing as things are set "
  "(expo with a 5-point curve, 4WS mode without a rear channel, ABS release with ABS off) "
  "is left out of the list until it does. The list ends with Restore baseline and Save "
  "baseline for the profile in use.",
  "The channels the radio's Channels page shows (main screen), and the crawler's Drive "
  "page under the steering. Up to 8 fit on the page; with more, the roller scrolls through "
  "them before it turns the page. ENTER on the page opens the list to pick them. "
  "ExpressLRS sends 16 channels; EdgeTX has 32.",
  "The throttle warning is always on. Battery sensor: the telemetry sensor that reads the car "
  "battery (RxBt unless you pick another). Some receivers report their own supply on RxBt "
  "instead of the pack: a steady 6 V or 7.4 V is the receiver, not the battery. Cells Auto "
  "counts Li cells when the battery connects; if the reading fits no pack the radio shows "
  "'cells?' and gives no cell alarm, so set the count (also for NiMH). The receiver supply "
  "alarm warns when the receiver's own power (BEC) drops. Failsafe is set in the receiver "
  "(ELRS Lua > Failsafe).",
  "The output channels the car functions work on.",
  "Equipment this car doesn't have can leave the radio's Equipment list (CAR SETUP > "
  "Equipment), so the menus stay short. Hidden equipment keeps its settings, and "
  "equipment in use always shows.",
  "The pages of the radio's main screen the roller (and PAGE) goes through on this model. "
  "Hide the ones you don't need, for example the Channels page or, on a basher, Laps: the "
  "roller skips them. Their settings stay. The Drive page always shows: it has the "
  "warnings and quick adjust, and racing mode keeps it."};

struct CarPanel::Field {
  int section;
  const char * label;
  const char * key;
  int min, max, def;
  int prec;
  const char * unit;
  const char * zero;        // text shown for 0
  CarFieldKind kind;
  const QStringList * choices;
};

#define NUM(s, l, k, mn, mx, d, p, u, z) {s, l, k, mn, mx, d, p, u, z, CF_NUM, nullptr}
#define CH(s, l, k, mn, d) {s, l, k, mn, 16, d, 0, nullptr, nullptr, CF_CH, nullptr}
#define SW(s, l, k) {s, l, k, -512, 512, 0, 0, nullptr, nullptr, CF_SW, nullptr}
// a voltage sensor of the model: index + 1, 0 = the zero text
#define BIT(s, l, k, bit) {s, l, k, bit, bit, 0, 0, nullptr, nullptr, CF_BIT, nullptr}
// a bit of a key whose default is not 0 (def: the whole key's default)
#define BITD(s, l, k, bit, def) {s, l, k, bit, bit, def, 0, nullptr, nullptr, CF_BIT, nullptr}
#define SENSOR(s, l, k, zero) {s, l, k, 0, CPN_MAX_SENSORS, 0, 0, nullptr, zero, CF_SENSOR, nullptr}
#define ONOFF(s, l, k, d) {s, l, k, 0, 1, d, 0, nullptr, nullptr, CF_ONOFF, nullptr}
#define CHOICE(s, l, k, d, list) {s, l, k, 0, (int)(list).size() - 1, d, 0, nullptr, nullptr, CF_CHOICE, &(list)}
// aux source: 0 none, 1.. switches SA.., 33.. knobs S1.., 41 trim keys (as the radio)
#define AUXSRC(s, l, k) {s, l, k, 0, 41, 0, 0, nullptr, nullptr, CF_AUXSRC, nullptr}
#define SWSRC(s, l, k) {s, l, k, 0, 32, 0, 0, nullptr, nullptr, CF_AUXSRC, nullptr}
#define AUX_FIELDS(n)                                                              \
    CH(S_AUX, "A" #n " channel", "a" #n "c", 0, 0),                                \
    AUXSRC(S_AUX, "A" #n " source", "a" #n "s"),                                   \
    CHOICE(S_AUX, "A" #n " mode", "a" #n "m", 0, auxModeNames),                    \
    NUM(S_AUX, "A" #n " position 1", "a" #n "1", -100, 100, -100, 0, "%", nullptr), \
    NUM(S_AUX, "A" #n " position 2", "a" #n "2", -100, 100, 0, 0, "%", nullptr),    \
    NUM(S_AUX, "A" #n " position 3", "a" #n "3", -100, 100, 100, 0, "%", nullptr),  \
    NUM(S_AUX, "A" #n " speed", "a" #n "v", 0, 100, 0, 1, " s", "OFF")

static const QList<CarPanel::Field> & fields()
{
  static const QList<CarPanel::Field> table = {
    NUM(S_STEERING, "Dual rate", "sdr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_STEERING, "Expo", "sex", -100, 100, 0, 0, "%", nullptr),
    NUM(S_STEERING, "Turn speed", "sts", 0, 100, 0, 2, " s", "OFF"),
    NUM(S_STEERING, "Return speed", "srs", 0, 100, 0, 2, " s", "OFF"),
    CHOICE(S_STEERING, "Curve", "scv", 0, curveNames),
    NUM(S_STEERING, "Curve at 25 %", "sp1", 0, 100, 25, 0, "%", nullptr),
    NUM(S_STEERING, "Curve at 50 %", "sp2", 0, 100, 50, 0, "%", nullptr),
    NUM(S_STEERING, "Curve at 75 %", "sp3", 0, 100, 75, 0, "%", nullptr),
    CH(S_STEERING, "Second steering servo", "s2c", 0, 0),
    NUM(S_STEERING, "Second servo rate", "s2r", -100, 100, 100, 0, "%", nullptr),
    NUM(S_STEERING, "Ackermann", "s2a", -50, 50, 0, 0, "%", nullptr),

    NUM(S_THROTTLE, "Forward rate", "tfr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake rate", "tbr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Full forward at", "tff", 50, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Full brake at", "tbf", 50, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Forward expo", "tfe", -100, 100, 0, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake expo", "tbe", -100, 100, 0, 0, "%", nullptr),
    NUM(S_THROTTLE, "Punch", "tpu", 0, 30, 0, 0, "%", "OFF"),
    CHOICE(S_THROTTLE, "Forward curve", "tfc", 0, curveNames),
    NUM(S_THROTTLE, "Forward at 25 %", "tf1", 0, 100, 25, 0, "%", nullptr),
    NUM(S_THROTTLE, "Forward at 50 %", "tf2", 0, 100, 50, 0, "%", nullptr),
    NUM(S_THROTTLE, "Forward at 75 %", "tf3", 0, 100, 75, 0, "%", nullptr),
    CHOICE(S_THROTTLE, "Brake curve", "tbc", 0, curveNames),
    NUM(S_THROTTLE, "Brake at 25 %", "tb1", 0, 100, 25, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake at 50 %", "tb2", 0, 100, 50, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake at 75 %", "tb3", 0, 100, 75, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake speed", "tbs", 0, 100, 0, 2, " s", "OFF"),

    NUM(S_ENGINE, "Neutral brake", "tnb", 0, 50, 0, 0, "%", "OFF"),
    SW(S_ENGINE, "Neutral brake switch", "tns"),
    NUM(S_ENGINE, "Idle up", "tiu", 0, 50, 0, 0, "%", "OFF"),
    SW(S_ENGINE, "Idle up switch", "tis"),
    SW(S_ENGINE, "Engine cut switch", "tcs"),
    NUM(S_ENGINE, "Engine cut position", "tcp", -100, 0, -100, 0, "%", nullptr),

    NUM(S_LAUNCH, "Launch throttle", "tla", 0, 100, 0, 0, "%", "OFF"),
    SW(S_LAUNCH, "Arm switch", "tls"),
    NUM(S_LAUNCH, "Hold time", "lch", 0, 300, 50, 2, " s", nullptr),
    NUM(S_LAUNCH, "Ramp time", "lcr", 0, 300, 30, 2, " s", nullptr),
    NUM(S_LAUNCH, "Power at 1/3 of the hold", "lp1", 0, 100, 0, 0, "%", "flat"),
    NUM(S_LAUNCH, "Power at 2/3 of the hold", "lp2", 0, 100, 0, 0, "%", "flat"),
    NUM(S_LAUNCH, "Power at the end of the hold", "lp3", 0, 100, 0, 0, "%", "flat"),
    SW(S_LAUNCH, "Trans brake switch", "trs"),
    NUM(S_LAUNCH, "Trans brake hold at", "trp", -100, 0, 0, 0, "%", nullptr),

    ONOFF(S_ABS, "ABS", "abo", 0),
    SW(S_ABS, "Switch", "abs"),
    NUM(S_ABS, "Trigger point", "abp", 0, 100, 60, 0, "%", nullptr),
    NUM(S_ABS, "Release", "abr", 0, 100, 40, 0, "%", nullptr),
    NUM(S_ABS, "Pulse rate", "abh", 1, 30, 12, 0, " Hz", nullptr),
    NUM(S_ABS, "Duty", "abd", 10, 90, 50, 0, "%", nullptr),
    NUM(S_ABS, "Delay", "abt", 0, 100, 10, 2, " s", nullptr),
    NUM(S_ABS, "Only with the steering over", "abx", 0, 100, 0, 0, "%", "always"),

    ONOFF(S_TRACTION, "Traction control", "tco", 0),
    SW(S_TRACTION, "Switch", "tcw"),
    CHOICE(S_TRACTION, "Mode", "tcm", 0, tcNames),
    NUM(S_TRACTION, "Trigger point (pulse)", "tct", 0, 100, 30, 0, "%", nullptr),
    NUM(S_TRACTION, "Cut (pulse)", "tcc", 0, 100, 30, 0, "%", nullptr),
    NUM(S_TRACTION, "Pulse rate (pulse)", "tch", 1, 30, 15, 0, " Hz", nullptr),
    NUM(S_TRACTION, "Duty (pulse)", "tcd", 10, 90, 50, 0, "%", nullptr),
    NUM(S_TRACTION, "Rise time (ramp)", "tcr", 1, 200, 20, 2, " s", nullptr),

    CH(S_4WS, "Rear steering channel", "w4c", 0, 0),
    CHOICE(S_4WS, "Mode", "w4m", 1, ws4Names),
    NUM(S_4WS, "Rear rate", "w4r", 0, 100, 100, 0, "%", nullptr),

    CH(S_ESC, "Front ESC channel", "ecc", 0, 0),
    CHOICE(S_ESC, "Mode", "ecm", 0, escNames),
    NUM(S_ESC, "Front rate", "ecr", 0, 100, 100, 0, "%", nullptr),

    CH(S_GYRO, "Gain channel", "gyc", 0, 0),
    NUM(S_GYRO, "Gain 1", "gy1", 0, 100, 50, 0, "%", nullptr),
    NUM(S_GYRO, "Gain 2", "gy2", 0, 100, 70, 0, "%", nullptr),
    SW(S_GYRO, "Gain 2 switch", "gys"),

    CH(S_BMIX, "Brake channel", "bmc", 0, 0),
    NUM(S_BMIX, "Rate", "bmr", -100, 100, 100, 0, "%", nullptr),
    NUM(S_BMIX, "Delay", "bmd", 0, 100, 0, 2, " s", "OFF"),
    ONOFF(S_BMIX, "ABS pulses", "bma", 1),
    CH(S_BMIX, "Second brake channel", "b2c", 0, 0),
    NUM(S_BMIX, "Second rate", "b2r", -100, 100, 100, 0, "%", nullptr),
    NUM(S_BMIX, "Second delay", "b2d", 0, 100, 0, 2, " s", "OFF"),
    ONOFF(S_BMIX, "Second ABS pulses", "b2a", 1),

    CH(S_TANK, "Right track channel", "tkc", 0, 0),
    NUM(S_TANK, "Steering mix", "tkm", 0, 100, 100, 0, "%", nullptr),

    AUX_FIELDS(1),
    AUX_FIELDS(2),
    AUX_FIELDS(3),
    AUX_FIELDS(4),

    CH(S_LIGHTS, "Front lights channel", "lfc", 0, 0),
    SW(S_LIGHTS, "Front lights switch", "lfs"),
    CHOICE(S_LIGHTS, "Front lights blink", "lfb", 0, blinkNames),
    SW(S_LIGHTS, "Front blink switch", "lfw"),
    CH(S_LIGHTS, "Rear lights channel", "lrc", 0, 0),
    SW(S_LIGHTS, "Rear lights switch", "lrs"),
    CHOICE(S_LIGHTS, "Rear lights blink", "lrb", 0, blinkNames),
    SW(S_LIGHTS, "Rear blink switch", "lrw"),
    NUM(S_LIGHTS, "Rear lights level", "lrl", 0, 100, 100, 0, "%", nullptr),
    CH(S_LIGHTS, "Brake lights channel", "lbc", 0, 0),
    CH(S_LIGHTS, "Reverse lights channel", "lvc", 0, 0),
    CHOICE(S_LIGHTS, "Reverse with", "lvm", 0, reverseNames),
    CH(S_LIGHTS, "Left turn signal channel", "ltl", 0, 0),
    CH(S_LIGHTS, "Right turn signal channel", "ltr", 0, 0),
    NUM(S_LIGHTS, "Turn signals with the wheel over", "ltp", 5, 100, 40, 0, "%", nullptr),
    SW(S_LIGHTS, "Turn signals switch", "lts"),
    SW(S_LIGHTS, "Hazard switch", "lhz"),
    NUM(S_LIGHTS, "Blink time", "lbr", 1, 20, 5, 1, " s", nullptr),
    NUM(S_LIGHTS, "Output for on", "lon", -100, 100, 100, 0, "%", nullptr),
    NUM(S_LIGHTS, "Output for off", "lof", -100, 100, -100, 0, "%", nullptr),

    CHOICE(S_KEYS, "Feedback", "kvo", 1, feedbackNames),
    CHOICE(S_KEYS, "T1", "k1", 0, keyNames),
    CHOICE(S_KEYS, "T2", "k2", 0, keyNames),
    CHOICE(S_KEYS, "T3", "k3", 0, keyNames),
    CHOICE(S_KEYS, "T4", "k4", 0, keyNames),
    CHOICE(S_KEYS, "T5", "k5", 0, keyNames),

    CHOICE(S_KNOBS, "S1 function", "n1f", 0, knobNames),
    NUM(S_KNOBS, "S1 min", "n1a", -100, 100, 0, 0, "%", nullptr),
    NUM(S_KNOBS, "S1 max", "n1b", -100, 100, 100, 0, "%", nullptr),
    CHOICE(S_KNOBS, "S2 function", "n2f", 0, knobNames),
    NUM(S_KNOBS, "S2 min", "n2a", -100, 100, 0, 0, "%", nullptr),
    NUM(S_KNOBS, "S2 max", "n2b", -100, 100, 100, 0, "%", nullptr),
    CHOICE(S_KNOBS, "S3 function", "n3f", 0, knobNames),
    NUM(S_KNOBS, "S3 min", "n3a", -100, 100, 0, 0, "%", nullptr),
    NUM(S_KNOBS, "S3 max", "n3b", -100, 100, 100, 0, "%", nullptr),
    CHOICE(S_KNOBS, "S4 function", "n4f", 0, knobNames),
    NUM(S_KNOBS, "S4 min", "n4a", -100, 100, 0, 0, "%", nullptr),
    NUM(S_KNOBS, "S4 max", "n4b", -100, 100, 100, 0, "%", nullptr),
    ONOFF(S_KNOBS, "Pickup", "kpu", 0),

    BIT(S_EQUIP, "Hide 4WS", "eqh", 0),
    BIT(S_EQUIP, "Hide dual ESC", "eqh", 1),
    BIT(S_EQUIP, "Hide gyro", "eqh", 2),
    BIT(S_EQUIP, "Hide brake mix", "eqh", 3),
    BIT(S_EQUIP, "Hide tank mix", "eqh", 4),
    BIT(S_EQUIP, "Hide lights", "eqh", 5),
    BIT(S_EQUIP, "Hide aux channels", "eqh", 6),

    BIT(S_PAGES, "Hide the Laps page", "pgh", 0),
    BIT(S_PAGES, "Hide the Telemetry page", "pgh", 1),
    BIT(S_PAGES, "Hide the Channels page", "pgh", 2),

    CHOICE(S_LAPS, "Lap source", "lsr", 0, lapSourceNames),
    NUM(S_LAPS, "Lap target", "lpt", 0, 9999, 0, 2, " s", "OFF"),
    CHOICE(S_LAPS, "Big timer", "btm", 0, timerNames),
    ONOFF(S_LAPS, "Lap voice", "lpv", 1),
    ONOFF(S_LAPS, "Lap beeps", "lpb", 1),
    SW(S_LAPS, "Lap switch", "lsw"),
    NUM(S_LAPS, "Shortest lap", "lmn", 10, 600, 30, 1, " s", nullptr),
    CHOICE(S_RACE, "Length", "rln", 0, raceLenNames()),
    CHOICE(S_RACE, "Starts on", "rst", 0, raceStartNames),
    SW(S_RACE, "Start switch", "rss"),
    ONOFF(S_RACE, "Racing mode while the race runs", "ral", 0),
    SW(S_RACING, "Racing mode switch", "rcs"),
    BIT(S_RACING, "Lock trim T1", "rlt", 0),
    BIT(S_RACING, "Lock trim T2", "rlt", 1),
    BIT(S_RACING, "Lock trim T3", "rlt", 2),
    BIT(S_RACING, "Lock trim T4", "rlt", 3),
    BIT(S_RACING, "Lock trim T5", "rlt", 4),
    BIT(S_RACING, "Lock knob S1", "rls", 0),
    BIT(S_RACING, "Lock knob S2", "rls", 1),
    BIT(S_RACING, "Lock knob S3", "rls", 2),
    BIT(S_RACING, "Lock knob S4", "rls", 3),
    SWSRC(S_PROFILES, "Profile switch", "prs"),
    CHOICE(S_PROFILES, "Profile (without a switch)", "psl", 0, profileNames),

    NUM(S_TELEMETRY, "Temperature alarm", "tma", 0, 150, 0, 0, " C", "OFF"),
    NUM(S_TELEMETRY, "Final drive ratio", "fdr", 0, 9999, 0, 2, nullptr, "OFF"),
    NUM(S_TELEMETRY, "Tyre diameter", "tdi", 0, 300, 0, 0, " mm", "OFF"),
    NUM(S_TELEMETRY, "Motor poles (eRPM sensor)", "mpl", 0, 24, 0, 0, nullptr, "rpm"),
    SW(S_TELEMETRY, "Speak switch", "spw"),
    BITD(S_TELEMETRY, "Say the battery", "spk", 0, 5),
    BITD(S_TELEMETRY, "Say the cell voltage", "spk", 1, 5),
    BITD(S_TELEMETRY, "Say the temperature", "spk", 2, 5),
    BITD(S_TELEMETRY, "Say the speed", "spk", 3, 5),
    BITD(S_TELEMETRY, "Say the last lap", "spk", 4, 5),
    ONOFF(S_TELEMETRY, "Spoken car messages (SD card files)", "svo", 1),

    CHOICE(S_QUICK, "Item 1", "q1", 0, quickNames),
    CHOICE(S_QUICK, "Item 2", "q2", 0, quickNames),
    CHOICE(S_QUICK, "Item 3", "q3", 0, quickNames),
    CHOICE(S_QUICK, "Item 4", "q4", 0, quickNames),
    CHOICE(S_QUICK, "Item 5", "q5", 0, quickNames),
    CHOICE(S_QUICK, "Item 6", "q6", 0, quickNames),

    // Channels page: a bit per channel, CH1-6 to start with
    BITD(S_CHPAGE, "CH1", "cs1", 0, 63),
    BITD(S_CHPAGE, "CH2", "cs1", 1, 63),
    BITD(S_CHPAGE, "CH3", "cs1", 2, 63),
    BITD(S_CHPAGE, "CH4", "cs1", 3, 63),
    BITD(S_CHPAGE, "CH5", "cs1", 4, 63),
    BITD(S_CHPAGE, "CH6", "cs1", 5, 63),
    BITD(S_CHPAGE, "CH7", "cs1", 6, 63),
    BITD(S_CHPAGE, "CH8", "cs1", 7, 63),
    BITD(S_CHPAGE, "CH9", "cs2", 0, 0),
    BITD(S_CHPAGE, "CH10", "cs2", 1, 0),
    BITD(S_CHPAGE, "CH11", "cs2", 2, 0),
    BITD(S_CHPAGE, "CH12", "cs2", 3, 0),
    BITD(S_CHPAGE, "CH13", "cs2", 4, 0),
    BITD(S_CHPAGE, "CH14", "cs2", 5, 0),
    BITD(S_CHPAGE, "CH15", "cs2", 6, 0),
    BITD(S_CHPAGE, "CH16", "cs2", 7, 0),
    BITD(S_CHPAGE, "CH17", "cs3", 0, 0),
    BITD(S_CHPAGE, "CH18", "cs3", 1, 0),
    BITD(S_CHPAGE, "CH19", "cs3", 2, 0),
    BITD(S_CHPAGE, "CH20", "cs3", 3, 0),
    BITD(S_CHPAGE, "CH21", "cs3", 4, 0),
    BITD(S_CHPAGE, "CH22", "cs3", 5, 0),
    BITD(S_CHPAGE, "CH23", "cs3", 6, 0),
    BITD(S_CHPAGE, "CH24", "cs3", 7, 0),
    BITD(S_CHPAGE, "CH25", "cs4", 0, 0),
    BITD(S_CHPAGE, "CH26", "cs4", 1, 0),
    BITD(S_CHPAGE, "CH27", "cs4", 2, 0),
    BITD(S_CHPAGE, "CH28", "cs4", 3, 0),
    BITD(S_CHPAGE, "CH29", "cs4", 4, 0),
    BITD(S_CHPAGE, "CH30", "cs4", 5, 0),
    BITD(S_CHPAGE, "CH31", "cs4", 6, 0),
    BITD(S_CHPAGE, "CH32", "cs4", 7, 0),

    SENSOR(S_SAFETY, "Battery sensor", "vbs", "RxBt (default)"),
    CHOICE(S_SAFETY, "Cells", "vcn", 0, cellNames),
    NUM(S_SAFETY, "Cell alarm (per cell)", "vca", 0, 420, 0, 2, " V", "OFF"),
    SENSOR(S_SAFETY, "Receiver supply sensor", "vrs", "none"),
    NUM(S_SAFETY, "Receiver supply alarm", "vra", 0, 120, 0, 1, " V", "OFF"),

    CH(S_CHANNELS, "Steering channel", "stc", 1, 1),
    CH(S_CHANNELS, "Throttle channel", "thc", 1, 2),
  };
  return table;
}

// ---------------------------------------------------------------- user data

static int findCarEntry(const ModelData * model)
{
  for (int i = 0; i < CPN_MAX_USER_DATA; i++)
    if (model->userData[i].key == "car") return i;
  return -1;
}

void CarPanel::load()
{
  values.clear();
  int i = findCarEntry(model);
  if (i < 0) return;
  const QString text = QString::fromStdString(model->userData[i].value);
  for (const QString & pair : text.split(';', Qt::SkipEmptyParts)) {
    int eq = pair.indexOf('=');
    if (eq > 0) values[pair.left(eq).trimmed()] = pair.mid(eq + 1).trimmed();
  }
}

void CarPanel::store()
{
  // same order as the radio, defaults left out, unknown keys kept at the end
  QString text;
  QMap<QString, QString> rest = values;
  QStringList bitKeys;   // several bit fields share one key: written once
  for (const Field & f : fields()) {
    rest.remove(f.key);
    if (f.kind == CF_BIT) {
      if (!bitKeys.contains(f.key)) {
        bitKeys << f.key;
        int raw = rawBits(f);
        if (raw != f.def) text += QString("%1=%2;").arg(f.key).arg(raw);
      }
      continue;
    }
    if (f.kind == CF_SW) {
      // the radio writes switches by name ("SA2", "!SB0"); none = left out
      const QString sw = values.value(f.key);
      if (!sw.isEmpty() && sw != "0" && sw != "NONE") text += QString("%1=%2;").arg(f.key, sw);
      continue;
    }
    int v = value(f);
    if (v != f.def) text += QString("%1=%2;").arg(f.key).arg(v);
  }
  for (auto it = rest.cbegin(); it != rest.cend(); ++it)
    text += QString("%1=%2;").arg(it.key(), it.value());

  int i = findCarEntry(model);
  if (text.isEmpty()) {
    if (i >= 0) model->userData[i].clear();
  } else {
    if (i < 0) {
      for (int k = 0; k < CPN_MAX_USER_DATA && i < 0; k++)
        if (model->userData[k].key.empty()) i = k;
      if (i < 0) return;  // no free entry
      model->userData[i].key = "car";
    }
    model->userData[i].value = text.toStdString();
  }
  emit modified();
}

// the whole key of a bit field: stored, else its default
int CarPanel::rawBits(const Field & f) const
{
  bool ok = false;
  int raw = values.value(f.key).toInt(&ok);
  return ok ? raw : f.def;
}

int CarPanel::value(const Field & f) const
{
  if (f.kind == CF_BIT) return (rawBits(f) >> f.min) & 1;
  bool ok = false;
  int v = values.value(f.key).toInt(&ok);
  if (!ok) return f.def;
  return qBound(f.min, v, f.max);
}

static void refreshPreviews(const QList<CarPreview *> & list);   // after CarPreview

int CarPanel::value(const char * key) const
{
  for (const Field & f : fields())
    if (!strcmp(f.key, key)) return value(f);
  return 0;
}

void CarPanel::setValue(const Field & f, int v)
{
  values[f.key] = QString::number(qBound(f.min, v, f.max));
  if (!lock) {
    store();
    refreshPreviews(previews);
    updateWarnings();
  }
}

// ---------------------------------------------------------------- previews
//
// The same shapes the radio draws next to its settings: transfer curves for
// steering and throttle, output over time for ABS, traction and launch.

static constexpr int RESX = 1024;

static int pct(int x, int p) { return x * p / 100; }

// 5-point curve on 0..RESX: (0,0), (25 %, p1), (50 %, p2), (75 %, p3), (100 %, 100 %)
static int pointCurve(int x, int p1, int p2, int p3)
{
  const int q = RESX / 4;
  const int pts[5] = {0, pct(RESX, p1), pct(RESX, p2), pct(RESX, p3), RESX};
  int a = std::max(0, std::min(RESX, x));
  int i = std::min(3, a / q);
  return pts[i] + (pts[i + 1] - pts[i]) * (a - i * q) / q;
}

static int pointCurveSym(int x, int p1, int p2, int p3)
{
  return x < 0 ? -pointCurve(-x, p1, p2, p3) : pointCurve(x, p1, p2, p3);
}

static int expoCurve(int x, int k)
{
  if (!k) return x;
  bool neg = x < 0;
  double a = std::min(1.0, std::abs(x) / double(RESX));
  double kk = k / 100.0;
  double y = kk >= 0 ? kk * a * a * a + (1 - kk) * a
                     : 1 - (-kk * (1 - a) * (1 - a) * (1 - a) + (1 + kk) * (1 - a));
  int r = int(y * RESX + 0.5);
  return neg ? -r : r;
}

class CarPreview : public QWidget
{
  public:
    enum Kind { CURVE, TIMELINE };
    CarPreview(QWidget * parent, Kind kind, const QString & label,
               std::function<int(int)> fn, std::function<int()> span = nullptr):
      QWidget(parent), kind(kind), label(label), fn(fn), span(span)
    {
      setMinimumSize(240, 170);
      setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Fixed);
    }

  protected:
    void paintEvent(QPaintEvent *) override
    {
      QPainter p(this);
      p.setRenderHint(QPainter::Antialiasing);
      const QRectF r(30, 8, width() - 40, height() - 34);
      p.fillRect(rect(), palette().base());
      p.setPen(QPen(palette().mid().color(), 1, Qt::DotLine));
      p.drawRect(r);
      QPainterPath path;
      if (kind == CURVE) {
        p.drawLine(QPointF(r.center().x(), r.top()), QPointF(r.center().x(), r.bottom()));
        p.drawLine(QPointF(r.left(), r.center().y()), QPointF(r.right(), r.center().y()));
        for (int i = 0; i <= 200; i++) {
          int in = -RESX + 2 * RESX * i / 200;
          int out = std::max(-RESX, std::min(RESX, fn(in)));
          QPointF pt(r.left() + r.width() * i / 200, r.center().y() - r.height() / 2 * out / RESX);
          i ? path.lineTo(pt) : path.moveTo(pt);
        }
        p.setPen(palette().text().color());
        p.drawText(QRectF(0, r.bottom() + 4, width(), 18), Qt::AlignCenter, label + tr(" in -> out"));
      } else {
        int ms = span ? span() : 500;
        for (int i = 0; i <= 300; i++) {
          int t = ms * i / 300;
          int v = std::max(0, std::min(100, fn(t)));
          QPointF pt(r.left() + r.width() * i / 300, r.bottom() - r.height() * v / 100);
          i ? path.lineTo(pt) : path.moveTo(pt);
        }
        p.setPen(palette().text().color());
        p.drawText(QRectF(0, r.bottom() + 4, width(), 18), Qt::AlignCenter,
                   QString("%1 over %2 s").arg(label).arg(ms / 1000.0, 0, 'f', 2));
      }
      p.setPen(QPen(palette().highlight().color(), 2));
      p.drawPath(path);
    }

  private:
    Kind kind;
    QString label;
    std::function<int(int)> fn;
    std::function<int()> span;
};

static void refreshPreviews(const QList<CarPreview *> & list)
{
  for (CarPreview * pv : list) pv->update();
}

// ---------------------------------------------------------------- UI

CarPanel::CarPanel(QWidget * parent, ModelData & model, GeneralSettings & generalSettings, Firmware * firmware,
                   CompoundItemModelFactory * sharedItemModels):
  ModelPanel(parent, model, generalSettings, firmware)
{
  switchModel = new FilteredItemModel(sharedItemModels->getItemModel(AbstractItemModel::IMID_RawSwitch),
                                      RawSwitch::MixesContext);
  load();

  auto * top = new QVBoxLayout(this);

  auto * typeRow = new QHBoxLayout();
  typeRow->addWidget(new QLabel(tr("Car type")));
  carType = new QComboBox(this);
  carType->addItems(carTypeNames);
  carType->setToolTip(tr("Picks the radio's main screen: Race (laps), Bash (trims, timer), "
                         "Crawler (all steering channels), Drift (gyro)"));
  typeRow->addWidget(carType);
  typeRow->addStretch();
  top->addLayout(typeRow);
  connect(carType, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this](int i) {
    if (lock || i < 0) return;
    this->model->carType = i;
    emit modified();
  });

  auto * body = new QHBoxLayout();
  sections = new QListWidget(this);
  sections->setMaximumWidth(190);
  pages = new QStackedWidget(this);
  for (int s = 0; s < S_COUNT; s++) pages->addWidget(buildSection(s));
  // the sections under the radio's CAR SETUP groups (a group's name is not a page)
  for (int g = 0; g < (int)(sizeof(groupNames) / sizeof(groupNames[0])); g++) {
    auto * head = new QListWidgetItem(tr(groupNames[g]), sections);
    QFont bold = head->font();
    bold.setBold(true);
    head->setFont(bold);
    head->setFlags(Qt::NoItemFlags);
    for (const int * sct = groupSections[g]; *sct >= 0; sct++) {
      auto * item = new QListWidgetItem("  " + tr(sectionNames[*sct]), sections);
      item->setData(Qt::UserRole, *sct);
    }
  }
  body->addWidget(sections);
  body->addWidget(pages, 1);
  top->addLayout(body, 1);
  connect(sections, &QListWidget::currentItemChanged, this,
          [this](QListWidgetItem * item, QListWidgetItem *) {
            if (item && item->data(Qt::UserRole).isValid())
              pages->setCurrentIndex(item->data(Qt::UserRole).toInt());
          });
  sections->setCurrentRow(1);   // Steering, under its group

  update();
}

CarPanel::~CarPanel()
{
  delete switchModel;
}

// the knob (0 = S1) of a knob field (its function, min, max, racing lock), -1: none
static int knobOfField(const CarPanel::Field & f)
{
  const char * k = f.key;
  if (k[0] == 'n' && k[1] >= '1' && k[1] <= '4' && (k[2] == 'f' || k[2] == 'a' || k[2] == 'b') &&
      !k[3])
    return k[1] - '1';
  if (!strcmp(k, "rls")) return f.min;
  return -1;
}

QWidget * CarPanel::buildSection(int section)
{
  auto * page = new QWidget(this);
  auto * v = new QVBoxLayout(page);

  auto * title = new QLabel(QString("<b>%1</b>").arg(tr(sectionNames[section])));
  v->addWidget(title);
  auto * help = new QLabel(tr(sectionHelp[section]));
  help->setWordWrap(true);
  v->addWidget(help);

  auto * form = new QFormLayout();
  v->addLayout(form);
  // Channels page: the 32 channels as a grid of check boxes, CH1-8 in the first column
  QGridLayout * grid = nullptr;
  if (section == S_CHPAGE) {
    grid = new QGridLayout();
    v->addLayout(grid);
  }

  // only the knobs that are pots (or sliders) in the radio's hardware settings are listed,
  // as on the radio (MT12: S1 and S2; S3 and S4 are spare inputs, NONE unless modded)
  const Board::Type board = firmware->getBoard();
  auto knobUsable = [this, board](int k) {
    const int in = Boards::getInputPotIndex(k + 1, board);   // "P1" is S1
    return in >= 0 && !generalSettings.isInputMultiPosPot(in) &&
           (generalSettings.isInputPot(in) || generalSettings.isInputSlider(in));
  };
  const QList<Field> & all = fields();
  for (int idx = 0; idx < all.size(); idx++) {
    const Field & f = all[idx];
    if (f.section != section) continue;
    const int knob = knobOfField(f);
    if (knob >= 0 && !knobUsable(knob)) continue;
    QWidget * w = nullptr;

    switch (f.kind) {
      case CF_NUM:
        if (f.prec) {
          auto * sb = new QDoubleSpinBox(page);
          double scale = f.prec == 2 ? 100.0 : 10.0;
          sb->setDecimals(f.prec);
          sb->setRange(f.min / scale, f.max / scale);
          sb->setSingleStep(1.0 / scale);
          if (f.unit) sb->setSuffix(f.unit);
          if (f.zero && f.min == 0) sb->setSpecialValueText(f.zero);
          connect(sb, QOverload<double>::of(&QDoubleSpinBox::valueChanged), this,
                  [this, idx, scale](double d) { setValue(fields()[idx], qRound(d * scale)); });
          w = sb;
        } else {
          auto * sb = new QSpinBox(page);
          sb->setRange(f.min, f.max);
          if (f.unit) sb->setSuffix(f.unit);
          if (f.zero && f.min == 0) sb->setSpecialValueText(f.zero);
          connect(sb, QOverload<int>::of(&QSpinBox::valueChanged), this,
                  [this, idx](int i) { setValue(fields()[idx], i); });
          w = sb;
        }
        break;

      case CF_CH: {
        auto * cb = new QComboBox(page);
        if (f.min == 0) cb->addItem(tr("OFF"), 0);
        for (int ch = 1; ch <= f.max; ch++) cb->addItem(tr("CH%1").arg(ch), ch);
        connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, idx, cb](int i) {
          if (i >= 0) setValue(fields()[idx], cb->itemData(i).toInt());
        });
        w = cb;
        break;
      }

      case CF_ONOFF:
      case CF_CHOICE: {
        auto * cb = new QComboBox(page);
        if (f.kind == CF_ONOFF) cb->addItems({tr("OFF"), tr("ON")});
        else cb->addItems(*f.choices);
        connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, idx](int i) {
          if (i >= 0) setValue(fields()[idx], i);
        });
        w = cb;
        break;
      }

      case CF_AUXSRC: {
        auto * cb = new QComboBox(page);
        cb->addItem(tr("---"), 0);
        const char * const switches[] = {"SA", "SB", "SC", "SD"};
        for (int i = 0; i < 4; i++) cb->addItem(switches[i], 1 + i);
        if (f.max > 32) {   // aux sources; the profile switch takes switches only
          cb->addItem("S1", 33);
          cb->addItem("S2", 34);
          cb->addItem(tr("Trim keys"), 41);
        }
        connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, idx, cb](int i) {
          if (lock || i < 0) return;
          setValue(fields()[idx], cb->itemData(i).toInt());
        });
        w = cb;
        break;
      }

      case CF_BIT: {
        auto * cb = new QCheckBox(page);
        connect(cb, &QCheckBox::toggled, this, [this, idx](bool on) {
          if (lock) return;
          const Field & f = fields()[idx];
          int raw = rawBits(f);
          raw = on ? (raw | (1 << f.min)) : (raw & ~(1 << f.min));
          values[f.key] = QString::number(raw);
          store();
        });
        w = cb;
        break;
      }

      case CF_SENSOR: {
        // filled in update(): the model's voltage sensors can change
        auto * cb = new QComboBox(page);
        connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, idx, cb](int i) {
          if (lock || i < 0) return;
          setValue(fields()[idx], cb->itemData(i).toInt());
        });
        w = cb;
        break;
      }

      case CF_SW: {
        auto * cb = new QComboBox(page);
        cb->setModel(switchModel);
        connect(cb, QOverload<int>::of(&QComboBox::currentIndexChanged), this, [this, idx, cb](int i) {
          if (lock || i < 0) return;
          const Field & f = fields()[idx];
          bool ok = false;
          RawSwitch rs(cb->itemData(i).toInt(&ok));
          if (!ok) return;
          if (rs.toValue() == 0) values.remove(f.key);
          else values[f.key] = QString::fromStdString(YamlRawSwitchEncode(rs));
          store();
        });
        w = cb;
        break;
      }
    }

    w->setProperty("carField", idx);
    if (grid) {
      const int n = grid->count();
      grid->addWidget(w, n % 8, n / 8);   // its text (with the channel name) in update()
      continue;
    }
    form->addRow(tr(f.label), w);
  }

  CarPreview * pv = nullptr;
  auto V = [this](const char * k) { return value(k); };
  switch (section) {
    case S_STEERING:
      pv = new CarPreview(page, CarPreview::CURVE, tr("Steering"), [V](int x) {
        // curve (expo or 5 points), then dual rate
        int y = V("scv") ? pointCurveSym(x, V("sp1"), V("sp2"), V("sp3")) : expoCurve(x, V("sex"));
        return pct(y, V("sdr"));
      });
      break;
    case S_THROTTLE:
      pv = new CarPreview(page, CarPreview::CURVE, tr("Throttle"), [V](int x) {
        if (x > 20) {
          x = std::min(RESX, x * 100 / V("tff"));
          x = V("tfc") ? pointCurve(x, V("tf1"), V("tf2"), V("tf3")) : expoCurve(x, V("tfe"));
          int pu = pct(RESX, V("tpu"));
          if (pu) x = pu + x * (RESX - pu) / RESX;
          return pct(x, V("tfr"));
        }
        if (x < -20) {
          x = std::max(-RESX, x * 100 / V("tbf"));
          x = V("tbc") ? -pointCurve(-x, V("tb1"), V("tb2"), V("tb3")) : expoCurve(x, V("tbe"));
          return pct(x, V("tbr"));
        }
        return V("tns") ? 0 : -pct(RESX, V("tnb"));
      });
      break;
    case S_LAUNCH:
      pv = new CarPreview(page, CarPreview::TIMELINE, tr("Throttle"), [V](int t) {
        if (t < 30) return 0;
        t -= 30;
        int l = V("tla"), hold = V("lch") * 10, ramp = V("lcr") * 10;
        if (!l) return 100;
        // power profile during the hold: 0 keeps the level before
        int p[4] = {l, V("lp1"), V("lp2"), V("lp3")};
        for (int i = 1; i < 4; i++)
          if (!p[i]) p[i] = p[i - 1];
        if (t < hold) {
          int seg = std::max(1, hold / 3);
          int i = std::min(2, t / seg);
          int len = i == 2 ? hold - 2 * seg : seg;
          return p[i] + (p[i + 1] - p[i]) * (t - i * seg) / std::max(1, len);
        }
        if (t < hold + ramp) return p[3] + (100 - p[3]) * (t - hold) / std::max(1, ramp);
        return 100;
      }, [V]() { return std::max(400, (V("lch") + V("lcr")) * 10 * 4 / 3); });
      break;
    case S_ABS:
      pv = new CarPreview(page, CarPreview::TIMELINE, tr("Brake"), [V](int t) {
        if (t < 40) return 0;
        t -= 40;
        if (!V("abo") || t < V("abt") * 10) return 100;
        int period = 1000 / std::max(1, V("abh"));
        int phase = (t - V("abt") * 10) % period;
        return phase < period * V("abd") / 100 ? 100 : 100 - V("abr");
      }, []() { return 500; });
      break;
    case S_TRACTION:
      pv = new CarPreview(page, CarPreview::TIMELINE, tr("Throttle"), [V](int t) {
        if (t < 40) return 0;
        t -= 40;
        if (!V("tco")) return 100;
        if (V("tcm") == 1) {
          int rise = V("tcr") * 10;
          return t >= rise ? 100 : 100 * t / std::max(1, rise);
        }
        int period = 1000 / std::max(1, V("tch"));
        return t % period < period * V("tcd") / 100 ? 100 : 100 - V("tcc");
      }, [V]() { return V("tcm") == 1 ? std::max(300, V("tcr") * 15) : 500; });
      break;
    default:
      break;
  }
  if (pv) {
    v->addWidget(pv);
    previews.append(pv);
  }

  auto * warn = new QLabel(page);
  warn->setWordWrap(true);
  warn->setStyleSheet("color: #c00000; font-weight: bold;");
  warn->hide();
  v->addWidget(warn);
  warnings[section] = warn;

  auto * reset = new QPushButton(tr("Reset %1 to defaults").arg(tr(sectionNames[section])), page);
  connect(reset, &QPushButton::clicked, this, [this, section]() { resetSection(section); });
  auto * row = new QHBoxLayout();
  row->addStretch();
  row->addWidget(reset);
  v->addLayout(row);
  v->addStretch();

  pageWidgets.append(page);
  return page;
}

// Same rules as the radio: one car function per channel (steering, throttle,
// then 4WS, dual ESC, gyro, brake mixes, second steering servo, tank, aux and
// lights: a later one on a taken channel is off; lights can share), and two
// knobs on one function: the first one wins.
void CarPanel::updateWarnings()
{
  struct ChUse { const char * key; int section; const char * name; bool light; };
  static const ChUse order[] = {
    {"stc", S_CHANNELS, "Steering", false}, {"thc", S_CHANNELS, "Throttle", false},
    {"w4c", S_4WS, "4WS", false}, {"ecc", S_ESC, "Dual ESC", false},
    {"gyc", S_GYRO, "Gyro", false}, {"bmc", S_BMIX, "Brake mix", false},
    {"b2c", S_BMIX, "Second brake channel", false}, {"s2c", S_STEERING, "Second steering servo", false},
    {"tkc", S_TANK, "Tank mix", false}, {"a1c", S_AUX, "A1", false}, {"a2c", S_AUX, "A2", false},
    {"a3c", S_AUX, "A3", false}, {"a4c", S_AUX, "A4", false},
    {"lfc", S_LIGHTS, "Front lights", true}, {"lrc", S_LIGHTS, "Rear lights", true},
    {"lbc", S_LIGHTS, "Brake lights", true}, {"lvc", S_LIGHTS, "Reverse lights", true},
    {"ltl", S_LIGHTS, "Left turn signal", true}, {"ltr", S_LIGHTS, "Right turn signal", true},
  };
  QMap<int, QStringList> text;
  const int count = sizeof(order) / sizeof(order[0]);
  for (int i = 0; i < count; i++) {
    int ch = value(order[i].key);
    if (ch <= 0) continue;
    for (int j = 0; j < i; j++) {
      if (order[i].light && order[j].light) continue;   // lights share channels
      if (value(order[j].key) == ch) {
        text[order[i].section] << tr("CH%1 is already used by %2, so %3 is off. Pick a free channel.")
                                     .arg(ch).arg(tr(order[j].name)).arg(tr(order[i].name));
        break;
      }
    }
  }
  const char * knobKeys[4] = {"n1f", "n2f", "n3f", "n4f"};
  for (int i = 0; i < 4; i++) {
    int fn = value(knobKeys[i]);
    if (!fn) continue;
    for (int j = 0; j < i; j++) {
      if (value(knobKeys[j]) == fn) {
        text[S_KNOBS] << tr("S%1 does the same as S%2 and is ignored: the first knob wins.")
                           .arg(i + 1).arg(j + 1);
        break;
      }
    }
  }
  for (auto it = warnings.begin(); it != warnings.end(); ++it) {
    const QStringList lines = text.value(it.key());
    it.value()->setText(lines.join("\n"));
    it.value()->setVisible(!lines.isEmpty());
  }
  // mark the sections with a clash in the list
  for (int row = 0; sections && row < sections->count(); row++) {
    auto * item = sections->item(row);
    const QVariant sct = item->data(Qt::UserRole);
    if (!sct.isValid()) continue;   // a group's name
    item->setText("  " + tr(sectionNames[sct.toInt()]) + (text.contains(sct.toInt()) ? "  (!)" : ""));
  }
}

void CarPanel::resetSection(int section)
{
  for (const Field & f : fields())
    if (f.section == section) values.remove(f.key);   // bit fields: the whole key
  store();
  update();
}

void CarPanel::update()
{
  lock = true;
  load();
  carType->setCurrentIndex(qBound(0, (int)model->carType, carTypeNames.size() - 1));

  const QList<Field> & all = fields();
  for (QWidget * page : pageWidgets) {
    for (QWidget * w : page->findChildren<QWidget *>()) {
      QVariant p = w->property("carField");
      if (!p.isValid()) continue;
      const Field & f = all[p.toInt()];
      int v = value(f);
      if (auto * chk = qobject_cast<QCheckBox *>(w)) {
        chk->setChecked(v);
        if (f.section == S_CHPAGE) {
          // "CH3 R.ST": the channel's name from the Outputs tab
          const int ch = QString(f.label).mid(2).toInt();
          const QString name = (ch >= 1 && ch <= CPN_MAX_CHNOUT)
                                 ? QString(model->limitData[ch - 1].name).trimmed()
                                 : QString();
          chk->setText(name.isEmpty() ? tr(f.label) : QString("%1 %2").arg(tr(f.label), name));
        }
      } else if (auto * sb = qobject_cast<QSpinBox *>(w)) {
        sb->setValue(v);
      } else if (auto * db = qobject_cast<QDoubleSpinBox *>(w)) {
        db->setValue(v / (f.prec == 2 ? 100.0 : 10.0));
      } else if (auto * cb = qobject_cast<QComboBox *>(w)) {
        if (f.kind == CF_SENSOR) {
          cb->clear();
          cb->addItem(tr(f.zero), 0);
          for (int i = 0; i < CPN_MAX_SENSORS; i++) {
            const SensorData & sd = model->sensorData[i];
            if (sd.isAvailable() && sd.unit == SensorData::UNIT_VOLTS)
              cb->addItem(QString("%1 (sensor %2)").arg(sd.label).arg(i + 1), i + 1);
          }
          int at = cb->findData(v);
          if (at < 0) {   // deleted, or not a voltage any more
            cb->addItem(tr("sensor %1 (not found)").arg(v), v);
            at = cb->count() - 1;
          }
          cb->setCurrentIndex(at);
        } else if (f.kind == CF_SW) {
          // switch names as in the model file; old numeric values show as none
          const QString sw = values.value(f.key);
          bool numeric = false;
          sw.toInt(&numeric);
          int code = (sw.isEmpty() || numeric) ? 0 : YamlRawSwitchDecode(sw.toStdString()).toValue();
          cb->setCurrentIndex(qMax(0, cb->findData(code)));
        } else if (f.kind == CF_CH || f.kind == CF_AUXSRC) {
          cb->setCurrentIndex(qMax(0, cb->findData(v)));
        } else {
          cb->setCurrentIndex(v);
        }
      }
    }
  }
  lock = false;
  refreshPreviews(previews);
  updateWarnings();
}
