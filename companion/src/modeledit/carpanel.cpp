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
#include <QFormLayout>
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

enum CarFieldKind { CF_NUM, CF_CH, CF_SW, CF_ONOFF, CF_CHOICE, CF_SENSOR, CF_BIT };

static const QStringList keyNames = {
  "Trim", "ST D/R", "ST expo", "TH fwd", "Brake", "Punch", "Neut brk",
  "ABS", "Traction", "Gyro", "4WS mode", "ESC mode", "Lap tgt", "Lap"};
static const QStringList knobNames = {
  "---", "Fwd rate", "Brake rate", "Punch", "Neut brk", "Gyro gain",
  "4WS rate", "ESC rate", "ABS release", "TC cut", "ST D/R", "ST expo"};
static const QStringList ws4Names = {"Front", "Counter", "Crab", "Rear"};
static const QStringList escNames = {"4WD", "Front", "Rear"};
static const QStringList tcNames = {"Pulse", "Ramp"};
static const QStringList timerNames = {"Timer 1", "Lap", "Run", "Race"};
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
  "Gyro gain 2", "4WS mode", "ESC mode", "Lap target", "Turn speed", "Launch thr"};
static const QStringList carTypeNames = {"Race", "Bash", "Crawler", "Drift"};
static const QStringList cellNames = {"Auto", "1S", "2S", "3S", "4S", "5S", "6S", "7S", "8S"};

enum CarSection {
  S_SERVOS, S_STEERING, S_THROTTLE, S_ENGINE, S_LAUNCH, S_ABS, S_TRACTION, S_4WS,
  S_ESC, S_GYRO, S_BMIX, S_KEYS, S_KNOBS, S_LAPS, S_RACE, S_RACING, S_QUICK, S_SAFETY,
  S_CHANNELS, S_COUNT
};

static const char * const sectionNames[S_COUNT] = {
  "Servos", "Steering", "Throttle", "Neutral / engine", "Launch", "ABS", "Traction",
  "4WS", "Dual ESC", "Gyro", "Brake mix", "Track keys", "Knobs",
  "Laps", "Race timer", "Racing mode", "Quick adjust", "Safety", "Channels"};

static const char * const sectionHelp[S_COUNT] = {
  "Reverse, sub-trim (centre) and end points of each output channel are the "
  "channel's settings in the Outputs tab. On the radio: CAR SETUP > Servos, with "
  "the output shown live and a slow test sweep.",
  "Dual rate and expo shape the steering movement (a knob or a trim switch can "
  "adjust them while driving). Turn and return speed slow the servo. The end points "
  "are in the Outputs tab (Servos on the radio).",
  "Shape of the throttle channel: rates, the trigger point where full "
  "throttle or brake is reached, expo, and punch (a jump off neutral).",
  "Drag brake at neutral, idle up for nitro engines, and the engine cut switch.",
  "Arm with the switch, hold the trigger at neutral, then pull: the throttle "
  "holds at the launch value, then ramps up to the trigger.",
  "Pulses the brake when it is pulled past the trigger point, so the wheels "
  "don't lock.",
  "Pulse: cuts throttle in pulses above the trigger point. Ramp: limits how "
  "fast the throttle can rise.",
  "Rear steering servo on its own channel, driven from the steering.",
  "Front ESC on its own channel, driven from the throttle (rear ESC = throttle channel).",
  "Gyro gain on its own channel, two gains chosen by a switch.",
  "Brake side of the trigger on a second channel (separate brake servo).",
  "What each trim switch adjusts while driving. The new value pops up on the "
  "main screen. Feedback: Beeps gives a beep per step and on/off tones; Voice also "
  "speaks the value once the key is still. Lap: each press is a lap (laps without "
  "EasyLap).",
  "Pots S1..S4 can set a car function live, between the Min and Max values.",
  "Laps come from EasyLap telemetry. Without EasyLap, a lap switch (or a trim set to "
  "Lap in Track keys) marks each lap: the first press starts the run, presses closer "
  "than the shortest lap are ignored. The big timer on the Drive page shows Timer 1, "
  "the current lap, the whole run or the race time left.",
  "A count-down for heats and finals: it starts on the first throttle, at the start "
  "line (EasyLap start or the first lap press) or by a switch, and calls each minute, "
  "30 s and the last 10 s. At time up you finish the lap you are on; then the radio "
  "shows the run summary. Racing mode: menus lock while the race runs.",
  "While the racing switch is on, the radio's menus and pages are locked. Choose which "
  "trims and knobs are locked too: a locked knob keeps the value it had when racing "
  "mode came on. Leave free the ones you adjust while driving.",
  "ENTER on the radio's Drive page opens a short list of settings to change at the "
  "track. Pick up to six items; with none picked the list follows the car type.",
  "The throttle warning is always on. Battery sensor: the telemetry sensor that reads the car "
  "battery (RxBt unless you pick another). Some receivers report their own supply on RxBt "
  "instead of the pack: a steady 6 V or 7.4 V is the receiver, not the battery. Cells Auto "
  "counts Li cells when the battery connects; if the reading fits no pack the radio shows "
  "'cells?' and gives no cell alarm, so set the count (also for NiMH). The receiver supply "
  "alarm warns when the receiver's own power (BEC) drops. Failsafe is set in the receiver "
  "(ELRS Lua > Failsafe).",
  "The output channels the car functions work on."};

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
#define SENSOR(s, l, k, zero) {s, l, k, 0, CPN_MAX_SENSORS, 0, 0, nullptr, zero, CF_SENSOR, nullptr}
#define ONOFF(s, l, k, d) {s, l, k, 0, 1, d, 0, nullptr, nullptr, CF_ONOFF, nullptr}
#define CHOICE(s, l, k, d, list) {s, l, k, 0, (int)(list).size() - 1, d, 0, nullptr, nullptr, CF_CHOICE, &(list)}

static const QList<CarPanel::Field> & fields()
{
  static const QList<CarPanel::Field> table = {
    NUM(S_STEERING, "Dual rate", "sdr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_STEERING, "Expo", "sex", -100, 100, 0, 0, "%", nullptr),
    NUM(S_STEERING, "Turn speed", "sts", 0, 100, 0, 2, " s", "OFF"),
    NUM(S_STEERING, "Return speed", "srs", 0, 100, 0, 2, " s", "OFF"),

    NUM(S_THROTTLE, "Forward rate", "tfr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake rate", "tbr", 0, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Full forward at", "tff", 50, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Full brake at", "tbf", 50, 100, 100, 0, "%", nullptr),
    NUM(S_THROTTLE, "Forward expo", "tfe", -100, 100, 0, 0, "%", nullptr),
    NUM(S_THROTTLE, "Brake expo", "tbe", -100, 100, 0, 0, "%", nullptr),
    NUM(S_THROTTLE, "Punch", "tpu", 0, 30, 0, 0, "%", "OFF"),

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

    ONOFF(S_ABS, "ABS", "abo", 0),
    SW(S_ABS, "Switch", "abs"),
    NUM(S_ABS, "Trigger point", "abp", 0, 100, 60, 0, "%", nullptr),
    NUM(S_ABS, "Release", "abr", 0, 100, 40, 0, "%", nullptr),
    NUM(S_ABS, "Pulse rate", "abh", 1, 30, 12, 0, " Hz", nullptr),
    NUM(S_ABS, "Duty", "abd", 10, 90, 50, 0, "%", nullptr),
    NUM(S_ABS, "Delay", "abt", 0, 100, 10, 2, " s", nullptr),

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
    CHOICE(S_QUICK, "Item 1", "q1", 0, quickNames),
    CHOICE(S_QUICK, "Item 2", "q2", 0, quickNames),
    CHOICE(S_QUICK, "Item 3", "q3", 0, quickNames),
    CHOICE(S_QUICK, "Item 4", "q4", 0, quickNames),
    CHOICE(S_QUICK, "Item 5", "q5", 0, quickNames),
    CHOICE(S_QUICK, "Item 6", "q6", 0, quickNames),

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
        int raw = values.value(f.key).toInt();
        if (raw) text += QString("%1=%2;").arg(f.key).arg(raw);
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

int CarPanel::value(const Field & f) const
{
  if (f.kind == CF_BIT) return (values.value(f.key).toInt() >> f.min) & 1;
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
  sections->setMaximumWidth(170);
  pages = new QStackedWidget(this);
  for (int s = 0; s < S_COUNT; s++) {
    sections->addItem(tr(sectionNames[s]));
    pages->addWidget(buildSection(s));
  }
  body->addWidget(sections);
  body->addWidget(pages, 1);
  top->addLayout(body, 1);
  connect(sections, &QListWidget::currentRowChanged, pages, &QStackedWidget::setCurrentIndex);
  sections->setCurrentRow(0);

  update();
}

CarPanel::~CarPanel()
{
  delete switchModel;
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

  const QList<Field> & all = fields();
  for (int idx = 0; idx < all.size(); idx++) {
    const Field & f = all[idx];
    if (f.section != section) continue;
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

      case CF_BIT: {
        auto * cb = new QCheckBox(page);
        connect(cb, &QCheckBox::toggled, this, [this, idx](bool on) {
          if (lock) return;
          const Field & f = fields()[idx];
          int raw = values.value(f.key).toInt();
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
    form->addRow(tr(f.label), w);
  }

  CarPreview * pv = nullptr;
  auto V = [this](const char * k) { return value(k); };
  switch (section) {
    case S_STEERING:
      pv = new CarPreview(page, CarPreview::CURVE, tr("Steering"), [V](int x) {
        return pct(expoCurve(x, V("sex")), V("sdr"));   // expo, then dual rate
      });
      break;
    case S_THROTTLE:
      pv = new CarPreview(page, CarPreview::CURVE, tr("Throttle"), [V](int x) {
        if (x > 20) {
          x = std::min(RESX, x * 100 / V("tff"));
          x = expoCurve(x, V("tfe"));
          int pu = pct(RESX, V("tpu"));
          if (pu) x = pu + x * (RESX - pu) / RESX;
          return pct(x, V("tfr"));
        }
        if (x < -20) {
          x = std::max(-RESX, x * 100 / V("tbf"));
          x = expoCurve(x, V("tbe"));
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
        if (t < hold) return l;
        if (t < hold + ramp) return l + (100 - l) * (t - hold) / std::max(1, ramp);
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
// then 4WS, dual ESC, gyro, brake mix: a later one on a taken channel is
// off), and two knobs on one function: the first one wins.
void CarPanel::updateWarnings()
{
  struct ChUse { const char * key; int section; const char * name; };
  static const ChUse order[] = {
    {"stc", S_CHANNELS, "Steering"}, {"thc", S_CHANNELS, "Throttle"}, {"w4c", S_4WS, "4WS"},
    {"ecc", S_ESC, "Dual ESC"}, {"gyc", S_GYRO, "Gyro"}, {"bmc", S_BMIX, "Brake mix"},
  };
  QMap<int, QStringList> text;
  for (int i = 0; i < 6; i++) {
    int ch = value(order[i].key);
    if (ch <= 0) continue;
    for (int j = 0; j < i; j++) {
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
  for (int sct = 0; sct < S_COUNT && sections; sct++) {
    auto * item = sections->item(sct);
    if (item) item->setText(tr(sectionNames[sct]) + (text.contains(sct) ? "  (!)" : ""));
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
        } else if (f.kind == CF_CH) {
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
