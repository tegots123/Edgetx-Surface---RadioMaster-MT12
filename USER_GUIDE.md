# EdgeTX MT12 Surface user guide

How each part of EdgeTX MT12 Surface works, in detail. The [README](README.md) has the overview and a
picture of every screen; [CAR_FORK.md](CAR_FORK.md) has the developer notes.

> **Safety:** this is experimental firmware for a radio that controls a real vehicle. Test every
> build in the simulator and on the bench (wheels off the ground) before driving.

## Contents

- [Main screen](#main-screen)
- [Car Setup](#car-setup)
- [Car functions](#car-functions)
- [Track keys, knobs, quick adjust and racing mode](#track-keys-knobs-quick-adjust-and-racing-mode)
- [Track profiles](#track-profiles)
- [Laps, race timer and run summary](#laps-race-timer-and-run-summary)
- [Telemetry, battery and alarms](#telemetry-battery-and-alarms)
- [Aux channels and lights](#aux-channels-and-lights)
- [Models](#models)
- [Chassis Setup tool](#chassis-setup-tool-lua)
- [Companion and simulator](#companion-and-simulator-windows)
- [Other changes](#other-changes-from-edgetx)

---

## Main screen

Each model has a **car type**: Race, Bash, Crawler or Drift. The car type picks the
**Drive** page. The roller or PAGE keys switch between **Drive**, **Laps**, **Telemetry** and
**Channels**. ENTER on the Drive page opens **Quick adjust**.

**Pages per model.** CAR SETUP > Driver controls > **Pages** hides the pages a model doesn't
need (Laps on a basher, the Channels page on a car with nothing on its extra channels): the
roller and PAGE keys skip them and the dots at the top right show only the pages left. Their
settings stay. The Drive page always shows: it has the warnings and quick adjust, and racing
mode keeps it.

| Race | Bash |
|---|---|
| ![Race drive page](docs/car/drive-race.png) | ![Bash drive page](docs/car/drive-bash.png) |
| Big timer, last / best lap and difference to the lap target, steering and throttle trims, D/R, steering expo and brake %. | Big timer, car battery in big digits with cell count and volts per cell, trims. |
| **Crawler** | **Drift** |
| ![Crawler drive page](docs/car/drive-crawler.png) | ![Drift drive page](docs/car/drive-drift.png) |
| The car from above: the front wheels follow the steering channel, the rear wheels the 4WS channel (or a mix from the steering on another channel); then the channels picked for the Channels page, 4WS mode. | Gyro gain (and which gain is active) and steering expo in big digits, steering output. |

Top line on every page: model name, clock, car battery, link bars, radio battery and page dots.
A **warning** takes the top line while it lasts (car battery low, receiver supply low, a
temperature over the alarm; two warnings take turns), so a knob turned or a lap meanwhile never
hides it. Passing feedback (a trim key, a knob, a lap, a profile change, a baseline restored)
shows on a **strip over the bottom line** for 2 seconds.

| Laps | All laps | Telemetry |
|---|---|---|
| ![Laps page](docs/car/laps.png) | ![All laps](docs/car/all-laps.png) | ![Telemetry page](docs/car/telemetry-page.png) |
| Newest lap first, best lap inverted, difference to the target, best, average and the chassis setup in use. **ENTER**: mute/unmute lap voice, All laps, Set target = best, Run summary, Start/Reset race, Clear run. | Every lap of the run with the difference to the best lap and to the target. | Two temperatures, motor rpm, speed (\* = from rpm and gearing), current and capacity, with the highest values. A temperature over the alarm blinks. |

| Channels | Feedback strip | Warning |
|---|---|---|
| ![Channels page](docs/car/channels.png) | ![Feedback strip](docs/car/feedback-strip.png) | ![Warning](docs/car/warning.png) |
| The output channels you picked, with names, bars and %. | A trim switch, knob or lap shows its value on the bottom strip for 2 seconds. | The car battery low on the top line, while a knob's value shows on the strip. |
| **Launch armed** | **Warning on the crawler page** | |
| ![Launch armed](docs/car/launch-armed.png) | ![Warning, crawler](docs/car/warning-crawler.png) | |
| **LAUNCH** shows under the timer when launch control is armed, and blinks while it runs. | Every page keeps the warning on top. | |

**Channels page.** It shows the channels picked in CAR SETUP > **Channels page**, any of the
32 EdgeTX channels (CH1-6 to start with): up to 6 with room, 7 or 8 in closer rows, more in
screens of eight with a scroll bar that the **roller** scrolls through before it turns the page
(the PAGE keys turn the page at once). **ENTER** on the page always opens the picker. In the
picker ENTER shows or hides a channel; each line has the
channel's output live, so moving a stick or switch shows which channel it is, and the title
says which channels the RF module sends: ExpressLRS sends 16 (CH1-16), whatever EdgeTX mixes
on CH17-32 stays in the radio. The crawler's Drive page lists its steering channel (the one
set in CAR SETUP > Channels), then the same picked channels.

| Eight channels | More than eight | Picking the channels |
|---|---|---|
| ![Eight channels](docs/car/channels-8.png) | ![Twelve channels](docs/car/channels-more.png) | ![Channels page picker](docs/car/channels-pick.png) |
| Closer rows for 7 or 8 channels. | Screens of eight; the roller scrolls through them. | ON / -- per channel, live output, what the module sends. |

More on the main screen:
- **Big timer**: Timer 1, the lap running now, the whole run, or the race time left.
- Under the timer: LAUNCH, then the race state (READY, LAST LAP, FINISH), then the track
  profile (P1..P3), else the drive mode name.
- **Racing mode** (on a switch, or while the race timer runs): menus and page keys are locked.
  The model name shows inverted, and a key press says "RACING MODE LOCKED".
- Hold **ENTER while switching the radio on** to go straight to the model list.

---

## Car Setup

MDL > **CAR SETUP** (page 3) starts with the **car type**, then five groups:

| Group | Functions |
|---|---|
| **Steering & throttle** | Steering, Throttle, Neutral/idle, Launch, ABS, Traction |
| **Equipment** | 4WS, Dual ESC, Gyro, Brake mix, Tank mix, Lights, Aux channels, Show/hide |
| **Driver controls** | Track keys, Knobs, Quick adjust, Profiles, Racing mode, Pages, Channels page |
| **Race & runs** | Laps, Race timer, Telemetry, Safety |
| **Model tools** | Servos, Channels, Template, Setup wizard, Copy from model |

Each group line shows a summary (equipment in use, the profile you are editing, the lap target,
the setup wizard's progress). In a group each function shows what it does now on the right
(`standard` = unchanged, `ABS ON 12Hz`, `4WS CH3 Counter`), and the functions the car type
uses most come first: a crawler's Equipment starts with 4WS, Dual ESC and Lights, a drift car's
with Gyro; a race car's Driver controls start with Profiles and Quick adjust.

| CAR SETUP | Equipment | Model tools |
|---|---|---|
| ![Car Setup](docs/car/setup-hub.png) | ![Equipment](docs/car/group-equipment.png) | ![Model tools](docs/car/group-model-tools.png) |

**Equipment the car doesn't have** can leave the list: Equipment > **Show/hide** (last line)
sets each one shown or hidden, **Hide unused** (ENTER twice) hides everything not in use and
**Show all** brings the list back. Hidden equipment keeps its settings, and equipment in use
always shows ("in use" in Show/hide), so a template or a channel you set can't hide a working
function.

| Equipment with two hidden | Show / hide | Continue setup |
|---|---|---|
| ![Equipment, hidden items](docs/car/group-equipment-hidden.png) | ![Show or hide](docs/car/equipment-show-hide.png) | ![Continue setup](docs/car/setup-continue.png) |
| Tank mix and gyro hidden; the gyro still shows because it is in use. | Shown / hidden per item, "in use" can't be hidden. | The setup wizard left half way: **Continue setup** under the car type. |

ENTER opens the function's own screen, EXIT goes back. **Long ENTER** on a line or screen shows
its help. Screens that shape the outputs show a live preview on the right while you edit. A
line marked on the left differs from the default, and **Reset** (ENTER twice) at the end of a
screen puts that screen's own settings back to defaults (Steering resets the steering end points
it shows, not the servo's reverse or sub-trim, which belong to Servos). Rows that don't apply
are hidden (a channel set to OFF hides its settings).

| Steering | Throttle | Neutral / engine |
|---|---|---|
| ![Steering](docs/car/steering.png) | ![Throttle](docs/car/throttle.png) | ![Neutral and idle](docs/car/neutral-idle.png) |
| Dual rate, expo or a 5-point curve, end points, turn / return speed, second steering servo with Ackermann. | Forward/brake rate, full-throttle and full-brake points, expo or 5-point curves, punch, brake speed. | Neutral brake, idle up, engine cut. |
| **Launch** | **ABS** | **Traction** |
| ![Launch](docs/car/launch-profile.png) | ![ABS](docs/car/abs.png) | ![Traction, pulse](docs/car/traction.png) |
| Launch throttle, arm switch, hold with a power profile, ramp, trans brake. | Trigger point, release, pulse rate, duty, delay, only with the steering turned. | Pulse (cut in pulses) or Ramp (rise time). |
| **4WS** | **Dual ESC** | **Gyro** |
| ![4WS](docs/car/4ws.png) | ![Dual ESC](docs/car/dual-esc.png) | ![Gyro](docs/car/gyro.png) |
| Rear steering: front, counter, crab or rear, with a rate. | Front ESC: 4WD, front or rear, with a rate. | Two gains, the second on a switch. |
| **Brake mix** | **Tank mix** | **Lights** |
| ![Brake mix](docs/car/brake-mix.png) | ![Tank mix](docs/car/tank.png) | ![Lights](docs/car/lights.png) |
| Two brake channels, each with rate, delay and ABS on or off. | Left and right track (skid steer). | Front, rear, brake, reverse, turn signals, hazard; the car drawing shows what is on. |
| **Aux channels** | **Aux A1** | **Servos** |
| ![Aux channels](docs/car/aux-list.png) | ![Aux A1](docs/car/aux-channel.png) | ![Servo](docs/car/servo.png) |
| Four spare channels, with source and live output. | Switch, knob or trims; position, toggle or momentary; speed. | Reverse, sub-trim, end points, live output and a slow test sweep (never on a motor: throttle, front ESC, a tank's right track). |
| **Profiles** | **Telemetry** | **Race timer** |
| ![Profiles](docs/car/profiles.png) | ![Telemetry setup](docs/car/telemetry-setup.png) | ![Race timer](docs/car/race-timer.png) |
| Profile switch, active profile, what each differs in. | Temperature alarm, gearing for speed from rpm, what to speak. | Length, start, racing mode while it runs. |
| **Laps** | **Track keys** | **Knobs** |
| ![Laps setup](docs/car/laps-race.png) | ![Track keys](docs/car/track-keys.png) | ![Knobs](docs/car/knobs.png) |
| Lap target, big timer, voice, beeps, lap switch, shortest lap. | What each trim switch adjusts, and the feedback (beeps or voice). | What each knob sets, between a min and a max. |
| **Racing mode** | **Quick adjust** | **Safety** |
| ![Racing mode](docs/car/racing-mode.png) | ![Quick adjust setup](docs/car/quick-adjust-setup.png) | ![Safety](docs/car/safety.png) |
| Racing switch, and which trims and knobs it locks. | The six items of the Drive page's quick list. | Battery and receiver sensors, cells, alarms. |

| Servos list | Template | Help (long ENTER) |
|---|---|---|
| ![Servos](docs/car/servos.png) | ![Template](docs/car/template.png) | ![Help](docs/car/help.png) |
| Every channel's (all 32) reverse, sub-trim and end points; ENTER opens one. | Channel names and presets for the car type (ENTER twice). | Every line and screen explains itself. |

More screens: **Channels** (steering and throttle channel), **Pages** (which pages of the main
screen this model shows) and **Channels page** (which channels the main screen's Channels page
shows), see [Main screen](#main-screen); **Setup wizard** and **Copy from model** (see
[Models](#models)).

**Knob and trim markers.** When a knob controls a setting, its row shows **S1..S4** (inverted)
and the knob's live value; you can't edit that row while the knob is assigned, because the
knob decides the value. With knob **pickup**, a knob still waiting for the saved value shows
its tag in turn with the arrow (which way to turn). When a trim switch adjusts a setting, its
row shows **T1..T5**. On screens with per-profile settings, the title shows the profile you are
editing (P1..P3).

| Knob and trim tags | A knob waiting (pickup) |
|---|---|
| ![Knob and trim tags](docs/car/knob-trim-tags.png) | ![A knob waiting](docs/car/knob-pickup-row.png) |

All car settings are saved in the model file (User Data entry `car`). Only values that differ
from the default are written, switches by name like the rest of the model file, and profiles 2
and 3 only where they differ from profile 1. The space for them holds every setting at its
longest value in all three profiles, so nothing is ever left out. Models from the very first
car build kept the steering end points as car settings; they move to the steering servo's end
points (Servos) the first time the model loads, with the same travel. With default values the
car layer changes nothing in the outputs.

---

## Car functions

They run in the mixer, right before the output limits, on the steering and throttle channels
you pick (CH1 and CH2 by default).

**Trims stay trims.** Neutral, forward and brake are read from the trigger and wheel themselves,
not from the channel value, so a throttle or steering trim is never taken for a pulled trigger
(no creeping at the punch level, neutral brake and launch work with any trim). The channel's
value at rest (the trims) is kept as an offset: the functions shape the movement away from it.
If a channel doesn't move with its control (reversed inside a mix), the functions leave it alone.
Servo speed, brake speed and the traction ramp keep their timing at any packet rate, 1000 Hz
included.

**One function per channel.** Each function needs its own output channel. In CAR SETUP only
free channels can be picked. If a model file has two functions on one channel anyway (edited
by hand), the one that comes first keeps it (steering, throttle, 4WS, dual ESC, gyro, brake
mixes, second steering servo, tank, aux A1..A4, lights); the other is switched off and shows
**CHx busy**, and Companion's Car tab explains the clash. Lights are the exception: lights can
share a channel with each other, and the brightest wins.

| Function | What it does |
|---|---|
| **Steering** | Dual rate; expo, or a 5-point curve (output at 25, 50 and 75 % of the wheel, the same both ways); left/right end points; turn and return speed (time for a full sweep). |
| **Second steering servo** | One servo per front wheel: the second servo follows the steering with its own rate. **Ackermann** turns the outer wheel less (+ or - picks which side). |
| **Throttle shaping** | Forward and brake rate; *full forward at* / *full brake at* reach full output before the end of the trigger; expo or 5-point curves for forward and brake; **punch** makes the throttle jump to a set level as soon as it leaves neutral, while full trigger stays full. |
| **Brake speed** | The brake goes on no faster than the set time to full brake; it comes off at once. |
| **Neutral brake** | Drag brake while the trigger is at neutral, optionally on a switch. |
| **Idle up** | Raises the idle of a nitro engine, on a switch. |
| **Engine cut** | A switch holds the throttle at the cut position. |
| **Launch control** | Arm with a switch and hold the trigger at neutral (READY). Pull: the throttle holds at the launch value, or follows the **power profile** (power at 1/3, 2/3 and the end of the hold), then ramps up to the trigger. |
| **Trans brake** | Drag racing: while its switch is held the throttle stays at the hold position (neutral or some brake) whatever the trigger does. Let go with the trigger pulled and the launch starts. |
| **ABS** | Brake pulled past the trigger point: after the delay the brake pulses, letting off by the release amount at the pulse rate and duty. Optionally only while the steering is turned more than a set amount. |
| **Traction control** | *Pulse*: above the trigger point the throttle is cut in pulses. *Ramp*: the throttle can't rise from neutral to full faster than the rise time. |
| **4-wheel steering** | Rear steering channel follows the steering: front only, counter (tighter turns), crab (same way) or rear only, with a rear rate. |
| **Dual ESC** | Front ESC channel follows the throttle: 4WD, front only or rear only, with a front rate. |
| **Gyro gain** | Gain channel sends gain 1, or gain 2 while a switch is on. |
| **Brake mix** | The brake side of the trigger also goes to one or two more channels (separate brake servos, e.g. front brakes of a large-scale car), each with a rate (negative reverses it), a delay after the brake goes on, and the ABS pulses on or off. |
| **Tank mix** | Tracked and skid-steer vehicles: the throttle channel drives the left side and another channel the right; the wheel turns them in opposite directions, on the spot at neutral. |
| **Aux channels** | See [Aux channels and lights](#aux-channels-and-lights). |
| **Lights** | See [Aux channels and lights](#aux-channels-and-lights). |

| Steering curve | Throttle curve | Trans brake |
|---|---|---|
| ![Steering curve](docs/car/steering-curve.png) | ![Throttle curve](docs/car/throttle-curve.png) | ![Trans brake](docs/car/trans-brake.png) |

---

## Track keys, knobs, quick adjust and racing mode

- **Track keys**: each trim switch (T1..T5) can adjust a car setting while driving instead of
  trimming: steering D/R or expo, forward rate, brake rate, punch, neutral brake, ABS on/off,
  traction on/off, gyro gain, 4WS mode, ESC mode, lap target. A trim can also be the **Lap**
  key, step the **Profile**, move an aux channel (**Aux 1..4**) or **Speak** the telemetry.
  **Feedback**: beeps (a beep per step, on/off tones, mode = that many beeps) or voice (also
  says the value once the key is still; `/SOUNDS/<lang>/car/abs_on.wav` etc. are played if you
  add them).
- **Knobs** (CAR SETUP > Driver controls > Knobs): each pot gets one job. Only inputs that are
  pots or sliders can be knobs and only those are listed (on the MT12: S1 and S2), and two
  knobs can't share a job. **Turn a knob and its line is picked** (a turn of more than 5 %;
  not while you edit a value), so you don't have to look for it; the Racing mode screen does
  the same with the knob lock lines.
  - **ST D/R, ST expo, Fwd rate, Brake rate** are set up on EdgeTX's own inputs, as you would
    on MDL > Inputs by hand: the knob becomes the steering input's **weight** (D/R) or
    **expo**, or the weight of the throttle input's forward or brake line (the throttle input
    is split into a line for each side of the trigger for that, and joined again when both
    are plain). Anyone who knows EdgeTX sees it on the Inputs page; nobody else has to.
    The whole knob travel counts, -100 % to +100 %, as in EdgeTX: **at the middle the weight
    is 0 % (no steering or throttle), below the middle it is negative and the steering or
    throttle reverses**; the Knobs screen shows the value and REVERSED. A knob you set on the
    Inputs page by hand shows on the Knobs page too. While a knob has one of these jobs, the
    car's own setting behind it (Steering > Dual rate, Expo; Throttle > Fwd rate, Brake rate)
    stays neutral, so the knob alone decides; its row shows S1/S2 and the knob's value. Taking
    the job off gives the input its own weight or expo back. Min, Max, pickup and baselines
    don't apply to these.
  - **The other jobs are car functions**: punch, neutral brake, gyro gain, 4WS rate, ESC rate,
    ABS release, traction cut, set live between the knob's **Min** and **Max**.

  A trim switch on a setting a knob controls says **KNOB S1**. A trim or knob on a setting
  that does nothing as the car is set says why instead of a value: **5-PT ON** (steering or
  throttle expo while the 5-point curve is in use), **NO CH** (4WS or ESC mode, gyro gain
  without its channel), **CH BUSY**, **NO SWITCH** (gyro gain 2), **ABS OFF**, **TC OFF**,
  **RAMP ON** / **PULSE ON** (the other traction mode's values).
- **Knob pickup** (CAR SETUP > Knobs > Pickup), for the car-function knobs. Off: the knob
  decides the value at once, as soon as it is assigned. On: after loading the model, changing the profile, restoring a
  baseline or racing mode letting the knob go, the **saved value stays** until the knob
  reaches it. Turning the knob shows the saved value and an arrow on the bottom strip
  (`Gyro gain 80% ->`: turn it up); once the knob gets there (or passes it) it takes over,
  and the value you leave it at is saved with the model. A saved value the knob's Min..Max
  can't reach is picked up at the knob's end. The Knobs screen shows the knob's position with
  a mark where it picks up, and on the Pickup line which knobs still wait. After **Restore
  baseline** every knob holds the restored value the same way, with Pickup on or off (see
  [Track profiles](#track-profiles)).
- **Quick adjust**: ENTER on the Drive page opens a short list of the settings you change most
  at the track; EXIT goes back to driving. Pick six items in CAR SETUP > Quick adjust, or leave
  them empty and the list follows the car type. **Gyro G1/G2** (first on a drift car) edits the
  gyro gain in use: G2 while the gain switch is on, G1 otherwise, so a change always acts at
  once (*Gyro gain 1* and *Gyro gain 2* can also be picked, to edit one gain whatever the
  switch). An item that does nothing as the car is set is left out until it does: steering expo while the 5-point curve is in use, 4WS or ESC mode
  without its channel, gyro gain without the gyro channel, ABS release with ABS off, traction
  values with traction off or in the other mode, launch throttle without a way to arm it.
  The list ends with **Restore baseline** (with the number of settings changed since, when the
  profile has a baseline) and **Save baseline** (see [Track profiles](#track-profiles)).
- **Racing mode**: on its switch (or while the race timer runs, if set) the menus and pages
  lock. A menu, a popup menu or a Lua tool that is open when racing mode comes on closes, back
  to the Drive page (the run summary after a race stays). You choose which trims and knobs it
  locks too: a knob left free (for example S1 on steering D/R) keeps working while racing, a
  locked knob holds the value it had. A trim set as the Lap key is never locked.

| Quick adjust | Quick adjust, crawler | Knob pickup |
|---|---|---|
| ![Quick adjust](docs/car/quick-adjust.png) | ![Quick adjust, crawler](docs/car/quick-adjust-crawler.png) | ![Knob pickup](docs/car/knob-pickup-drive.png) |
| **Knobs: a knob waiting** | **Knobs: pickup** | **S2 on the steering input** |
| ![Knob waiting](docs/car/knobs-pickup.png) | ![Pickup per knob](docs/car/knobs-pickup-list.png) | ![S2 is the steering input's weight](docs/car/knobs-input.png) |
| **Below the middle: reversed** | **Steering with S2 on the input** | **Turning S2** |
| ![The knob below the middle](docs/car/knobs-reversed.png) | ![Dual rate set by S2](docs/car/steering-knob-input.png) | ![S2 on the strip](docs/car/knob-input-drive.png) |

---

## Track profiles

Three profiles per model (dry, wet, practice...), each with its own steering, throttle, brake,
ABS, traction, gyro gains and lap target. Everything else (channels, lights, aux...) is shared.

- **Switch**: its position picks P1, P2 or P3 (a 2-position switch picks P1 or P2). Without a
  switch, pick the profile in CAR SETUP > Profiles, or with a trim set to **Profile**.
- Every screen edits the profile in use; the title of those screens and the Drive page show it.
- P2 and P3 start as copies of P1 and follow P1 until you change them; **Same as P1** puts a
  profile back. The Profiles screen counts how many settings each one changes.
- A **template** only changes what it sets (channels, 4WS, ESC, gyro, brake mix, neutral brake,
  lap voice): P2 and P3 keep every value they have of their own.
- **Baseline**: each profile can keep a known-good tuning. **Save baseline** (CAR SETUP >
  Profiles, or the end of quick adjust; ENTER twice) stores the profile's tuning now, with the
  date and time; **Restore baseline** brings all of it back in one go after a day of
  experiments, and shows how many settings changed since. The baseline line says which profile
  it belongs to and when it was saved (`P2 16 Dec 14:32`). It holds the tuning only: servo
  direction, centre (sub-trim) and travel (end points) are calibration and stay as they are, as
  do channels and alarms. Restoring P1's baseline also brings back P2 and P3 where they
  followed P1. The baselines are saved with the model.
- **Baselines and knobs**: a baseline holds the values the car uses. Where a knob sets a value
  (Pickup off: the knob decides), Save baseline takes the knob's value, not the saved one it
  overrides. Restore baseline brings knob-set values back too and **holds** them until the
  knob reaches them, with Pickup on or off: the car uses the baseline at once, and turning the
  knob shows the value and the way to turn (`Brake rate 80% <-`); once the knob gets there it
  takes over again. The changes count compares the baseline with what the car uses now, so a
  knob turned away afterwards shows as a change. Changing the profile ends the hold.

| Profiles | Steering in P2 | Drive page in P2 |
|---|---|---|
| ![Profiles](docs/car/profiles.png) | ![Steering, P2](docs/car/steering-p2.png) | ![Drive page, P2](docs/car/drive-profile.png) |
| **Baseline of P2** | **Restore in quick adjust** | **Restored** |
| ![Profile baseline](docs/car/profiles-baseline.png) | ![Restore, sure?](docs/car/baseline-sure.png) | ![Baseline restored](docs/car/baseline-restored.png) |

---

## Laps, race timer and run summary

**Where laps come from** (CAR SETUP > Race & runs > Laps > **Lap source**). The EasyLap
trackside (the laptop program and the XIAO ESP32 sketches) is the
[EZLap](https://github.com/tegots123/Radiomaster-MT12-EZLap-Telemetry) project; its options A
and B send the laps by ELRS telemetry, option C through the AUX port.

- **Telemetry**: EasyLap text from a trackside ELRS receiver (`EZ WAIT`, `L0 START`,
  `L12 23.456` in the CRSF flight-mode sensor, FM). With ELRS on both modules, telemetry from the
  external (trackside) module is ignored, so car voltage and link quality come from the car, and
  lap text is only taken from the trackside module.
- **AUX port**: the same texts from an ESP32 next to the radio (the EZLap bridge, which hears the
  trackside over ESP-NOW), as `EZ <text>` lines at 115200 baud. Plug it into the radio's **AUX
  socket** (the 3-pin S/+/− socket on the side) like a servo: its TX pin to **S** (a 1 kΩ
  resistor in the wire protects both ends), **5V** to **+** (the socket gives 5 V, so the ESP32
  needs no USB power; don't use both) and **GND** to **−**. SYS > HARDWARE > **AUX socket** must
  be **Laps**, the default. The radio reads the socket itself (no Lua script; delete
  `ezlap.lua`), and a line only counts when it arrives
  twice in a row (the ESP32 sends each line 4 times a second), so a damaged line never makes a
  lap. The internal AUX1 header works too (SYS > Hardware > Serial port: **AUX1 = LUA**). The
  car's own ELRS link keeps all its telemetry. When the ESP32 hears no trackside (`EZ NOLINK`), the Laps page says **NO TRACKSIDE** (or **NO LINK** under
  the laps of the run) and the Drive page shows **NO LINK** in its lap block.
- **Lap button**: a lap switch (on the same screen) or a trim set to **Lap** marks each lap. The
  first press starts the run; presses closer than the *shortest lap* are ignored. With an
  EasyLap source picked, a press only says where the laps come from.
- **Auto** (the default): all of them. The AUX port comes first: while AUX lap text came in the
  last 3 s, the FM text is only noted, and a lap that arrives on both links counts once.

**Input** on the same screen shows what came in last (`AUX L12 23.456`, `AUX: no trackside`,
`AUX: bad signal` = something on the socket but no EasyLap line, `AUX: nothing`, `AUX socket:
Servo` or `Off` = the socket is set to something else, `FM EZ WAIT`...).
The AUX1 header is only read with the AUX port as a source (Auto or AUX port); with Telemetry or
Lap button a Lua script can use it.

**SYS > HARDWARE > AUX socket** says what the 3-pin socket on the side does: **Laps** (the
default) reads EasyLap lines; **Servo** lets the servo tools in SYS > TOOLS (PWM output) drive it;
**Off** leaves it alone. Opening PWM output with the socket on Laps or Off says so, and ENTER
switches it to Servo. Even on Servo, the tool won't drive the socket while something sends on it
(a lap receiver left plugged in). Lap messages lost on
the way are noticed from the lap numbers: the Laps page shows **N MISSED** and the average uses
the laps received.

- Laps show on the Drive and Laps pages (up to 80 per run) with best, average and the difference
  to a lap target. Laps over 100 s (crawler courses) show as m:ss.t.
- Laps are spoken (or the difference to the target), with optional beeps; mute from the Laps page.
- Every lap is logged to `/LOGS/ezlap.csv`: date and time, model, lap, ms, car battery volts and
  the **chassis setup** in use (from the Chassis Setup tool).

**Race timer** (CAR SETUP > Race timer): a count-down for heats and finals, 15 s steps up to an
hour. It starts on the first throttle (on the main screen only), at the start line (EasyLap start
or the first lap press), or by a switch; Laps > ENTER also starts and resets it. It calls each
minute, 30 s and the last 10 s. At time up you finish the lap you are on (**LAST LAP**); then the
race is over (**FINISH**) and the **run summary** shows. Racing mode can be on while it runs.

**Run summary**: laps (and lost ones), run time, best lap, average, lowest battery, highest
temperature and top speed, with the chassis setup. Every run is logged to `/LOGS/carruns.csv`.

| Race timer running | Time up | Run summary |
|---|---|---|
| ![Race timer](docs/car/drive-race-timer.png) | ![Time up](docs/car/time-up.png) | ![Run summary](docs/car/run-summary.png) |
| **Laps after a heat** | **Lap key, no laps yet** | **Long laps** |
| ![Laps after a heat](docs/car/laps-after-race.png) | ![Lap key](docs/car/laps-lapkey.png) | ![Long laps](docs/car/laps-long.png) |

---

## Telemetry, battery and alarms

- **Telemetry page**: the first two temperature sensors (ESC and motor), motor rpm, speed,
  current and capacity, with the highest values since the model was loaded. Without a speed
  sensor, speed comes from the motor rpm with the **final drive ratio** and **tyre diameter**
  (CAR SETUP > Telemetry; *motor poles* for a sensor that sends eRPM).
- **Temperature alarm**: a temperature over the limit beeps, vibrates, shows "EscT HOT 92C"
  on the top line while it stays hot, says it, and repeats every 10 s.
- **Speak**: a switch (or a trim set to Speak) says the items you choose: battery, cell voltage,
  temperature, speed, last lap.
- **Spoken messages**: with the EdgeTX MT12 Surface SD card the radio says "ABS on", "traction off",
  "race start", "last lap", "race over", "best lap", "launch ready", "profile two", "racing
  mode on", "car battery low", "receiver battery low" and "temperature high" (English, from
  `/SOUNDS/en/car/`). Without those files it beeps as before; CAR SETUP > Telemetry turns them
  off and shows how many are on the card.
- **Battery sensor** (CAR SETUP > Safety): the sensor that reads the car battery, RxBt unless
  you pick another. Depending on the receiver, RxBt can be the main pack or the receiver's own
  supply (a steady 6 V or 7.4 V); then pick the sensor that reads the pack.
- **Cell count**: *Auto* counts Li cells (LiPo, LiHV, LiFe) when the battery is connected, only
  if the reading fits a pack (3.30–4.35 V per cell). Otherwise Safety shows **cells?** and there
  is no cell alarm until you set 1S..8S (also for NiMH).
- **Cell alarm** in volts per cell ("BATT LOW 3.41V/cell" on the top line after 2 seconds
  under it, with a beep and voice every 15 seconds), and a **receiver supply alarm** for the
  BEC ("RX BATT LOW 4.50V"). Warnings stay on the top line while the reading is low (and 3
  seconds after); feedback from trims, knobs and laps uses the bottom strip, so it never covers
  a warning.

---

## Aux channels and lights

**Aux channels A1..A4** drive spare channels: a winch, a two-speed gearbox, a horn, a servo-
switched accessory. Each has a channel, a **source** (a switch, a knob, or the trims set to
Aux 1..4), a **mode** and three positions:

- *Position*: switch up / middle / down = position 1 / 2 / 3 (a 2-position switch uses 1 and 3);
  a knob goes from position 1 through 2 to 3; trims step through them.
- *Toggle*: each flip of the switch (or trim press) swaps positions 1 and 3 — a button that
  turns something on and off.
- *Momentary*: position 3 while the switch is away from up (horn, winch while pressed).
- *Speed*: the time to move end to end (slow doors, ramps, gearbox servos).

**Lights**, each on its channel (lights can share one):
- **Front** and **rear**: on by their switch (none = always on), **steady or blinking**; with
  *Blink: Switch* they blink only while the blink switch is on. The rear light has a level, so
  a dim tail light and the brake light can share one channel (bright when braking).
- **Brake**: on while braking. **Reverse**: on while reversing; *Brake x2* follows an ESC that
  reverses on the second push after neutral, *Direct* a forward/reverse ESC.
- **Turn signals**: blink while the wheel is turned past the set point (and their switch, if
  set, is on). **Hazard**: a switch blinks both.
- **Blink time** and the channel values for **on** and **off** fit LED controllers and switches.

| Lights (more) | Aux A2, momentary | Tank mix |
|---|---|---|
| ![Lights, more rows](docs/car/lights-2.png) | ![Aux momentary](docs/car/aux-momentary.png) | ![Tank mix](docs/car/tank.png) |

---

## Models

- **Create model** asks the car type, applies its template (main screen, channel names,
  presets such as 4WS on CH3 for a crawler or a gyro on CH3 for a drift car), then starts the
  **setup wizard**: receiver, steering direction, centre and end points, throttle direction,
  ESC calibration and failsafe, one step per screen with the roller.
- **Receiver** (the first step): as soon as the radio gets the receiver's telemetry the step
  says *Receiver connected* with the link quality, verifies itself and moves on (the step is
  also verified by itself whenever the receiver connects, wizard open or not). Not seen yet:
  switch the car on. Not bound: power the receiver on and off 3 times (its LED blinks twice),
  then **Bind** (ExpressLRS 3.4 or later binds from this screen; otherwise bind in Model setup
  or the ExpressLRS Lua), or give the radio and the receiver the same binding phrase. With
  telemetry off (ExpressLRS Telem Ratio Off) the radio can't see the receiver: pick **Wheels
  move** once the wheels respond. While the radio sees no receiver (and you didn't confirm it),
  the steering, throttle and ESC steps show **NO RECEIVER** in the title: the wheels can't move
  yet.
- The wizard **remembers each step**: *pending*, *configured* (set but not checked, such
  as a channel just reversed: the step asks again) or *verified* (you saw it work). EXIT
  ("later") keeps everything; CAR SETUP then shows **Continue setup** under the car type, and
  CAR SETUP > Model tools > **Setup wizard** lists the steps with their state, the cursor on the
  first one to do (ENTER does it, then the next ones still to do). **Start over** (ENTER twice)
  makes every step pending again without touching the settings.
- A verified step stays verified only while what it checked stays the same. Change it later,
  wherever (Servos, the Steering screen's end points, the Outputs page, Companion, or another
  steering or throttle channel in Channels), and the step is *configured* again, with
  **Continue setup** offered: a new sub-trim undoes the centre check; reversing the steering
  undoes its direction and end points (the centre too if it has a sub-trim); a throttle end
  point undoes the ESC calibration; the throttle's PPM centre or sub-trim, or the radio's own
  failsafe for the throttle channel, undo the failsafe check; another RF module or receiver
  number in Model setup undoes the receiver step. Trims and car settings are not calibration
  and change nothing here. After binding another receiver, check the failsafe again.
- **Failsafe check** (wheels up, motor on): *Check now*, then pull a little throttle and hold
  it so the wheels spin. After 3 seconds the radio **cuts the signal for 5 seconds**: the RF
  module powers down, as with Internal RF OFF, but the radio and the wizard stay on and the
  model is not changed. The wheels must stop. The wizard checks that the receiver really lost
  the link and that you held some throttle (with neither, the check shows nothing and it says
  so). The signal comes back **only with the trigger at neutral** (*let go of the trigger*), so
  the car can't drive off when the link returns; then, with the receiver connected again, it
  asks whether the wheels stopped. *No* explains where to set the failsafe (the receiver's web
  page or the ExpressLRS Lua), then *Check again*; *Later* leaves it pending. EXIT during the
  check ends it (the signal back at neutral), and whatever happens the signal is off for 15
  seconds at most. Left during the check, the Drive page's top line says *NO SIGNAL (CHECK)*,
  then *LET GO OF THE TRIGGER*. The check needs the receiver: until the radio sees it (or you
  confirmed it with Wheels move), the step offers *Receiver* instead.
- **Copy from model** (CAR SETUP > Model tools): copies another model's car type and car
  settings (not its servo reverse, sub-trim, end points or mixes). The setup checks were the
  other car's, so this model's setup wizard steps start over as pending and CAR SETUP offers
  **Continue setup**: check this car's receiver, steering, throttle, ESC and failsafe.
- The **model list** shows each model's car type on the right (RACE / BASH / CRAWL / DRIFT).
  ENTER > **Sort by car type** groups the models and keeps their order within each type.
- The model menu is reordered for cars: Select, Setup, **Car Setup**, Drive modes, Telemetry,
  Display, then Inputs, Mixes, Outputs, Curves, Logical switches, Special functions, Scripts.

| Wizard start | Receiver: not seen yet | Receiver connected |
|---|---|---|
| ![Wizard 1](docs/car/wizard-1.png) | ![Wizard, receiver](docs/car/wizard-2.png) | ![Wizard, receiver connected](docs/car/wizard-2-ok.png) |
| **Centre the steering** | **No receiver** | **Failsafe: a little throttle** |
| ![Wizard, centre](docs/car/wizard-4.png) | ![Wizard, no receiver](docs/car/wizard-3-norx.png) | ![Wizard, hold a little throttle](docs/car/wizard-9-arm.png) |
| **Failsafe: no signal** | **Let go of the trigger** | **Did the wheels stop?** |
| ![Wizard, no signal](docs/car/wizard-9-off.png) | ![Wizard, let go](docs/car/wizard-9-return.png) | ![Wizard, question](docs/car/wizard-9-question.png) |
| **They didn't** | **Coming back later** | **Drive page during the check** |
| ![Wizard, set the failsafe](docs/car/wizard-9-fix.png) | ![Wizard, steps and states](docs/car/wizard-overview.png) | ![Drive page, no signal](docs/car/nosignal-drive.png) |

---

## Chassis Setup tool (Lua)

`SYS > TOOLS > Chassis Setup` (`sdcard/SCRIPTS/TOOLS/ChassisSetup.lua`) keeps chassis setup
sheets per model in `/CARSETUP/<model name>.yml`. It is created from a template if a model has
none.

- **Current setup**: every adjustable value (caster, camber, toe, droop, ride height, shock oil,
  pistons, springs, tyres, wheel size and more), front and rear, edited with ENTER.
- **Setups**: several setups per car with date and the best lap on each. ENTER makes a setup
  current, long ENTER copies it. The radio logs the current setup with each lap, so the best
  lap per setup stays right after you switch setups.
- **History**: every change, with the average lap time before and after it.
- **Gearing**: final drive ratio and rollout from spur, pinion, internal ratio and tyre diameter.
- **Pinion table**: FDR and rollout for nearby pinions.
- **Lap graph**: lap times of the last run, plus the car battery per lap when it was logged.
- **Params**: what can be adjusted (side, step, min, max). Names, option lists and track notes
  are edited on the PC.

---

## Companion and simulator (Windows)

The *MT12 Surface Windows Companion* workflow builds `companion-mt12-surface-windows-<version>.exe`. It
installs as **"EdgeTX Companion <version> MT12 Surface"**, next to a regular Companion, and includes the
MT12 car simulator.

The model editor has a **Car** tab: the car type and every car setting in the same groups and
sections as CAR SETUP on the radio (with Show / hide and knob pickup), each with an
explanation, switch and source pickers, a *Reset to defaults* button per section, warnings for
channel clashes, and the same previews as the radio (steering and throttle curves, ABS,
traction and launch over time). It edits profile 1; profiles 2 and 3, the baselines and the
setup wizard's progress are kept as they are.

---

## Other changes from EdgeTX

- **Throttle warning** is always on, also for a held brake/reverse, and the setting is shown
  locked.
- **Wording** for surface radios: "Drive" instead of "Flight", "Startup checks" instead of
  "Pre-start checks".
- PAGE UP in the model menu wraps to the last page.
- Everything in the fork sits behind the `CAR_FORK` build option. It is on for the MT12 and absent
  on every other radio, so EdgeTX for other radios is unchanged.

