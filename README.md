# edgetx-car

**EdgeTX for RC cars, on the RadioMaster MT12.**

edgetx-car is a fork of [EdgeTX](https://github.com/EdgeTX/edgetx) that turns the MT12 into a
car radio. On-road, off-road, crawling, drifting, drag and bashing all get screens, menus and
functions built for driving, not flying. The car functions that other car radios sell as named
features are built in: ABS, traction control, launch control with trans brake, 4-wheel steering,
dual steering servos, dual ESC, gyro gain, brake mixing, tank mixing, aux channels and lights.
So are lap timing (EasyLap or a lap key), a race timer, track profiles, a telemetry page,
chassis setup sheets and a Windows Companion with the car simulator.

> **Safety:** this is experimental firmware for a radio that controls a real vehicle. It has not
> been tested on a real car yet. Test every build in the simulator, then on the bench with the
> wheels off the ground, before driving.

> **Base:** the fork follows EdgeTX `main` (the 3.1 development line), not the stable 2.12
> release. A weekly check brings EdgeTX's changes in as a pull request (see
> [Keeping up with EdgeTX](#keeping-up-with-edgetx)).

Every picture below was drawn by the firmware itself during the automated tests (MT12 screen,
128 x 64, shown 3x).

---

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
- [Installing](#installing)
- [Keeping up with EdgeTX](#keeping-up-with-edgetx)
- [Building and testing](#building-and-testing)
- [Status](#status)

---

## Main screen

Each model has a **car type**: Race, Bash, Crawler or Drift. The car type picks the
**Drive** page. The roller or PAGE keys switch between **Drive**, **Laps**, **Telemetry** and
**Channels**. ENTER on the Drive page opens **Quick adjust**.

| Race | Bash |
|---|---|
| ![Race drive page](docs/car/drive-race.png) | ![Bash drive page](docs/car/drive-bash.png) |
| Big timer, last / best lap and difference to the lap target, steering and throttle trims, D/R, steering expo and brake %. | Big timer, car battery in big digits with cell count and volts per cell, trims. |
| **Crawler** | **Drift** |
| ![Crawler drive page](docs/car/drive-crawler.png) | ![Drift drive page](docs/car/drive-drift.png) |
| The car from above with the front and rear wheels turning with the steering outputs, all channels, 4WS mode. | Gyro gain (and which gain is active) and steering expo in big digits, steering output. |

Top line on every page: model name, clock, car battery, link bars, radio battery and page dots.

| Laps | All laps | Telemetry |
|---|---|---|
| ![Laps page](docs/car/laps.png) | ![All laps](docs/car/all-laps.png) | ![Telemetry page](docs/car/telemetry-page.png) |
| Newest lap first, best lap inverted, difference to the target, best, average and the chassis setup in use. **ENTER**: mute/unmute lap voice, All laps, Set target = best, Run summary, Start/Reset race, Clear run. | Every lap of the run with the difference to the best lap and to the target. | Two temperatures, motor rpm, speed (\* = from rpm and gearing), current and capacity, with the highest values. A temperature over the alarm blinks. |

| Channels | Track key popup | Launch armed |
|---|---|---|
| ![Channels page](docs/car/channels.png) | ![Track key popup](docs/car/track-key-popup.png) | ![Launch armed](docs/car/launch-armed.png) |
| Output channels with names, bars and %. | A trim switch, knob or alarm shows its new value in large text for 2 seconds. | **LAUNCH** shows under the timer when launch control is armed, and blinks while it runs. |

More on the main screen:
- **Big timer**: Timer 1, the lap running now, the whole run, or the race time left.
- Under the timer: LAUNCH, then the race state (READY, LAST LAP, FINISH), then the track
  profile (P1..P3), else the drive mode name.
- **Racing mode** (on a switch, or while the race timer runs): menus and page keys are locked.
  The model name shows inverted, and a key press says "RACING MODE LOCKED".
- Hold **ENTER while switching the radio on** to go straight to the model list.

---

## Car Setup

MDL > **CAR SETUP** (page 3) is a list of the car functions, each with what it does now on the
right (`standard` = unchanged, `ABS ON 12Hz`, `4WS CH3 Counter`). The list starts with what the
car type uses most: a race car starts with Steering, Throttle, Profiles and Laps; a crawler
with Steering, 4WS, Lights and Aux; a drift car with Gyro.

| Race | Crawler | Drift |
|---|---|---|
| ![Car Setup, race](docs/car/setup-race.png) | ![Car Setup, crawler](docs/car/setup-crawler.png) | ![Car Setup, drift](docs/car/setup-drift.png) |

ENTER opens the function's own screen, EXIT goes back. **Long ENTER** on a line or screen shows
its help. Screens that shape the outputs show a live preview on the right while you edit. A
line marked on the left differs from the default, and **Reset** (ENTER twice) at the end of a
screen puts that screen back to defaults. Rows that don't apply are hidden (a channel set to OFF
hides its settings).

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
| Four spare channels, with source and live output. | Switch, knob or trims; position, toggle or momentary; speed. | Reverse, sub-trim, end points, live output and a slow test sweep. |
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
| Every channel's reverse, sub-trim and end points; ENTER opens one. | Channel names and presets for the car type (ENTER twice). | Every line and screen explains itself. |

More screens: **Channels** (steering and throttle channel), **Setup wizard** and **Copy from
model** (see [Models](#models)).

**Knob and trim markers.** When a knob controls a setting, its row shows **S1..S4** (inverted)
and the knob's live value; you can't edit that row while the knob is assigned, because the
knob decides the value. When a trim switch adjusts a setting, its row shows **T1..T5**. On
screens with per-profile settings, the title shows the profile you are editing (P1..P3).

![Knob and trim tags](docs/car/knob-trim-tags.png)

All car settings are saved in the model file (User Data entry `car`). Only values that differ
from the default are written, switches by name like the rest of the model file, and profiles 2
and 3 only where they differ from profile 1. With default values the car layer changes nothing
in the outputs.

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
- **Knobs**: each pot can set forward rate, brake rate, punch, neutral brake, gyro gain, 4WS
  rate, ESC rate, ABS release, traction cut, steering D/R or steering expo, between a min and
  a max. Only inputs that are pots or sliders can be knobs (on the MT12: S1 and S2). Two knobs
  can't share a function; a trim switch on a setting a knob controls says **KNOB S1**.
- **Quick adjust**: ENTER on the Drive page opens a short list of the settings you change most
  at the track; EXIT goes back to driving. Pick six items in CAR SETUP > Quick adjust, or leave
  them empty and the list follows the car type.
- **Racing mode**: on its switch (or while the race timer runs, if set) the menus and pages
  lock. You choose which trims and knobs it locks too: a knob left free (for example S1 on
  steering D/R) keeps working while racing, a locked knob holds the value it had. A trim set
  as the Lap key is never locked.

| Quick adjust | Quick adjust, crawler |
|---|---|
| ![Quick adjust](docs/car/quick-adjust.png) | ![Quick adjust, crawler](docs/car/quick-adjust-crawler.png) |

---

## Track profiles

Three profiles per model (dry, wet, practice...), each with its own steering, throttle, brake,
ABS, traction, gyro gains and lap target. Everything else (channels, lights, aux...) is shared.

- **Switch**: its position picks P1, P2 or P3 (a 2-position switch picks P1 or P2). Without a
  switch, pick the profile in CAR SETUP > Profiles, or with a trim set to **Profile**.
- Every screen edits the profile in use; the title of those screens and the Drive page show it.
- P2 and P3 start as copies of P1 and follow P1 until you change them; **Same as P1** puts a
  profile back. The Profiles screen counts how many settings each one changes.

| Profiles | Steering in P2 | Drive page in P2 |
|---|---|---|
| ![Profiles](docs/car/profiles.png) | ![Steering, P2](docs/car/steering-p2.png) | ![Drive page, P2](docs/car/drive-profile.png) |

---

## Laps, race timer and run summary

**Laps from EasyLap** (no Lua script needed): the firmware reads the trackside text (`EZ WAIT`,
`L0 START`, `L12 23.456`) from the CRSF flight-mode sensor. With ELRS on both modules, telemetry
from the external (trackside) module is ignored, so car voltage and link quality come from the
car, and lap text is only taken from the trackside module. Lap messages lost on the way are
noticed from the lap numbers: the Laps page shows **N MISSED** and the average uses the laps
received.

**Laps without EasyLap**: a lap switch (CAR SETUP > Laps) or a trim set to **Lap** marks each
lap. The first press starts the run; presses closer than the *shortest lap* are ignored. EasyLap
and the lap key can both be set; use whichever the track has.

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
- **Temperature alarm**: a temperature over the limit beeps, vibrates, shows "EscT HOT 92C",
  says it, and repeats every 10 s.
- **Speak**: a switch (or a trim set to Speak) says the items you choose: battery, cell voltage,
  temperature, speed, last lap.
- **Spoken messages**: with the edgetx-car SD card the radio says "ABS on", "traction off",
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
- **Cell alarm** in volts per cell ("CAR BATT LOW" after 2 seconds under it, every 15 seconds),
  and a **receiver supply alarm** for the BEC ("RX BATT LOW").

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
  **setup wizard**: steering direction, centre and end points, throttle direction, ESC
  calibration and failsafe, one step per screen with the roller.
- **Copy from model** (CAR SETUP): copies another model's car type and car settings.
- The **model list** shows each model's car type on the right (RACE / BASH / CRAWL / DRIFT).
  ENTER > **Sort by car type** groups the models and keeps their order within each type.
- The model menu is reordered for cars: Select, Setup, **Car Setup**, Drive modes, Telemetry,
  Display, then Inputs, Mixes, Outputs, Curves, Logical switches, Special functions, Scripts.

| Wizard start | Centre the steering | Left end |
|---|---|---|
| ![Wizard 1](docs/car/wizard-1.png) | ![Wizard 3](docs/car/wizard-3.png) | ![Wizard 4](docs/car/wizard-4.png) |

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

The *edgetx-car Windows Companion* workflow builds `companion-car-windows-<version>.exe`. It
installs as **"EdgeTX Companion <version> Car"**, next to a regular Companion, and includes the
MT12 car simulator.

The model editor has a **Car** tab: the car type and every car setting in the same sections as
CAR SETUP on the radio, each with an explanation, switch and source pickers, a *Reset to
defaults* button per section, warnings for channel clashes, and the same previews as the radio
(steering and throttle curves, ABS, traction and launch over time). It edits profile 1; profiles
2 and 3 are kept as they are.

---

## Other changes from EdgeTX

- **Throttle warning** is always on, also for a held brake/reverse, and the setting is shown
  locked.
- **Wording** for surface radios: "Drive" instead of "Flight", "Startup checks" instead of
  "Pre-start checks".
- PAGE UP in the model menu wraps to the last page.
- Everything in the fork sits behind the `CAR_FORK` build option. It is on for the MT12 and absent
  on every other radio, so EdgeTX for other radios is unchanged.

---

## Installing

Take the files from a release (Releases, when there is one), or from the newest green
*edgetx-car release* run in the **Actions** tab (Run workflow makes a test build):
`edgetx-car-mt12-<...>.bin` (firmware), `edgetx-car-sdcard-en.zip` (SD card) and
`companion-car-windows-<version>.exe` (Companion with the simulator).

1. Back up your SD card (models in `/MODELS`, radio settings in `/RADIO`).
2. **SD card**: unzip `edgetx-car-sdcard-en.zip` onto the card (FAT32), over the old files. It
   has EdgeTX's files for the MT12, the English voice pack with the car messages, the Chassis
   Setup tool and the `/CARSETUP` folder. Remove an old `ezlap.lua` if you used it: the
   firmware does EasyLap itself now.
3. Optional: put your chassis setup sheets in `/CARSETUP/<model name>.yml`.
4. **Firmware**: flash the `.bin` with EdgeTX Buddy, or copy it to `/FIRMWARE` on the SD card
   and flash it from the bootloader.
5. **Simulator**: install the Companion; it installs as "Companion <version> Car" next to a
   regular Companion.

---

## Keeping up with EdgeTX

`car/main` (the default branch) follows EdgeTX's `main` branch, the 3.1 development line, so
moving to the final 3.1 is a merge, not a port.

- Every Monday the *edgetx-car EdgeTX update* workflow (`.github/workflows/car_upstream.yml`)
  looks for new EdgeTX commits. If there are any, it opens a pull request **EdgeTX:main →
  car/main** (or keeps the open one, which follows EdgeTX by itself), test-merges it, runs the
  MT12 tests on the merged code, and writes on the pull request whether it merges cleanly and
  passes. Merging stays a manual step. It can also be run from the Actions tab.
- Fork code lives in its own files (`radio/src/car/`, `view_main_car.cpp`,
  `model_car_setup.cpp`, `carpanel.cpp`); changes to EdgeTX files are small and guarded with
  `#if defined(CAR_FORK)`, which keeps merges easy.

**Releases**: the *edgetx-car release* workflow (`.github/workflows/car_release.yml`) builds the
firmware, the Windows Companion and the SD card zip (`car_sdcard.yml`: EdgeTX's latest SD
card files and English voice pack, plus the car messages made from `sdcard/car_prompts.csv`
with the Piper voice). Run from the Actions tab it is a dry run by default (the
files stay as the run's artifacts). A `car-v*` tag, or a run with *Only build* off, makes a
**draft** release with the files: nothing is public until the draft is published by hand.

---

## Building and testing

- Build: CMake preset `mt12` (`PCB=X7`, `PCBREV=MT12`). `CAR_FORK` is on by default for the
  MT12. Build `-DCAR_FORK=OFF` for stock EdgeTX.
- Fork code lives in `radio/src/car/` (car functions, laps, race, profiles, telemetry,
  settings) and `radio/src/gui/128x64/` (`view_main_car.cpp`, `model_car_setup.cpp`).
- `radio/src/tests/car_tests.cpp` tests every car function, saving and loading the settings
  (all of them changed at once included), profiles, laps, the race timer, the logs, and editing
  a setup screen with real key presses.
- Every push to a `car/**` branch runs the tests and builds the firmware
  (`.github/workflows/car_fw.yml`) and the Windows Companion
  (`.github/workflows/car_companion.yml`). The test run also saves a picture of every car screen
  to the `shots/<branch>` branch; the pictures in this README come from there.

---

## Status

Done: everything above, on `car/main`. The roadmap and developer notes are in
[CAR_FORK.md](CAR_FORK.md).

Still to do:
- testing on a real MT12 and car;
- translated text (the car screens are in English);
- the first release (the release workflow is ready; publishing waits for testing).

Not planned: touch-screen features, motion steering, brand-specific servo/ESC programming.

---

## Based on EdgeTX

edgetx-car is built on [EdgeTX](https://github.com/EdgeTX/edgetx), the open-source firmware for
R/C radios, and is licensed under the same [GPLv2](LICENSE). All the radio features of EdgeTX
are still there. For EdgeTX itself see the [EdgeTX manual](https://manual.edgetx.org),
[Lua documentation](https://luadoc.edgetx.org/), [Buddy](https://github.com/EdgeTX/buddy) and
[Discord](https://discord.gg/wF9wUKnZ6H).

edgetx-car is not an official EdgeTX project. Report its problems in this repository, not to
EdgeTX.

Some icon assets are provided by [ICONS8](https://icons8.com).
