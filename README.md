<h1 align="center">edgetx-car</h1>

<p align="center">
  <b>EdgeTX for RC cars, on the RadioMaster MT12.</b><br>
  On-road, off-road, crawling, drifting, drag racing and bashing.
</p>

<p align="center">
  <a href="https://github.com/tegots123/edgetx-car/actions/workflows/car_fw.yml"><img alt="MT12 firmware" src="https://github.com/tegots123/edgetx-car/actions/workflows/car_fw.yml/badge.svg"></a>
  <a href="https://github.com/tegots123/edgetx-car/actions/workflows/car_companion.yml"><img alt="Windows Companion" src="https://github.com/tegots123/edgetx-car/actions/workflows/car_companion.yml/badge.svg"></a>
  <a href="LICENSE"><img alt="License: GPLv2" src="https://img.shields.io/badge/license-GPLv2-blue"></a>
</p>

<p align="center">
  <img src="docs/car/hero.png" width="760" alt="The four Drive pages of edgetx-car: Race, Bash, Crawler and Drift">
</p>

edgetx-car is a fork of [EdgeTX](https://github.com/EdgeTX/edgetx) that turns the RadioMaster
MT12 into a radio made for cars. The screens, menus and words are built for driving, not
flying. The car functions that other car radios sell as named features come built in, each one
a setting you switch on rather than a mix you build. Laps, a race timer, track profiles,
telemetry and spoken messages are there for race day.

> [!WARNING]
> This is experimental firmware for a radio that controls a real vehicle, and it has not been
> tested on a real car yet. Test every build in the simulator, then on the bench with the wheels
> off the ground, before you drive.

---

## Focus

- **One radio, one job.** Only the MT12, only cars. Every screen is designed for its 128 x 64
  display, its wheel and trigger, five trim switches and two knobs.
- **Car-first everywhere.** Each model has a car type (Race, Bash, Crawler or Drift) that picks
  its main screen and puts the settings it uses most at the top. The model menu leads with
  CAR SETUP, and the wording is for driving ("Drive modes", "Startup checks").
- **Named functions, not mixer puzzles.** ABS, traction control, launch control, trans brake,
  4-wheel steering, dual ESC, gyro, brake mixing, tank mixing, aux channels and lights are
  settings with a name, not a stack of mixes and logical switches.
- **Quick, clear setup.** One screen per function, a live preview while you edit, help on every
  line (long ENTER), changed lines marked, a reset on every screen, and rows that don't apply
  hidden. A wizard sets up a new car step by step.
- **Safe by design.** A trim is never taken for a pulled trigger, the throttle warning is always
  on, each channel has one function, and at default values the car functions change nothing.
- **Made for the track.** EasyLap built in (or a lap key), a race timer, run summaries, three
  track profiles, racing mode with locks you choose, a telemetry page and spoken messages.
- **Close to EdgeTX.** Everything sits behind one build option, and the fork follows EdgeTX's
  3.1 development line with a weekly update pull request. All of EdgeTX's features stay.

---

## Features

| Area | What you get |
|---|---|
| **Main screen** | A Drive page per car type, plus Laps, Telemetry and Channels pages. ENTER opens quick adjust; changes pop up in large text. The Channels page shows the channels you pick, any of the 32. |
| **Steering** | Dual rate, expo or a 5-point curve, end points, turn and return speed, a second steering servo with Ackermann. |
| **Throttle and brake** | Rates, full-throttle and full-brake points, expo or 5-point curves, punch, brake speed, neutral brake, idle up, engine cut. |
| **Launch and drag** | Launch control with a power profile, and a trans brake. |
| **Grip** | ABS (optionally only with the wheel turned) and traction control (pulse or ramp). |
| **Drivetrain** | 4-wheel steering (front, counter, crab, rear), dual ESC (4WD, front, rear), gyro gain, brake mix on two channels, tank/skid-steer mix. |
| **Accessories** | Four aux channels (switch, knob or trims; position, toggle or momentary; speed) and lights: front and rear steady or blinking, brake, reverse, turn signals, hazard. |
| **Driver controls** | Track keys on the trims, settings on the knobs, quick adjust (only settings that do something as the car is set), racing mode that closes and locks the menus and locks the trims and knobs you choose, three track profiles. |
| **Laps and racing** | EasyLap built in, a lap key or lap switch, lap target and lap voice, a race timer with calls, a run summary, lap and run logs with the chassis setup in use. |
| **Telemetry** | Car battery with cell count and alarm, receiver supply alarm, a telemetry page (temperatures, rpm, speed, current, capacity), temperature alarm, speak on a switch, spoken messages. |
| **Setup tools** | Setup wizard, car-type templates, copy settings from another model, model list sorted by car type, chassis setup sheets with history and gearing (Lua tool). |
| **On the PC** | Windows Companion with the MT12 car simulator and a Car tab for every setting; a ready SD card zip with English voice messages. |

The [user guide](USER_GUIDE.md) explains how each function works.

---

## Screens

Every picture below was drawn by the firmware itself in the automated tests (the MT12's
128 x 64 screen, shown 3x).

### Main screen

| Race | Bash | Crawler |
|---|---|---|
| ![Race drive page](docs/car/drive-race.png) | ![Bash drive page](docs/car/drive-bash.png) | ![Crawler drive page](docs/car/drive-crawler.png) |
| Big timer, last and best lap, difference to the target, trims, D/R, expo, brake %. | Big timer and the car battery in big digits, with cell count and volts per cell. | The car from above, front wheels on the steering channel and rear wheels on the 4WS channel; the channels you picked; 4WS mode. |
| **Drift** | **Laps** | **All laps** |
| ![Drift drive page](docs/car/drive-drift.png) | ![Laps page](docs/car/laps.png) | ![All laps](docs/car/all-laps.png) |
| Gyro gain (and which gain is on) and steering expo in big digits. | Newest lap first, best lap inverted, difference to the target, best, average, setup in use. | Every lap of the run, against the best lap and the target. |
| **Telemetry** | **Channels** | **Eight channels** |
| ![Telemetry page](docs/car/telemetry-page.png) | ![Channels page](docs/car/channels.png) | ![Eight channels](docs/car/channels-8.png) |
| Two temperatures, rpm, speed, current and capacity, with the highest values. | The channels you picked (CH1-6 to start with), with name, bar and %. | Seven or eight channels in closer rows. |
| **More than eight** | **The next eight** | **Crawler with picked channels** |
| ![Twelve channels](docs/car/channels-more.png) | ![The next channels](docs/car/channels-next.png) | ![Crawler drive page, picked channels](docs/car/drive-crawler-picked.png) |
| Screens of eight, with a scroll bar. | The roller scrolls to the next eight, then on to the next page; ENTER always opens the picker. | The crawler lists its steering channel, then the channels you picked. |

### At the track

| Quick adjust (race) | Quick adjust (bash) | Quick adjust (crawler) |
|---|---|---|
| ![Quick adjust, race](docs/car/quick-adjust.png) | ![Quick adjust, bash](docs/car/quick-adjust-bash.png) | ![Quick adjust, crawler](docs/car/quick-adjust-crawler.png) |
| ENTER on the Drive page: the settings you change most, EXIT back to driving. | Each car type has its own list, or pick your six. | Steering, rates, neutral brake and 4WS mode for a crawler (ESC mode once a front ESC is set: settings that do nothing are left out). |
| **Quick adjust (drift)** | **Value pop-up** | **Launch armed** |
| ![Quick adjust, drift](docs/car/quick-adjust-drift.png) | ![Track key popup](docs/car/track-key-popup.png) | ![Launch armed](docs/car/launch-armed.png) |
| The gyro gain in use first for a drift car (G1, or G2 while the gain switch is on). | A trim, knob or alarm shows its new value in large text. | LAUNCH under the timer while launch control is armed. |
| **Track profile** | | |
| ![Profile on the Drive page](docs/car/drive-profile.png) | | |
| The profile in use (P1..P3) under the timer. | | |

### Laps, race timer and run summary

| Race ready | Race running | Race on the Bash page |
|---|---|---|
| ![Race ready](docs/car/race-ready.png) | ![Race running](docs/car/drive-race-timer.png) | ![Race on the Bash page](docs/car/drive-bash-race.png) |
| The race timer armed: it starts on the throttle, the start line or a switch. | The big timer counts the race down. | Any Drive page can show the race time. |
| **Time up** | **Last lap** | **Finish** |
| ![Time up](docs/car/time-up.png) | ![Last lap](docs/car/last-lap.png) | ![Finish](docs/car/race-finish.png) |
| At 0:00 you finish the lap you are on. | LAST LAP until you cross the line. | Race over; the run summary opens. |
| **Run summary** | **Laps from a lap key** | **Laps after a heat** |
| ![Run summary](docs/car/run-summary.png) | ![Lap key](docs/car/laps-lapkey.png) | ![Laps after a heat](docs/car/laps-after-race.png) |
| Laps, time, best, average, lowest battery, hottest temperature, top speed. | Without EasyLap: a trim or switch marks each lap. | Lap list with the difference to the target. |
| **Long laps** | | |
| ![Long laps](docs/car/laps-long.png) | | |
| Laps over 100 s (crawler courses) as m:ss.t. | | |

### CAR SETUP

MDL > **CAR SETUP**: a list of the car functions with what each does now on the right. The
order follows the car type.

| Race | Bash | Crawler |
|---|---|---|
| ![Car Setup, race](docs/car/setup-race.png) | ![Car Setup, bash](docs/car/setup-bash.png) | ![Car Setup, crawler](docs/car/setup-crawler.png) |
| **Drift** | **End of the list** | |
| ![Car Setup, drift](docs/car/setup-drift.png) | ![End of the Car Setup list](docs/car/setup-hub-end.png) | |

#### Steering and throttle

| Steering | Steering curve | Second steering servo |
|---|---|---|
| ![Steering](docs/car/steering.png) | ![Steering curve](docs/car/steering-curve.png) | ![Second steering servo](docs/car/steering-2nd-servo.png) |
| Dual rate, expo, end points, turn and return speed, with the curve beside it. | A 5-point curve instead of expo. | One servo per front wheel, with Ackermann. |
| **Throttle** | **Throttle curve** | **Brake curve and speed** |
| ![Throttle](docs/car/throttle.png) | ![Throttle curve](docs/car/throttle-curve.png) | ![Brake curve and brake speed](docs/car/throttle-brake.png) |
| Rates, full-throttle and full-brake points, expo, punch. | 5-point forward curve. | 5-point brake curve, punch and brake speed. |

#### Neutral, launch, ABS and traction

| Neutral / engine | Launch | Launch power profile |
|---|---|---|
| ![Neutral and engine](docs/car/neutral-idle.png) | ![Launch](docs/car/launch.png) | ![Launch power profile](docs/car/launch-profile.png) |
| Neutral brake, idle up, engine cut. | Launch throttle, arm switch, hold and ramp, with the curve over time. | Power at 1/3, 2/3 and the end of the hold. |
| **Trans brake** | **ABS** | **Traction: pulse** |
| ![Trans brake](docs/car/trans-brake.png) | ![ABS](docs/car/abs.png) | ![Traction, pulse](docs/car/traction.png) |
| Hold the switch: the car waits; let go: the launch starts. | Trigger point, release, pulse rate, duty, delay, only with the wheel turned. | Throttle cut in pulses above the trigger point. |
| **Traction: ramp** | | |
| ![Traction, ramp](docs/car/traction-ramp.png) | | |
| The throttle can't rise faster than the rise time. | | |

#### Drivetrain

| 4WS | Dual ESC | Gyro |
|---|---|---|
| ![4WS](docs/car/4ws.png) | ![Dual ESC](docs/car/dual-esc.png) | ![Gyro](docs/car/gyro.png) |
| Rear steering: front, counter, crab or rear, with a rate. | Front ESC: 4WD, front or rear, with a rate. | Two gains, the second on a switch. |
| **Brake mix** | **Brake mix, two channels** | **Tank mix** |
| ![Brake mix](docs/car/brake-mix-one.png) | ![Brake mix with two channels](docs/car/brake-mix.png) | ![Tank mix](docs/car/tank.png) |
| The brake side on a separate brake servo. | Each brake channel with rate, delay and ABS on or off. | Left and right tracks for tracked and skid-steer vehicles. |

#### Aux channels and lights

| Aux channels | Aux A1 on a switch | Aux A2, momentary |
|---|---|---|
| ![Aux channels](docs/car/aux-list.png) | ![Aux A1](docs/car/aux-channel.png) | ![Aux A2](docs/car/aux-momentary.png) |
| Four spare channels with source and live output. | Switch, knob or trims; three positions; speed. | Position 3 while the button is pressed (horn, winch). |
| **Lights** | **Lights: rear, brake, reverse** | **Lights: turn signals, output** |
| ![Lights](docs/car/lights.png) | ![Lights, more rows](docs/car/lights-2.png) | ![Lights, last rows](docs/car/lights-3.png) |
| The car drawing shows what is on; front and rear steady or blinking. | Dim tail light with the brake light on one channel. | Turn signals, hazard, blink time, on and off values. |

#### Driver controls and profiles

| Track keys | Knobs | Quick adjust items |
|---|---|---|
| ![Track keys](docs/car/track-keys.png) | ![Knobs](docs/car/knobs.png) | ![Quick adjust items](docs/car/quick-adjust-setup.png) |
| What each trim adjusts while driving, with beeps or voice. | What each knob sets, between a min and a max. | The six items of the Drive page's quick list. |
| **Racing mode** | **Profiles** | **Editing profile 2** |
| ![Racing mode](docs/car/racing-mode.png) | ![Profiles](docs/car/profiles.png) | ![Steering in profile 2](docs/car/steering-p2.png) |
| Racing switch, and which trims and knobs it locks. | Profile switch, active profile, what P2 and P3 change. | The title shows the profile you are editing. |

#### Laps, race timer, telemetry and safety

| Laps | Race timer | Safety |
|---|---|---|
| ![Laps setup](docs/car/laps-race.png) | ![Race timer](docs/car/race-timer.png) | ![Safety](docs/car/safety.png) |
| Lap target, big timer, voice, beeps, lap switch, shortest lap. | Length, start, racing mode while it runs. | Battery and receiver sensors, cells, alarms, failsafe. |
| **Telemetry** | **Speak and voice messages** | |
| ![Telemetry setup](docs/car/telemetry-setup.png) | ![Speak and voice messages](docs/car/telemetry-setup-2.png) | |
| Temperature alarm and gearing for speed from rpm. | What to speak, and the voice files found on the SD card. | |

#### Servos and model tools

| Servos | Servo | Channels |
|---|---|---|
| ![Servos](docs/car/servos.png) | ![Servo](docs/car/servo.png) | ![Channels](docs/car/setup-channels.png) |
| Every channel's (all 32) reverse, sub-trim and end points. | One servo with its live output and a slow test sweep (never on a motor channel). | The steering and throttle channels. |
| **Channels page** | **Template** | **Copy from model** |
| ![Channels page](docs/car/channels-pick.png) | ![Template](docs/car/template.png) | ![Copy from model](docs/car/copy-model.png) |
| Which of the 32 channels the Channels page shows (ENTER on a line), each with its output live; the title shows what the RF module sends. ENTER on the Channels page opens it. | Channel names and presets for the car type. | Copies another model's car settings (here the test card has no other model). |

#### Setup wizard

Starts after **Create model** (and from CAR SETUP): one step per screen, values with the roller.

| 1. Start | 2. Steering direction | 3. Centre |
|---|---|---|
| ![Wizard, start](docs/car/wizard-1.png) | ![Wizard, steering direction](docs/car/wizard-2.png) | ![Wizard, centre](docs/car/wizard-3.png) |
| **4. End left** | **5. End right** | **6. Throttle direction** |
| ![Wizard, end left](docs/car/wizard-4.png) | ![Wizard, end right](docs/car/wizard-5.png) | ![Wizard, throttle direction](docs/car/wizard-6.png) |
| **7. ESC calibration** | **8. Failsafe** | **9. Done** |
| ![Wizard, ESC](docs/car/wizard-7.png) | ![Wizard, failsafe](docs/car/wizard-8.png) | ![Wizard, done](docs/car/wizard-9.png) |

#### Help and markers

| Help: car type | Help: launch | Help: safety |
|---|---|---|
| ![Help, car type](docs/car/help-car-type.png) | ![Help, launch](docs/car/help.png) | ![Help, safety](docs/car/help-safety.png) |
| Long ENTER on any line or screen explains it. | | |
| **Knob and trim markers** | | |
| ![Knob and trim markers](docs/car/knob-trim-tags.png) | | |
| S1 / T3 on a row: a knob or trim controls that setting. | | |

### Also in the fork

- **Chassis Setup tool** (`SYS > TOOLS > Chassis Setup`, Lua): setup sheets per car with every
  adjustable value, several named setups, a history of changes with lap times before and after,
  gearing and a pinion table, and a lap graph.
- **Model list**: each model shows its car type, and the list can be sorted by car type.
- **Windows Companion**: the MT12 car simulator, and a Car tab in the model editor with every car
  setting, explanations, previews and channel clash warnings.

---

## Install

Take the files from a release (Releases, when there is one), or from the newest green
*edgetx-car release* run in the **Actions** tab:

| File | What it is |
|---|---|
| `edgetx-car-mt12-<...>.bin` | The radio firmware. |
| `edgetx-car-sdcard-en.zip` | The SD card: EdgeTX's files for the MT12, the English voice pack with the car messages, the Chassis Setup tool, the `CARSETUP` folder. |
| `companion-car-windows-<version>.exe` | Companion with the car simulator; installs next to a regular Companion. |

1. Back up your SD card.
2. Unzip the SD card zip onto the card (FAT32). It holds no models or radio settings, so yours
   stay. Delete an old `ezlap.lua`: the firmware reads EasyLap itself.
3. Flash the `.bin` with [EdgeTX Buddy](https://buddy.edgetx.org) or from the bootloader.
4. Create a model: pick the car type and follow the setup wizard, with the wheels off the
   ground.

---

## Keeping up with EdgeTX

`car/main` follows EdgeTX's `main` branch, the 3.1 development line, so the final 3.1 release
is a merge away. Every Monday a workflow opens (or updates) a pull request with EdgeTX's new
commits, test-merges it, runs the MT12 tests on the merged code and writes the result on the
pull request. Merging stays a manual step.

## Building and testing

- CMake preset `mt12` (`PCB=X7`, `PCBREV=MT12`); the `CAR_FORK` option is on for the MT12 and
  absent everywhere else.
- `radio/src/tests/car_tests.cpp` tests every car function, saving and loading, profiles, laps,
  the race timer, the logs and the screens, and draws the pictures on this page.
- Every push to `car/**` runs the tests and builds the firmware and the Windows Companion.

## Documentation

- [User guide](USER_GUIDE.md): how every screen and function works.
- [Developer notes](CAR_FORK.md): how the fork is built, CI, releases and the roadmap.

## Status

Everything on this page is on `car/main` and passes the tests. Still to do: testing on a real
MT12 and car, translated text (the car screens are in English) and the first release.

---

## Based on EdgeTX

edgetx-car is built on [EdgeTX](https://github.com/EdgeTX/edgetx), the open-source firmware for
R/C radios, under the same [GPLv2](LICENSE) license. For EdgeTX itself see the
[EdgeTX manual](https://manual.edgetx.org). edgetx-car is not an official EdgeTX project:
report its problems in this repository, not to EdgeTX.

Some icon assets are provided by [ICONS8](https://icons8.com).
