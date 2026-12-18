<h1 align="center">EdgeTX MT12 Surface</h1>

<p align="center">
  <b>EdgeTX for RC cars, on the RadioMaster MT12.</b><br>
  On-road, off-road, crawling, drifting, drag racing and bashing.
</p>

<p align="center">
  <a href="https://github.com/tegots123/EdgeTX-MT12-Surface/actions/workflows/car_fw.yml"><img alt="MT12 firmware" src="https://github.com/tegots123/EdgeTX-MT12-Surface/actions/workflows/car_fw.yml/badge.svg"></a>
  <a href="https://github.com/tegots123/EdgeTX-MT12-Surface/actions/workflows/car_companion.yml"><img alt="Windows Companion" src="https://github.com/tegots123/EdgeTX-MT12-Surface/actions/workflows/car_companion.yml/badge.svg"></a>
  <a href="LICENSE"><img alt="License: GPLv2" src="https://img.shields.io/badge/license-GPLv2-blue"></a>
</p>

<p align="center">
  <img src="docs/car/hero.png" width="760" alt="The four Drive pages of EdgeTX MT12 Surface: Race, Bash, Crawler and Drift">
</p>

EdgeTX MT12 Surface is a fork of [EdgeTX](https://github.com/EdgeTX/edgetx) that turns the RadioMaster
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
- **Quick, clear setup.** CAR SETUP in five groups, with the equipment a car doesn't have
  hidden. One screen per function, a live preview while you edit, help on every line (long
  ENTER), changed lines marked, a reset on every screen, and rows that don't apply hidden. A
  wizard sets up a new car step by step and remembers how far it got.
- **Safe by design.** A trim is never taken for a pulled trigger, the throttle warning is always
  on, each channel has one function, and at default values the car functions change nothing.
- **Made for the track.** EasyLap built in, by ELRS telemetry or an ESP32 plugged into the AUX
  socket (or a lap key; you pick the source), a race timer, run summaries, three
  track profiles, racing mode with locks you choose, a telemetry page and spoken messages.
- **Close to EdgeTX.** Everything sits behind one build option, and the fork follows EdgeTX's
  3.1 development line with a weekly update pull request. All of EdgeTX's features stay.

---

## Features

| Area | What you get |
|---|---|
| **Main screen** | A Drive page per car type, plus Laps, Telemetry and Channels pages; each model shows the pages you pick (hide the ones you don't need, the roller skips them). ENTER opens quick adjust. A trim, knob or lap shows its value on a strip at the bottom; car battery, receiver and temperature warnings take the top line and stay there while they last. The Channels page shows the channels you pick, any of the 32. |
| **Steering** | Dual rate, expo or a 5-point curve, end points, turn and return speed, a second steering servo with Ackermann. |
| **Throttle and brake** | Rates, full-throttle and full-brake points, expo or 5-point curves, punch, brake speed, neutral brake, idle up, engine cut. |
| **Launch and drag** | Launch control with a power profile, and a trans brake. |
| **Grip** | ABS (optionally only with the wheel turned) and traction control (pulse or ramp). |
| **Drivetrain** | 4-wheel steering (front, counter, crab, rear), dual ESC (4WD, front, rear), gyro gain, brake mix on two channels, tank/skid-steer mix. |
| **Accessories** | Four aux channels (switch, knob or trims; position, toggle or momentary; speed) and lights: front and rear steady or blinking, brake, reverse, turn signals, hazard. |
| **Driver controls** | Track keys on the trims, knobs (turn one and its line is picked; only the radio's pots are listed): steering D/R and expo, forward and brake rate set right on EdgeTX's inputs (the knob becomes the input's weight or expo, as on MDL > Inputs), the other car functions between a Min and a Max with optional pickup (a knob takes over once it reaches the saved value, an arrow shows which way to turn), quick adjust (only settings that do something as the car is set), racing mode that closes and locks the menus and locks the trims and knobs you choose, three track profiles, each with a baseline: save the known-good tuning, restore it in one go (a value a knob sets comes back too and holds until the knob reaches it). |
| **Laps and racing** | EasyLap built in, from telemetry (a trackside ELRS receiver) or from an ESP32 plugged into the AUX socket on the side (no setting; the car keeps its own telemetry; the trackside parts are in [EZLap](#lap-times-from-easylap-ezlap)), or a lap key or lap switch; a lap source picks which (Auto takes all, the AUX port first). Lap target and lap voice, a race timer with calls, a run summary, lap and run logs with the chassis setup in use. |
| **Telemetry** | Car battery with cell count and alarm, receiver supply alarm, a telemetry page (temperatures, rpm, speed, current, capacity), temperature alarm, speak on a switch, spoken messages. |
| **Setup tools** | Setup wizard: the receiver (seen by itself, or bound from the screen), steering, throttle, ESC, and a failsafe check that cuts the signal for 5 s with the radio still on; each step remembers its state (pending, configured, verified). Car-type templates, copy settings from another model, model list sorted by car type, chassis setup sheets with history and gearing (Lua tool). |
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
| **A page hidden** | | |
| ![Drive page without the Channels page](docs/car/drive-pages.png) | | |
| A model without the Channels page (CAR SETUP > Driver controls > Pages): three dots, the roller skips it. | | |

### At the track

| Quick adjust (race) | Quick adjust (bash) | Quick adjust (crawler) |
|---|---|---|
| ![Quick adjust, race](docs/car/quick-adjust.png) | ![Quick adjust, bash](docs/car/quick-adjust-bash.png) | ![Quick adjust, crawler](docs/car/quick-adjust-crawler.png) |
| ENTER on the Drive page: the settings you change most, EXIT back to driving. | Each car type has its own list, or pick your six. | Steering, rates, neutral brake and 4WS mode for a crawler (ESC mode once a front ESC is set: settings that do nothing are left out). |
| **Quick adjust (drift)** | **Feedback strip** | **Warning** |
| ![Quick adjust, drift](docs/car/quick-adjust-drift.png) | ![Feedback strip](docs/car/feedback-strip.png) | ![Warning on the top line](docs/car/warning.png) |
| The gyro gain in use first for a drift car (G1, or G2 while the gain switch is on). | A trim, knob or lap shows its value on a strip over the bottom line for 2 s; the page stays readable. | Car battery, receiver supply and temperature warnings take the top line while they last; a knob turned meanwhile still shows on the strip. |
| **Knob pickup** | **Baseline** | **Baseline restored** |
| ![Knob pickup on the Drive page](docs/car/knob-pickup-drive.png) | ![Baseline in quick adjust](docs/car/quick-adjust-baseline.png) | ![Baseline restored](docs/car/baseline-restored.png) |
| Pickup on: the saved 80 % stays until the knob gets there; the arrow says which way to turn. | Quick adjust ends with Restore baseline (with the number of changes since) and Save baseline. | ENTER twice: the profile's tuning is back (knob-set values held until the knob gets there), servo calibration untouched. |
| **Launch armed** | **Track profile** | |
| ![Launch armed](docs/car/launch-armed.png) | ![Profile on the Drive page](docs/car/drive-profile.png) | |
| LAUNCH under the timer while launch control is armed. | The profile in use (P1..P3) under the timer. | |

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

MDL > **CAR SETUP**: the car type, then five groups. Each group lists its functions with what
each does now on the right, in the order the car type uses them most.

| CAR SETUP | Steering & throttle | Equipment |
|---|---|---|
| ![Car Setup](docs/car/setup-hub.png) | ![Steering and throttle](docs/car/group-steering-throttle.png) | ![Equipment](docs/car/group-equipment.png) |
| The car type and the five groups, each with a summary (equipment in use, the lap target, the channels). | Steering, throttle, neutral and idle, launch, ABS and traction. | 4WS, dual ESC, gyro, brake mix, lights, aux channels, tank mix, then Show/hide. |
| **Driver controls** | **Race & runs** | **Model tools** |
| ![Driver controls](docs/car/group-driver-controls.png) | ![Race and runs](docs/car/group-race-runs.png) | ![Model tools](docs/car/group-model-tools.png) |
| Profiles, quick adjust, racing mode, track keys, knobs, pages, Channels page. | Laps, race timer, telemetry, safety (battery and receiver alarms). | Servos (direction, centre, travel), channels, template, setup wizard, copy from model. |
| **Equipment of a crawler** | **Equipment of a drift car** | **Unused equipment hidden** |
| ![Equipment, crawler](docs/car/group-equipment-crawler.png) | ![Equipment, drift](docs/car/group-equipment-drift.png) | ![Equipment with hidden items](docs/car/group-equipment-hidden.png) |
| 4WS, dual ESC and lights first. | The gyro first. | Gyro and tank mix hidden; the gyro still shows while it is in use. |
| **Show / hide** | **Continue setup** | |
| ![Show or hide equipment](docs/car/equipment-show-hide.png) | ![Continue setup](docs/car/setup-continue.png) | |
| Hide what the car doesn't have; in use = always shown. Hide unused / Show all. | A setup wizard left half way: Continue setup, with the steps verified so far. | |

#### Steering & throttle

| Steering | Steering curve | Second steering servo |
|---|---|---|
| ![Steering](docs/car/steering.png) | ![Steering curve](docs/car/steering-curve.png) | ![Second steering servo](docs/car/steering-2nd-servo.png) |
| Dual rate, expo, end points, turn and return speed, with the curve beside it. | A 5-point curve instead of expo. | One servo per front wheel, with Ackermann. |
| **Throttle** | **Throttle curve** | **Brake curve and speed** |
| ![Throttle](docs/car/throttle.png) | ![Throttle curve](docs/car/throttle-curve.png) | ![Brake curve and brake speed](docs/car/throttle-brake.png) |
| Rates, full-throttle and full-brake points, expo, punch. | 5-point forward curve. | 5-point brake curve, punch and brake speed. |

#### Steering & throttle: neutral, launch, ABS and traction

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

#### Equipment: drivetrain

| 4WS | Dual ESC | Gyro |
|---|---|---|
| ![4WS](docs/car/4ws.png) | ![Dual ESC](docs/car/dual-esc.png) | ![Gyro](docs/car/gyro.png) |
| Rear steering: front, counter, crab or rear, with a rate. | Front ESC: 4WD, front or rear, with a rate. | Two gains, the second on a switch. |
| **Brake mix** | **Brake mix, two channels** | **Tank mix** |
| ![Brake mix](docs/car/brake-mix-one.png) | ![Brake mix with two channels](docs/car/brake-mix.png) | ![Tank mix](docs/car/tank.png) |
| The brake side on a separate brake servo. | Each brake channel with rate, delay and ABS on or off. | Left and right tracks for tracked and skid-steer vehicles. |

#### Equipment: aux channels and lights

| Aux channels | Aux A1 on a switch | Aux A2, momentary |
|---|---|---|
| ![Aux channels](docs/car/aux-list.png) | ![Aux A1](docs/car/aux-channel.png) | ![Aux A2](docs/car/aux-momentary.png) |
| Four spare channels with source and live output. | Switch, knob or trims; three positions; speed. | Position 3 while the button is pressed (horn, winch). |
| **Lights** | **Lights: rear, brake, reverse** | **Lights: turn signals, output** |
| ![Lights](docs/car/lights.png) | ![Lights, more rows](docs/car/lights-2.png) | ![Lights, last rows](docs/car/lights-3.png) |
| The car drawing shows what is on; front and rear steady or blinking. | Dim tail light with the brake light on one channel. | Turn signals, hazard, blink time, on and off values. |

#### Driver controls: keys, knobs, profiles and baselines

| Track keys | Knobs | Quick adjust items |
|---|---|---|
| ![Track keys](docs/car/track-keys.png) | ![Knobs](docs/car/knobs.png) | ![Quick adjust items](docs/car/quick-adjust-setup.png) |
| What each trim adjusts while driving, with beeps or voice. | Each knob's job: on EdgeTX's inputs (D/R, expo, rates) or a car function between a min and a max. Turn a knob: its line is picked. The MT12's S1 and S2 only. | The six items of the Drive page's quick list. |
| **Racing mode** | **Profiles** | **Editing profile 2** |
| ![Racing mode](docs/car/racing-mode.png) | ![Profiles](docs/car/profiles.png) | ![Steering in profile 2](docs/car/steering-p2.png) |
| Racing switch, and which trims and knobs it locks (turn a knob: its line is picked). | Profile switch, active profile, what P2 and P3 change. | The title shows the profile you are editing. |
| **Baseline of a profile** | **Knob waiting (pickup)** | **Pickup** |
| ![Profile baseline](docs/car/profiles-baseline.png) | ![Knob waiting for pickup](docs/car/knobs-pickup.png) | ![Pickup per knob](docs/car/knobs-pickup-list.png) |
| Which profile the baseline belongs to and when it was saved; Save, and Restore with the changes since. | The knob's position, a mark where it picks up the saved value, and the arrow. | Pickup on or off; each knob waiting (turn which way) or set. |
| **S2 on the steering input** | **Below the middle** | **Steering with S2** |
| ![S2 is the steering input's weight](docs/car/knobs-input.png) | ![The knob below the middle: reversed](docs/car/knobs-reversed.png) | ![Dual rate set by S2 on the input](docs/car/steering-knob-input.png) |
| ST D/R on S2: the steering input's weight is S2 (MDL > Inputs shows it). | The whole knob counts, as in EdgeTX: below the middle the steering reverses. | The car's own D/R stays neutral; its row shows S2 and the knob's value. |
| **Pages** | **Channels page** | |
| ![Pages](docs/car/pages.png) | ![Channels page](docs/car/channels-pick.png) | |
| Which pages of the main screen this model shows: Laps, Telemetry and Channels can be hidden, the roller skips them. The Drive page always shows (warnings, quick adjust, racing mode). | Which of the 32 channels the Channels page shows (ENTER on a line), each with its output live; the title shows what the RF module sends. ENTER on the Channels page opens it. | |

#### Race & runs: laps, race timer, telemetry and safety

| Laps | Race timer | Safety |
|---|---|---|
| ![Laps setup](docs/car/laps-race.png) | ![Race timer](docs/car/race-timer.png) | ![Safety](docs/car/safety.png) |
| Lap source (here the lap button: lap switch, shortest lap), lap target, big timer, voice, beeps. | Length, start, racing mode while it runs. | Battery and receiver sensors, cells, alarms, failsafe. |
| **Telemetry** | **Speak and voice messages** | **Laps from the AUX port** |
| ![Telemetry setup](docs/car/telemetry-setup.png) | ![Speak and voice messages](docs/car/telemetry-setup-2.png) | ![Lap source: AUX port](docs/car/laps-aux.png) |
| Temperature alarm and gearing for speed from rpm. | What to speak, and the voice files found on the SD card. | Lap source AUX port; Input shows what the ESP32 in the AUX socket sent last. |
| **No trackside link** | **During a run** | **On the Drive page** |
| ![Laps page, no trackside](docs/car/laps-notrackside.png) | ![Laps page, no link](docs/car/laps-nolink.png) | ![Drive page, no link](docs/car/drive-nolink.png) |
| The ESP32 in the AUX socket hears no trackside (`EZ NOLINK`). | The laps stay; NO LINK until the trackside is heard again. | NO LINK in the lap block. |

#### Model tools: servos, channels, template, copy

| Servos | Servo | Channels |
|---|---|---|
| ![Servos](docs/car/servos.png) | ![Servo](docs/car/servo.png) | ![Channels](docs/car/setup-channels.png) |
| Every channel's (all 32) reverse, sub-trim and end points. | One servo with its live output and a slow test sweep (never on a motor channel). | The steering and throttle channels. |
| **Template** | **Copy from model** | **Setup wizard** |
| ![Template](docs/car/template.png) | ![Copy from model](docs/car/copy-model.png) | ![Setup wizard, steps and states](docs/car/wizard-overview.png) |
| Channel names and presets for the car type. | Copies another model's car settings (here the test card has no other model). | Each step pending, configured or verified (see below). |

#### Setup wizard

Starts after **Create model** (and from CAR SETUP > Model tools): one step per screen, values
with the roller. Each step remembers its state: **pending**, **configured** (set here, not
checked yet, for example a reversed channel) or **verified** (you saw it work). EXIT keeps what
is done and CAR SETUP offers **Continue setup**. A verified step is undone when what it
checked changes later (a new sub-trim, a reversed channel, an end point, another channel, the
RF module or receiver number), and copying another model's setup starts the steps over: they
were the other car's.

The receiver comes first. It verifies itself as soon as the radio gets the receiver's
telemetry, and an ExpressLRS receiver (3.4 or later) binds from the screen. The failsafe check
cuts the signal for 5 seconds while you hold a little throttle: the radio stays on, the wizard
checks that the link really dropped, and the signal comes back only with the trigger at
neutral.

| 1. Start | 2. Receiver | 2. Bind sent |
|---|---|---|
| ![Wizard, start](docs/car/wizard-1.png) | ![Wizard, receiver not seen](docs/car/wizard-2.png) | ![Wizard, bind sent](docs/car/wizard-2-bind.png) |
| | Not seen: switch the car on, or bind it (power the receiver on and off 3 times, then Bind). Telemetry off: Wheels move. | Once bound, the wizard moves on by itself. |
| **2. Connected** | **3. Steering direction** | **No receiver** |
| ![Wizard, receiver connected](docs/car/wizard-2-ok.png) | ![Wizard, steering direction](docs/car/wizard-3.png) | ![Wizard, no receiver](docs/car/wizard-3-norx.png) |
| Verified by itself, on after a moment. | | The title says when the wheels can't move. |
| **4. Centre** | **5. End left** | **6. End right** |
| ![Wizard, centre](docs/car/wizard-4.png) | ![Wizard, end left](docs/car/wizard-5.png) | ![Wizard, end right](docs/car/wizard-6.png) |
| **7. Throttle direction** | **8. ESC calibration** | **9. Failsafe** |
| ![Wizard, throttle direction](docs/car/wizard-7.png) | ![Wizard, ESC](docs/car/wizard-8.png) | ![Wizard, failsafe](docs/car/wizard-9.png) |
| | Done, not needed, or later. | Check now, or later. |
| **9. A little throttle** | **9. No signal** | **9. Let go** |
| ![Wizard, hold a little throttle](docs/car/wizard-9-arm.png) | ![Wizard, no signal](docs/car/wizard-9-off.png) | ![Wizard, let go of the trigger](docs/car/wizard-9-return.png) |
| Pull and hold: the wheels spin. The signal goes off after 3 s. | 5 s without signal (the RF module powered down): the wheels must stop. | The signal comes back only with the trigger at neutral. |
| **9. Did they stop?** | **9. They didn't** | **9. No receiver yet** |
| ![Wizard, did the wheels stop](docs/car/wizard-9-question.png) | ![Wizard, set the failsafe](docs/car/wizard-9-fix.png) | ![Wizard, failsafe needs the receiver](docs/car/wizard-9-norx.png) |
| Asked once the receiver is back. | Set the receiver's failsafe, then check again. | The check waits for the receiver. |
| **10. Done** | **Steps still to do** | **Coming back** |
| ![Wizard, done](docs/car/wizard-10.png) | ![Wizard, steps left](docs/car/wizard-10-left.png) | ![Wizard, steps and states](docs/car/wizard-overview.png) |
| Every step verified. | The end lists what is still to do. | Each step with its state, the cursor on the first one to do; Start over at the end. |
| **Drive page during the check** | | |
| ![Drive page, no signal](docs/car/nosignal-drive.png) | | |
| Left during the check: the top line says so (then "let go of the trigger"). | | |

#### Help and markers

| Help: car type | Help: launch | Help: a group |
|---|---|---|
| ![Help, car type](docs/car/help-car-type.png) | ![Help, launch](docs/car/help.png) | ![Help, Equipment](docs/car/help-group.png) |
| Long ENTER on any line or screen explains it. | | |
| **Knob and trim markers** | **A knob waiting** | **Help: safety** |
| ![Knob and trim markers](docs/car/knob-trim-tags.png) | ![A knob waiting for pickup](docs/car/knob-pickup-row.png) | ![Help, safety](docs/car/help-safety.png) |
| S1 / T3 on a row: a knob or trim controls that setting. | With pickup, the S1 tag takes turns with the arrow until the knob reaches the saved value. | |

### Lap times from EasyLap (EZLap)

The trackside side lives in its own project,
**[Radiomaster-MT12-EZLap-Telemetry](https://github.com/tegots123/Radiomaster-MT12-EZLap-Telemetry)**:
`ezlap.exe` on a laptop reads the EasyLap decoder, a Seeed XIAO ESP32 next to it sends each lap
on, and the radio gets it one of two ways. This firmware reads both by itself (no `ezlap.lua`);
pick the way in CAR SETUP > Race & runs > Laps > **Lap source**:

| How the laps reach the radio | EZLap parts | Lap source |
|---|---|---|
| ELRS telemetry: a trackside ELRS receiver on the MT12's external module, as the FM sensor (Options A and B) | `ezlap.exe`, `firmware/ezlap_trackside` + an EP2 receiver (or a USB-serial adapter) | **Telemetry** |
| The AUX socket: a second XIAO plugged into the MT12's AUX socket (the 3-pin S/+/− on the side) hears the trackside XIAO over ESP-NOW, so the car's own ELRS link keeps all its telemetry (Option C; SYS > HARDWARE > AUX socket: Laps, the default) | `ezlap.exe`, `firmware/ezlap_trackside`, `firmware/ezlap_radio` | **AUX port** |
| No decoder: a lap switch or a trim set to Lap | none | **Lap button** |

**Auto** takes all of them (the AUX port first; a lap that arrives both ways counts once). The
EZLap README's section *5b* has the same steps from the trackside's point of view.

**Wiring the AUX socket:** like a servo lead: the XIAO's TX pin (`AUX_TX_PIN` in
`firmware/ezlap_radio`) → **S**, **5V** → **+**, **GND** → **−**. A 1 kΩ resistor in the signal
wire protects both ends. The socket's + gives 5 V, so the XIAO needs no USB power (don't power it
from both). The socket is not EdgeTX's AUX1, which is an internal header: its S pin has no UART,
so this firmware reads it in software, and a line only counts when it arrives twice in a row.
Stock EdgeTX can't read the socket: with `ezlap.lua` the XIAO has to go on the internal AUX1
header (SYS > Hardware > Serial port: AUX1 = LUA), which this firmware reads too.
SYS > HARDWARE > **AUX socket** says what the socket does: **Laps** (the default) reads the lap
lines, **Servo** hands it to the servo tools in SYS > TOOLS, **Off** leaves it alone.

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
*MT12 Surface release* run in the **Actions** tab:

| File | What it is |
|---|---|
| `edgetx-mt12-surface-<...>.bin` | The radio firmware. |
| `edgetx-mt12-surface-sdcard-en.zip` | The SD card: EdgeTX's files for the MT12, the English voice pack with the car messages, the Chassis Setup tool, the `CARSETUP` folder. |
| `companion-mt12-surface-windows-<version>.exe` | Companion with the car simulator; installs next to a regular Companion. |

1. Back up your SD card.
2. Unzip the SD card zip onto the card (FAT32). It holds no models or radio settings, so yours
   stay. Delete an old `ezlap.lua`: the firmware reads EasyLap itself (telemetry or the AUX
   port).
3. Flash the `.bin` with [EdgeTX Buddy](https://buddy.edgetx.org) or from the bootloader.
4. Create a model: pick the car type and follow the setup wizard, with the wheels off the
   ground. You can stop half way: CAR SETUP > Continue setup picks up where you left off.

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
- [EZLap](https://github.com/tegots123/Radiomaster-MT12-EZLap-Telemetry): the EasyLap trackside
  (laptop program and the XIAO sketches) that sends the lap times to the radio.

## Status

Everything on this page is on `car/main` and passes the tests. Testing on a real MT12 is under
way, and EasyLap through the AUX socket is confirmed on the radio. Still to do: testing with a
car, translated text (the car screens are in English) and the first release.

---

## Based on EdgeTX

EdgeTX MT12 Surface is built on [EdgeTX](https://github.com/EdgeTX/edgetx), the open-source firmware for
R/C radios, under the same [GPLv2](LICENSE) license. For EdgeTX itself see the
[EdgeTX manual](https://manual.edgetx.org). EdgeTX MT12 Surface is not an official EdgeTX project:
report its problems in this repository, not to EdgeTX.

Some icon assets are provided by [ICONS8](https://icons8.com).
