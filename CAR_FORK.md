# EdgeTX MT12 Surface: developer notes

A fork of [EdgeTX](https://github.com/EdgeTX/edgetx) for the **RadioMaster MT12**, aimed at RC cars:
on-road, off-road, crawling, drifting, drag racing and scale. What it does, with a picture of
every screen, is in the [README](README.md); how every function works is in the
[user guide](USER_GUIDE.md). This file is about how the fork is built and kept up.

> **Safety:** this is experimental firmware for a radio that controls a real vehicle.
> Test every build in the simulator and on the bench (wheels off the ground) before driving.

## How it is built

- All fork changes sit behind the `CAR_FORK` CMake option, which is **ON by default for the MT12**
  (`PCB=X7`, `PCBREV=MT12`, preset `mt12`) and absent on every other radio.
  Build stock EdgeTX for the MT12 with `-DCAR_FORK=OFF`.
- Fork code lives in its own files: `radio/src/car/car.h` and `car.cpp` (settings, car functions
  in the mixer, laps, race timer, run statistics, profiles, telemetry, alarms),
  `radio/src/gui/128x64/view_main_car.cpp` (Drive, Laps, Telemetry, Channels pages, run summary),
  `radio/src/gui/128x64/model_car_setup.cpp` (CAR SETUP: the car type and five groups, their
  screens, equipment show/hide, quick adjust, the resumable wizard, copy from model), `companion/src/modeledit/carpanel.cpp` (Companion's Car tab) and
  `sdcard/SCRIPTS/TOOLS/ChassisSetup.lua`.
- Changes to EdgeTX files are small and guarded with `#if defined(CAR_FORK)`, so merges from
  upstream stay easy.

### Settings

- Every car setting is one `int16_t` in `CarSettings`, declared once in the `CAR_SETTINGS(X)` table
  in `car.h`: field, key, min, max, default. Saving, loading, defaults, clamping and the tests all
  come from that table. Add a setting there, then its row on a CAR SETUP screen and its field in
  `carpanel.cpp` (same key, range and default).
- Saved in the model file as User Data `car`: `key=value;` pairs, only values that differ from the
  default, switches by name (`SA2`, `!SB0`). Unknown keys are ignored on load (older/newer fork
  versions) and kept by Companion.
- Laps: `lsr` (lap source: 0 Auto, 1 AUX port, 2 telemetry, 3 lap button). EasyLap text has
  two links with their own priming and repeat filter (`lapTextFrom()`): the FM sensor
  (`carLapText()` from crossfire.cpp) and the AUX port. The AUX port is the MT12's AUX socket
  (S pin = PB0, the servo-test port, which has no UART: EXTI0 times each edge with the DWT cycle
  counter into a queue and `readAuxSocket()` rebuilds 115200 8N1 in `carTimingTick()`; a socket
  line counts the second time in a row) and the internal AUX1 header (`serialGetPortCtx()` / the
  driver's `getByte` of the port in `UART_MODE_LUA`, only while the lap source takes the AUX
  port, otherwise a Lua script may use it). The socket is read whatever the lap source, so
  SYS > TOOLS > PWM output (`radio_servo_pwm.cpp`) refuses while a lap receiver drives the pin
  (`carAuxSocketPwm()`). SYS > HARDWARE > AUX socket (`g_eeGeneral.carAuxSocket`, the 2 spare
  bits after `ppmunit`, YAML key `carAuxSocket`, also in Companion's hardware panel) picks Laps
  (default: lap lines), Servo (the servo tools; the pin is only watched) or Off (left alone).
  In Auto the FM text is only
  noted while AUX lap text came in the last 3 s; a lap number already recorded with the same
  time is the other link's copy, not a new run.
- Spoken messages: `carPromptNames` in `car.cpp` and `sdcard/car_prompts.csv` list the same
  files in the same order (a test checks it); CI makes the English voice files from the csv.
- Track profiles: the settings in `CAR_PROFILED` have three values. `carSettings` holds the
  active profile; profile 1 is saved under the plain keys, profiles 2 and 3 as `2key` / `3key`,
  only where they differ from profile 1. P2/P3 follow P1 until they are changed.
- Baselines: a snapshot of a profile's `CAR_PROFILED` values as the car uses them (the tuning;
  where a knob decides a value with pickup off, the knob's value; servo limits are model data
  and never part of it). Restoring forces a pickup on every knob (`knobForce`) so knob-set
  values hold until the knob reaches them; `carBaselineChanges()` counts against what the car
  uses now. Saved as `4@=MMDDhhmm;` (P1; `5@` / `6@` for P2 / P3, 0
  without a clock) and `4key=v;` where the snapshot differs from the defaults. The save
  buffer (`CAR_TEXT_MAX`) counts three full baselines, and the densest-setup test fills them.
- UI state that belongs to the model is also a setting: `eqh` (hidden equipment bits),
  `pgh` (main screen pages the roller skips: 1 Laps, 2 Telemetry, 4 Channels; the Drive page
  always shows, `carPageShown()` / `carNextPage()` in view_main_car.cpp),
  `kpu` (knob pickup), `wzs` (setup wizard: 2 bits a step for the seven steering, throttle,
  ESC and failsafe steps, 0 pending / 1 configured / 2 verified), `wzr` (the receiver step,
  the wizard's first, kept apart so `wzs` stays as it was), `wzf` (1 = left half way, 4 = the
  receiver confirmed by the driver because the radio gets no telemetry; 2 was the earlier
  power-cycle failsafe check and is dropped at load) and `wg1`-`wg8` (for each verified step a
  signature of what it checked: the channel and its output as the servo gets it, for the
  failsafe also the radio's own failsafe, for the receiver each RF module's type, protocol and
  receiver number). `carPeriodic()` compares them with the model as it is, so a change from
  anywhere (screens, Outputs, Model setup, Companion) makes the step configured again, and it
  verifies the receiver step whenever telemetry streams; `carWizardState()` /
  `carWizardSetState()` are the only way in.
- The failsafe check cuts the signal without touching the model: `carRfOff()` sets a RAM-only
  state that `getRequiredProtocol()` (pulses.cpp, one guarded line) answers with
  `PROTOCOL_CHANNELS_NONE`, so the pulses code deinits and powers down the modules exactly as
  for RF OFF, and re-inits them when the state clears. `carRfReturn()` / `carPeriodic()` bring
  the signal back only with the trigger inside the car's neutral band, after 15 s at the most
  whatever the screen does; the Drive page's top line shows the state meanwhile.
- Ranges may use the enums (`CAR_KEY_COUNT - 1`, `CAR_KNOB_COUNT - 1`, `CAR_AUX_SRC_MAX`): the
  table is only expanded with ranges after the header.

### Car layer in the mixer

- `carApplyFunctionsAt(q, count, now, wheel, trigger)` runs on the mixer outputs just before the
  output limits. It works on a static copy of the settings with the knob values applied (the
  mixer task's stack is small: no big locals there).
- Neutral, forward and brake come from the wheel and trigger; the channel value at rest (trims) is
  kept as an offset. Speeds use 1/256 positions so timing is exact at 1 kHz.
- Channel ownership: `channelOrder()` lists every channel setting in priority order; a later
  function on a taken channel is off (`carChannelOwned`). Lights may share channels with lights.
- Knob jobs on EdgeTX's inputs (steering D/R and expo, forward and brake rate): the inputs are
  the only place they live. `carKnobJobSet()` writes the knob as the source of the steering
  input's weight or expo, or of the throttle input's forward / brake line weight (splitting
  the throttle line in two, joining it again when both are plain), and gives the line its own
  value back when the job goes. `scanInputJobs()` (each `carPeriodic`, and on load / reset)
  finds them, also when set by hand on MDL > Inputs; the mixer then keeps the car setting
  behind each job neutral and `effective` shows the knob's value. Old `kn*Fn` values for these
  jobs (earlier builds, Companion's Car tab) move onto the inputs at load.
- Knobs (`applyKnobs`): with pickup on, a knob leaves the saved value alone until it reaches or
  crosses it (clamped to the knob's range), then writes what it sets back into `carSettings`,
  marked for saving 500 ms after the last change on the mixer's clock. Loading, a profile
  change, a baseline restore and racing mode unlocking re-arm it; after a restore the hold
  applies with pickup off too, until the knob reaches the value or the profile changes. The
  screens read `carKnobPickupDir()`.
- Copy from model (`carSettingsCopyFrom`): the other model's car type and settings text; the
  setup wizard's states start over (all pending, `CAR_WIZ_RUNNING`), since the checks were
  that car's.
- Warnings (`raiseWarning`): the alarms keep their warning up while the condition holds (3 s
  after); the Drive pages draw it on the top line. `carShowPopup()` is passing feedback, drawn
  as a strip over the bottom line, and never replaces a warning.

### Tests and pictures

- `radio/src/tests/car_tests.cpp`: car functions, settings round trips (every setting changed),
  profiles, laps, race timer, logs (on a scratch SD card), telemetry, and screen editing with key
  presses. `carTestClockMs` fixes the lap/race/telemetry clock in tests.
- `CAR_SHOTS=<folder>` makes the Screenshots test write a PNG of every car screen; CI publishes
  them to the `shots/<branch>` branch, and `docs/car/` holds the README's copies (3x, MT12
  colours).

## CI and releases

| Workflow | When | What |
|---|---|---|
| `car_fw.yml` | push to `car/**`, pull requests into `car/main`, on demand, from the release | MT12 tests (and screen pictures), firmware build |
| `car_companion.yml` | push to `car/**`, on demand, from the release | MT12 simulator module, Windows Companion "Companion <version> MT12 Surface" |
| `car_upstream.yml` | Mondays, on demand | EdgeTX `main` → `car/main` pull request, test merge, MT12 tests on the merged code, result on the pull request |
| `car_sdcard.yml` | from the release, on demand | SD card zip: EdgeTX's latest `bw128x64` files and English voice pack, the car voice messages (Piper voice, from `sdcard/car_prompts.csv`), Chassis Setup tool, `CARSETUP` folder |
| `car_release.yml` | `surface-v*` tag, on demand | firmware + Companion + SD card; a **draft** release (nothing public until published by hand); on demand it is a dry run unless *Only build* is off, and *files branch* puts the files on `builds/test` |

EdgeTX's own scheduled jobs come along with every merge from EdgeTX: the nightly release
(`nightly.yml`, every radio built each night and published as a public "Nightly Build"), the
branch sync (`sync_repos.yml`, force-pushes `main` and `2.11`) and the issue auto-close
(`auto_close.yml`). Each has one added line, `if: github.repository == 'EdgeTX/edgetx'` (the
same check EdgeTX uses for its web simulator), so they show as skipped here. Keep that line if a
merge from EdgeTX conflicts on it. EdgeTX's other workflows only run on pushes to `main`, EdgeTX
version tags, pull requests or by hand.

## Staying in sync with upstream

`car/main` is the default branch and follows EdgeTX `main` (3.1 development), so the final 3.1
release is a merge away. The weekly pull request does the work; by hand:

```sh
git remote add upstream https://github.com/EdgeTX/edgetx.git
git fetch upstream
git checkout car/main
git merge upstream/main      # or a release tag when 3.1 is out
```

Conflicts are usually in the few EdgeTX files with `CAR_FORK` blocks: keep both sides.

## Roadmap

| # | Step | Status |
|---|---|---|
| 1 | Base: `CAR_FORK` flag, MT12 CI, throttle warning always on (incl. held brake), wording | Done |
| 2 | Driving screens, car-first model menu, per-model car type | Done |
| 3 | Track keys with value popup | Done |
| 4 | EasyLap in the firmware: lap block, Laps page, voice/beeps, lap navigate, racing mode, CSV log | Done |
| 5–9 | Car Setup: steering, throttle, launch, ABS, traction, 4WS, dual ESC, gyro, brake mix | Done |
| 10 | Model tools: car-type templates, model list sorted by car type, battery alarms | Done |
| 11–12 | Chassis setup sheets with history, gearing, pinion table, lap graph (Lua tool) | Done |
| 13 | Drift screen | Done |
| 14 | CAR SETUP as a hub with one screen per function and live previews | Done |
| 15 | Windows Companion with the car simulator and a Car tab | Done |
| 16 | Tests for every car function; screen pictures from CI | Done |
| 17 | Polish: new-car wizard, help on long ENTER, knob/trim tags, per-cell alarm, target from best lap | Done |
| 18 | Fixes: one function per channel, first knob wins, trims never a pulled trigger, exact timing at 1 kHz, battery sensor choice, EasyLap from the trackside module only | Done |
| 19 | Servos screen with test sweep, steering D/R and expo, reset per screen and changed marks, racing locks per trim and knob | Done |
| 20 | Quick adjust, setup wizard, copy from model, track key feedback (beeps/voice) | Done |
| 21 | Lap key and lap switch (EasyLap kept), race timer, run summary and run log, chassis setup per lap | Done |
| 22 | 5-point curves, brake speed, ABS by steering, trans brake, launch profile, second steering servo with Ackermann, brake mix delay/ABS and a second brake channel, tank mix, aux channels, lights | Done |
| 23 | Track profiles, Telemetry page, temperature alarm, speak telemetry | Done |
| 24 | Default branch `car/main`, weekly EdgeTX update pull request, release workflow (drafts) | Done |
| 25 | Fixes: reset per screen keeps other screens' settings, templates keep P2/P3, no sweep on any motor, racing mode closes open menus and Lua tools, settings that do nothing left out of quick adjust (keys and knobs say why), first-version end points moved to the servo limits, save space for the densest setup, quick adjust Gyro G1/G2 (the gain in use, first on a drift car) | Done |
| 26 | Channels page: pick any of the 32 channels (closer rows for 7-8, screens of eight with ENTER), picker with live outputs and the module's sent range; crawler page follows it and its configured steering channel; ENTER on the Channels page always opens the picker, the roller scrolls through more than eight; Servos list with all 32 channels | Done |
| 27 | CAR SETUP in five groups with unused equipment hidden; a baseline per profile (save / restore the tuning, calibration kept apart); warnings on the top line over adjustment feedback (bottom strip); optional knob pickup with a direction arrow; resumable setup wizard (pending / configured / verified, Continue setup, failsafe check across a power cycle) | Done |
| 28 | Fixes: copying another model's setup starts the setup checks over; a verified check is undone when what it checked changes later (sub-trim, reverse, end points, PPM centre, channel, the radio's failsafe); baselines hold the values the car uses and a restore holds knob-set values until the knob reaches them (also with pickup off); a knob's value saved half a second after it rests | Done |
| 29 | Knobs on EdgeTX's inputs: steering D/R and expo, forward and brake rate become the input's weight or expo (as on MDL > Inputs, the whole knob travel), found there when set by hand; the other knob jobs stay car functions | Done |
| 30 | Knobs pick their line when turned (Knobs, Racing mode); only real pots listed (MT12: S1, S2, also in Companion); setup wizard: a receiver step (verified by telemetry, bind from the screen, manual confirm with telemetry off, NO RECEIVER on the steps that need it) and a failsafe check that cuts the signal for 5 s with the radio on (link drop confirmed, back only at neutral) | Done |
| 31 | Main screen pages per model: Laps, Telemetry and Channels can be hidden (CAR SETUP > Driver controls > Pages, also in Companion); the roller, PAGE keys and page dots skip them | Done |
| 32 | Lap source per model: Auto, AUX port, telemetry or lap button. EasyLap `EZ <text>` lines read from the AUX port in LUA mode (115200), `EZ NOLINK` shown as no trackside link; in Auto the FM text only counts after 3 s without AUX laps, and a lap from both links counts once | Done |
| 33 | EasyLap on the MT12's AUX socket: the S pin read in software (115200 8N1), a line counts the second time in a row, the ESP32 powered from the socket; SYS > HARDWARE > AUX socket: Laps, Servo or Off (also in Companion); SYS > TOOLS > PWM output keeps off a lap receiver | Done |
| 34 | Testing on a real MT12 and car; first release | In progress (MT12: EasyLap on the AUX socket confirmed) |
| 35 | Translated strings | Not planned for now |

Not planned: touch-screen features, motion steering, brand-specific servo/ESC programming.
