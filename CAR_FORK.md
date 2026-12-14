# edgetx-car

A fork of [EdgeTX](https://github.com/EdgeTX/edgetx) for the **RadioMaster MT12**, aimed at RC cars:
on-road, off-road, crawling, drifting, drag racing and scale.

> **Safety:** this is experimental firmware for a radio that controls a real vehicle.
> Test every build in the simulator and on the bench (wheels off the ground) before driving.

## How it is built

- All fork changes sit behind the `CAR_FORK` CMake option, which is **ON by default for the MT12**
  (`PCB=X7`, `PCBREV=MT12`, preset `mt12`) and absent on every other radio.
  Build stock EdgeTX for the MT12 with `-DCAR_FORK=OFF`.
- In code, guard changes with `#if defined(CAR_FORK)` and keep them small, so merges from upstream stay easy.
- Pushing to any `car/**` branch runs `.github/workflows/car_fw.yml`, which tests and builds the
  MT12 firmware. Download the `.bin` from the run's *Artifacts* and flash it with EdgeTX Buddy or the SD card.

## Changes so far (phase 1)

| Area | Change |
|---|---|
| Startup safety | Throttle warning is always on for car models; the setting is shown locked |
| Startup safety | Throttle warning also triggers on held brake/reverse, not only forward |
| Wording | Remaining "Flight" labels (timer persistence, reset function) read "Drive" on surface radios |
| CI | MT12-only test and build workflow for `car/**` branches |

## Changes in `car/model-menus`

| Area | Change |
|---|---|
| Main screen | New **Drive** page: model name, clock, car battery (RxBt), link bars, radio battery; Timer 1 large; lap block (placeholders until EasyLap); ST/TH trim bars with values; D/R, steering expo and brake % |
| Main screen | New **Channels** page: first 6 channels with their names, centred bars and % |
| Main screen | PAGE / view keys switch between Drive and Channels; drive mode name shown under the timer only when the model uses drive modes |
| Model menu | Order: Select, Setup, Drive Modes, Telemetry, Display, then Inputs, Mixes, Outputs, Curves, Logical Switches, Special Functions, Scripts |
| Wording | "Pre-start Checks" reads "Startup checks" on surface radios |

| Model Setup | New **Car type** row (Race / Bash / Crawler / Drift), saved per model in the 2 spare model bits (`carType` in the model YAML) |
| Main screen | **Race**: the Drive page above. **Bash**: Timer 1 and car battery in big digits, ST/TH trims. **Crawler**: top-view chassis whose front/rear wheels follow the steering outputs, channel values, D/R, 4WS mode and brake. **Drift**: Race layout for now |

Crawler rear steering: the first output channel other than CH1 that has a mix from the steering
input (Input 1) or the steering wheel is drawn as the rear axle; the strip names the mode
(FRONT, CRAB, COUNTER) from the signs of CH1 and that channel.

How the rates strip is read: **D/R** and **EXP** come from the input line of Input 1 (steering)
that is active right now (switch and drive mode respected); **BRK** is the weight of the active
Input 2 (throttle) line that covers the brake side (`x<0` or both sides).

## User guide

### Installing
1. Download the latest *edgetx-car MT12 firmware* artifact from the Actions tab and flash the `.bin`
   with EdgeTX Buddy (or copy it to `/FIRMWARE` and flash from the bootloader).
2. Copy `sdcard/SCRIPTS/TOOLS/ChassisSetup.lua` to `/SCRIPTS/TOOLS/` on the SD card.
3. Optional: put chassis setup sheets in `/CARSETUP/<model name>.yml` (the file name must match the
   model name, e.g. model `MRXME` -> `/CARSETUP/MRXME.yml`).

### Simulator and Companion on Windows
The *edgetx-car Windows Companion* workflow builds `companion-car-windows-<version>.exe` with the
MT12 car simulator. It installs as **"EdgeTX Companion <version> Car"**, next to a regular
Companion. Add a radio profile for the RadioMaster MT12, open a model and start the simulator.

The model editor has a **Car** tab: the car type, and every car setting in the same sections as
CAR SETUP on the radio, each with a short explanation, switch pickers, a *Reset to defaults*
button, and the same previews as the radio (steering and throttle curves, ABS, traction and
launch over time).

### Main screen
- Roller or PAGE keys switch between **Drive**, **Laps** and **Channels**.
- **Drive** depends on the car type: Race (big timer, last/best/target, trims, D/R / EXP / BRK),
  Bash (big timer and car battery, trims), Crawler (wheel angles, channels, 4WS mode),
  Drift (gyro gain and steering expo big, steering output).
- The big timer is Timer 1, the lap running now, or the run (CAR SETUP > Laps & race).
- **LAUNCH** shows under the timer when launch control is armed, and blinks while it runs.
- **Laps**: newest lap first, best inverted, best / average, difference to the lap target.
  ENTER opens a menu: mute or unmute lap voice, **All laps** (every lap of the run with the
  difference to the best lap and to the target), clear the run.
- Model name shown **inverted** = racing mode is on: menus are locked and a key press says so.
- Hold **ENTER while switching the radio on** to go straight to the model list.
- **Laps > ENTER > Set target = best** makes your best lap of the run the lap target.
- Bash page: cell count and volts per cell next to the car battery (blinks under the alarm).

### Models
- **Create model** asks the car type (Race, Bash, Crawler, Drift) and applies its template:
  the main screen, channel names and presets are ready at once.
- The model list shows each model's car type on the right. ENTER > **Sort by car type**
  groups the models (Race, Bash, Crawler, Drift), keeping their order within a type.

### Car Setup (MDL > CAR SETUP, page 3)
A list of the car functions, each with what it does now on the right (`standard` = unchanged,
`ABS ON 12Hz`, `4WS CH3 Counter`). The list starts with what the car type uses most (a crawler
starts with Steering and 4WS, a drift car with Gyro). ENTER opens the function's own screen;
EXIT goes back. **Long ENTER** on a line or screen shows its help. Screens that shape the outputs
show a live preview on the right while you edit.

A setting that a knob controls shows **S1..S4** (inverted) with the knob's live value and can't
be edited while the knob is assigned. A setting a trim switch adjusts shows **T1..T5**.

| Screen | Settings | Preview |
|---|---|---|
| Steering | dual rate and expo (the active input line), left/right end, turn and return speed | steering curve, live wheel position |
| Throttle | forward/brake rate, full forward / full brake trigger point, forward/brake expo, punch | throttle curve, live trigger |
| Neutral/engine | neutral brake (+ switch), idle up (+ switch), engine cut switch and position | throttle output, NB / IDLE / CUT tags |
| Launch | launch throttle, arm switch, hold time, ramp time | throttle over time; title shows SET / READY / GO |
| ABS | on/off, switch, trigger point, release, pulse rate, duty, delay | brake over time with the pulses |
| Traction | on/off, switch, mode; Pulse: trigger point, cut, pulse rate, duty; Ramp: rise time (only the rows of the mode are shown) | throttle over time |
| 4WS | rear steering channel, mode (front / counter / crab / rear), rear rate | car from above, wheels turning |
| Dual ESC | front ESC channel, mode (4WD / front / rear), front rate | front and rear outputs |
| Gyro | gain channel, gain 1, gain 2, gain 2 switch | active gain |
| Brake mix | brake channel, rate | throttle and brake outputs |
| Track keys | T1..T5: Trim (normal) or ST D/R, ST expo, TH fwd, Brake, Punch, Neut brk, ABS, Traction, Gyro, 4WS mode, ESC mode, Lap tgt | |
| Knobs | S1..S4: function (forward/brake rate, punch, neutral brake, gyro gain, 4WS rate, ESC rate, ABS release, TC cut) and its value at the knob's min and max | knob position and value |
| Laps & race | lap target, big timer, lap voice, lap beeps, racing mode switch | |
| Safety | throttle warning (always on), cell alarm (volts per cell), cell count (Auto or 1S..8S), live battery, where failsafe is set | |
| Channels | steering and throttle channel | |
| Template | names the channels and sets presets for the car type (ENTER twice) | |

How it works:
- **Full forward / full brake at**: the trigger travel where full throttle or brake is reached (e.g. 80 %).
- **Punch**: the throttle jumps to this level as soon as it leaves neutral; full trigger stays full.
- **Launch**: arm with the switch, hold the trigger at neutral (READY), pull: the throttle stays at the
  launch value for the hold time, then ramps to the trigger over the ramp time.
- **Knobs**: a knob overrides the setting while it is assigned; turning it shows the value.
- 4WS / dual ESC / gyro / brake mix **replace** the output of the channel you pick. Only channels no
  other car function uses can be picked; if two functions end up on one channel (file edited by hand),
  the first in the order steering, throttle, 4WS, ESC, gyro, brake mix keeps it and the other shows
  `CHx busy` and is off.
- Two knobs can't share a function (if a file has it, the first knob wins). A trim switch on a
  setting a knob controls shows `KNOB S1` and changes nothing. Only pots and sliders can be knobs.
- Neutral, forward and brake come from the trigger and wheel themselves; trims are kept as an
  offset, so a trim is never a pulled trigger. Servo speed and traction ramp keep exact timing at
  1000 Hz.
- Safety: battery sensor (RxBt unless chosen), cell count only from a believable pack reading
  (`cells?` otherwise), receiver supply sensor and alarm.
- Template resets 4WS, ESC, gyro, brake mix, neutral brake and lap voice first, then applies the
  car type's presets; channel names from other templates are cleared, your own names are kept.

Settings are stored in the model file as User Data `car` (only values that differ from the default;
switches by name, as in the rest of the model file).

### EasyLap
The firmware reads the trackside text (`EZ WAIT`, `L0 START`, `L12 23.456`) from the CRSF flight-mode
sensor. Laps show on the Drive and Laps pages, are spoken (or, with a lap target, the difference to
the target is spoken), and are logged to `/LOGS/ezlap.csv` (time, model, lap, ms, car battery volts). With ELRS on both modules, telemetry
sensors from the external (trackside) module are ignored, so voltage and link come from the car.
`ezlap.lua` is no longer needed.

### Chassis Setup tool (SYS > TOOLS > Chassis Setup)
Current setup values (ENTER edits; front then rear), setups (ENTER = make current, long ENTER =
copy, best EasyLap lap per setup), history (every change; ENTER = lap average before/after),
gearing (FDR and rollout from `Spur`, `Pinion`, `Internal`, `Tire dia`), pinion table, lap graph
of the last run (with the car battery per lap when it was logged), params (side, step, min, max). Names, option lists and track notes (`note:`) are
edited on the PC.

## Roadmap

| # | Step | Status |
|---|---|---|
| 1 | Base: `CAR_FORK` flag, MT12 CI, throttle warning always on (incl. held brake), wording | Done (`car/phase1-base`) |
| 2 | Driving screens, car-first model menu, per-model car type | Done (`car/model-menus`) |
| 3 | Track keys with value popup | Done (`car/functions`) |
| 4 | EasyLap in the firmware: lap block, Laps page (80 laps), voice/beeps, lap navigate, racing mode, CSV log, car telemetry from the internal module | Done (`car/functions`) |
| 5 | Car Setup: steering | Done (`car/functions`) |
| 6 | Car Setup: throttle | Done; full-throttle/brake trigger point, launch control with hold and ramp (`car/ux-review`). The 70:30 trigger split is mechanical on the MT12 |
| 7 | ABS | Done, with live preview (`car/ux-review`) |
| 8 | Traction control (pulse / ramp) | Done (`car/functions`) |
| 9 | Mixing presets: 4WS, dual ESC, gyro, brake mix | Done (`car/functions`) |
| 10 | Model tools: car-type template, ENTER at power-on for the model list, car battery alarm | Done (`car/functions`); model list sorted by car type not included |
| 11 | Chassis setup sheets with history (Lua tool) | Done (`car/setup-tools`) |
| 12 | Setup tools: gearing, rollout, pinion table, lap graph (with battery voltage), track notes | Done (`car/setup-tools`, `car/ux-review`) |
| 13 | Drift screen | Done (`car/functions`) |
| 14 | UX review: CAR SETUP as a hub with one screen per function and live previews, knob controls, big timer choice, launch tag, Laps menu and All laps, racing-mode message | Done (`car/ux-review`) |
| 15 | Windows Companion with the car simulator, and a Car tab in the model editor | Done (`car/setup-tools`, `car/ux-review`) |
| 16 | Tests: unit tests for every car function; CI saves a picture of every car screen to the `shots/<branch>` branch | Done (`car/ux-review`) |
| 17 | Polish: new-car wizard, list order per car type, help on long ENTER, knob/trim tags, per-cell alarm, target from best lap, car types in the model list and sort, Companion switches and previews, more tests | Done (`car/ux-polish`) |
| 18 | Translated strings, releases | To do |

Not planned: touch-screen features, motion steering, brand-specific servo/ESC programming.

## Staying in sync with upstream

```sh
git remote add upstream https://github.com/EdgeTX/edgetx.git
git fetch upstream
git merge upstream/main   # or a release tag such as v2.12.x
```
