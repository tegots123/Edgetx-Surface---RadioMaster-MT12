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
2. Copy `sdcard/SCRIPTS/TOOLS/CarSetup.lua` to `/SCRIPTS/TOOLS/` on the SD card.
3. Optional: put chassis setup sheets in `/CARSETUP/<model name>.yml` (the file name must match the
   model name, e.g. model `MRXME` -> `/CARSETUP/MRXME.yml`).

### Simulator on Windows
The *edgetx-car Windows Companion* workflow builds `companion-car-windows-<version>.exe` with the
MT12 car simulator. It installs as **"EdgeTX Companion <version> Car"**, next to a regular
Companion. In Companion, add a radio profile for the RadioMaster MT12, open a model and start the
simulator. Companion keeps the car type and the car settings (User Data) when it saves models;
the car settings themselves are edited on the radio or in the simulator (Car Setup page), not in
Companion's model editor.

### Main screen
- Roller or PAGE keys switch between **Drive**, **Laps** and **Channels**.
- **Drive** depends on *Model Setup > Car type*: Race (timer, laps, trims, D/R / EXP / BRK),
  Bash (timer and car battery big, trims), Crawler (wheel angles, channels, 4WS mode),
  Drift (gyro gain and steering expo big, steering output).
- **Laps**: newest lap first, best inverted, best / average, lap-navigate deltas.
  ENTER = mute/unmute lap voice and beeps, long ENTER = clear the run.
- Model name shown **inverted** = racing mode is on (menus locked).
- Hold **ENTER while switching the radio on** to go straight to the model list.

### Car Setup (MDL > CAR SETUP, page 3)
All car functions of the model, grouped. With default values nothing is changed in the outputs.

| Group | Settings |
|---|---|
| Steering | steering channel, dual rate and expo (edit the active input line), left/right end, turn and return speed |
| Throttle | throttle channel, forward/brake rate and expo, punch, neutral brake (+ switch), idle up (+ switch), engine cut switch and position, launch limit (+ switch) |
| ABS | on/off, switch, trigger point, release, pulse rate, duty, start delay |
| Traction | on/off, switch, mode Pulse (trigger point, cut, pulse rate, duty) or Ramp (rise time) |
| 4WS | rear steering channel, mode (front / counter / crab / rear), rear rate |
| Dual ESC | front ESC channel, mode (4WD / front / rear), front rate |
| Gyro | gain channel, gain 1, gain 2, gain 2 switch |
| Brake mix | brake channel, rate |
| Track keys | T1..T5: Trim (normal) or ST D/R, ST expo, TH fwd, Brake, Punch, Neut brk, ABS, Traction, Gyro, 4WS mode, ESC mode, Lap tgt |
| Laps | lap target (lap navigate), lap voice, lap beeps |
| Racing / alarms | racing mode switch, car battery low voltage |
| Template | names the channels and sets presets for the car type (ENTER twice) |

Settings are stored in the model file as User Data `car` (only values that differ from the default).
4WS / dual ESC / gyro / brake mix **replace** the output of the channel you pick, so use a free channel.

### EasyLap
The firmware reads the trackside text (`EZ WAIT`, `L0 START`, `L12 23.456`) from the CRSF flight-mode
sensor. Laps show on the Drive and Laps pages, are spoken (or, with a lap target, the difference to
the target is spoken), and are logged to `/LOGS/ezlap.csv`. With ELRS on both modules, telemetry
sensors from the external (trackside) module are ignored, so voltage and link come from the car.
`ezlap.lua` is no longer needed.

### Car Setup tool (SYS > TOOLS > Car Setup)
Current setup values (ENTER edits; front then rear), setups (ENTER = make current, long ENTER =
copy, best EasyLap lap per setup), history (every change; ENTER = lap average before/after),
gearing (FDR and rollout from `Spur`, `Pinion`, `Internal`, `Tire dia`), pinion table, lap graph
of the last run, params (side, step, min, max). Names, option lists and track notes (`note:`) are
edited on the PC.

## Roadmap

| # | Step | Status |
|---|---|---|
| 1 | Base: `CAR_FORK` flag, MT12 CI, throttle warning always on (incl. held brake), wording | Done (`car/phase1-base`) |
| 2 | Driving screens, car-first model menu, per-model car type | Done (`car/model-menus`) |
| 3 | Track keys with value popup | Done (`car/functions`) |
| 4 | EasyLap in the firmware: lap block, Laps page (80 laps), voice/beeps, lap navigate, racing mode, CSV log, car telemetry from the internal module | Done (`car/functions`) |
| 5 | Car Setup: steering | Done (`car/functions`) |
| 6 | Car Setup: throttle | Done (`car/functions`); the 70:30 forward/brake trigger split is not included (it is a mechanical trigger setting); start/launch is a launch limit on a switch |
| 7 | ABS | Done (`car/functions`); no live preview graph yet |
| 8 | Traction control (pulse / ramp) | Done (`car/functions`) |
| 9 | Mixing presets: 4WS, dual ESC, gyro, brake mix | Done (`car/functions`) |
| 10 | Model tools: car-type template, ENTER at power-on for the model list, car battery alarm | Done (`car/functions`); model list sorted by car type not included |
| 11 | Chassis setup sheets with history (Lua tool) | Done (`car/setup-tools`) |
| 12 | Setup tools: gearing, rollout, pinion table, lap graph, track notes | Done (`car/setup-tools`); lap graph has lap times only (no voltage) |
| 13 | Drift screen | Done (`car/functions`) |
| 14 | Polish: Windows Companion with the car simulator (done, `car/setup-tools`); Companion model-editor pages for car settings, translated strings, releases | Partly done |

Not planned: touch-screen features, motion steering, brand-specific servo/ESC programming.

## Staying in sync with upstream

```sh
git remote add upstream https://github.com/EdgeTX/edgetx.git
git fetch upstream
git merge upstream/main   # or a release tag such as v2.12.x
```
