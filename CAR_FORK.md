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

## Roadmap

Each step gets its own `car/...` branch and CI build. Every function below writes normal
EdgeTX mixes, curves and logical switches, so model files stay standard EdgeTX.

| # | Step | Status |
|---|---|---|
| 1 | **Base:** `CAR_FORK` build flag, MT12 CI, throttle warning always on (incl. held brake), car wording | Done (`car/phase1-base`) |
| 2 | **Driving screens and menus:** Drive and Channels pages, car-first model menu, per-model **Car type** (Race / Bash / Crawler / Drift) picking the main screen | Done (`car/model-menus`) |
| 3 | **Track keys:** map trim switches, knob and buttons to named functions (ST trim, ST D/R, throttle ATL, brake %, steering expo, ABS on/off, gyro gain, drive mode); the value pops up large for ~2 s when changed | Planned |
| 4 | **EasyLap in the firmware:** read the trackside FM text (`L<n> <time>`); fill the Drive lap block; lap voice and best/slower beeps; **lap list** page (up to 80 laps); **lap navigate** (target lap time, ahead/behind on screen and voice); **racing mode** (locks menus, only Drive page and track keys work); lap log tagged with the current chassis setup; car voltage taken only from the internal module's receiver | Planned |
| 5 | **Car Setup: Steering tab:** left/right end points, dual rate, expo, separate turn and return speed, subtrim, reverse | Planned |
| 6 | **Car Setup: Throttle tab:** forward/brake split (50:50 ... 100:0), forward and brake end points and expo, punch, neutral (drag) brake, idle up, engine cut, start/launch | Planned |
| 7 | **ABS:** trigger point, release %, pulse rate, duty, start delay, live brake-pulse preview, switch and track-key control | Planned |
| 8 | **Traction control:** mode **Pulse** (trigger point, cut %, pulse rate, duty) or **Ramp** (forward rise time); switch and track-key control | Planned |
| 9 | **Mixing presets:** 4WS (front / counter / crab / rear), dual ESC (front / rear / 4WD), gyro gain (knob, two gains per group, per drive mode), brake mixing to a second channel | Planned |
| 10 | **Model tools:** setup wizard by car type (inputs, mixes, channel names, main screen, voice and alarm defaults), quick model picker by holding a key at power-on, model list sorted by car type, simple telemetry limit alarms | Planned |
| 11 | **Chassis setup sheets:** per-model parameter list and setups on the SD card (`/CARSETUP/<model>.yml`), current setup, change history with EasyLap before/after times | Planned |
| 12 | **Setup tools:** gearing (FDR) and rollout from spur, pinion, internal ratio and tire diameter; pinion comparison table; tire wear tracking; track notes per setup; run log graph (car voltage, lap times) | Planned |
| 13 | **Drift screen:** gyro gain and steering expo large, counter-steer on the strip | Planned |
| 14 | **Polish:** simulator/Companion support, manual, releases tracking upstream EdgeTX | Planned |

Not planned: touch-screen features (MT12 screen is monochrome), motion steering (no motion
sensor known in the MT12), brand-specific servo/ESC programming (only later as Lua scripts).

## Staying in sync with upstream

```sh
git remote add upstream https://github.com/EdgeTX/edgetx.git
git fetch upstream
git merge upstream/main   # or a release tag such as v2.12.x
```
