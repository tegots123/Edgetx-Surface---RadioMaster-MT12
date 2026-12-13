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

## Roadmap

1. **Base:** build flag, CI, startup safety, wording *(in progress)*
2. **Car setup core:** steering (L/R endpoints, dual rate, expo, speed), throttle (forward/brake endpoints and expo,
   neutral trim, punch, brake mix), per-track setups, lap/race timers, ESC/motor telemetry
3. **Discipline modules:** ABS and traction control, 4WS and dig for crawlers, drift gyro gain,
   drag launch control and line lock, nitro idle-up, automatic lights
4. **Polish:** simulator/Companion support, manual, releases tracking upstream EdgeTX

## Staying in sync with upstream

```sh
git remote add upstream https://github.com/EdgeTX/edgetx.git
git fetch upstream
git merge upstream/main   # or a release tag such as v2.12.x
```
