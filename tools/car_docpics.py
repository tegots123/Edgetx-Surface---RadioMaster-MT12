#!/usr/bin/env python3
# edgetx-car: README pictures from the car screen captures.
#   CAR_SHOTS=/tmp/shots ./gtests-radio --gtest_filter=CarTest.Screenshots
#   tools/car_docpics.py /tmp/shots docs/car
# The captures (128x64, grey 0 = pixel, 200 = background) are drawn 3x in the
# MT12's screen colours with a dark frame (400 x 208).
import glob, os, sys
from PIL import Image
SRC = sys.argv[1]
DST = sys.argv[2]
BG, PX, FRAME = (178, 196, 170), (20, 24, 20), (30, 30, 30)

def find(name):
    p = os.path.join(SRC, name + ".png")
    if os.path.exists(p): return p
    g = glob.glob(os.path.join(SRC, name))
    if len(g) == 1: return g[0]
    raise SystemExit("not found: " + name + " " + str(g))

def pic(src, out):
    im = Image.open(find(src)).convert("L")
    w, h = im.size
    rgb = Image.new("RGB", (w, h))
    px = im.load(); o = rgb.load()
    for y in range(h):
        for x in range(w):
            o[x, y] = PX if px[x, y] < 100 else BG
    big = rgb.resize((w * 3, h * 3), Image.NEAREST)
    frame = Image.new("RGB", (w * 3 + 16, h * 3 + 16), FRAME)
    frame.paste(big, (8, 8))
    frame.save(os.path.join(DST, out + ".png"))

MAP = {
  # main screen
  "drive-race": "main_Race_0", "drive-bash": "main_Bash_0", "drive-crawler": "main_Crawler_0",
  "drive-drift": "main_Drift_0", "laps": "main_Race_1", "all-laps": "all_laps",
  "channels": "main_Race_3", "track-key-popup": "main_Race_popup", "launch-armed": "main_Race_launch",
  "telemetry-page": "main_telemetry", "drive-race-timer": "main_Race_race", "time-up": "main_Race_timeup",
  "run-summary": "run_summary", "laps-lapkey": "main_Race_1_lapkey", "laps-after-race": "main_Race_1_after",
  "laps-long": "main_Race_1_long", "drive-profile": "main_Race_profile", "quick-adjust": "quick_Race",
  "quick-adjust-crawler": "quick_Crawler",
  # car setup hub
  "setup-race": "hub_type_Race", "setup-crawler": "hub_type_Crawler",
  "setup-drift": "hub_type_Drift",
  # car setup screens
  "steering": "setup_*_Steering.png", "throttle": "setup_*_Throttle.png",
  "neutral-idle": "setup_*_Neutral_idle.png",
  "abs": "setup_*_ABS.png", "traction": "setup_*_Traction.png",
  "4ws": "setup_*_4WS.png", "dual-esc": "setup_*_Dual_ESC.png", "gyro": "setup_*_Gyro.png",
  "brake-mix": "setup_brakemix_two", "track-keys": "setup_*_Track_keys.png",
  "knobs": "setup_*_Knobs.png", "laps-race": "setup_laps_manual", "safety": "setup_*_Safety.png", "template": "setup_*_Template.png",
  "servos": "setup_*_Servos.png", "servo": "servo_ch1", "racing-mode": "setup_*_Racing_mode.png",
  "quick-adjust-setup": "setup_*_Quick_adjust.png",
  "race-timer": "setup_race_timer_on", "tank": "setup_tank_on", "aux-list": "aux_list",
  "aux-channel": "aux_1", "aux-momentary": "aux_2", "lights": "setup_lights_on", "lights-2": "setup_lights_2",
  "profiles": "setup_profiles", "steering-p2": "setup_steering_p2", "telemetry-setup": "setup_telemetry",
  "steering-curve": "setup_steering_points", "throttle-curve": "setup_throttle_points",
  "launch-profile": "setup_launch_profile", "trans-brake": "setup_launch_trans",
  "knob-trim-tags": "setup_throttle_editing", "help": "help_Launch",
  "wizard-1": "wizard_1", "wizard-3": "wizard_3", "wizard-4": "wizard_4",
}
for out, src in MAP.items():
    pic(src, out)
print(len(MAP), "pictures")
