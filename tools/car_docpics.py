#!/usr/bin/env python3
# MT12 Surface: README pictures from the car screen captures.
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
  # main screen: Drive pages per car type, Laps, Telemetry, Channels
  "drive-race": "main_Race_0", "drive-bash": "main_Bash_0", "drive-crawler": "main_Crawler_0",
  "drive-drift": "main_Drift_0", "laps": "main_Race_1", "all-laps": "all_laps",
  "telemetry-page": "main_telemetry", "channels": "main_Race_3",
  "channels-8": "channels_8", "channels-more": "channels_12", "channels-next": "channels_12_next",
  "channels-pick": "channels_pick", "drive-crawler-picked": "main_Crawler_picked",
  "pages": "setup_pages_hidden", "drive-pages": "main_Race_pages",
  "laps-aux": "setup_laps_aux", "laps-nolink": "laps_nolink",
  "laps-notrackside": "laps_notrackside", "drive-nolink": "main_Race_nolink",
  # on the main screen
  "quick-adjust": "quick_Race", "quick-adjust-bash": "quick_Bash",
  "quick-adjust-crawler": "quick_Crawler", "quick-adjust-drift": "quick_Drift",
  "feedback-strip": "main_Race_popup", "launch-armed": "main_Race_launch",
  "drive-profile": "main_Race_profile", "warning": "main_Race_warning",
  "warning-crawler": "main_Crawler_warning", "knob-pickup-drive": "main_Race_pickup",
  "quick-adjust-baseline": "quick_baseline", "baseline-sure": "quick_baseline_sure",
  "baseline-restored": "main_Race_baseline",
  # laps, race timer, run summary
  "race-ready": "main_Race_ready", "drive-race-timer": "main_Race_race",
  "drive-bash-race": "main_Bash_race", "time-up": "main_Race_timeup", "last-lap": "main_Race_lastlap",
  "race-finish": "main_Race_finish", "run-summary": "run_summary", "laps-lapkey": "main_Race_1_lapkey",
  "laps-after-race": "main_Race_1_after", "laps-long": "main_Race_1_long",
  # car setup: the five groups, equipment shown or hidden, continue setup
  "setup-hub": "hub", "setup-continue": "hub_continue",
  "group-steering-throttle": "group_Steering_throttle", "group-equipment": "group_Equipment",
  "group-driver-controls": "group_Driver_controls", "group-race-runs": "group_Race_runs",
  "group-model-tools": "group_Model_tools", "group-equipment-hidden": "group_Equipment_hidden",
  "equipment-show-hide": "equip_showhide", "group-equipment-crawler": "group_Equipment_Crawler",
  "group-equipment-drift": "group_Equipment_Drift", "help-group": "help_group_Equipment",
  # car setup screens
  "steering": "setup_*_Steering.png", "steering-curve": "setup_steering_points",
  "steering-2nd-servo": "setup_steering_points_2", "steering-p2": "setup_steering_p2",
  "throttle": "setup_*_Throttle.png", "throttle-curve": "setup_throttle_points",
  "throttle-brake": "setup_throttle_points_2", "neutral-idle": "setup_*_Neutral_idle.png",
  "launch": "setup_*_Launch.png", "launch-profile": "setup_launch_profile",
  "trans-brake": "setup_launch_trans", "abs": "setup_*_ABS.png", "traction": "setup_*_Traction.png",
  "traction-ramp": "setup_traction_ramp", "4ws": "setup_7_4WS.png", "dual-esc": "setup_*_Dual_ESC.png",
  "gyro": "setup_*_Gyro.png", "brake-mix-one": "setup_*_Brake_mix.png",
  "brake-mix": "setup_brakemix_two", "track-keys": "setup_*_Track_keys.png",
  "knobs": "setup_*_Knobs.png", "laps-race": "setup_laps_manual", "safety": "setup_*_Safety.png",
  "setup-channels": "setup_*_Channels.png", "template": "setup_*_Template.png",
  "servos": "setup_*_Servos.png", "servo": "servo_ch1", "racing-mode": "setup_*_Racing_mode.png",
  "quick-adjust-setup": "setup_*_Quick_adjust.png", "copy-model": "setup_*_Copy_from_model.png",
  "race-timer": "setup_race_timer_on", "tank": "setup_tank_on", "aux-list": "aux_list",
  "aux-channel": "aux_1", "aux-momentary": "aux_2", "lights": "setup_lights_on",
  "lights-2": "setup_lights_2", "lights-3": "setup_lights_3", "profiles": "setup_profiles",
  "telemetry-setup": "setup_telemetry", "telemetry-setup-2": "setup_telemetry_3",
  "knob-trim-tags": "setup_throttle_editing", "help": "help_Launch", "help-car-type": "help_Car_type",
  "help-safety": "help_Safety", "knob-pickup-row": "setup_gyro_pickup", "knobs-input": "setup_knobs_input",
  "knobs-reversed": "setup_knobs_reversed", "steering-knob-input": "setup_steering_input",
  "knob-input-drive": "main_Race_input",
  "knobs-pickup": "setup_knobs_waiting", "knobs-pickup-list": "setup_knobs_pickup",
  "profiles-baseline": "setup_profiles_baseline",
  # setup wizard: receiver, steering, throttle, ESC, failsafe check (the signal off)
  "wizard-1": "wizard_1", "wizard-2": "wizard_2", "wizard-2-bind": "wizard_2_bind",
  "wizard-2-ok": "wizard_2_ok", "wizard-3": "wizard_3", "wizard-3-norx": "wizard_3_norx",
  "wizard-4": "wizard_4", "wizard-5": "wizard_5", "wizard-6": "wizard_6", "wizard-7": "wizard_7",
  "wizard-8": "wizard_8", "wizard-9": "wizard_9", "wizard-9-arm": "wizard_9_arm",
  "wizard-9-off": "wizard_9_off", "wizard-9-return": "wizard_9_return",
  "wizard-9-question": "wizard_9_question", "wizard-9-fix": "wizard_9_fix",
  "wizard-9-norx": "wizard_9_norx", "wizard-10": "wizard_10", "wizard-10-left": "wizard_10_left",
  "wizard-overview": "wizard_overview", "nosignal-drive": "main_Race_nosignal",
}
for out, src in MAP.items():
    pic(src, out)

# hero picture for the top of the README: the four Drive pages, 2 x 2
from PIL import ImageDraw, ImageFont
tiles = [("Race", "drive-race"), ("Bash", "drive-bash"), ("Crawler", "drive-crawler"), ("Drift", "drive-drift")]
W, H, GAP, LABEL = 400, 208, 24, 34
hero = Image.new("RGB", (2 * W + 3 * GAP, 2 * (H + LABEL) + 3 * GAP - LABEL // 2), (24, 26, 27))
draw = ImageDraw.Draw(hero)
try:
    font = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf", 22)
except Exception:
    font = None
for i, (label, name) in enumerate(tiles):
    x = GAP + (i % 2) * (W + GAP)
    y = GAP + (i // 2) * (H + LABEL + GAP // 2)
    draw.text((x + 2, y), label, fill=(230, 232, 228), font=font)
    hero.paste(Image.open(os.path.join(DST, name + ".png")), (x, y + LABEL))
hero.save(os.path.join(DST, "hero.png"))
print(len(MAP), "pictures + hero")
