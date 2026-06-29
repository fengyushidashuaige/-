# Centralized configuration for line-following drone system
# All tunable parameters in one place
import os

# --- Serial Ports ---
# RK3588 UARTs: /dev/ttyS3, /dev/ttyS6, /dev/ttyS7, /dev/ttyS8
# Cube Orange TELEM2/SERIAL typically 921600 baud
FC_PORT = "/dev/ttyS8"
FC_BAUD = 115200

# TFMini sensors (115200 8N1 standard)
ALT_TOF_PORT = "/dev/ttyS7"    # downward altitude sensor (optional)
TOF_BAUD = 115200

# --- Camera ---
CAMERA_DEVICE = int(os.getenv("CAMERA_DEVICE", "0"))   # reboot后可能变号，line_detector 会自动找 USB 相机
CAMERA_WIDTH = 640
CAMERA_HEIGHT = 480
CAMERA_FPS = 24                 # lower load for RK3588 Python/OpenCV loop
CAMERA_BUFFER_SIZE = 1          # 1 = lowest capture latency (V4L2)
CAMERA_EXPOSURE = int(os.getenv("CAMERA_EXPOSURE", "156"))  # 室内固定曝光，auto_tune 会覆盖
CAMERA_GAIN = int(os.getenv("CAMERA_GAIN", "120"))
CAMERA_BRIGHTNESS = int(os.getenv("CAMERA_BRIGHTNESS", "22"))
CAMERA_CONTRAST = int(os.getenv("CAMERA_CONTRAST", "2"))
CAMERA_BACKLIGHT = int(os.getenv("CAMERA_BACKLIGHT", "40"))   # 过高易过曝/白斑
CAMERA_GAMMA = int(os.getenv("CAMERA_GAMMA", "100"))
CAMERA_FOCUS = int(os.getenv("CAMERA_FOCUS", "350"))
CAMERA_EXPOSURE_AUTO = int(os.getenv("CAMERA_EXPOSURE_AUTO", "0"))  # 0=手动
PREVIEW_FPS = 12
PREVIEW_JPEG_QUALITY = 32
PREVIEW_WIDTH = 480
PREVIEW_HEIGHT = 360
PREVIEW_ASYNC_ENCODE = True
CAMERA_GRAB_SKIP = 0
CAMERA_AUTO_TUNE = os.getenv("CAMERA_AUTO_TUNE", "1") not in ("0", "false", "False")  # 默认开，启动时自动检测室内/室外
CAMERA_ALLOW_V4L2_AUTO = os.getenv("CAMERA_ALLOW_V4L2_AUTO", "0") not in ("0", "false", "False")
CAMERA_TARGET_MEAN = 90          # 略暗一点，避免地面反光过曝
CAMERA_TUNE_MEAN_LO = 70
CAMERA_TUNE_MEAN_HI = 130
CAMERA_TUNE_MAX_MEAN = 175      # reject blown-out settings
GUTTER_DETECT_DOWNSCALE = 1.0
GUTTER_DETECT_EVERY_N = 1           # every frame — skip caused overlay/frame mismatch jitter
GUTTER_FAST_OVERLAY = False
GUTTER_OVERLAY_TEXT = False     # 文字在网页上方，不画在视频上

# --- Line Detection (Blue Tape HSV) ---
BLUE_H_LO, BLUE_H_HI = 82, 138   # blue hue range (wider for motion blur)
BLUE_S_LO, BLUE_S_HI = 25, 255   # saturation (tolerant when tape blurs)
BLUE_V_LO, BLUE_V_HI = 12, 255   # value (allow darker short-exposure frames)
ROI_BOTTOM_RATIO = 0.5            # use bottom half of image
MIN_CONTOUR_AREA = 25             # px², filter noise while keeping thin tape
LINE_HOLD_SEC = 0.22              # bridge brief dropouts while moving
LINE_SMOOTH_ALPHA = 0.58          # detection smooth (lower=steadier, higher=faster)
PIXELS_PER_CM = 5.0               # calibrate: px per cm at flight altitude

# --- Gutter Detection (aluminium channel, forward-down camera) ---
GUTTER_ROI_TOP_RATIO = float(os.getenv("GUTTER_ROI_TOP_RATIO", "0.05"))
GUTTER_ROI_BOTTOM_RATIO = float(os.getenv("GUTTER_ROI_BOTTOM_RATIO", "0.98"))
GUTTER_ROI_LEFT_RATIO = float(os.getenv("GUTTER_ROI_LEFT_RATIO", "0.00"))
GUTTER_ROI_RIGHT_RATIO = float(os.getenv("GUTTER_ROI_RIGHT_RATIO", "1.00"))
GUTTER_CANNY_LOW = 45
GUTTER_CANNY_HIGH = 130
GUTTER_USE_METAL_MASK = True      # suppress saturated colored objects like yellow rulers
GUTTER_METAL_MAX_S = 95           # aluminium/white/gray: low saturation
GUTTER_METAL_MIN_V = 45           # ignore very dark background
GUTTER_IGNORE_YELLOW = True       # lab-only: ignore yellow level/ruler in the test scene
GUTTER_YELLOW_H_LO = 18
GUTTER_YELLOW_H_HI = 42
GUTTER_YELLOW_S_MIN = 55
GUTTER_YELLOW_V_MIN = 55
GUTTER_HOUGH_THRESHOLD = 42
GUTTER_HOUGH_MIN_LINE_LEN = 50
GUTTER_HOUGH_MAX_GAP = 26
GUTTER_MAX_ANGLE_FROM_VERTICAL_DEG = 72.0  # straight ~0; higher allows gentle turns
GUTTER_MIN_WIDTH_PX = 55          # lower if camera is high/far from the test channel
GUTTER_MAX_WIDTH_PX = 320         # reject very wide unrelated edges in cluttered scenes
GUTTER_CENTER_MARGIN_RATIO = 0.08 # centerline must stay near/inside image
GUTTER_CENTER_PRIOR_WEIGHT = 0.10 # preference for a pair near image center
GUTTER_EXPECTED_WIDTH_PX = 0      # set after calibration; 0 disables hard width prior
GUTTER_WIDTH_PRIOR_WEIGHT = 0.45
GUTTER_TRACK_CENTER_MAX_JUMP_PX = 90
GUTTER_TRACK_WIDTH_MAX_JUMP_PX = 120
GUTTER_TRACK_PRIOR_WEIGHT = 0.70
GUTTER_TRACK_RESET_MISSES = 12
GUTTER_CONF_SCORE_SCALE = 260.0
GUTTER_MIN_CONFIDENCE = 0.20
GUTTER_SMOOTH_ALPHA = 0.20        # fast enough to track tape visually; control still has vy/yaw smoothing
GUTTER_OVERLAY_LINE_ALPHA = 0.30   # responsive yellow/red lines in preview
GUTTER_HOLD_SEC = 2.00            # extended hold after flicker window
GUTTER_FLICKER_FRAMES = 15        # ~0.5s at 30fps — ignore brief dropouts
GUTTER_MAX_OFFSET_JUMP_PX = 20    # allow faster offset tracking when shaking
GUTTER_MAX_ANGLE_JUMP_DEG = 3.0
GUTTER_HELD_CMD_SCALE = 1.0       # do NOT cut vy/yaw during hold (was causing hitch)
GUTTER_MODE = os.getenv("GUTTER_MODE", "blue")  # blue = taped aluminium; edge = bare aluminium
GUTTER_BLUE_MIN_AREA = 180
GUTTER_BLUE_MIN_HEIGHT_PX = 28
GUTTER_BLUE_MIN_ASPECT = 0.35
GUTTER_BLUE_REQUIRE_PAIR = True
GUTTER_BLUE_MIN_PAIR_SEP_PX = 100
GUTTER_BLUE_MAX_PAIR_SEP_PX = 580
GUTTER_BLUE_CANDIDATE_TOP_N = 0
GUTTER_BLUE_EVAL_TOP_RATIO = 0.05
GUTTER_BLUE_EVAL_BOTTOM_RATIO = 0.96
GUTTER_BLUE_MIN_OVERLAP_PX = 18
GUTTER_BLUE_SHORT_TAPE_MODE = True
GUTTER_BLUE_DEFAULT_WIDTH_PX = 200
GUTTER_BLUE_ALLOW_SINGLE = False
GUTTER_BLUE_SINGLE_MIN_AREA_SCALE = 2.0
GUTTER_BLUE_WIDTH_SMOOTH_ALPHA = 0.12
GUTTER_BLUE_ALLOW_BLOB_CENTER = False
GUTTER_BLUE_BLOB_PRIMARY = False
GUTTER_BLUE_SIMPLE_CENTER = True
GUTTER_BLUE_PAIR_LOCK = False          # disable lock — causes lag when yawing
GUTTER_BLUE_PAIR_LOCK_MAX_MISS = 10
GUTTER_BLUE_USE_EDGE_LINES = False
GUTTER_BLUE_ANGLE_FROM_CENTER = True
GUTTER_BLUE_BLOB_MIN_AREA_SCALE = 0.6
GUTTER_BLUE_BLOB_USE_ANGLE = False        # short tape angle is noisy; steer mainly by offset

# --- Scene hint (optional) ---
# Default OFF — program auto-tunes exposure for indoor/outdoor.
# Set OUTDOOR=1 only to enable extra sun-glare detection tweaks.
OUTDOOR_MODE = os.getenv("OUTDOOR", os.getenv("GUTTER_OUTDOOR", "0")) not in ("0", "false", "False")
GUTTER_BLUE_CLAHE = True
GUTTER_BLUE_CLAHE_CLIP = 2.2
GUTTER_BLUE_WASHED_RANGE = True     # second HSV band for bright low-saturation tape
BLUE_WASH_H_LO, BLUE_WASH_H_HI = 88, 132
BLUE_WASH_S_LO, BLUE_WASH_S_HI = 6, 90
BLUE_WASH_V_LO, BLUE_WASH_V_HI = 140, 255
GUTTER_BLUE_BGR_DOMINANCE = True    # catch blurred/washed tape when HSV saturation is weak
GUTTER_BLUE_BGR_MIN_BLUE = 35
GUTTER_BLUE_BGR_MIN_DELTA = 14
GUTTER_BLUE_MIN_MEAN_S = 8        # reject grey sky blobs (0 = off)
GUTTER_BLUE_SKY_TOP_RATIO = 0.00  # tape is on the upper visible part of the channel
GUTTER_BLUE_BOTTOM_BIAS = False   # channel tape does not need to touch the bottom of image
GUTTER_BLUE_BOTTOM_TOUCH_RATIO = 0.45
TANK_SAFE_MODE = True          # 启用硬性速度上限与丢线保护
MAX_FORWARD_SPEED_CAP = 0.18   # 程序硬顶：前进绝不超过此值 (m/s)
MAX_LATERAL_SPEED_CAP = 0.12   # 程序硬顶：横移上限 (m/s)
MAX_YAW_RATE_CAP = 0.15        # 程序硬顶：偏航角速度 (rad/s)
MAX_HORIZ_SPEED = 0.16         # 水平合速度上限 sqrt(vx²+vy²)
REQUIRE_LINE_FOR_FORWARD = True  # 没检测到槽心禁止前进
LINE_LOST_TIMEOUT = 1.2        # 真丢槽(非FLICKER/HOLD)超过此秒 → 悬停+请求Loiter
LINE_LOST_REQUEST_LOITER = False  # False=stay GUIDED hover only (needed for vy/yaw align)
GUTTER_LOST_HOVER = True       # NO GUTTER 时立即 vx=vy=yaw=0 悬停（实飞）

# --- Control ---
FORWARD_SPEED = 0.18           # m/s max cruise when aligned (ALIGN_FIRST scales this)
FORWARD_SPEED_MIN = 0.08
MAX_LATERAL_SPEED = 0.12       # m/s max lateral
FORWARD_SPEED_SLOW = 0.10
VY_SMOOTH_ALPHA = 0.18         # vy low-pass (lower = smoother, less wobble)
YAW_SMOOTH_ALPHA = 0.22        # yaw low-pass
VX_SMOOTH_ALPHA = 0.18         # vx ramp (lower = slower acceleration)
CMD_SLEW_VX = 0.12             # max forward speed change per second (m/s²)
VY_ANGLE_SCALE_DEG = 28.0      # large angle -> reduce vy, align yaw first
CMD_SLEW_VY = 0.42             # allow faster catch-up (less lag-then-snap)
CMD_SLEW_YAW = 0.48
CMD_COAST_SEC = 1.40           # after full track loss, decay vy/yaw (not instant zero)
FC_CMD_RATE_HZ = 20            # MAVLink velocity send rate (avoid 200Hz FC twitch)
ARM_SETTLE_SEC = 2.0           # after arm: hold zero vy/yaw while FC stabilizes
CONTROL_MIN_QUALITY = 0.42     # below this: no lateral/yaw commands
CONTROL_MIN_CONFIDENCE = 0.28  # detector confidence gate
CONTROL_DISABLE_ON_FLICKER = True  # flicker/held track: yaw/vy off, avoid fighting noise
CMD_DEADZONE_VY = 0.018        # m/s — ignore tiny lateral commands
CMD_DEADZONE_YAW = 0.018       # rad/s — ignore tiny yaw commands
CMD_USE_MIN_FLOOR = False      # True=bang-bang near deadband (causes wobble)
MIN_YAW_CMD = 0.04
MIN_VY_CMD = 0.03
GUIDED_KEEPALIVE_SEC = 2.5
# False = never auto-switch mode; RC AltHold takeoff, then manually switch GUIDED.
AUTO_REQUEST_GUIDED = False
YAW_ALIGN_MAX_OUT = 0.12

# --- Quality-gated forward (FULL mode) ---
ALIGN_FIRST = True             # vx scales with track quality (not hard stop/go)
CRUISE_QUALITY_THRESHOLD = 0.62  # need better alignment before CRUISE
QUALITY_SMOOTH_ALPHA = 0.32    # track-quality low-pass (smoother vx changes)
FORWARD_QUALITY_POWER = 3.2    # 偏线时前进更保守（水槽安全）
LOSE_ALIGN_OFFSET_CM = 12.0    # tighter quality window for accuracy
LOSE_ALIGN_ANGLE_DEG = 12.0
SEQUENTIAL_ALIGN = False       # False=dual axis vy+yaw together (single-tape style)
YAW_FIRST_ANGLE_DEG = 8.0      # above this, hold vx/vy and yaw only
YAW_ALIGNED_ANGLE_DEG = 4.0    # allow lateral correction below this
YAW_EXIT_HYST_DEG = 1.5        # stay in YAW_ALIGN until angle drops further
LATERAL_ALIGN_OFFSET_CM = 8.0  # allow forward only when centered inside this band
LAT_EXIT_HYST_CM = 2.0         # stay in LAT_ALIGN until closer to center
ALIGN_RECENTER_OFFSET_CM = 12.0
CROSS_AXIS_DAMP = 0.55         # soften vy+yaw when both axes need correction
LAT_ALIGN_YAW_SCALE = 0.0       # no yaw during lateral-only stage

# --- Yaw-only / center-only test modes ---
YAW_ONLY_KP = 0.0035
YAW_ONLY_KI = 0.0
YAW_ONLY_KD = 0.0008
YAW_ONLY_MAX_I = 0.02
YAW_ONLY_MAX_OUT = 0.040
YAW_ONLY_SLEW = 0.05
YAW_ONLY_SMOOTH_ALPHA = 0.10
YAW_ANGLE_FILTER_ALPHA = 0.06
YAW_ONLY_ANGLE_DEADBAND_DEG = 6.0
YAW_ONLY_ENTER_DEG = 7.0          # start yaw when |angle| above this
YAW_ONLY_EXIT_DEG = 3.5           # stop yaw when |angle| below this (hysteresis)
YAW_ONLY_P_GAIN = 0.0028          # rad/s per degree (P-only, no D jitter)
YAW_ONLY_USE_P_ONLY = True        # skip PID D on noisy vision angle
YAW_ONLY_MAX_OFFSET_CM = 5.5      # block yaw only when off-center AND angle small
YAW_ONLY_OFFSET_BLOCK_MAX_ANG = 6.0 # if |angle| above this, yaw allowed even when off-center
YAW_ONLY_MIN_CMD_DEG = 7.0        # ignore tiny angles below enter threshold
CENTER_ONLY_KP = 0.0035
CENTER_ONLY_KD = 0.0008
CENTER_ONLY_MAX_OUT = 0.040
CENTER_ONLY_SLEW = 0.05
CENTER_ONLY_SMOOTH_ALPHA = 0.10
OFFSET_FILTER_ALPHA_CENTER = 0.06
CENTER_ONLY_OFFSET_DEADBAND_CM = 2.5   # ~12px — red line "close enough"
CMD_STABLE_TRACK_SEC = 0.45            # wait for stable PAIR before moving
CMD_MIN_CONFIDENCE = 0.38              # require decent tape detection
CMD_REQUIRE_PAIR = True                # only cmd when both tapes seen (PAIR/SHORT)
CMD_BLOCK_ON_HELD = True
ALIGN_USE_YAW = True                     # yaw + vy together (like single tape)
ALIGN_SOFT_YAW_PRIORITY = True           # reduce vy while angle large, not zero
YAW_PRIORITY_ANGLE_DEG = 7.0
VY_DURING_YAW_SCALE = 0.35               # still allow some centering while yawing
YAW_DURING_LAT_SCALE = 0.55              # still allow some yaw while centering
LATERAL_START_OFFSET_CM = 3.0          # start vy when red line off-center this much

# --- First outdoor flight (slow crawl) ---
# Set FIRST_FLIGHT=0 in env to restore faster caps after tuning.
FIRST_FLIGHT = os.getenv("FIRST_FLIGHT", "1") not in ("0", "false", "False")
if FIRST_FLIGHT:
    MAX_FORWARD_SPEED_CAP = 0.07    # ~7 cm/s hard cap
    FORWARD_SPEED = 0.07            # max forward when perfectly aligned
    FORWARD_SPEED_MIN = 0.03
    FORWARD_SPEED_SLOW = 0.04
    MAX_LATERAL_SPEED_CAP = 0.08    # faster centering, still conservative
    MAX_LATERAL_SPEED = 0.08
    LINE_MAX_OUT = 0.08
    MAX_YAW_RATE_CAP = 0.06         # ~3.4 deg/s — gentle yaw
    YAW_MAX_OUT = 0.06
    MAX_HORIZ_SPEED = 0.08
    VX_SMOOTH_ALPHA = 0.12          # very slow vx ramp-up
    CMD_SLEW_VX = 0.06
    CMD_SLEW_VY = 0.08
    CMD_SLEW_YAW = 0.15
    FC_CMD_RATE_HZ = 8
    ARM_SETTLE_SEC = 2.0
    CONTROL_MIN_QUALITY = 0.50      # only gates forward (--forward), not vy/yaw
    CONTROL_MIN_CONFIDENCE = 0.22
    CMD_DEADZONE_VY = 0.020
    CMD_DEADZONE_YAW = 0.022
    CMD_USE_MIN_FLOOR = False       # never force minimum cmd (causes oscillation)
    MIN_YAW_CMD = 0.0
    MIN_VY_CMD = 0.0
    GUIDED_KEEPALIVE_SEC = 2.5
    YAW_ALIGN_MAX_OUT = 0.06        # same cap as cruise (was 0.12 = too aggressive)
    OFFSET_FILTER_ALPHA = 0.18      # steadier offset filter
    OFFSET_DEADBAND_PX = 24
    ANGLE_DEADBAND_DEG = 9.0
    VY_SMOOTH_ALPHA = 0.22
    YAW_SMOOTH_ALPHA = 0.10
    LINE_KP = 0.005
    LINE_KI = 0.0
    LINE_KD = 0.004
    YAW_KP = 0.0028
    YAW_KI = 0.0
    YAW_KD = 0.001
    CROSS_AXIS_DAMP = 0.40
    LAT_ALIGN_YAW_SCALE = 0.0
    YAW_EXIT_HYST_DEG = 2.0
    LAT_EXIT_HYST_CM = 2.5
    GUTTER_HELD_CMD_SCALE = 0.50
    YAW_ONLY_KP = 0.0025
    YAW_ONLY_KD = 0.0
    YAW_ONLY_MAX_OUT = 0.055
    YAW_ONLY_SLEW = 0.025
    YAW_ONLY_SMOOTH_ALPHA = 0.22
    YAW_ANGLE_FILTER_ALPHA = 0.15
    YAW_ONLY_ENTER_DEG = 3.5
    YAW_ONLY_EXIT_DEG = 1.5
    YAW_ONLY_P_GAIN = 0.005
    YAW_ONLY_MAX_OFFSET_CM = 8.0
    YAW_ONLY_OFFSET_BLOCK_MAX_ANG = 5.5
    FC_CMD_RATE_HZ = 6
    CENTER_ONLY_KP = 0.0030
    CENTER_ONLY_KD = 0.0006
    CENTER_ONLY_MAX_OUT = 0.035
    CENTER_ONLY_SLEW = 0.04
    CMD_STABLE_TRACK_SEC = 0.50
    CMD_MIN_CONFIDENCE = 0.40
    SEQUENTIAL_ALIGN = False
    ALIGN_SOFT_YAW_PRIORITY = True
    YAW_PRIORITY_ANGLE_DEG = 6.5
    VY_DURING_YAW_SCALE = 0.55
    YAW_DURING_LAT_SCALE = 0.80
    YAW_ALIGNED_ANGLE_DEG = 4.0
    LATERAL_ALIGN_OFFSET_CM = 2.5
    OFFSET_DEADBAND_PX = 20
    ANGLE_DEADBAND_DEG = 8.0
    YAW_ONLY_ENTER_DEG = 3.5
    YAW_ONLY_EXIT_DEG = 1.5
    CRUISE_QUALITY_THRESHOLD = 0.72
    LINE_LOST_TIMEOUT = 1.0     # first flight: faster Loiter on gutter loss
    ALT_RNG_MAX_VZ = 0.10       # gentler vertical corrections
    ALT_RNG_KP = 0.85
    ALT_RNG_KD = 0.25

# Extra sun-glare detection when OUTDOOR=1
if OUTDOOR_MODE:
    BLUE_S_LO = 12
    BLUE_V_LO = 8
    GUTTER_BLUE_MIN_AREA = 120
    GUTTER_BLUE_MIN_HEIGHT_PX = 22
    GUTTER_FLICKER_FRAMES = 20
    GUTTER_HOLD_SEC = 2.5

# --- Filtering ---
OFFSET_FILTER_ALPHA = 0.14     # offset low-pass (steadier tracking)
OFFSET_DEADBAND_PX = 12        # px deadband — filter micro-jitter
ANGLE_DEADBAND_DEG = 5.5       # deg deadband on heading

# --- Left-side ToF safety (TFMini on RK3588 UART6) ---
# Geometry: sensor is ~30cm inboard of the left prop/wall side.
# prop_clearance ≈ reading_cm - LEFT_TOF_MOUNT_OFFSET_CM
# At reading=50cm -> prop~20cm to eave (already tight; user-defined minimum).
LEFT_TOF_ENABLED = True
LEFT_TOF_PORT = "/dev/ttyS6"
LEFT_TOF_MOUNT_OFFSET_CM = 30
LEFT_TOF_MIN_VALID_CM = 5
LEFT_TOF_MAX_VALID_CM = 300
LEFT_TOF_STALE_SEC = 0.5
LEFT_TOF_EMERGENCY_CM = 50     # prop~20cm: zero velocity + request Loiter
LEFT_TOF_BLOCK_CM = 60         # prop~30cm: forbid moving left + stop forward
LEFT_TOF_PUSH_CM = 70          # prop~40cm: stop forward + bias gently right
LEFT_TOF_PUSH_VY = 0.03        # vy>0 moves right, away from left-side obstacle

# --- Altitude: let flight controller hold height (Option A) ---
# 3588 sends vx/vy/yaw only; vz is NOT sent (MAVLink VZ_IGNORE).
# Configure ArduPilot downward RFND + EK3_RNG_USE_HGT so FC uses laser AGL.
# Take off in ALT_HOLD on RC, then switch GUIDED for gutter follow.
FC_ALTITUDE_HOLD = True
ALT_RNG_HOLD_ENABLED = False    # 3588-side rng PID (disabled; FC holds height)

# --- Rangefinder altitude hold (3588 GUIDED vz, optional fallback) ---
# Set ALT_RNG_HOLD_ENABLED=True only if FC altitude hold is unavailable.
ALT_RNG_TARGET_M = float(os.getenv("ALT_RNG_TARGET_M", "0"))
ALT_RNG_ARM_CAPTURE = True
ALT_RNG_MIN_M = 0.30
ALT_RNG_MAX_M = 6.0
ALT_RNG_FILTER_ALPHA = 0.30
ALT_RNG_DEADBAND_M = 0.03       # hold within ±3cm
ALT_RNG_KP = 1.0
ALT_RNG_KI = 0.06
ALT_RNG_KD = 0.30
ALT_RNG_MAX_I = 0.12
ALT_RNG_MAX_VZ = 0.18           # body vz (+ = down)
ALT_RNG_SLEW = 0.45

# --- Wall Following (legacy left-side laser TOF) ---
WALL_FOLLOW_ENABLED = False    # FC avoidance on; enable only if board wall TOF active
WALL_TOF_PORT = LEFT_TOF_PORT
WALL_SETPOINT_CM = 100         # target distance from left wall (cm)
WALL_MIN_CM = 50               # closer than this -> emergency Loiter
WALL_MAX_CM = 200              # ignore readings farther than this (cm)

# --- Safety ---
AUTO_FALLBACK_MODE = True      # program requests Loiter on abort (RC should also switch)
FALLBACK_MODES = ("LOITER", "ALT_HOLD")  # try in order; outdoor prefer LOITER
HEARTBEAT_TIMEOUT = 1.0        # seconds before considering FC disconnected
TOF_STALE_TIMEOUT = 1.0        # seconds before ignoring stale TOF data

# --- PID Gains (tune in flight) ---
LINE_KP = 0.0075                # lateral proportional — lower = less swing
LINE_KI = 0.0003                # tiny integral
LINE_KD = 0.018                 # derivative damping (reduce oscillation)
LINE_MAX_I = 0.03               # anti-windup integral clamp
LINE_MAX_OUT = 0.14             # match MAX_LATERAL_SPEED

# Sign correction — follow gutter CENTER (body frame vy + yaw_rate):
# offset_px>0 = gutter center RIGHT in image = drone LEFT of center -> vy>0 move/roll RIGHT
# offset_px<0 = drone RIGHT of center -> vy<0 move/roll LEFT
# angle_deg>0 = nose biased RIGHT -> yaw<0 CCW; angle_deg<0 = nose LEFT -> yaw>0 CW
LINE_PID_NEGATE = False
YAW_PID_NEGATE = False
YAW_KP = 0.006                  # heading proportional — softer for smooth turns
YAW_KI = 0.0                    # heading integral (usually 0)
YAW_KD = 0.004                  # heading derivative
YAW_MAX_I = 0.05
YAW_MAX_OUT = 0.15              # max yaw rate (rad/s)

WALL_KP = 0.03                  # wall following proportional
WALL_KI = 0.002                 # wall following integral
WALL_KD = 0.01                  # wall following derivative
WALL_MAX_I = 0.15               # anti-windup integral clamp
WALL_MAX_OUT = 0.3              # max output clamp (m/s)
