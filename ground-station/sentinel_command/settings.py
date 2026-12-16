"""All tunable numbers in one place: ports, rates, timeouts, vehicle IP.

The Settings page can override VEHICLE_IP / CONTROL_PORT / TELEMETRY_PORT at
runtime (stored in QSettings); everything else is fixed here.
"""

from __future__ import annotations

# --- Network (Sentinel ICD v0.3 draft) ---------------------------------------
VEHICLE_IP: str = "127.0.0.1"   # the ESP32-S3 drops in by changing only this
CONTROL_PORT: int = 4210        # laptop -> vehicle
TELEMETRY_PORT: int = 4211      # vehicle -> laptop

# --- Rates --------------------------------------------------------------------
CONTROL_HZ: float = 30.0        # control stream; doubles as the heartbeat
TELEMETRY_HZ: float = 10.0      # vehicle telemetry rate
UI_HZ: float = 20.0             # UI refresh, block on_state() calls, ui_alive() ticks

# --- Safety timeouts ------------------------------------------------------------
LINK_TIMEOUT_S: float = 0.5     # no telemetry for this long -> link lost
UI_ALIVE_TIMEOUT_S: float = 0.3  # no UI tick for this long -> stop sending
VEHICLE_FAILSAFE_S: float = 0.4  # vehicle stops if no control packet this long
EXIT_STOP_PACKETS: int = 3      # explicit stop packets sent on exit
REPEAT_PACKETS: int = 6         # door / flag commands repeat this many packets

# --- Vehicle thresholds (used by the app for display and by the sim) ----------
LOW_BATTERY_V: float = 7.0
CRITICAL_BATTERY_V: float = 6.4

# --- Driving ------------------------------------------------------------------
DRIVE_MAX: int = 1000           # |left|, |right| limit in the control packet
DEFAULT_SPEED_PCT: int = 50
MIN_SPEED_PCT: int = 10

# --- Camera (blocks/camera) ------------------------------------------------------
# CAMERA_SOURCE is the default; the Settings page overrides it (QSettings).
#   "webcam:0"           laptop webcam (testing until the ESP32-CAM arrives)
#   "esp32cam:<ip>"      ESP32-CAM MJPEG stream at http://<ip>:81/stream
#   "file:<path>"        a video file, looped (tests and demos)
#   "pattern"            built-in moving test image (no camera needed)
CAMERA_SOURCE: str = "webcam:0"        # "esp32cam:<ip>" when the board arrives
CAMERA_WIDTH: int = 640
CAMERA_HEIGHT: int = 480
CAMERA_TIMEOUT_S: float = 1.5          # no frame this long -> "Camera lost"
CAMERA_CONNECT_TIMEOUT_S: float = 3.0  # ESP32-CAM HTTP connect timeout
CAMERA_BACKOFF_S: tuple[float, ...] = (0.5, 1.0, 2.0)   # reconnect delays, last one repeats
CAMERA_STATUS_PERIOD_S: float = 1.0    # pipeline status callback period / fps window
ESP32CAM_STREAM_PORT: int = 81
ESP32CAM_CONTROL_PORT: int = 80
# esp32-camera framesize_t value for 640x480. In esp32-camera >= 2.0 the enum is
# 96X96=0, QQVGA=1, QCIF=2, HQVGA=3, 240X240=4, QVGA=5, CIF=6, HVGA=7, VGA=8.
# Older (1.x) libraries used VGA=6 -- check against the library you flash.
ESP32CAM_FRAMESIZE_VGA: int = 8
ESP32CAM_JPEG_QUALITY: int = 12        # 0..63, lower = better quality, bigger frames

# --- YOLO (blocks/camera/detector.py, tools/pick_model.py) ---------------------
YOLO_CANDIDATES: tuple[str, ...] = ("yolo26x", "yolo26l", "yolo26m")   # most accurate first
YOLO_CPU_FALLBACK: str = "yolo26s"     # used when CUDA is missing
YOLO_BUDGET_MS: float = 25.0           # p95 inference budget per frame
YOLO_IMGSZ: int = 640
YOLO_CONF: float = 0.5                 # default threshold (UI slider 0.25 .. 0.90)
YOLO_CONF_MIN: float = 0.25
YOLO_CONF_MAX: float = 0.90
YOLO_DEVICE: int | str = 0
YOLO_HALF: bool = True
YOLO_CHOICE_FILE: str = "models/choice.json"   # written by tools/pick_model.py
YOLO_BENCH_WARMUP: int = 20
YOLO_BENCH_RUNS: int = 200
PERSON_AHEAD_AREA: float = 0.05        # "Person ahead" when a person box covers >= 5 % of the frame

# --- Navigation (blocks/nav) ----------------------------------------------------
# NAV_SOURCE is the default; the Settings page overrides it (QSettings).
#   "vehicle"              GPS/heading fields of vehicle telemetry (real ESP32-S3 or fake vehicle)
#   "serial:<port>[@baud]" NMEA + $PSNHDG over USB from nav_bench, e.g. serial:COM5@115200
#   "replay:<path>"        a recorded nav log (.csv or .nmea), original timing, looped
NAV_SOURCE: str = "vehicle"            # "serial:COM5@115200" | "replay:<path>"
NAV_FIX_LOST_S: float = 3.0            # no valid fix this long after having one -> "GPS lost"
NAV_STARTUP_GRACE_S: float = 120.0     # no "no fix" alert before this (NEO-6M cold start 30 s - few min)
NAV_WEAK_SATS: int = 5
NAV_WEAK_HDOP: float = 4.0
NAV_TRAIL_POINTS: int = 300
NAV_DECLINATION_DEG: float = 6.0       # Baku, about 6 deg E - check NOAA; used by the replay of raw logs only
NAV_LOG_DIR: str = "logs/nav"
NAV_SERIAL_BAUD: int = 115200          # default when serial:<port> has no @baud
NAV_GPS_PRESENT_S: float = 3.0         # no GPS sentence this long -> GPS not detected (serial source)
NAV_BACKOFF_S: tuple[float, ...] = (0.5, 1.0, 2.0)   # serial reconnect delays, last one repeats
NAV_POLL_HZ: float = 20.0              # nav worker poll rate (serial / replay)
NAV_ACCURACY_MIN_M: float = 2.5        # accuracy circle radius = max(this, this x HDOP)
NAV_MAP_SCALES_M: tuple[float, ...] = (1, 2, 5, 10, 20, 50)   # metres per grid division

# Return-home - MUST match firmware/lib/SentinelNav/nav_config.h (a test checks this)
RTH_ARRIVE_M: float = 3.0
RTH_ARRIVE_CONSECUTIVE: int = 3        # fixes in a row inside the circle before "arrived"
RTH_AVG_FIXES: int = 3                 # position used for guidance = mean of the last N fixes
RTH_ALIGN_DEG: float = 20.0            # turn in place until |error| < this
RTH_REALIGN_DEG: float = 45.0          # while driving, |error| > this -> stop and re-align
RTH_TURN_CMD: int = 450                # -1000..1000 per ICD
RTH_DRIVE_CMD: int = 500
RTH_KP: float = 8.0                    # steering command per degree of error while driving
RTH_MIN_SATS: int = 5
RTH_MAX_HDOP: float = 4.0
RTH_FIX_TIMEOUT_S: float = 3.0         # no fix this long -> abort, stop and hold
RTH_UPDATE_HZ: float = 5.0

# Simulator defaults (fake vehicle). First-pass estimates, not measurements.
SIM_HOME: tuple[float, float] = (40.3777, 49.8920)   # any open spot in Baku; overridable by flag
SIM_MAX_SPEED_MPS: float = 0.45        # TT motor at about 6 V with a 65 mm wheel, loaded
SIM_TRACK_M: float = 0.184
SIM_SKID_FACTOR: float = 1.5           # effective track = 1.5 x track (skid-steer scrub)
SIM_GPS_HZ: float = 1.0
SIM_GPS_CEP_M: float = 2.5
SIM_GPS_TAU_S: float = 60.0            # slow wander (Gauss-Markov time constant)
SIM_GPS_WHITE_M: float = 0.3           # white noise per axis on top of the wander
SIM_GPS_COLD_START_S: float = 35.0
SIM_GPS_SETTLE_S: float = 30.0         # first fix has 3x the error, settling over this
SIM_COMPASS_NOISE_DEG: float = 1.0
SIM_COMPASS_BIAS_DEG: float = 3.0      # residual calibration error
SIM_COMPASS_UNCAL_BIAS_DEG: float = 25.0   # bias with --uncalibrated
SIM_MOTOR_INTERFERENCE_DEG: float = 4.0  # extra error at full motor command

# --- UI -----------------------------------------------------------------------
COMMAND_LOG_LINES: int = 50
ORG_NAME: str = "Sentinel"
APP_NAME: str = "Sentinel Command"
