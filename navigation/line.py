#!/usr/bin/env python3
"""line.py - follow a green tape line using the downward camera.

  python3 line.py --test              detection only, robot does not move
  python3 line.py                     follow the line until it ends
  python3 line.py 7000                follow, stopping after 7000 mm
  python3 line.py 7000 0.10           with a specific proportional gain
  python3 line.py 7000 0.10 0         with a specific damping gain

Steering is proportional to the offset of the line from TARGET_X, measured in
a band well ahead of the robot.  That lookahead supplies the lead term: the
offset at a distant point is cross-track error plus heading error, so a plain
P law on it behaves like PD without any lag.  KD adds a second, temporal lead
on top and is normally left at 0 - see the build notes.
"""
import rospy, cv2, numpy as np, smbus2, struct, time, sys
from sensor_msgs.msg import Image
from hiwonder.motor import EncoderMotorController

# ---------------- tune ----------------
GREEN_LO, GREEN_HI = (40, 0, 125), (255, 115, 255)   # LAB range for the tape
TARGET_X    = 308.1      # where the line should sit; from the --test calibration
BASE        = 45         # motor command
KP          = 0.10       # steering gain on offset (cross-track error)
KD          = 0.0        # damping gain on offset slope; the band already leads
MAX_U       = 25         # max steering differential
LOST_FRAMES = 8          # consecutive blank frames before stopping
BAND_TOP    = 0.15       # horizontal slice of the image used (the lookahead)
BAND_BOT    = 0.45
MIN_AREA    = 800
MIN_STEP_MM = 8.0        # min travel before recomputing the slope
SLOPE_EMA   = 0.4        # weight of each new slope sample
# ---------------- fixed ----------------
ADDR, REG     = 0x34, 60
SIGNS         = (-1, +1, +1, -1)      # m1 FR, m2 BR, m3 FL, m4 BL
COUNTS_PER_MM = 14.4
MAX_SECONDS   = 150

TEST = "--test" in sys.argv
args = [a for a in sys.argv[1:] if not a.startswith("--")]
LIMIT = float(args[0]) if len(args) > 0 else 0
KP    = float(args[1]) if len(args) > 1 else KP
KD    = float(args[2]) if len(args) > 2 else KD

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("line", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)
mc = EncoderMotorController(1)

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

def find_line(save=None):
    """Return (offset_px, area) or (None, area_of_largest_rejected_blob)."""
    img = latest["img"]
    h, w = img.shape[:2]
    y0, y1 = int(h * BAND_TOP), int(h * BAND_BOT)
    band = cv2.GaussianBlur(img[y0:y1], (5, 5), 3)
    lab  = cv2.cvtColor(band, cv2.COLOR_BGR2LAB)
    mask = cv2.inRange(lab, np.array(GREEN_LO), np.array(GREEN_HI))
    mask = cv2.dilate(cv2.erode(mask, np.ones((3, 3), np.uint8)), np.ones((7, 7), np.uint8))
    c, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not c:
        return None, 0
    b  = max(c, key=cv2.contourArea)
    ar = cv2.contourArea(b)
    if ar < MIN_AREA:
        return None, ar
    M = cv2.moments(b)
    cx = M["m10"] / M["m00"]
    if save:
        out = img.copy()
        cv2.rectangle(out, (0, y0), (w, y1), (255, 255, 0), 1)
        cv2.drawContours(out[y0:y1], [b], -1, (0, 255, 0), 2)
        cv2.line(out, (int(TARGET_X), 0), (int(TARGET_X), h), (0, 0, 255), 1)
        cv2.circle(out, (int(cx), (y0 + y1) // 2), 7, (0, 0, 255), -1)
        cv2.imwrite(save, out)
    return cx - TARGET_X, ar

def read_enc():
    with smbus2.SMBus(1) as bus:
        return struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))

def travelled(base):
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    return abs(sum(c) / 4.0) / COUNTS_PER_MM

def drive(right_cmd, left_cmd):
    mc.set_speed(int(SIGNS[0] * right_cmd), motor_id=1)
    mc.set_speed(int(SIGNS[1] * right_cmd), motor_id=2)
    mc.set_speed(int(SIGNS[2] * left_cmd),  motor_id=3)
    mc.set_speed(int(SIGNS[3] * left_cmd),  motor_id=4)

def stop():
    for m in (1, 2, 3, 4):
        mc.set_speed(0, motor_id=m)
    time.sleep(0.3)

# ---------------- test mode ----------------
if TEST:
    print("detection test - move the robot over the line, ctrl-C to stop\n")
    try:
        while True:
            off, ar = find_line(save="/home/hiwonder/line.jpg")
            if off is None:
                print("  no line   (largest blob area %.0f)" % ar)
            else:
                print("  offset %+7.1f px   area %6.0f   %s"
                      % (off, ar, "LEFT of target" if off < 0 else "RIGHT of target"))
            time.sleep(0.4)
    except KeyboardInterrupt:
        print("\ndone - check /home/hiwonder/line.jpg")
    raise SystemExit

# ---------------- follow ----------------
print("following the line   base=%d  kp=%.2f  kd=%.1f  limit=%s"
      % (BASE, KP, KD, LIMIT or "none"))
input(">>> Enter when the path is clear ")
base = read_enc()
lost = 0
prev_off, prev_d, slope = None, 0.0, 0.0
t0 = time.time()
try:
    while True:
        d = travelled(base)
        if LIMIT and d >= LIMIT:
            print("\nreached %.0f mm - stopping" % d); break
        if time.time() - t0 > MAX_SECONDS:
            print("\ntimeout"); break

        off, ar = find_line()
        if off is None:
            lost += 1
            print("  %6.0f mm   NO LINE   best blob area %5.0f   [%d/%d]"
                  % (d, ar, lost, LOST_FRAMES))
            if lost >= LOST_FRAMES:
                print("\nline lost at %.0f mm - stopping" % d); break
            drive(BASE, BASE)           # coast straight briefly
            time.sleep(0.05)
            continue
        lost = 0

        # slope = d(offset)/d(distance), i.e. heading error - the lead term
        if prev_off is None:
            prev_off, prev_d = off, d
        elif d - prev_d >= MIN_STEP_MM:
            raw   = (off - prev_off) / (d - prev_d)
            slope = (1.0 - SLOPE_EMA) * slope + SLOPE_EMA * raw
            prev_off, prev_d = off, d

        u = max(-MAX_U, min(MAX_U, KP * off + KD * slope))
        # line right of target -> steer right -> right slower
        drive(BASE - u, BASE + u)
        print("  %6.0f mm   off %+6.1f px   ar %5.0f   slope %+6.3f   u %+5.1f   R=%3d L=%3d"
              % (d, off, ar, slope, u, BASE - u, BASE + u))
        time.sleep(0.05)
finally:
    stop()
    print("travelled %.0f mm" % travelled(base))
