#!/usr/bin/env python3
"""patrol.py - drive the taped line out and back, any number of times.

  python3 patrol.py         one round trip
  python3 patrol.py 5       five round trips

Turn direction alternates every leg.  Ten same-direction in-place spins per
run put the same reaction torque through the same wheel fastener each time,
which backs the grub screws out; alternating cancels it and leaves the robot
at net zero rotation per lap.
"""
import rospy, cv2, numpy as np, smbus2, struct, time, sys
from sensor_msgs.msg import Image
from hiwonder.motor import EncoderMotorController

# ---------------- line following ----------------
GREEN_LO, GREEN_HI = (40, 0, 125), (255, 115, 255)
TARGET_X    = 308.1
BASE        = 35
KP          = 0.10
KD          = 0.0
MAX_U       = 25
LOST_FRAMES = 4
BAND_TOP    = 0.15
BAND_BOT    = 0.45
MIN_AREA    = 800
MIN_STEP_MM = 8.0
SLOPE_EMA   = 0.4
LOOP_SLEEP  = 0.02
PRINT_EVERY = 250
BACKUP_MM   = 300
# ---------------- turning ----------------
TURN_CMD       = 25
SEARCH_CMD     = 15      # slower still, for the recovery sweep
SEARCH_SECS    = 2.5     # per sweep direction
SEARCH_MAX_OFF = 150     # ignore the line if it appears this far off - bad angle
COUNTS_PER_DEG = 34.4
COAST_COUNTS   = 390
# ---------------- fixed ----------------
ADDR, REG     = 0x34, 60
SIGNS         = (-1, +1, +1, -1)      # m1 FR, m2 BR, m3 FL, m4 BL
COUNTS_PER_MM = 14.4
LEG_SECONDS   = 150
TURN_SECONDS  = 25

args = [a for a in sys.argv[1:] if not a.startswith("--")]
LAPS = int(args[0]) if args else 1

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("patrol", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)
mc = EncoderMotorController(1)

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

def find_line():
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
    return M["m10"] / M["m00"] - TARGET_X, ar

def read_enc():
    with smbus2.SMBus(1) as bus:
        return struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))

def travelled(base):
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    return abs(sum(c) / 4.0) / COUNTS_PER_MM

def rotation(base):
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    return abs(((c[2] + c[3]) - (c[0] + c[1])) / 4.0)

def drive(right_cmd, left_cmd):
    mc.set_speed(int(SIGNS[0] * right_cmd), motor_id=1)
    mc.set_speed(int(SIGNS[1] * right_cmd), motor_id=2)
    mc.set_speed(int(SIGNS[2] * left_cmd),  motor_id=3)
    mc.set_speed(int(SIGNS[3] * left_cmd),  motor_id=4)

def spin(cmd):
    drive(-cmd, cmd)

def stop():
    for m in (1, 2, 3, 4):
        mc.set_speed(0, motor_id=m)
    time.sleep(0.4)

def follow():
    """Follow the tape to its end.  Returns (mm, reason, peak_px, rms_px)."""
    base = read_enc()
    lost, nxt = 0, PRINT_EVERY
    prev_off, prev_d, slope = None, 0.0, 0.0
    peak, n, sumsq = 0.0, 0, 0.0
    t = time.time()
    reason = "?"
    while True:
        d = travelled(base)
        if time.time() - t > LEG_SECONDS:
            reason = "timeout"; break
        off, ar = find_line()
        if off is None:
            lost += 1
            if lost >= LOST_FRAMES:
                reason = "tape ended"; break
            drive(BASE, BASE)
            time.sleep(LOOP_SLEEP)
            continue
        lost = 0

        if prev_off is None:
            prev_off, prev_d = off, d
        elif d - prev_d >= MIN_STEP_MM:
            slope = (1.0 - SLOPE_EMA) * slope + SLOPE_EMA * (off - prev_off) / (d - prev_d)
            prev_off, prev_d = off, d

        u = max(-MAX_U, min(MAX_U, KP * off + KD * slope))
        drive(BASE - u, BASE + u)

        peak = max(peak, abs(off)); n += 1; sumsq += off * off
        if d >= nxt:
            print("      %6.0f mm   off %+6.1f px   ar %5.0f   u %+5.1f" % (d, off, ar, u))
            nxt += PRINT_EVERY
        time.sleep(LOOP_SLEEP)
    stop()
    return travelled(base), reason, peak, (sumsq / n) ** 0.5 if n else 0.0

def reverse(mm):
    base = read_enc()
    t = time.time()
    drive(-BASE, -BASE)
    while travelled(base) < mm:
        if time.time() - t > 20:
            break
        time.sleep(0.02)
    stop()
    return travelled(base)

def turn(deg, sense):
    base   = read_enc()
    target = deg * COUNTS_PER_DEG
    t = time.time()
    spin(sense * TURN_CMD)
    while rotation(base) < max(0.0, target - COAST_COUNTS):
        if time.time() - t > TURN_SECONDS:
            break
        time.sleep(0.02)
    stop()
    return rotation(base) / COUNTS_PER_DEG

def wait_for_line(timeout):
    t = time.time()
    while time.time() - t < timeout:
        off, _ = find_line()
        if off is not None:
            return off
        time.sleep(0.05)
    return None

def search_line(sense):
    """Look for the tape after a turn; sweep slowly if it isn't already there."""
    off = wait_for_line(1.5)
    if off is not None:
        return off
    print("  line not seen - sweeping")
    for s, secs in ((sense, SEARCH_SECS), (-sense, 2 * SEARCH_SECS), (sense, SEARCH_SECS)):
        t = time.time()
        spin(s * SEARCH_CMD)
        while time.time() - t < secs:
            off, _ = find_line()
            if off is not None and abs(off) < SEARCH_MAX_OFF:
                stop()
                return off
            time.sleep(0.03)
        stop()
    return None

print("patrol: %d round trip(s)   base=%d  kp=%.2f" % (LAPS, BASE, KP))
input(">>> Enter when the path is clear ")
started, sense = time.time(), +1
try:
    for lap in range(1, LAPS + 1):
        for leg in ("out", "back"):
            print("\n--- lap %d, %s ---" % (lap, leg))
            d, reason, peak, rms = follow()
            print("  leg done: %.0f mm (%s)   peak %.0f px   rms %.0f px"
                  % (d, reason, peak, rms))
            time.sleep(0.5)
            b = reverse(BACKUP_MM)
            print("  reversed %.0f mm onto the tape" % b)
            time.sleep(0.5)
            a = turn(180, sense)
            print("  turned %.1f deg (%s)" % (a, "cw" if sense > 0 else "ccw"))
            time.sleep(0.5)
            off = search_line(sense)
            if off is None:
                raise SystemExit("  line not found after the turn - stopping")
            print("  line re-acquired at %+.1f px" % off)
            sense = -sense
    print("\nall done in %.0f s" % (time.time() - started))
finally:
    stop()
