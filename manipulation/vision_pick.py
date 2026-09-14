#!/usr/bin/env python3
"""vision_pick.py - iterative visual refinement, then a suction pick.

  python3 vision_pick.py --test          report what each colour detector sees; nothing moves
  python3 vision_pick.py red             refine onto the red cube, dry run: prints the first
                                         correction and stops without moving
  python3 vision_pick.py red --go        refine, descend, grab, lift, release, home

The manipulation subsystem characterised in the paper, on its own. The camera
rides on the arm, so the arm servos itself: acquire an image, measure the
pixel error between the object's centroid and the nozzle's calibrated image
position, convert that error to a Cartesian correction through the inverse of
the measured pixel-to-millimetre matrix, move, repeat. Three details are load
bearing and are the difference between the 50-60 percent single-shot rate and
forty of forty:
  * GAIN under-corrects, because barrel distortion makes the linear model
    progressively wrong toward the frame edge; 0.6 converges for any model
    error short of a factor of two.
  * a move the workspace refuses is retried at half magnitude, not abandoned.
  * the routine will not descend on an estimate it did not converge to.

Constants were measured on our unit (calibration/) and will not transfer.
Each attempt appends one row to /home/hiwonder/trials.csv.
"""
import rospy, cv2, numpy as np, time, sys, os, hiwonder
from sensor_msgs.msg import Image

# ---- calibration: pixel shift per STEP mm of arm motion, one axis at a time
STEP        = 50.0
DX1, DY1    = 99.2, 22.2
DX2, DY2    = 6.0, -82.1
NOZZLE_REF  = (278.0, 318.0)     # image position of the nozzle at working height

# ---- LAB thresholds (L, a, b). Lightness gates keep pale objects apart from
#      saturated ones under the laboratory's overhead lighting.
COLORS = {
    "red":    ((20, 150, 120), (255, 255, 255)),
    "green":  ((20,   0, 120), (180, 115, 255)),
    "blue":   ((20, 100,   0), (255, 145, 110)),
    "yellow": ((170, 100, 140), (255, 150, 255)),
}

# ---- servo loop
TOL_PX      = 8.0
MAX_ITERS   = 12
GAIN        = 0.6        # fraction of the computed correction applied
MAX_STEP_MM = 60.0       # clamp on any single correction
MIN_AREA    = 500

# ---- heights
GRAB_Z, APPROACH_Z, LIFT_Z = 0.0, 100.0, 222.8
CSV = "/home/hiwonder/trials.csv"

M    = np.array([[DX1 / STEP, DX2 / STEP], [DY1 / STEP, DY2 / STEP]])
Minv = np.linalg.inv(M)

TEST  = "--test" in sys.argv
GO    = "--go" in sys.argv
args  = [a for a in sys.argv[1:] if not a.startswith("--")]
COLOR = args[0] if args else None
if not TEST and COLOR not in COLORS:
    raise SystemExit(__doc__)

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("vision_pick", anonymous=True)
# buff_size must exceed one frame or the subscription silently delivers nothing
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)
jetmax = hiwonder.JetMax()
sucker = hiwonder.Sucker()
t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames - is usb_cam running?")


def blob(color, img=None):
    """Centroid and area of the largest blob of `color`, or None."""
    lo, hi = COLORS[color]
    src  = latest["img"] if img is None else img
    lab  = cv2.cvtColor(cv2.GaussianBlur(src, (5, 5), 5), cv2.COLOR_BGR2LAB)
    mask = cv2.inRange(lab, np.array(lo), np.array(hi))
    mask = cv2.dilate(cv2.erode(mask, np.ones((3, 3), np.uint8)), np.ones((5, 5), np.uint8))
    c, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not c:
        return None
    b  = max(c, key=cv2.contourArea)
    ar = cv2.contourArea(b)
    if ar < MIN_AREA:
        return None
    x, y, w, h = cv2.boundingRect(b)
    return x + w / 2.0, y + h / 2.0, ar


def find(color, n=8):
    """Centroid averaged over n frames; None unless seen in at least a third."""
    pts = []
    for _ in range(n):
        r = blob(color)
        if r:
            pts.append((r[0], r[1]))
        time.sleep(0.08)
    if len(pts) < max(2, n // 3):
        return None
    a = np.array(pts)
    return a[:, 0].mean(), a[:, 1].mean()


def centre_on(color, tol=TOL_PX, iters=MAX_ITERS, dry=False):
    """Put the nozzle over `color`. Returns (x, y, iterations) only on convergence."""
    hx, hy, hz = [float(v) for v in jetmax.position]
    tx, ty = hx, hy
    emag = 999.0
    for it in range(1, iters + 1):
        px = find(color)
        if px is None:
            print("   %s not visible" % color)
            return None
        err  = np.array([px[0] - NOZZLE_REF[0], px[1] - NOZZLE_REF[1]])
        emag = float(np.hypot(*err))
        print("   refine %2d: error %6.1f px" % (it, emag))
        if emag <= tol:
            return tx, ty, it
        d   = -Minv.dot(err) * GAIN
        mag = float(np.hypot(*d))
        if mag > MAX_STEP_MM:
            d = d * (MAX_STEP_MM / mag)
        if dry:
            print("   dry run: first correction would be (%+.1f, %+.1f) mm" % (d[0], d[1]))
            return None
        moved = False
        for _ in range(4):                       # a refused move is retried smaller
            try:
                jetmax.set_position((tx + d[0], ty + d[1], hz), 1.5)
                time.sleep(1.7)
                tx, ty = tx + d[0], ty + d[1]
                moved = True
                break
            except Exception:
                d = d * 0.5
        if not moved:
            print("   outside the workspace - move the object closer")
            return None
    print("   NOT CONVERGED - stalled at %.1f px; not descending" % emag)
    return None


def move_to(x, y, z, secs=1.5):
    for zz in (z, z - 20.0, z - 40.0, z - 60.0):
        try:
            jetmax.set_position((x, y, zz), secs)
            time.sleep(secs + 0.2)
            return zz
        except Exception:
            continue
    return None


def pick_at(tx, ty):
    sucker.set_state(True)
    move_to(tx, ty, APPROACH_Z, 1.5)
    move_to(tx, ty, GRAB_Z, 2.0)
    z = move_to(tx, ty, LIFT_Z, 1.8)
    print("   lifted to z=%.0f" % (z if z else -1))


def log(run, color, secs, iters, ok):
    new = not os.path.exists(CSV)
    with open(CSV, "a") as f:
        if new:
            f.write("run,mode,cube,seconds,iterations,success\n")
        f.write("%d,auto,%s,%.1f,%d,%s\n" % (run, color, secs, iters, "yes" if ok else "no"))


if TEST:
    print("detection test - ctrl-C to stop.  Frame: /home/hiwonder/pick.jpg\n")
    try:
        while True:
            img = latest["img"].copy()
            for name in COLORS:
                r = blob(name, img)
                print("  %-7s %s" % (name, "not found" if r is None
                      else "centre (%6.1f, %6.1f)  area %7.0f" % r))
                if r:
                    cv2.circle(img, (int(r[0]), int(r[1])), 10, (0, 255, 255), 2)
            cv2.drawMarker(img, (int(NOZZLE_REF[0]), int(NOZZLE_REF[1])),
                           (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
            cv2.imwrite("/home/hiwonder/pick.jpg", img)
            print("")
            time.sleep(0.6)
    except KeyboardInterrupt:
        pass
    raise SystemExit

run, t_start, ok, iters = int(time.time()) % 100000, time.time(), False, 0
try:
    print("[home]"); jetmax.go_home(2); time.sleep(2.2)
    c = centre_on(COLOR, dry=not GO)
    if c is None:
        raise SystemExit("   no pick")
    iters = c[2]
    pick_at(c[0], c[1])
    print("[hold 3 s]"); time.sleep(3)
    sucker.release(3); time.sleep(1)
    ok = True
    print("PICK COMPLETE")
finally:
    if GO:
        log(run, COLOR, time.time() - t_start, iters, ok)
    try: sucker.release(3)
    except Exception: pass
    jetmax.go_home(2); time.sleep(2)
