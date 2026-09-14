#!/usr/bin/env python3
"""tagsweep.py - find the arm height where markers actually decode.

  python3 tagsweep.py

Holds X and Y, raises Z in 20 mm steps, and at each height reports the focus
score and how many markers each dictionary detects.  Saves a frame per height
as /home/hiwonder/sweep_<z>.jpg so you can see the blur clear up.

Position the arm over the markers first with arm.py, then run this.
"""
import rospy, cv2, numpy as np, time, hiwonder
from sensor_msgs.msg import Image

DICTS = [
    ("4X4_50",         cv2.aruco.DICT_4X4_50),
    ("4X4_250",        cv2.aruco.DICT_4X4_250),
    ("5X5_50",         cv2.aruco.DICT_5X5_50),
    ("5X5_250",        cv2.aruco.DICT_5X5_250),
    ("6X6_50",         cv2.aruco.DICT_6X6_50),
    ("6X6_250",        cv2.aruco.DICT_6X6_250),
    ("APRILTAG_16h5",  cv2.aruco.DICT_APRILTAG_16h5),
    ("APRILTAG_25h9",  cv2.aruco.DICT_APRILTAG_25h9),
    ("APRILTAG_36h11", cv2.aruco.DICT_APRILTAG_36h11),
    ("ARUCO_ORIGINAL", cv2.aruco.DICT_ARUCO_ORIGINAL),
]
DZ_MAX, DZ_STEP = 180, 20

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("tagsweep", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)
jetmax = hiwonder.JetMax()

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

par = cv2.aruco.DetectorParameters_create()
par.minMarkerPerimeterRate = 0.01
par.adaptiveThreshWinSizeMin = 3
par.adaptiveThreshWinSizeMax = 45
par.adaptiveThreshWinSizeStep = 6

def try_all(gray):
    """Return (dict_name, ids, upscaled) for the best match, or None."""
    best = None
    big = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)
    for name, did in DICTS:
        d = cv2.aruco.Dictionary_get(did)
        for img, up in ((gray, False), (big, True)):
            _, ids, rej = cv2.aruco.detectMarkers(img, d, parameters=par)
            n = 0 if ids is None else len(ids)
            if n and (best is None or n > best[1]):
                best = (name, n, sorted(ids.flatten().tolist()), up, len(rej))
    return best

hx, hy, hz = [float(v) for v in jetmax.position]
print("starting from x=%.1f y=%.1f z=%.1f\n" % (hx, hy, hz))
print("%6s %8s %7s   %s" % ("dz", "focus", "size px", "result"))
print("-" * 62)

results = []
try:
    for dz in range(0, DZ_MAX + 1, DZ_STEP):
        try:
            jetmax.set_position((hx, hy, hz + dz), 1.4)
        except Exception:
            print("%6d   out of arm reach - stopping sweep" % dz)
            break
        time.sleep(1.8)

        img  = latest["img"].copy()
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        focus = cv2.Laplacian(gray, cv2.CV_64F).var()
        cv2.imwrite("/home/hiwonder/sweep_%03d.jpg" % (hz + dz), img)

        best = try_all(gray)
        if best:
            name, n, ids, up, _ = best
            # rough marker size from the first detected quad
            d = cv2.aruco.Dictionary_get(dict(DICTS)[name])
            corners, _, _ = cv2.aruco.detectMarkers(gray, d, parameters=par)
            side = 0.0
            if corners:
                p = corners[0].reshape(4, 2)
                side = float(np.linalg.norm(p[0] - p[1]))
            print("%6d %8.0f %7.0f   %d found  %s  %s%s"
                  % (dz, focus, side, n, name, ids, "  (2x)" if up else ""))
            results.append((n, focus, dz, name))
        else:
            print("%6d %8.0f %7s   nothing" % (dz, focus, "-"))
except KeyboardInterrupt:
    pass
finally:
    try:
        jetmax.set_position((hx, hy, hz), 1.5); time.sleep(1.7)
    except Exception:
        pass

print("")
if results:
    results.sort(reverse=True)
    n, focus, dz, name = results[0]
    print("BEST: raise the arm %d mm  ->  %d markers with %s (focus %.0f)" % (dz, n, name, focus))
    print("      put %s in DICT_NAME, and look at /home/hiwonder/sweep_%03d.jpg" % (name, hz + dz))
else:
    print("nothing decoded at any height.")
    print("  focus climbing with height means keep going - raise DZ_MAX")
    print("  focus flat and low means the markers are too small; print bigger ones")
