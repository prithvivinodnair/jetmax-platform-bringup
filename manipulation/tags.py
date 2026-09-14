#!/usr/bin/env python3
"""tags.py - find ArUco markers with the arm camera.

  python3 tags.py --scan     try every dictionary, report which one matches
  python3 tags.py            watch continuously using DICT_NAME below

Writes an annotated frame to /home/hiwonder/tags.jpg each cycle.
"""
import rospy, cv2, numpy as np, time, sys
from sensor_msgs.msg import Image

DICT_NAME  = "4X4_50"                 # set this from what --scan reports
NOZZLE_REF = (290.1, 339.1)           # where the suction nozzle sits in frame

DICTS = [
    ("4X4_50",         cv2.aruco.DICT_4X4_50),
    ("4X4_250",        cv2.aruco.DICT_4X4_250),
    ("5X5_50",         cv2.aruco.DICT_5X5_50),
    ("5X5_250",        cv2.aruco.DICT_5X5_250),
    ("6X6_50",         cv2.aruco.DICT_6X6_50),
    ("6X6_250",        cv2.aruco.DICT_6X6_250),
    ("7X7_50",         cv2.aruco.DICT_7X7_50),
    ("APRILTAG_36h11", cv2.aruco.DICT_APRILTAG_36h11),
    ("ARUCO_ORIGINAL", cv2.aruco.DICT_ARUCO_ORIGINAL),
]
SCAN = "--scan" in sys.argv
PARAMS = cv2.aruco.DetectorParameters_create()

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("tags", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

def detect(img, dict_id):
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    d = cv2.aruco.Dictionary_get(dict_id)
    corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=PARAMS)
    out = []
    if ids is not None:
        for c, i in zip(corners, ids.flatten()):
            p = c.reshape(4, 2)
            cx, cy = p[:, 0].mean(), p[:, 1].mean()
            side = float(np.linalg.norm(p[0] - p[1]))
            out.append((int(i), cx, cy, side))
    return out, corners, ids

# ---------------- dictionary scan ----------------
if SCAN:
    print("scanning dictionaries - hold the cubes in view\n")
    time.sleep(1.0)
    img = latest["img"]
    best = None
    for name, did in DICTS:
        found, _, _ = detect(img, did)
        print("  %-16s %d marker(s)  %s"
              % (name, len(found), sorted(f[0] for f in found) if found else ""))
        if found and (best is None or len(found) > best[1]):
            best = (name, len(found))
    print("\nbest match: %s" % (best[0] if best else "none - check lighting and framing"))
    print("put that name in DICT_NAME at the top of tags.py")
    raise SystemExit

# ---------------- continuous watch ----------------
DICT_ID = dict(DICTS)[DICT_NAME]
print("watching with %s   nozzle at (%.0f, %.0f)   ctrl-C to stop\n"
      % (DICT_NAME, NOZZLE_REF[0], NOZZLE_REF[1]))
try:
    while True:
        img = latest["img"].copy()
        found, corners, ids = detect(img, DICT_ID)
        if not found:
            print("  no markers")
        else:
            for i, cx, cy, side in sorted(found):
                print("  id %-3d  centre (%6.1f, %6.1f)  side %5.1f px   "
                      "offset from nozzle (%+6.1f, %+6.1f)"
                      % (i, cx, cy, side, cx - NOZZLE_REF[0], cy - NOZZLE_REF[1]))
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(img, corners, ids)
        cv2.circle(img, (int(NOZZLE_REF[0]), int(NOZZLE_REF[1])), 8, (0, 0, 255), 2)
        cv2.line(img, (int(NOZZLE_REF[0]) - 14, int(NOZZLE_REF[1])),
                      (int(NOZZLE_REF[0]) + 14, int(NOZZLE_REF[1])), (0, 0, 255), 1)
        cv2.line(img, (int(NOZZLE_REF[0]), int(NOZZLE_REF[1]) - 14),
                      (int(NOZZLE_REF[0]), int(NOZZLE_REF[1]) + 14), (0, 0, 255), 1)
        cv2.imwrite("/home/hiwonder/tags.jpg", img)
        print("")
        time.sleep(0.5)
except KeyboardInterrupt:
    print("\ndone - check /home/hiwonder/tags.jpg")
