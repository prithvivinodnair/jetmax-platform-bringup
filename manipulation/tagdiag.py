#!/usr/bin/env python3
"""tagdiag.py - work out why markers are not detected.

  python3 tagdiag.py

Homes the arm first so the camera looks where it normally does, then reports
focus, brightness, and for every dictionary how many markers were DETECTED
versus how many square candidates were REJECTED.  Also tries QR.

  rejected > 0  ->  it sees the squares but cannot decode them
                    (wrong family, too small, or too blurry)
  rejected = 0  ->  it never even finds the squares
                    (not in frame, out of focus, or washed out)
"""
import rospy, cv2, numpy as np, time, sys, hiwonder
from sensor_msgs.msg import Image

DICTS = [
    ("4X4_50",         cv2.aruco.DICT_4X4_50),
    ("4X4_250",        cv2.aruco.DICT_4X4_250),
    ("5X5_50",         cv2.aruco.DICT_5X5_50),
    ("5X5_250",        cv2.aruco.DICT_5X5_250),
    ("6X6_50",         cv2.aruco.DICT_6X6_50),
    ("6X6_250",        cv2.aruco.DICT_6X6_250),
    ("7X7_50",         cv2.aruco.DICT_7X7_50),
    ("APRILTAG_16h5",  cv2.aruco.DICT_APRILTAG_16h5),
    ("APRILTAG_25h9",  cv2.aruco.DICT_APRILTAG_25h9),
    ("APRILTAG_36h11", cv2.aruco.DICT_APRILTAG_36h11),
    ("ARUCO_ORIGINAL", cv2.aruco.DICT_ARUCO_ORIGINAL),
]

latest = {"img": None}
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("tagdiag", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, _cb, queue_size=1, buff_size=2**24)
jetmax = hiwonder.JetMax()

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

print("homing the arm so the camera looks where it normally does...")
jetmax.go_home(2); time.sleep(2.5)

img  = latest["img"].copy()
gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
cv2.imwrite("/home/hiwonder/tag_raw.jpg", img)

h, w = gray.shape
focus = cv2.Laplacian(gray, cv2.CV_64F).var()
print("\nframe %dx%d   mean brightness %.0f/255   focus score %.0f"
      % (w, h, gray.mean(), focus))
print("  focus below ~100 usually means the image is too blurred to decode")
print("  saved /home/hiwonder/tag_raw.jpg - LOOK AT IT, are the cubes in frame?\n")

# relaxed parameters: accept much smaller markers than the default
relaxed = cv2.aruco.DetectorParameters_create()
relaxed.minMarkerPerimeterRate = 0.01
relaxed.adaptiveThreshWinSizeMin = 3
relaxed.adaptiveThreshWinSizeMax = 45
relaxed.adaptiveThreshWinSizeStep = 6

big = cv2.resize(gray, None, fx=2.0, fy=2.0, interpolation=cv2.INTER_CUBIC)

print("%-16s %-18s %-18s" % ("dictionary", "normal (det/rej)", "2x upscaled (det/rej)"))
print("-" * 56)
best = None
for name, did in DICTS:
    d = cv2.aruco.Dictionary_get(did)
    c1, i1, r1 = cv2.aruco.detectMarkers(gray, d, parameters=relaxed)
    c2, i2, r2 = cv2.aruco.detectMarkers(big,  d, parameters=relaxed)
    n1 = 0 if i1 is None else len(i1)
    n2 = 0 if i2 is None else len(i2)
    print("%-16s %-18s %-18s" % (name, "%d / %d" % (n1, len(r1)), "%d / %d" % (n2, len(r2))))
    if n1 or n2:
        ids = sorted((i1 if n1 else i2).flatten().tolist())
        print("%-16s   -> ids %s" % ("", ids))
        if best is None or max(n1, n2) > best[1]:
            best = (name, max(n1, n2), n2 > n1)
    if len(r1) and best is None:
        # draw what it thought might be a marker
        vis = img.copy()
        cv2.aruco.drawDetectedMarkers(vis, r1, borderColor=(0, 0, 255))
        cv2.imwrite("/home/hiwonder/tag_rejected.jpg", vis)

print("")
qr = cv2.QRCodeDetector()
ok, pts = qr.detectMulti(gray)
print("QR codes found: %s" % (len(pts) if ok and pts is not None else 0))

print("")
if best:
    print("MATCH: %s%s" % (best[0], "  (only when upscaled 2x)" if best[2] else ""))
    print("       put that name in DICT_NAME in tags.py")
else:
    print("no dictionary matched.")
    print("  if the rejected counts above are 0  -> framing, focus or lighting")
    print("  if they are non-zero -> check /home/hiwonder/tag_rejected.jpg")
