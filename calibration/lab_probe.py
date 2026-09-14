#!/usr/bin/env python3
"""lab_probe.py - report the LAB colour of whatever is under the centre of view.
Place the marker so it fills the middle of the frame, then run."""
import rospy, cv2, numpy as np, time
from sensor_msgs.msg import Image

latest = {"img": None}
def cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a

rospy.init_node("lab_probe", anonymous=True)
rospy.Subscriber("/usb_cam/image_raw", Image, cb, queue_size=1, buff_size=2**24)
t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    time.sleep(0.1)
if latest["img"] is None:
    raise SystemExit("no camera frames")

img = cv2.GaussianBlur(latest["img"], (5,5), 5)
lab = cv2.cvtColor(img, cv2.COLOR_BGR2LAB)
h, w = lab.shape[:2]
S = 40
patch = lab[h//2-S:h//2+S, w//2-S:w//2+S].reshape(-1, 3)
mean = patch.mean(axis=0); lo = np.percentile(patch, 5, axis=0); hi = np.percentile(patch, 95, axis=0)
print("centre patch LAB   mean L=%.0f a=%.0f b=%.0f" % tuple(mean))
print("                   5%%   L=%.0f a=%.0f b=%.0f" % tuple(lo))
print("                   95%%  L=%.0f a=%.0f b=%.0f" % tuple(hi))
print()
print("suggested range:")
print('  ((%d, %d, %d), (%d, %d, %d))'
      % (max(0,lo[0]-30), max(0,lo[1]-12), max(0,lo[2]-12),
         min(255,hi[0]+30), min(255,hi[1]+12), min(255,hi[2]+12)))
cv2.rectangle(img, (w//2-S, h//2-S), (w//2+S, h//2+S), (0,255,0), 2)
cv2.imwrite("/home/hiwonder/probe.jpg", img)
print("SAVED /home/hiwonder/probe.jpg - check the green box is on the marker")
