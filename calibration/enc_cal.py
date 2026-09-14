#!/usr/bin/env python3
"""enc_cal.py - drive a short distance and measure counts per mm.
Usage: python3 enc_cal.py [seconds]   (default 2.0)
"""
import smbus2, struct, time, sys
from hiwonder.mecanum import MecanumChassis

ADDR, REG = 0x34, 60
SPEED = 400
secs = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0

def read():
    with smbus2.SMBus(1) as bus:
        return struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))

c = MecanumChassis()
print("CLEAR THE PATH - driving forward for %.1f s" % secs)
print("mark the floor at the robot's start position\n")
input(">>> Enter when ready ")

a = read()
c.set_velocity(SPEED, 90, 0)
time.sleep(secs)
c.set_velocity(0, 0, 0)
time.sleep(0.5)
b = read()

d = [y - x for x, y in zip(a, b)]
print("\nencoder change:")
print("  m1 front-right %+8d" % d[0])
print("  m2 back-right  %+8d" % d[1])
print("  m3 front-left  %+8d" % d[2])
print("  m4 back-left   %+8d" % d[3])
right = (d[0] + d[1]) / 2.0
left  = (d[2] + d[3]) / 2.0
print("\n  right side avg %+9.1f" % right)
print("  left  side avg %+9.1f" % left)
if abs(right) > 1 and abs(left) > 1:
    print("  left/right ratio %.3f  (1.000 = perfectly matched)" % (abs(left)/abs(right)))
print("\nNow measure how far the robot actually travelled, in mm.")
print("counts per mm = (average |count|) / (distance in mm)")
avg = (abs(right) + abs(left)) / 2.0
print("average |count| = %.1f" % avg)
