#!/usr/bin/env python3
"""motor_map.py - which encoder responds to which motor command?"""
import smbus2, struct, time
from hiwonder.motor import EncoderMotorController

ADDR, REG = 0x34, 60
NAMES = ["m1 front-right", "m2 back-right", "m3 front-left", "m4 back-left"]

def read():
    with smbus2.SMBus(1) as bus:
        return struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))

c = EncoderMotorController(1)
print("WHEELS MUST BE OFF THE GROUND\n")
input(">>> Enter when the robot is propped up ")

for mid in (1, 2, 3, 4):
    a = read()
    c.set_speed(40, motor_id=mid)
    time.sleep(1.2)
    c.set_speed(0, motor_id=mid)
    time.sleep(0.6)
    b = read()
    d = [y - x for x, y in zip(a, b)]
    moved = [(NAMES[i], d[i]) for i in range(4) if abs(d[i]) > 50]
    print("command motor_id=%d  ->  %s" % (mid, moved if moved else "nothing moved"))
    print("     raw deltas: %s\n" % (d,))
    time.sleep(0.4)

for mid in (1, 2, 3, 4):
    c.set_speed(0, motor_id=mid)
print("done - all stopped")
