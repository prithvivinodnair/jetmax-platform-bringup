#!/usr/bin/env python3
"""enc.py - live encoder counts. Spin each wheel by hand and watch which number moves."""
import smbus2, struct, time
ADDR, REG = 0x34, 60

def read():
    with smbus2.SMBus(1) as bus:
        d = bus.read_i2c_block_data(ADDR, REG, 16)
    return struct.unpack("<4i", bytes(d))

print("spin ONE wheel at a time - note which column changes")
print("ctrl-C to stop\n")
base = read()
try:
    while True:
        c = read()
        print("m1 %+9d   m2 %+9d   m3 %+9d   m4 %+9d" %
              tuple(x - b for x, b in zip(c, base)))
        time.sleep(0.3)
except KeyboardInterrupt:
    print("\ndone")
