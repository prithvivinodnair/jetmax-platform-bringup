#!/usr/bin/env python3
"""turn.py - spin in place, measured by the wheel encoders.

  python3 turn.py --time 3.0     spin 3.0 s, report the counts used
  python3 turn.py 180            turn 180 degrees
  python3 turn.py 180 33.0       turn 180 degrees at a given counts-per-degree

Calibrate with --time: divide the reported counts by the angle you actually
measured to get COUNTS_PER_DEG.  If the run overshoots by a constant amount,
put that amount in COAST_COUNTS and the motors will cut that much early.
"""
import smbus2, struct, time, sys
from hiwonder.motor import EncoderMotorController

TURN_CMD       = 25       # slower than driving: less coast, finer control
COUNTS_PER_DEG = 34.4     # measured on our unit with --time; recalibrate on yours
COAST_COUNTS   = 390      # counts the chassis coasts after the cut at this speed (ours: 390-396)
ADDR, REG      = 0x34, 60
SIGNS          = (-1, +1, +1, -1)      # m1 FR, m2 BR, m3 FL, m4 BL
MAX_SECONDS    = 25

mc = EncoderMotorController(1)

def read_enc():
    with smbus2.SMBus(1) as bus:
        return struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))

def rotation(base):
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    right = (c[0] + c[1]) / 2.0
    left  = (c[2] + c[3]) / 2.0
    return abs(left - right) / 2.0

def spin(cmd):
    mc.set_speed(int(SIGNS[0] * -cmd), motor_id=1)
    mc.set_speed(int(SIGNS[1] * -cmd), motor_id=2)
    mc.set_speed(int(SIGNS[2] *  cmd), motor_id=3)
    mc.set_speed(int(SIGNS[3] *  cmd), motor_id=4)

def stop():
    for m in (1, 2, 3, 4):
        mc.set_speed(0, motor_id=m)
    time.sleep(0.4)

args    = [a for a in sys.argv[1:] if not a.startswith("--")]
BY_TIME = "--time" in sys.argv
if not args:
    raise SystemExit(__doc__)
if not BY_TIME and len(args) > 1:
    COUNTS_PER_DEG = float(args[1])

if BY_TIME:
    secs = float(args[0])
    print("spinning %.2f s at cmd %d" % (secs, TURN_CMD))
else:
    deg    = float(args[0])
    target = deg * COUNTS_PER_DEG
    print("turning %.1f deg = %.0f counts (cutting at %.0f)"
          % (deg, target, target - COAST_COUNTS))

input(">>> Enter when clear ")
base = read_enc()
t0   = time.time()
cut  = 0.0
try:
    spin(TURN_CMD)
    if BY_TIME:
        while time.time() - t0 < secs:
            time.sleep(0.02)
    else:
        while rotation(base) < target - COAST_COUNTS:
            if time.time() - t0 > MAX_SECONDS:
                print("timeout"); break
            time.sleep(0.02)
    cut = rotation(base)
finally:
    stop()
    final = rotation(base)
    print("cut %.0f   final %.0f   coast %.0f   =  %.1f deg   in %.2f s"
          % (cut, final, final - cut, final / COUNTS_PER_DEG, time.time() - t0))
