# Hiwonder JetMax Pro: Recovered Python API

The JetMax ships with a `hiwonder` Python package that its own demos import, but no
documentation for using it independently. This file is what we recovered by
introspection and testing on the robot. Every call below was verified working on
Ubuntu 18.04 / ROS Melodic / Python 3.6.9.

If you are starting a project on this platform, this page is the thing we most wish
had existed.

---

## Before anything else

**Use `python3`.** Plain `python` is Python 2.7 on this image, and the package will
not import under it. Every "module not found" we hit early on was this.

**The package is a zipped egg.** `ls` on its path fails with "not a directory", so
you cannot browse it. Introspect it instead:

```python
import pkgutil, hiwonder
for m in pkgutil.iter_modules(hiwonder.__path__):
    print(m.name)
```

**But grep the vendor's own demos first; it's the more productive method.** The
demonstration scripts are on the filesystem in plain Python, and they show you the
calls _in working context_ rather than just their names:

```bash
grep -rniE "pump|suction|sucker|servo" /home/hiwonder --include=*.py
```

Between those two, everything below was recovered.

---

## Imports

```python
import hiwonder
from hiwonder import serial_servo
from hiwonder.motor import EncoderMotorController
from hiwonder.mecanum import MecanumChassis
```

> `from hiwonder import Board` raises `ImportError`. Board-level helpers do not live
> under that name on this image, whatever other Hiwonder documentation suggests.
> `serial_servo` is what you want.

---

## Arm

```python
jetmax = hiwonder.JetMax()

jetmax.set_position((x, y, z), seconds)   # Cartesian, millimetres
jetmax.position                           # -> (x, y, z) as currently commanded
jetmax.go_home(seconds)
```

`set_position` **raises an exception when the target is outside the workspace**, so
wrap it. This is the single most useful behaviour in the SDK: it lets you probe the
reachable envelope safely rather than discovering it by collision:

```python
def move_to(x, y, z, secs=1.5):
    """Move, stepping z down if the arm refuses. Returns the z reached, or None."""
    for zz in (z, z - 20.0, z - 40.0, z - 60.0):
        try:
            jetmax.set_position((x, y, zz), secs)
            time.sleep(secs + 0.2)
            return zz
        except Exception:
            continue
    return None
```

`set_position` returns immediately; the motion takes the time you asked for. Sleep
for at least `seconds + 0.2` before reading `position` or taking a picture, or you
will act on a frame captured mid-motion.

`jetmax.position` reports the **commanded** pose. On our robot it matched the actual
pose exactly on every move we logged, which is how we ruled out mechanical binding
as the cause of a servoing failure, but it is a command echo, not an encoder read.

### Individual servos

```python
serial_servo.read_pos(servo_id, count=100)     # count = read attempts
serial_servo.set_position(servo_id, pos, duration)
```

Servo IDs: **1 = base, 2 = shoulder, 3 = elbow.** Positions are raw servo units
(roughly 0–1000, home near 500), not degrees.

### The wrist is easy to miss entirely

The arm is sold as three-axis, but there is a fourth movable joint. The wrist is a
**PWM servo, not a bus servo**, addressed through a different call and unreachable
from the Cartesian interface:

```python
hiwonder.pwm_servo1.set_position(angle, seconds)
```

Nothing in `JetMax()` or `serial_servo` will move it, and nothing tells you it exists.
If you need to rotate an object about the vertical axis after grasping it, this is the
only way to do it.

---

## Suction gripper

```python
sucker = hiwonder.Sucker()
sucker.set_state(True)      # pump on
sucker.release(3)           # release, with a brief positive blow-off
```

The `3` in `release()` is the blow-off duration. Releasing without it tends to leave
the object stuck to the nozzle.

**Do not build a grasp check on vision alone.** Ours released good grabs: a cube held
against the nozzle sits too close and too shadowed for the camera to segment, the
measured area comes back zero, and the code concludes the grasp failed. There is no
force or vacuum-pressure feedback exposed, so a confirmed grasp check needs a
contact sensor added in hardware.

---

## Chassis

Two interfaces exist and they behave differently.

### Whole-chassis velocity

```python
chassis = MecanumChassis()
chassis.set_velocity(speed, direction, angular_rate)   # mm/s, degrees, rate
chassis.set_velocity(0, 0, 0)                          # stop
```

Convenient, but the mixing from `(speed, direction, angular_rate)` to individual
wheels is opaque. We could not get closed-loop straight-line control to work through
it: corrections saturated and made drift worse, so we moved to per-motor control.

> **`reset_motors()` raises `ValueError: Invalid motor id` and leaves the wheels
> turning.** Never rely on it to stop the robot. Use `set_velocity(0, 0, 0)`, or set
> every motor to zero individually.

### Per-motor

```python
mc = EncoderMotorController(1)
mc.set_speed(speed, motor_id=N)     # N in 1..4
```

Motor IDs on our robot: **1 = front right, 2 = back right, 3 = front left, 4 = back
left.** Verify yours: the mapping is not marked on the chassis. Drive one motor at a
time and watch which wheel turns.

Each motor needs a sign to make "forward" mean forward. Ours:

```python
SIGNS = (-1, +1, +1, -1)     # index 0..3 -> motor_id 1..4
```

Forgetting these signs is a silent, expensive bug: raw counts from the four wheels
cancel when averaged, and a robot that has driven 15,000 counts reports −108.

Driving forward with steering is then:

```python
def drive(right_cmd, left_cmd):
    mc.set_speed(int(SIGNS[0] * right_cmd), motor_id=1)
    mc.set_speed(int(SIGNS[1] * right_cmd), motor_id=2)
    mc.set_speed(int(SIGNS[2] * left_cmd),  motor_id=3)
    mc.set_speed(int(SIGNS[3] * left_cmd),  motor_id=4)
```

---

## Wheel encoders are not exposed by the library

`EncoderMotorController` is **write-only**. It will set speeds and will not tell you
what the wheels did. The encoders exist; you read them off the I²C bus directly:

```python
import smbus2, struct

ADDR, REG = 0x34, 60          # motor controller, encoder count block

with smbus2.SMBus(1) as bus:
    counts = struct.unpack("<4i", bytes(bus.read_i2c_block_data(ADDR, REG, 16)))
```

Four signed 32-bit counters, one per motor, in motor-ID order. Apply `SIGNS` before
combining them.

```python
COUNTS_PER_MM = 14.4          # measure your own

def travelled(base):
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    return abs(sum(c) / 4.0) / COUNTS_PER_MM

def rotation(base):           # in-place spin, differential of the two sides
    r = read_enc()
    c = [(r[i] - base[i]) * SIGNS[i] for i in range(4)]
    return abs(((c[2] + c[3]) - (c[0] + c[1])) / 4.0)
```

### What the encoders can and cannot tell you

This distinction cost us weeks, so it is worth stating plainly.

**Rotation: reliable.** In-place turns repeated to within 1°, and the post-cut coast
was 390 then 396 counts across separate runs, a fifth of a degree of variation.
Encoder-measured turns work.

**Translation: not reliable.** Mecanum rollers let the chassis slide sideways while
the wheels turn exactly as commanded. That slip is **structurally invisible** to
wheel encoders, because there is no measurement that could reveal it. We closed a control
loop on encoder difference, drove the difference to a stable plateau, and the robot
still finished 30 cm off line. No amount of tuning fixes this, because the sensor
cannot observe the error.

If you need to travel straight on a mecanum chassis, you need an external lateral
reference. We used a taped line and the camera.

---

## Camera

The camera is published over ROS as a standard image topic:

```python
rospy.Subscriber("/usb_cam/image_raw", Image, callback,
                 queue_size=1, buff_size=2**24)
```

**`buff_size=2**24` is mandatory.** The default is 64 kB, frames are multiple
megabytes, and the subscription simply never delivers; it times out silently and
looks exactly like a disconnected camera. We spent a day diagnosing hardware that was
working the whole time.

Decoding the frame:

```python
def _cb(m):
    a = np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3)
    latest["img"] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if m.encoding == "rgb8" else a
```

### Camera properties worth knowing

- It is a **USB** camera, not CSI.
- It is mounted **on the arm** and moves with the end effector.
- Fixed focus, sharp around the 250 mm working plane. Objects at ~120 mm are visibly
  blurred, enough to make fiducial markers undecodable while colour detection is
  unaffected.
- **Noticeable barrel distortion.** A single linear pixel-to-millimetre mapping holds
  near the image centre and breaks down at the periphery. Servoing from the frame
  edge with a full-gain correction oscillates; under-correcting (gain ≈ 0.6)
  converges.
- The stored vendor calibration assumes a 162.8 mm object plane. At our 250 mm
  working distance it is off by roughly a third. Derive your own.

---

## Sensors that are not there

```python
get_distance()      # returns a constant 5000 when no ultrasonic sensor is fitted
```

A constant reading is the signature of an absent sensor, not a broken one. There is
no IMU on this platform either. Plan your navigation on that basis.

---

## System notes

**The Jetson has no real-time clock.** It boots to a fixed date every time, so every
file you write is stamped in 2023 and absolute timestamps in logs are meaningless.
Elapsed times from `time.time()` deltas are fine; wall-clock stamps are not.

**Wi-Fi AP mode is not reliable for long unattended runs.** Expect
`client_loop: send disconnect` to end multi-minute sessions. Anything that must
survive to completion should be resilient to losing the SSH session.
