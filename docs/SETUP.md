# Setup: day one

What it takes to go from a boxed JetMax Pro to running your own code on it.
None of this is documented by the vendor.

## Connect

The robot boots into access-point mode and serves its own Wi-Fi network. Join
it, then:

```bash
ssh hiwonder@192.168.149.1
```

While your laptop is on the robot's network it has no route to the internet.
Anything you need installed on the robot must be fetched while connected to
another network, or copied over with `scp`.

## The image

- Ubuntu 18.04, ROS Melodic, Python 3.6.9, OpenCV 4.5.3.
- `python` is Python 2.7, under which the vendor package will not import.
  Always run `python3`.
- `nano` is not present. Use `vim`, or edit on your laptop and `scp` the file.
- The vendor package is `hiwonder`, shipped as a compressed egg. Its contents
  cannot be listed from the shell. `docs/SDK_REFERENCE.md` is what we recovered
  from it; the script in the paper's Fig. 3 lists its modules:

```python
import pkgutil, hiwonder
for m in pkgutil.iter_modules(hiwonder.__path__):
    print(m.name)
```

## Verify the camera

Do not open `/dev/video*`. The vendor node holds the device and republishes
frames on `/usb_cam/image_raw`; opening the device yourself fails in a way that
looks exactly like absent hardware. Subscribe instead, and raise the buffer
size or the subscription silently delivers nothing:

```python
rospy.Subscriber("/usb_cam/image_raw", Image, callback, queue_size=1, buff_size=2**24)
```

`python3 manipulation/vision_pick.py --test` prints what each colour detector
sees and writes an annotated frame to `/home/hiwonder/pick.jpg`.

## Verify the arm

```bash
python3 calibration/arm.py
```

An interactive positioner: type `x y z` to move, `p` to print the pose, `s` and
`r` for suction on and release, `h` to home. Moves larger than 60 mm on any axis
are refused unless forced. `JetMax().position` returns the _commanded_ pose, not
a measurement; in every log we kept it matched the achieved pose exactly.

## Read the encoders

The vendor motor class is write-only. The encoders are readable directly over
I2C, address `0x34`, register `60`, as four signed 32-bit counters:

```bash
python3 calibration/enc.py
```

Turn each wheel by hand and confirm which counter moves. Then measure the
constants in the order below; none of ours will transfer to your unit.

| Constant                       | Script                                                           | Ours                             |
| ------------------------------ | ---------------------------------------------------------------- | -------------------------------- |
| Motor id → wheel position      | `calibration/motor_map.py`                                       | 1 FR, 2 BR, 3 FL, 4 BL           |
| Sign for forward, per motor    | `calibration/enc.py`                                             | `(-1, +1, +1, -1)`               |
| Encoder counts per mm          | `calibration/enc_cal.py`                                         | 14.4                             |
| Turn counts per degree, coast  | `navigation/turn.py --time 3.0`                                  | 34.4, coast 390                  |
| Pixel shift per 50 mm arm step | `calibration/arm.py`, read centroid with `vision_pick.py --test` | 99.2/22.2 px, 6.0/−82.1 px       |
| Colour thresholds (L\*a\*b\*)  | `calibration/lab_probe.py`                                       | see `COLORS` in `vision_pick.py` |

## Then

Navigation before manipulation: it is the part that constrains everything else.

```bash
python3 navigation/line.py --test     # detection only
python3 navigation/line.py 2000       # follow the tape for 2 m
python3 navigation/turn.py 180        # one encoder-measured turn
python3 navigation/patrol.py 5        # five out-and-back laps
```

Every script that moves the robot has a mode that does not. Use it first.
