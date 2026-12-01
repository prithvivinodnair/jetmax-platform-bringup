# JetMax Platform Bring-Up

Code, calibration procedures, and the recovered vendor interface for turning a
Hiwonder JetMax Pro, a three-axis arm with a suction end effector on a mecanum
chassis, running ROS Melodic on an NVIDIA Jetson Nano, from a demonstration
device into a programmable research platform.

This is the code release accompanying the paper _From Educational Kit to
Teaching and Research Platform: Bring-Up, Failure Modes, and Closed-Loop
Control of a Low-Cost Mobile Manipulator_. It exists because almost none of what follows was
documented anywhere: the vendor ships the robot with a browser app and a set of
demos, and using it as a platform means recovering an undocumented Python
package, discovering which sensors are actually fitted, and finding out which
textbook approaches this hardware does not support.

Everything here was measured on the robot, not simulated. Two subsystems are
characterised independently: closed-loop visual navigation and vision-guided
grasping.

## What was measured

|                                  | Before                     | After                                              |
| -------------------------------- | -------------------------- | -------------------------------------------------- |
| Lateral drift over 5 m           | 1,740 mm, open loop        | **bounded band**, closed loop, 10 consecutive laps |
| 15 m corridor                    | hit the wall twice         | completed                                          |
| Suction grasp                    | 50–60%, single shot        | **40 of 40 attempted**, iterative refinement       |
| Grasp trials overall             | n/a                        | 40 of 42; the two misses were detection, not grasp |
| 95% lower bound on grasp success | n/a                        | **93%**                                            |
| 180° turn                        | timed, drifts with battery | encoder-measured, coast repeatable to 0.2°         |

Two relationships fell out of the data:

- **Pick cycle time is set by how many times the arm has to look.**
  `t = 10.3 + 2.63n` seconds over the 40 successful grasps, R² = 0.96.
  Optimising arm trajectories is pointless; reducing refinement count is not.
  The trials are in `data/trials.csv`; the fit is reproduced by
  `figures/make_plots.py`.
- **The line-following plant can be identified from its own instability.**
  A diverging oscillation of wavelength λ gives the plant gain via
  `λ = 2π/√(AK)`. We measured A ≈ 3.5 × 10⁻⁴ and cross-checked it from the
  chassis geometry at 3.3 × 10⁻⁴. The derivative gain that model predicted
  made things worse; moving the sampled image band ahead of the robot fixed it
  at the same proportional gain and no derivative term.

Negative results are reported deliberately: encoder feedback that degraded
straight-line accuracy because mecanum slip is unobservable to wheel encoders;
a correctly derived derivative gain that produced a saturated limit cycle; and
supplied fiducial markers that the supplied camera cannot decode at any usable
distance.

## Hardware

| Item         | Detail                                                                    |
| ------------ | ------------------------------------------------------------------------- |
| Arm          | Hiwonder JetMax Pro, three bus servos (ids 1 base, 2 shoulder, 3 elbow)   |
| Wrist        | A separate PWM servo, not reachable through the Cartesian interface       |
| End effector | Suction nozzle with onboard vacuum pump; no force or pressure feedback    |
| Chassis      | Four mecanum wheels, encoder motor controller read directly over I²C      |
| Compute      | NVIDIA Jetson Nano, Ubuntu 18.04, ROS Melodic, Python 3.6.9, OpenCV 4.5.3 |
| Camera       | Fixed-focus USB camera mounted **on the arm**; it moves with the nozzle  |
| Not fitted   | No IMU. No ultrasonic sensor (`get_distance()` returns a constant 5000)   |

The camera riding on the arm is the single most consequential design fact
about this platform. It gives eye-in-hand servoing for free, and it means the
robot cannot look where it is going while it is looking at what it is holding.

## Repository map

```
docs/
  SDK_REFERENCE.md      the recovered vendor interface; start here
  SETUP.md              day one: connect, verify camera and arm, read encoders
  TROUBLESHOOTING.md    symptom → actual cause → fix, everything we hit
calibration/
  motor_map.py          which motor id is which wheel
  enc.py                read the four encoders over I²C; establish the signs
  enc_cal.py            counts per millimetre
  lab_probe.py          L*a*b* values of what the camera sees
  arm.py                interactive arm positioner
navigation/
  line.py               closed-loop tape following with a lookahead band
  turn.py               encoder-measured in-place turn, with coast calibration
  patrol.py             out-and-back laps, alternating turn direction
manipulation/
  vision_pick.py        iterative visual refinement and suction pick
  tags.py               ArUco detection with the arm camera
  tagdiag.py            why markers are not detected: focus, brightness, rejects
  tagsweep.py           detection against arm height, to find the focal plane
data/
  trials.csv            the 42 grasp trials: run, colour, seconds, iterations, outcome
figures/
  make_plots.py         regenerates the paper's data figures from the logs
```

## Quickstart

```bash
ssh hiwonder@192.168.149.1                  # the robot serves its own network
python3 calibration/arm.py                  # arm responds?  h to home, p to print pose
python3 manipulation/vision_pick.py --test  # camera publishing?  what do the detectors see?
python3 navigation/line.py --test           # tape detected?  nothing moves
python3 navigation/line.py 2000             # follow the tape for 2 m
```

Every script that moves the robot has a mode that does not. Use it first. Most
of the time lost on this project went to control problems that were perception
problems.

`docs/SETUP.md` walks through the environment traps: which Python, why the
camera device is unavailable, the buffer size without which the image
subscription silently delivers nothing.

## Reproducing the calibration

The constants in these scripts are ours and **will not transfer** to another
unit. Measure your own, in this order:

| Constant                    | Script                                         | Ours                         |
| --------------------------- | ---------------------------------------------- | ---------------------------- |
| Motor id → wheel position   | `calibration/motor_map.py`                     | 1 FR, 2 BR, 3 FL, 4 BL       |
| Sign for forward, per motor | `calibration/enc.py`                           | `(-1, +1, +1, -1)`           |
| Encoder counts per mm       | `calibration/enc_cal.py`                       | 14.4                         |
| Turn counts per degree      | `navigation/turn.py --time 3.0`                | 34.4, coast 390              |
| Pixel shift per 50 mm step  | `calibration/arm.py` + `vision_pick.py --test` | 99.2/22.2, 6.0/−82.1 px      |
| Colour thresholds           | `calibration/lab_probe.py`                     | `COLORS` in `vision_pick.py` |

After a full disassembly and reassembly of our unit by laboratory members
working only from these files, all four calibration constants re-measured to
the values above.

## Citing

Please cite the paper and the archived release; see `CITATION.cff`.

## License

MIT. If it saves you a week, that was the point.
