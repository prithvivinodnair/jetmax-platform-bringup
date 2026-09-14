#!/usr/bin/env python3
"""arm.py - drive the arm by hand to find and record positions.

  python3 arm.py                 start from where the arm is
  python3 arm.py 0 -170 100      move there first

Commands:
  x y z        move to that absolute position (mm)
  d dx dy dz   move by that much from here
  f x y z      force a big absolute move past the safety guard
  m <name>     remember this position under that name
  h            home        s   suction on        r   release
  p            print position                    q   quit and dump names
"""
import sys, time
import hiwonder

STEP_LIMIT = 60.0     # refuse a single jump bigger than this, on any axis
MOVE_SECS  = 1.5

print("=" * 46)
print(" arm.py - interactive positioner")
print("=" * 46)

jetmax = hiwonder.JetMax()
sucker = hiwonder.Sucker()
marks  = {}

def pos():
    return [float(v) for v in jetmax.position]

def show():
    p = pos()
    print("      x=%7.1f   y=%7.1f   z=%7.1f" % (p[0], p[1], p[2]))

def goto(t, force=False):
    cur = pos()
    jump = max(abs(t[i] - cur[i]) for i in range(3))
    if jump > STEP_LIMIT and not force:
        print("      %.0f mm jump - use 'f %g %g %g' if you meant it"
              % (jump, t[0], t[1], t[2]))
        return
    try:
        jetmax.set_position((t[0], t[1], t[2]), MOVE_SECS)
        time.sleep(MOVE_SECS + 0.2)
        show()
    except Exception:
        print("      OUT OF REACH - arm refused that position")

args = sys.argv[1:]
if len(args) == 3:
    goto([float(a) for a in args], force=True)
else:
    show()

print(__doc__.split("Commands:")[1])
try:
    while True:
        raw = input("arm> ").strip()
        if not raw:
            continue
        parts = raw.split()
        c = parts[0]

        if c == "q":
            break
        elif c == "p":
            show()
        elif c == "h":
            jetmax.go_home(2.0); time.sleep(2.2); show()
        elif c == "s":
            sucker.set_state(True); print("      suction ON")
        elif c == "r":
            sucker.release(3); print("      released")
        elif c == "m" and len(parts) == 2:
            marks[parts[1]] = pos()
            print("      remembered '%s'" % parts[1]); show()
        elif c == "d" and len(parts) == 4:
            cur = pos()
            goto([cur[i] + float(parts[i + 1]) for i in range(3)])
        elif c == "f" and len(parts) == 4:
            goto([float(v) for v in parts[1:]], force=True)
        elif len(parts) == 3:
            goto([float(v) for v in parts])
        else:
            print("      ?")
except (KeyboardInterrupt, EOFError):
    pass

print("\n--- recorded positions ---")
for k, v in marks.items():
    print("%-10s = (%.1f, %.1f, %.1f)" % (k, v[0], v[1], v[2]))
if not marks:
    print("(none - use 'm <name>' to record one)")
