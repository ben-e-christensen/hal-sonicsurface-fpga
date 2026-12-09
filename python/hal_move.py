#!/usr/bin/env python3
"""hal_move.py -- hold a trap, then move it around on command.

Run from the python/ folder:
    python hal_move.py --y 93.6            # PC computes phases, 259-byte frames
    python hal_move.py --y 93.6 --points   # FPGA computes phases, 8-byte points
    python hal_move.py --y 93.6 --mock     # no hardware

--points needs the HAL FPGA build with the live focal point command
(Distribute_hal.v); on stock firmware the board ignores those bytes.

Starts by holding a plain focus at the home point. Load the particle, then type:
    x 10        out 10 mm along +x and back home   (x -10 for -x)
    z 10        same along z
    y -10       move 10 mm down (toward the array) and STAY there; y 10 = up
    c 10        circle, radius 10 mm, around home  (c 10 3 = three laps)
    s 10        square, 10 mm side, around home
    8 10        figure-eight, 10 mm half-width
    g X Y Z     go to a point and stay there
    h           back home
    v 5         set the base speed in mm/s (default 5)
    p           print the current position
    q           quit (ALL OFF)
  Speed for one move: add  s N  (N times slower) and/or  f N  (N times faster)
  after any move command, e.g.  c 15 s 5,  c 15 f 2,  c 15 3 f 4,  x 10 f 3
Ctrl+C at any time = ALL OFF and exit (the particle will drop).
Coordinates: mm, origin at the array-face centre, +Y up toward the plate.
"""

import argparse
import math
import sys
import time

import numpy as np

from hal_control import phases as ph
from hal_control.protocol import build_frame
from hal_control.serial_link import MockLink, SerialLink

RATE = 80.0          # trap positions per second; set by --rate (frames top out ~85-89/s)
POINT_TIME = 8 * 10 / 230400   # 8-byte point command on the wire, ~0.35 ms
XZ_LIMIT = 40.0      # mm, refuse lateral targets beyond this
Y_MIN = 20.0         # mm above the array face
MAX_SPEED = 2000.0    # mm/s, hard cap on base speed x multiplier
DENSE = 0.05         # mm, polyline resolution before resampling


def point_command(p_mm, twin=False):
    """252, then x, y, z in 1/16 mm as 12-bit values split into 6-bit halves, then flags."""
    out = [252]
    for v in (round(c * 16) for c in p_mm):
        v &= 0xFFF
        out += [v >> 6, v & 0x3F]
    out.append(1 if twin else 0)
    return bytes(out)


class Mover:
    def __init__(self, link, home, speed, y_max, points=False):
        self.link = link
        self.points = points
        self.home = np.array(home, float)
        self.pos = self.home.copy()
        self.speed = speed
        self.y_max = y_max

    def check(self, p):
        x, y, z = p
        if abs(x) > XZ_LIMIT or abs(z) > XZ_LIMIT:
            raise ValueError(f"x/z must stay within +-{XZ_LIMIT:g} mm")
        if not (Y_MIN <= y <= self.y_max):
            raise ValueError(f"y must be between {Y_MIN:g} and {self.y_max:g} mm")
        if self.points and not (abs(x) < 128 and abs(z) < 128 and y < 255.9):
            raise ValueError("points mode: x, z within +-128 mm and y below 255.9 mm")

    def emit(self, p):
        p = np.asarray(p, float)
        if self.points:
            frame = point_command(p)
        else:
            frame = build_frame(ph.discretize(ph.focus(p / 1000.0)))
        if not self.link.submit(frame):
            raise RuntimeError(f"link down: {self.link.stats().error}")
        self.pos = p

    def path(self, pts, mult=1.0):
        """Follow the polyline current pos -> pts at speed*mult, evenly spaced in time."""
        pts = [np.asarray(p, float) for p in pts]
        for p in pts:                       # check the whole route before moving
            self.check(p)
        speed = min(self.speed * mult, MAX_SPEED)
        # densify, then resample by arc length so speed is constant on curves too
        poly = [self.pos.copy()]
        for p in pts:
            a = poly[-1]
            n = max(1, math.ceil(np.linalg.norm(p - a) / DENSE))
            poly += [a + (p - a) * i / n for i in range(1, n + 1)]
        poly = np.array(poly)
        seg = np.linalg.norm(np.diff(poly, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        total = s[-1]
        if total == 0:
            return 0.0, 0.0
        step = speed / RATE
        samples = np.append(np.arange(step, total, step), total)
        idx = np.searchsorted(s, samples)
        sent0 = self.link.stats().frames_sent if hasattr(self.link, "stats") else 0
        t0 = time.monotonic()
        for k, i in enumerate(idx):
            self.emit(poly[min(i, len(poly) - 1)])
            wait = t0 + (k + 1) / RATE - time.monotonic()
            if wait > 0:
                time.sleep(wait)
        dt = time.monotonic() - t0
        try:
            self.updates = (self.link.stats().frames_sent - sent0) / dt if dt > 0 else 0.0
        except Exception:
            self.updates = 0.0
        return total, dt

    def go(self, target, mult=1.0):
        return self.path([target], mult)


def shape_points(kind, size, laps, home):
    hx, hy, hz = home
    if kind == "c":
        n = 360
        pts = [(hx + size, hy, hz)]
        for _ in range(laps):
            pts += [(hx + size * math.cos(2 * math.pi * k / n), hy,
                     hz + size * math.sin(2 * math.pi * k / n)) for k in range(1, n + 1)]
        return pts + [tuple(home)]
    if kind == "s":
        a = size / 2
        corners = [(hx + a, hy, hz - a), (hx + a, hy, hz + a),
                   (hx - a, hy, hz + a), (hx - a, hy, hz - a)]
        pts = []
        for _ in range(laps):
            pts += corners
        return pts + [corners[0], tuple(home)]
    if kind == "8":
        n = 480
        pts = []
        for _ in range(laps):
            pts += [(hx + size * math.sin(2 * math.pi * k / n), hy,
                     hz + size / 2 * math.sin(4 * math.pi * k / n)) for k in range(1, n + 1)]
        return pts + [tuple(home)]
    raise ValueError(kind)


def parse_args(tokens):
    """Numbers -> positional args; 's N' slows by N, 'f N' speeds up by N."""
    nums, mult, i = [], 1.0, 0
    while i < len(tokens):
        t = tokens[i].lower()
        if t in ("s", "f"):
            if i + 1 >= len(tokens):
                raise ValueError(f"'{t}' needs a number after it")
            n = float(tokens[i + 1])
            if n <= 0:
                raise ValueError("speed factor must be > 0")
            mult = mult / n if t == "s" else mult * n
            i += 2
        else:
            nums.append(float(t))
            i += 1
    return nums, mult


def run(m):
    print(__doc__.split("then type:\n")[1].split("Coordinates")[0].rstrip())
    while True:
        try:
            line = input(f"[{m.pos[0]:.1f}, {m.pos[1]:.1f}, {m.pos[2]:.1f}] > ").split()
        except EOFError:
            return
        if not line:
            continue
        cmd = line[0].lower()
        try:
            args, mult = parse_args(line[1:])
            moved = None
            if cmd == "q":
                return
            elif cmd == "h":
                moved = m.go(m.home, mult)
            elif cmd == "p":
                print(f"position {m.pos.round(2).tolist()} mm, base speed {m.speed:g} mm/s")
            elif cmd == "v":
                m.speed = max(0.2, min(MAX_SPEED, args[0]))
                print(f"base speed {m.speed:g} mm/s")
            elif cmd in ("x", "z"):
                d = args[0]
                out = m.home + (np.array([d, 0, 0]) if cmd == "x" else np.array([0, 0, d]))
                moved = m.path([out, m.home], mult)
            elif cmd == "y":
                moved = m.go(m.pos + np.array([0, args[0], 0]), mult)
            elif cmd == "g":
                moved = m.go(args[:3], mult)
            elif cmd in ("c", "s", "8"):
                laps = int(args[1]) if len(args) > 1 else 1
                moved = m.path(shape_points(cmd, args[0], laps, m.home), mult)
            else:
                print("unknown command")
            if moved and moved[1] > 0:
                dist, dt = moved
                print(f"  {dist:.1f} mm in {dt:.2f} s = {dist / dt:.1f} mm/s, "
                      f"{getattr(m, 'updates', 0):.0f} updates/s "
                      f"({'FPGA computes' if m.points else 'PC computes'}, "
                      f"{dist / max(1, getattr(m, 'updates', 0) * dt):.3f} mm per update)")
        except (ValueError, IndexError) as e:
            print(f"not moved: {e}")


def main():
    ap = argparse.ArgumentParser(description="Hold a trap and move it around.")
    ap.add_argument("--port", default="/dev/ttyUSB0")
    ap.add_argument("--mock", action="store_true")
    ap.add_argument("--x", type=float, default=0.0)
    ap.add_argument("--y", type=float, default=80.7)
    ap.add_argument("--z", type=float, default=0.0)
    ap.add_argument("--speed", type=float, default=5.0, help="base speed, mm/s")
    ap.add_argument("--gap", type=float, default=100.0, help="array face to plate, mm")
    ap.add_argument("--points", action="store_true",
                    help="send focal points (8 bytes) and let the FPGA compute the phases")
    ap.add_argument("--rate", type=float, default=None,
                    help="trap positions per second (default 80 for frames, 1000 for --points)")
    a = ap.parse_args()

    global RATE
    RATE = a.rate if a.rate else (1000.0 if a.points else 80.0)
    interval = POINT_TIME if a.points else None
    if a.mock:
        link = MockLink(min_interval=interval) if interval else MockLink()
    else:
        link = SerialLink(a.port, min_interval=interval) if interval else SerialLink(a.port)
    try:
        m = Mover(link, (a.x, a.y, a.z), a.speed, y_max=a.gap - 1.0, points=a.points)
        m.check(m.home)
        m.emit(m.home)
        if not link.wait_idle(timeout=2.0):
            print(f"ERROR: send failed: {link.stats().error}")
            return 1
        mode = "points, FPGA computes the phases" if a.points else "phase frames, PC computes the phases"
        print(f"Holding trap at ({a.x:g}, {a.y:g}, {a.z:g}) mm [{mode}, {RATE:g} positions/s]. "
              "Load the particle, then type a command.")
        run(m)
    except KeyboardInterrupt:
        print("\nCtrl+C: ALL OFF.")
    finally:
        link.close()   # sends ALL OFF
        print("output off.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
