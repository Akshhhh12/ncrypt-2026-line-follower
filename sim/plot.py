"""Draw a simulated run: track tape, axle path and sensor bar.

  python plot.py --fw comp --track 1 [--seed 3 | --nominal] [--cmd "set kp 0.04"] --png out.png
"""
import argparse
import csv
import math
import os
import subprocess
import tempfile

from PIL import Image, ImageDraw

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = {"orig": "sim_orig.exe", "safe": "sim_safe.exe", "comp": "sim_comp.exe"}
STATE_COL = {3: (30, 120, 255), 4: (255, 0, 0), 5: (255, 140, 0), 6: (0, 170, 0), 7: (170, 0, 170), 8: (90, 90, 90)}


def track_points(track_id):
    """Rebuild the tape geometry by sampling the sim's track builder via a tiny C-like port."""
    # Mirror of sim.cpp Turtle so the plot does not need extra output from the simulator.
    strokes = [[(0.0, 0.0)]]
    st = {"p": (0.0, 0.0), "h": 0.0, "pen": True}

    def add(q):
        if st["pen"]:
            strokes[-1].append(q)
        st["p"] = q

    def fwd(l):
        n = max(1, math.ceil(l / 0.004))
        a = st["p"]
        for k in range(1, n + 1):
            add((a[0] + l * k / n * math.cos(st["h"]), a[1] + l * k / n * math.sin(st["h"])))

    def arc(r, deg):
        sw = math.radians(deg)
        n = max(1, math.ceil(abs(sw) * r / 0.004))
        h0 = st["h"]
        p = st["p"]
        if sw > 0:
            c = (p[0] - r * math.sin(h0), p[1] + r * math.cos(h0))
            for k in range(1, n + 1):
                f = h0 + sw * k / n
                add((c[0] + r * math.sin(f), c[1] - r * math.cos(f)))
        else:
            c = (p[0] + r * math.sin(h0), p[1] - r * math.cos(h0))
            for k in range(1, n + 1):
                f = h0 + sw * k / n
                add((c[0] - r * math.sin(f), c[1] + r * math.cos(f)))
        st["h"] = h0 + sw

    def corner(deg):
        st["h"] += math.radians(deg)

    def pen_up():
        st["pen"] = False

    def pen_down():
        st["pen"] = True
        strokes.append([st["p"]])

    def gap(l):
        pen_up(); fwd(l); pen_down()

    t = track_id
    if t == 0:
        fwd(0.6); arc(0.30, 90); fwd(0.3); arc(0.30, -90); fwd(0.3); arc(0.20, 180); fwd(0.5); arc(0.25, -120); fwd(0.4)
    elif t == 1:
        fwd(0.8); corner(90); fwd(0.6); corner(90); fwd(0.4); corner(-90); fwd(0.4)
        corner(-90); fwd(0.7); corner(-90); fwd(0.5); corner(90); fwd(0.5)
    elif t == 2:
        fwd(0.6); corner(90); fwd(0.25); corner(-90); fwd(0.25); corner(90); fwd(0.25)
        corner(-90); fwd(0.25); corner(-90); fwd(0.25); corner(90); fwd(0.5)
    elif t == 3:
        fwd(0.7); corner(135); fwd(0.5); corner(-135); fwd(0.6)
    elif t == 4:
        fwd(0.6); gap(0.05); fwd(0.4); gap(0.10); fwd(0.4); arc(0.5, 20)
        pen_up(); arc(0.5, 8); pen_down(); arc(0.5, 20); fwd(0.5)
    elif t == 5:
        fwd(0.6); arc(0.3, 270); fwd(0.6); arc(0.3, -270); fwd(0.25)
    elif t == 6:
        fwd(0.4); arc(0.15, 90); arc(0.15, -180); arc(0.15, 180); arc(0.15, -90); fwd(0.4)
    else:
        fwd(0.5); arc(0.25, 90); fwd(0.25); corner(-90); fwd(0.35); arc(0.2, -90)
        fwd(0.3); corner(90); fwd(0.2); gap(0.05); fwd(0.3); corner(135); fwd(0.35)
        arc(0.3, -100); fwd(0.4)
    return strokes


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fw", default="comp")
    ap.add_argument("--track", type=int, default=1)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--nominal", action="store_true")
    ap.add_argument("--width", type=float, default=0.02)
    ap.add_argument("--cmd", action="append", default=[])
    ap.add_argument("--png", required=True)
    a = ap.parse_args()

    trajf = os.path.join(tempfile.gettempdir(), f"traj_{os.getpid()}.csv")
    args = [os.path.join(HERE, "bin", EXE[a.fw]), "--track", str(a.track), "--width", str(a.width), "--traj", trajf]
    args += ["--nominal"] if a.nominal else ["--seed", str(a.seed)]
    for c in a.cmd:
        args += ["--cmd", c]
    out = subprocess.run(args, capture_output=True, text=True).stdout.strip().splitlines()[-1]
    rows = list(csv.DictReader(open(trajf)))
    strokes = track_points(a.track)

    xs = [p[0] for s in strokes for p in s] + [float(r["x"]) for r in rows]
    ys = [p[1] for s in strokes for p in s] + [float(r["y"]) for r in rows]
    minx, maxx, miny, maxy = min(xs) - 0.2, max(xs) + 0.2, min(ys) - 0.2, max(ys) + 0.2
    scale = 700 / max(maxx - minx, maxy - miny)
    w, h = int((maxx - minx) * scale), int((maxy - miny) * scale) + 40
    img = Image.new("RGB", (w, h), "white")
    d = ImageDraw.Draw(img)

    def px(x, y):
        return ((x - minx) * scale, h - 40 - (y - miny) * scale)

    lw = max(1, int(a.width * scale))
    for s in strokes:
        if len(s) > 1:
            d.line([px(*p) for p in s], fill=(0, 0, 0), width=lw)
    for i, r in enumerate(rows):
        if i % 6 == 0:
            st = int(r["state"])
            col = STATE_COL.get(st, (0, 120, 255))
            d.line([px(float(r["lx"]), float(r["ly"])), px(float(r["rx"]), float(r["ry"]))], fill=col + (60,), width=1)
    d.line([px(float(r["x"]), float(r["y"])) for r in rows], fill=(220, 0, 0), width=2)
    d.text((5, h - 35), out[:160], fill=(0, 0, 0))
    d.text((5, h - 20), "red=axle path; bar colour: blue follow, red brake, orange turn, green gap, purple search", fill=(0, 0, 0))
    img.save(a.png)
    print(out)


if __name__ == "__main__":
    main()
