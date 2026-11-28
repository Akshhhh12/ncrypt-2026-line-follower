"""Run many simulations in parallel and summarise them.

Each run randomises the robot (nose length, wheel size and spacing, battery,
motor lag/deadband/mismatch, sensor levels and blur, A8 threshold, possible
LED on GPIO2, ADC noise) unless --nominal is given.

Example:
  python run_batch.py --fw orig safe comp --tracks 0-7 --seeds 20
  python run_batch.py --fw comp --tracks 1,2 --seeds 30 --cmd "set kp 0.04"
"""
import argparse
import collections
import concurrent.futures as cf
import json
import os
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
EXE = {"orig": "sim_orig.exe", "safe": "sim_safe.exe", "comp": "sim_comp.exe", "s90": "sim_s90.exe"}


def parse_range(text):
    out = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        else:
            out.append(int(part))
    return out


def run_one(fw, track, width, seed, nominal, cmds, maxrun, harsh=False, nose=None):
    args = [os.path.join(HERE, "bin", EXE[fw]), "--track", str(track), "--width", str(width), "--maxrun", str(maxrun)]
    args += ["--nominal"] if nominal else ["--seed", str(seed)]
    if harsh:
        args += ["--harsh"]
    if nose:
        args += ["--nose", str(nose)]
    for c in cmds:
        args += ["--cmd", c]
    p = subprocess.run(args, capture_output=True, text=True, timeout=300)
    line = [l for l in p.stdout.splitlines() if l.startswith("{")]
    if not line:
        return {"fw": fw, "track": str(track), "ok": 0, "reason": "crash: " + p.stderr[-200:], "t": 0, "seed": seed}
    r = json.loads(line[-1])
    r["width"] = width
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--fw", nargs="+", default=["comp"])
    ap.add_argument("--tracks", default="0-7")
    ap.add_argument("--widths", nargs="+", type=float, default=[0.015, 0.020, 0.025])
    ap.add_argument("--seeds", type=int, default=10)
    ap.add_argument("--seed0", type=int, default=1)
    ap.add_argument("--nominal", action="store_true")
    ap.add_argument("--harsh", action="store_true", help="wider robot variation, slow ADC, dead channels")
    ap.add_argument("--nose", type=float, default=None, help="axle-to-sensor distance in m")
    ap.add_argument("--cmd", action="append", default=[])
    ap.add_argument("--maxrun", type=float, default=60)
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 1))
    ap.add_argument("--out", default=None)
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    tracks = parse_range(a.tracks)
    seeds = [0] if a.nominal else list(range(a.seed0, a.seed0 + a.seeds))
    jobs = [(fw, t, w, s) for fw in a.fw for t in tracks for w in a.widths for s in seeds]
    results = []
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        futs = [ex.submit(run_one, fw, t, w, s, a.nominal, a.cmd if fw == "comp" else [], a.maxrun, a.harsh, a.nose)
                for fw, t, w, s in jobs]
        for f in cf.as_completed(futs):
            results.append(f.result())

    if a.out:
        with open(a.out, "w") as fh:
            for r in results:
                fh.write(json.dumps(r) + "\n")

    by = collections.defaultdict(list)
    for r in results:
        by[(r["fw"], r["track"])].append(r)
    fws = sorted({r["fw"] for r in results})
    trk = []
    for r in results:
        if r["track"] not in trk:
            trk.append(r["track"])
    order = ["curves", "corners90", "zigzag", "acute", "gaps", "figure8", "scurves", "mixed"]
    trk.sort(key=lambda n: order.index(n) if n in order else 99)
    print(f"{'track':<11}" + "".join(f"{fw:>24}" for fw in fws))
    total = collections.Counter()
    okc = collections.Counter()
    for t in trk:
        row = f"{t:<11}"
        for fw in fws:
            rs = by.get((fw, t), [])
            ok = [r for r in rs if r["ok"]]
            total[fw] += len(rs)
            okc[fw] += len(ok)
            med = statistics.median([r["t"] for r in ok]) if ok else 0
            row += f"{len(ok):>8}/{len(rs):<3} ok  {med:6.2f}s  "
        print(row)
    print(f"{'TOTAL':<11}" + "".join(f"{okc[fw]:>8}/{total[fw]:<3} = {100.0 * okc[fw] / max(1, total[fw]):5.1f}%    " for fw in fws))
    if not a.quiet:
        for fw in fws:
            reasons = collections.Counter(
                (r["track"], r["reason"]) for r in results if r["fw"] == fw and not r["ok"])
            if reasons:
                print(f"\nfailures [{fw}]:")
                for (t, why), n in reasons.most_common(25):
                    print(f"  {n:3d}  {t:<10} {why}")


if __name__ == "__main__":
    main()
