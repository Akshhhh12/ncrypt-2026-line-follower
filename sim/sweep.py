"""Parameter sweep for the competition firmware: each variant is a list of
serial 'set' commands; every variant runs the same randomised robots.

  python sweep.py --harsh --seeds 15 --variant "unwindMs=0" --variant "unwindMs=25" ...
"""
import argparse
import collections
import concurrent.futures as cf
import os
import statistics
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from run_batch import run_one  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--variant", action="append", required=True, help='"kp=0.03,kd=0.4"')
    ap.add_argument("--tracks", default="0-7")
    ap.add_argument("--widths", nargs="+", type=float, default=[0.015, 0.020, 0.025])
    ap.add_argument("--seeds", type=int, default=15)
    ap.add_argument("--harsh", action="store_true")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 1))
    a = ap.parse_args()
    tracks = []
    for part in a.tracks.split(","):
        if "-" in part:
            x, y = part.split("-")
            tracks += range(int(x), int(y) + 1)
        else:
            tracks.append(int(part))

    def cmds(v):
        return [f"set {k} {val}" for k, val in (kv.split("=") for kv in v.split(",") if kv)]

    jobs = [(v, t, w, s) for v in a.variant for t in tracks for w in a.widths for s in range(1, a.seeds + 1)]
    res = collections.defaultdict(list)
    with cf.ThreadPoolExecutor(a.jobs) as ex:
        futs = {ex.submit(run_one, "comp", t, w, s, False, cmds(v), 60, a.harsh): (v, t) for v, t, w, s in jobs}
        for f in cf.as_completed(futs):
            v, t = futs[f]
            res[v].append(f.result())
    print(f"{'variant':<48} {'ok':>9} {'rate':>7} {'med t':>7} {'mean t':>7}  failures")
    for v in a.variant:
        rs = res[v]
        ok = [r for r in rs if r["ok"]]
        # time over the runs that every variant finished would be fairer; median is a fine first look
        reasons = collections.Counter(r["reason"].split(":")[0] + ":" + r["track"] for r in rs if not r["ok"])
        print(f"{v:<48} {len(ok):>4}/{len(rs):<4} {100.0 * len(ok) / len(rs):6.1f}% "
              f"{statistics.median([r['t'] for r in ok]) if ok else 0:7.2f} "
              f"{statistics.mean([r['t'] for r in ok]) if ok else 0:7.2f}  {dict(reasons.most_common(4))}")


if __name__ == "__main__":
    main()
