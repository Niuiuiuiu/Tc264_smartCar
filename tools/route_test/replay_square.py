"""Open-loop square regression on the two optional 2026-12-29 TC01 recordings.

    python -B tools/route_test/replay_square.py E:/TC264_runs
    python -B tools/route_test/replay_square.py --run-114226 /path/to/run.tc01

Recompute the C controller from recorded binary images, timestamps and wheel
samples. The original targets are printed for comparison only. The recordings
keep following the old trajectory, so neither case demonstrates a finished lap.
"""

import argparse
from itertools import groupby
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import check

# First frame, last frame, steering probe, expected original aim, final guard.
# The first clip diverges from the new commands, the second has a long RX gap.
CASES = {
    "114226": (2220, 2735, 2712, (28, 58), 4),
    "125843": (2320, 2863, 2756, (72, 46), 6),
}


def verify(exe, name, path):
    begin, end, probe, old_aim, reason = CASES[name]
    data = check.replay_bytes(check.REPO, path, begin, end)
    rows = check.run(exe, start="square", data=data)
    by_frame = {int(row["frame"]): row for row in rows}
    from track_view import Stream
    raw = next((f for _, f in Stream().feed(path.read_bytes()) if f[0] == probe), None)
    if raw is None or raw[3:5] != old_aim:
        raise ValueError(f"expected recording {name}, aim {old_aim} at frame {probe}")

    stages = [(int(s), int(next(g)["frame"])) for s, g in groupby(rows, key=lambda r: r["state"])]
    print(f"{name}  {len(rows)} frames  state@frame " + " ".join(f"{s}@{n}" for s, n in stages))
    r = by_frame[probe]
    print(f"  frame {probe}  recorded aim {old_aim} wheels {raw[5][0]:.2f}/{raw[5][2]:.2f}"
          f"  replay aim ({r['aim_u']}, {r['aim_v']}) wheels {r['left_target']}/{r['right_target']}"
          f"  omega {r['cmd_w']} rad/s")
    if [s for s, _ in stages] != [5, 6, 7, 8, 10]:
        raise ValueError("expected approach, square, search, exit lock and protective stop in order")
    if any(row["state"] == "8" and (row["visit"], row["locked_exit"], row["status"])
           != ("45", "2", "2") for row in rows):
        raise ValueError("lost straight exit lock or selected a different branch")
    for fid in range(probe - 2, probe + 3):
        p = by_frame.get(fid)
        if not p or p["state"] != "8" or not (
            94 < float(p["aim_u"]) < 188 and 0 <= float(p["aim_v"]) < 120
            and float(p["cmd_w"]) < 0 and float(p["left_target"]) > float(p["right_target"])
        ):
            raise ValueError(f"missing frame, no exit lock or wrong steering at {fid}")
    if abs(float(r["aim_u"]) - float(by_frame[probe - 1]["aim_u"])) > 10:
        raise ValueError("abrupt lateral aim jump at the return branch")
    u, v = round(float(r["aim_u"])), round(float(r["aim_v"]))
    if not raw[-1][max(v - 1, 0):v + 2, u - 1:u + 2].any():
        raise ValueError("replayed aim misses the observed white strip")
    if end not in by_frame or any(
        p["state"] == "10" and (int(p["reason"]) != reason or p["status"] != "0"
                                or float(p["left_target"]) or float(p["right_target"]))
        for p in rows
    ):
        raise ValueError(f"expected a latched protective stop, reason {reason}")
    print(f"  PASS  exit locked at {stages[3][1]}, guard reason {reason} at {stages[4][1]}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", type=Path, nargs="?", help="Directory containing 20261229_HHMMSS/run.tc01")
    for name in CASES:
        ap.add_argument(f"--run-{name}", type=Path, metavar="FILE", help=f"Explicit {name} TC01 file")
    args = ap.parse_args()
    cases = {}
    for name in CASES:
        path = getattr(args, f"run_{name}")
        if path is not None and not path.is_file():
            ap.error(f"Missing recording {path}")
        if path is None and args.runs:
            path = args.runs / f"20261229_{name}" / "run.tc01"
        if path is not None and path.is_file():
            cases[name] = path
    if not cases:
        ap.error("Supply an available recording or its parent runs directory")
    failed = False
    with TemporaryDirectory(prefix="square-replay-") as work:
        exe = check.compile_model(Path(work))
        for name, path in cases.items():
            try:
                verify(exe, name, path)
            except ValueError as error:
                print(f"{name} FAIL  {error}", file=sys.stderr)
                failed = True
    return int(failed)


if __name__ == "__main__":
    sys.exit(main())
