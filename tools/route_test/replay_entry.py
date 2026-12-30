"""Check the first square crossing against the two optional TC01 recordings.

    python -B tools/route_test/replay_entry.py E:/TC264_runs

Only recorded images, timestamps and wheel feedback are replayed. The footage
does not change in response to the new commands, so this tests controller
decisions and cannot establish that the car physically completed a lap.
"""
import argparse
from pathlib import Path
from tempfile import TemporaryDirectory

import check

# Recording, initial frame, last required straight-through frame, end of clip.
WINDOWS = (("114226", 2220, 2325, 2333), ("125843", 2320, 2426, 2438))


def verify(exe, path, start, keep, end):
    data = check.replay_bytes(check.REPO, path, start, end)
    rows = check.run(exe, start="square", data=data)
    from track_view import Stream
    images = {f[0]: f[-1] for _, f in Stream().feed(path.read_bytes()) if start <= f[0] <= end}
    if keep not in images or end not in images or len(rows) != len(images):
        raise ValueError(f"wrong or incomplete recording at {path}")

    crossing = release = None
    prev = None
    locked = 0
    for row in rows:
        fid = int(row["frame"])
        if row["state"] == "6" and crossing is None:
            crossing = fid
        if row["locked_exit"] != "2":
            release = fid
            break
        if row["state"] not in ("5", "6") or row["status"] != "2" or row["reason"] != "0":
            raise ValueError(f"missing through command at frame {fid}")
        if int(row["hits"]) < 5 or int(row["flags"]) & 0x0F != 0x0B:
            raise ValueError(f"expected a visible, odometry-valid axis lock at frame {fid}")
        u, v = round(float(row["aim_u"])), round(float(row["aim_v"]))
        if not (0 <= u < 188 and 0 <= v < 120 and images[fid][v, u]):
            raise ValueError(f"target ({u},{v}) is off the white line at frame {fid}")
        if prev is not None and abs(u - prev) > 14:
            raise ValueError(f"lateral target jump at frame {fid}: {prev} -> {u}")
        if not 0 < float(row["cmd_v"]) <= .25:
            raise ValueError(f"invalid approach speed at frame {fid}")
        prev = u
        locked += 1
    if crossing is None or release is None or not start < crossing < keep < release <= end:
        raise ValueError(f"wrong crossing sequence: enter={crossing}, release={release}")
    print(f"{path.parent.name} PASS  approach={rows[0]['frame']} crossing={crossing} "
          f"release={release} straight_frames={locked} on_tape={locked}/{locked}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("runs", type=Path, help="Directory containing both 20261229_HHMMSS/run.tc01 files")
    args = ap.parse_args()
    with TemporaryDirectory(prefix="square-entry-") as work:
        exe = check.compile_model(Path(work))
        for name, begin, keep, end in WINDOWS:
            path = args.runs / f"20261229_{name}" / "run.tc01"
            if not path.is_file():
                ap.error(f"Missing recording {path}")
            verify(exe, path, begin, keep, end)


if __name__ == "__main__":
    main()
