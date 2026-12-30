"""Replay the recorded hexagon entry and first return, using real TC01 images only.

    python3.13 -B tools/route_test/replay_hex.py E:/TC264_runs

The replay uses the available wheel samples between packets. It checks the
controller's choice of tape, not the resulting motion of the car.
"""
import argparse
from itertools import groupby
from pathlib import Path
from tempfile import TemporaryDirectory

import check


def verify(exe, recording, begin):
    data = check.replay_bytes(check.REPO, recording, begin, 1597)
    records = check.run(exe, start="hex", data=data)
    from track_view import Stream
    images = {f[0]: f for _, f in Stream().feed(recording.read_bytes()) if begin <= f[0] <= 1597}
    if 1573 not in images or images[1573][3:5] != (61, 84) or len(images) != len(records):
        raise ValueError("Expected the 20261229_171558 recording, including the first return")
    phases = [(int(s), int(next(g)["frame"])) for s, g in groupby(records, key=lambda r: r["state"])]
    if [s for s, _ in phases] != [2, 3, 4] or phases[-1][1] != 1565:
        raise ValueError(f"Unexpected entry or exit: {phases}")
    locked = 0
    for row in records:
        frame = int(row["frame"])
        flags = int(row["flags"])
        if int(row["reason"]) or not int(row["status"]):
            raise ValueError(f"Unexpected stop at {frame}")
        if frame < 1565:
            if flags & 32:
                raise ValueError(f"Premature exit at {frame}")
            continue
        if (flags & 43) != 43 or row["visit"] != "39" or row["locked_exit"] != "2":
            raise ValueError(f"Lost the exit lock at {frame}")
        u, v = round(float(row["aim_u"])), round(float(row["aim_v"]))
        if not (0 <= u < 188 and 0 <= v < 120 and images[frame][-1][v, u]):
            raise ValueError(f"Aim off the tape at {frame}: {(u, v)}")
        if frame in (1573, 1579, 1585):
            old_u, old_v = images[frame][3:5]
            if u < old_u + 9 or v > old_v - 5:
                raise ValueError(f"Wrong branch at {frame}: {(u, v)}")
        locked += 1
    if locked != 17:
        raise ValueError(f"Expected 17 consecutive exit observations, got {locked}")
    print(f"{recording.parent.name} PASS  begin={begin} exit=1565 on_tape={locked}/{locked}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", type=Path)
    recording = parser.parse_args().runs / "20261229_171558" / "run.tc01"
    if not recording.is_file():
        parser.error(f"Missing recording {recording}")
    with TemporaryDirectory(prefix="recorded-hex-") as work:
        exe = check.compile_model(Path(work))
        for begin in (1363, 1385):
            verify(exe, recording, begin)


if __name__ == "__main__":
    main()
