"""Check decisions on the four TC01 runs from 20261229_175511.

Usage: python3.13 -B tools/route_test/replay_stops.py E:/TC264_runs/20261229_175511/run.tc01

Uses the recorded binary images and measured points directly. No frame is
generated. Recorded wheel samples are not a full 10 ms encoder history.
"""
import argparse
from itertools import groupby
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

import check

sys.path.insert(0, str(check.REPO / "tools"))
from track_view import Stream


def compile_replay(work):
    code = check.REPO / "code"
    for stub in check.STUBS:
        (work / (stub + ".h")).touch()
    for name in ("replay_stops.c", "host.h"):
        shutil.copyfile(check.HERE / (name + ".in"), work / name)
    exe = work / "replay_stops.exe"
    cmd = ["gcc", "-std=c11", "-O2", "-fno-strict-aliasing", "-include", "host.h",
           "-I.", "-I" + str(code), "-DLINE_FOLLOW_IMAGE_TX_ENABLE=0"]
    cmd += ["-I" + str(p) for p in (code / "Lib").iterdir() if p.is_dir()]
    cmd += ["-o", str(exe), "replay_stops.c"]
    cmd += [str(code / p) for p in ("line_detect.c", "pure_pursuit.c", "ipm.c", "chassis.c")]
    subprocess.run(cmd + ["-lm"], cwd=work, check=True)
    return exe


def replay(exe, frames, mode, begin, end):
    data = bytearray()
    ids = []
    for fid, _, tick, _, _, d, points, meta, pixels in frames:
        if begin <= fid <= end:
            ids.append(fid)
            data += struct.pack("<IIfff4B", fid, tick, d[1], d[3], d[15],
                                len(points), int(d[7]), int(d[13]), meta.route.hits)
            data += points.tobytes() + pixels.tobytes()
    output = subprocess.check_output([str(exe), mode], input=data)
    rows = {int(r[0]): tuple(map(float, r[1:])) for r in map(bytes.split, output.splitlines())}
    assert list(rows) == ids and ids[0] == begin and ids[-1] == end
    return rows


def verify(exe, path):
    runs = [[]]
    for _, frame in Stream().feed(path.read_bytes()):
        if runs[-1] and frame[0] < runs[-1][-1][0]:
            runs.append([])
        runs[-1].append(frame)
    if list(map(len, runs)) != [729, 464, 930, 699]:
        raise ValueError("Expected the complete 20261229_175511 recording with four starts")

    state, status, reason, u, v, white, omega, lock, flags = range(9)
    # A near strip must be measurable on the recorded long straights.
    # These sampled wheel speeds cannot certify actual under-tyre clearance.
    samples = 0
    for run in runs:
        straight = [f for f in run if f[7].route.visit == 3
                    and 85 <= f[7].route.progress_cm <= 205]
        rows = replay(exe, straight, "straight", straight[0][0], straight[-1][0])
        assert all(r[status] and not r[reason] and r[white] == 1 for r in rows.values())
        samples += len(rows)
    print(f"PASS  Axle geometry, lost history, near strip on {samples} straight frames")
    bend = replay(exe, runs[1], "track", 1021, 1035)
    for fid, r in bend.items():
        assert r[state] == 1 and r[status] and not r[reason] and int(r[flags]) & 16, fid
        assert r[omega] < 0 and r[white] == 1 and r[u] > 110, fid
    print("PASS  Run 2  right on tape at 1024/1026", bend[1024][u:v+1], bend[1026][u:v+1])

    for run, begin, end in [(1, 1569, 1728), (3, 1562, 1696), (4, 1592, 1722)]:
        rows = replay(exe, runs[run-1], "corner", begin, end)
        stages = [(int(s), next(group)[0]) for s, group in
                  groupby(rows.items(), key=lambda item: item[1][state])]
        assert [s for s, _ in stages] == ([4, 5] if run == 4 else [4, 5, 6]), stages
        for fid, r in rows.items():
            assert r[status] and not r[reason], fid
            if r[state] >= 5:
                assert r[lock] == 2 and r[white] == 1, fid
        print(f"PASS  Run {run}  corner and straight lock", stages)

    square = replay(exe, runs[2], "search", 1794, 1826)
    for fid, r in square.items():
        if fid <= 1812:
            assert r[state] == 7 and r[white] == 1 and r[omega] < 0 and r[status], fid
    assert square[1826][status] == 0 and square[1826][reason] == 1
    print("PASS  Run 3  right at 1800", square[1800][u:v+1], "stop on actual loss at 1826")

    finish = replay(exe, runs[0], "search", 1806, 1867)
    assert finish[1819][state] == 8 and finish[1819][lock] == 2
    assert all(r[status] and not r[reason] for r in finish.values())
    # The old vehicle stopped here. There is no measured travel to the cap afterwards.
    assert finish[1867][state] == 8 and int(finish[1867][flags]) & 4
    assert finish[1867][lock] == 2
    print("PASS  Run 1  lock at 1819, continue on encoders at old stop 1867")
    bar = replay(exe, runs[0], "bar", 1806, 1837)
    assert all(r[state] == 7 for fid, r in bar.items() if fid < 1837)
    assert bar[1837][state] == 8 and bar[1837][lock] == 2
    print("PASS  Run 1  independent return crossing confirmation at 1837")
    print("PASS  Wheel targets, endpoint, travel bounds, stall and fault stops")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory(prefix="tc264-observations-") as directory:
        verify(compile_replay(Path(directory)), args.recording)
