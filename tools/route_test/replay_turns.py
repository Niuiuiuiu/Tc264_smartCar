"""Check actual TC01 bend observations from the four starts in 20261230_170432.

Only the command for each captured image is checked. A recording cannot show
where the car would go with different steering.
"""
import argparse
from pathlib import Path
import shutil
import struct
import subprocess
from tempfile import TemporaryDirectory

from replay_stops import Stream, check, compile_replay, replay


def compile_turns(work):
    code = check.REPO / "code"
    for stub in check.STUBS:
        (work / (stub + ".h")).touch()
    for name in ("replay_turns.c", "host.h"):
        shutil.copyfile(check.HERE / (name + ".in"), work / name)
    exe = work / "turns.exe"
    cmd = ["gcc", "-std=c11", "-O2", "-fno-strict-aliasing", "-include", "host.h",
           "-I.", "-I" + str(code), "-I" + str(check.HERE), "-DLINE_FOLLOW_IMAGE_TX_ENABLE=0"]
    cmd += ["-I" + str(p) for p in (code / "Lib").iterdir() if p.is_dir()]
    cmd += ["-o", str(exe), "replay_turns.c"]
    cmd += [str(code / p) for p in ("line_detect.c", "pure_pursuit.c", "ipm.c", "chassis.c")]
    subprocess.run(cmd + ["-lm"], cwd=work, check=True)
    return exe


def verify(exe, recording):
    starts = [{}]
    stream = Stream()
    for _, f in stream.feed(recording.read_bytes()):
        if starts[-1] and f[0] < next(reversed(starts[-1])):
            starts.append({})
        starts[-1][f[0]] = f
    if stream.bad or list(map(len, starts)) != [589, 669, 563, 609]:
        raise ValueError("Expected the four complete starts in 20261230_170432")

    # First square approach, already rotating into the square, ordinary steps.
    square = [(1, 1365), (2, 1516), (4, 1408)]
    turning = [(1, 1371), (2, 1525), (4, 1417)]
    ordinary = [(1, 811), (2, 895), (3, 754), (4, 859), (4, 754)]
    cases = square + turning + ordinary
    payload = bytearray()
    for start, fid in cases:
        _, _, tick, _, _, d, points, meta, pixels = starts[start-1][fid]
        assert d[7] == d[8] == d[9] == 0 and d[15] < 0
        assert meta.route.state == (1 if (start, fid) in ordinary else 6)
        if (start, fid) not in turning:
            assert min(d[0], d[2]) == 0, (start, fid)
        payload += struct.pack("<IIfff5B", fid, tick, d[1], d[3], d[15],
                               len(points), int(d[7]), int(d[13]), meta.route.hits, meta.route.visit)
        payload += points.tobytes() + pixels.tobytes()
    output = subprocess.check_output([str(exe)], input=payload)
    results = {}
    for case, row in zip(cases, output.splitlines(), strict=True):
        fid, k, ratio, x, y, white = map(float, row.split())
        assert fid == case[1]
        print(f"Run {case[0]} #{int(fid)}  k={k:+.2f}/m  ratio={ratio:.2f}"
              f"  aim=({x*1000:.0f},{y*1000:.0f})mm  white={int(white)}")
        results[case] = k, ratio, white
    for case in square + ordinary:
        k, ratio, white = results[case]
        assert ratio >= .40 and white == 1, case
    for case in turning:
        k, ratio, white = results[case]
        assert k < -1 and white == 1, case
    print("PASS  Delay the early pivot on approach, steer right on the outgoing tape")
    # Recorded wheel samples are sparse. Check the local decision only.
    controller = compile_replay(exe.parent)
    for run, begin, lock in [(1, 1419, 1449), (4, 1476, 1500)]:
        rows = replay(controller, starts[run-1].values(), "search", begin, lock)
        assert rows[lock-3][0] == 7 and rows[lock][0] == 8 and rows[lock][5] == 1
    rows = replay(controller, starts[2].values(), "corner", 1289, 1300)
    assert rows[1297][0] == 4 and rows[1297][5] == 1 and rows[1297][3] > 120
    rows = replay(controller, starts[1].values(), "search", 1577, 1633)
    assert rows[1621][0] == 8 and rows[1621][6] > 0
    assert rows[1633][0] == 10 and rows[1633][2] == 4
    print("PASS  Return locks, hex exit and protection on excessive recorded offset")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory(prefix="tc264-turns-") as tmp:
        verify(compile_turns(Path(tmp)), args.recording)
