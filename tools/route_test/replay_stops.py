"""Check decisions on the four TC01 runs from 20261229_175511.

Usage: python3.13 -B tools/route_test/replay_stops.py E:/TC264_runs/20261229_175511/run.tc01

Uses the recorded binary images and measured points directly. No frame is
generated. Recorded wheel samples are not a full 10 ms encoder history.
"""
import argparse
from itertools import groupby
import math
from pathlib import Path
import shutil
import struct
import subprocess
import sys
from tempfile import TemporaryDirectory

import check

sys.path.insert(0, str(check.REPO / "tools"))
from track_view import HEADER, ROUTE, TIMING, Stream, decode


def compile_replay(work):
    code = check.REPO / "code"
    for stub in check.STUBS:
        (work / (stub + ".h")).touch()
    for name in ("replay_stops.c", "host.h", "exit_checks.h"):
        shutil.copyfile(check.HERE / (name + ".in"), work / name)
    exe = work / "replay_stops.exe"
    cmd = ["gcc", "-std=c11", "-O2", "-fno-strict-aliasing", "-include", "host.h",
           "-I.", "-I" + str(code), "-DLINE_FOLLOW_IMAGE_TX_ENABLE=0", "-DTC01_DRIVE_CHECKS"]
    cmd += ["-I" + str(p) for p in (code / "Lib").iterdir() if p.is_dir()]
    cmd += ["-o", str(exe), "replay_stops.c"]
    cmd += [str(code / p) for p in ("line_detect.c", "pure_pursuit.c", "ipm.c", "chassis.c",
                                   "motor_ctrl.c", "drv_motor.c", "Lib/Lib_pid/lib_pid.c",
                                   "Lib/Lib_math/lib_math.c", "Lib/Lib_filter/lib_filter.c")]
    subprocess.run(cmd + ["-lm"], cwd=work, check=True)
    return exe


def replay(exe, frames, mode, begin, end, previous=None):
    data = bytearray()
    ids = []
    for fid, _, tick, _, _, d, points, meta, pixels in frames:
        if begin <= fid <= end:
            ids.append(fid)
            data += struct.pack("<IIfff4B", fid, tick, d[1], d[3], d[15],
                                len(points), int(d[7]), int(d[13]), meta.route.hits)
            data += points.tobytes() + pixels.tobytes()
            if mode in ("transverse", "incoming", "rescan"):
                age = round(((tick-previous[2]) & 0xffffffff)/100000)
                u, v = previous[3:5]
                if v >= previous[-1].shape[0] or u >= previous[-1].shape[1] or not previous[-1][v, u]:
                    u = v = 255
                data += bytes((meta.route.visit, u, v, age, int(d[8])))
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
    assert finish[1834][9] == 0 and finish[1837][9] > 0
    assert finish[1867][9] == finish[1837][9]
    print("PASS  Run 1  lock at 1819, continue on encoders at old stop 1867")
    bar = replay(exe, runs[0], "bar", 1806, 1837)
    assert all(r[state] == 7 for fid, r in bar.items() if fid < 1837)
    assert bar[1837][state] == 8 and bar[1837][lock] == 2
    print("PASS  Run 1  independent return crossing confirmation at 1837")
    print("PASS  Wheel targets, endpoint, travel bounds, stall and fault stops")


def recorded_images(folder, sizes):
    """Read these specific TC01 files. Skip the 11-byte optional telemetry
    block offline only. Keep the on-car and live-view protocols at V13.
    """
    data = (folder / "run.tc01").read_bytes()
    runs = [{}]
    offset = 0
    while offset < len(data):
        _, size, fid, _, _, mode, _, _, *d = HEADER.unpack_from(data, offset)
        assert 211 <= size <= 3040 and mode in (0x38, 0xb8)
        raw = bytearray(data[offset:offset+size])
        assert len(raw) == size and Stream._crc_ok(raw)
        offset += size
        pos = HEADER.size + 2*int(d[5])
        if mode & 0x80:
            pos += 5 + 2*raw[pos+4]
        pos += ROUTE.size + TIMING.size
        del raw[pos:pos+11]
        raw[18] &= ~8
        struct.pack_into("<H", raw, 4, len(raw))
        frame = decode(raw)
        if runs[-1] and fid < next(reversed(runs[-1])):
            runs.append({})
        runs[-1][fid] = frame
    assert list(map(len, runs)) == sizes
    return runs


def check_fix(exe, root):
    runs = recorded_images(root / "20261230_171916", [398, 593, 591, 595, 843])
    for run, fid in [(1, 915), (2, 469), (3, 463), (3, 766), (4, 456), (4, 1052)]:
        frames = runs[run-1]
        prev = frames[max(k for k in frames if k < fid)]
        assert prev[5][9] == 0 and frames[fid][5][9] == 1
        r = replay(exe, [frames[fid]], "transverse", fid, fid, prev)[fid]
        assert r[1] and not r[2] and r[5] == 1 and (r[6] > 0 if fid == 1052 else r[6] < 0)
    print("PASS  V13 detector, six transverse turns and rejection at forks")
    for run, first, stop in [(2, 1468, 1536), (3, 1488, 1554), (4, 1491, 1566), (5, 1408, 1465)]:
        rows = replay(exe, runs[run-1].values(), "search", first, stop)
        last = rows[stop]
        if run < 4:
            assert last[0] == 9 and last[2] == 8
        else:
            assert last[0] == 8 and last[1] and not last[2] and last[10] > last[11] > 0
        if run == 4:
            assert rows[1529][9] > 0 and rows[1529][0] == 8
    print("PASS  Return crossing, fixed distance and allowance on angled approach")

    turns = recorded_images(root / "20261230_170432", [589, 669, 563, 609])
    for frames, start, end in [(turns[2], 1289, 1300), (runs[4], 1209, 1299)]:
        rows = replay(exe, frames.values(), "corner", start, end)
        assert all(r[1] and not r[2] for r in rows.values())
    for run, start, lock in [(1, 1419, 1449), (4, 1476, 1500)]:
        rows = replay(exe, turns[run-1].values(), "search", start, lock)
        assert rows[lock-3][0] == 7 and rows[lock][0] == 8 and rows[lock][7] == 2
    offset = replay(exe, turns[1].values(), "search", 1577, 1633)
    assert offset[1633][0] == 10 and offset[1633][2] == 4
    print("PASS  Exit corner, cropped crossing and stop on excessive deviation")


def check_long_start(exe, root):
    # Actual TC01 from the long-straight start. The last file contains two boots.
    captures = []
    for name in ("185533", "185628", "185656", "185749"):
        data = (root / ("20261230_" + name) / "run.tc01").read_bytes()
        captures.append({})
        for _, frame in Stream().feed(data):
            if captures[-1] and frame[0] < next(reversed(captures[-1])):
                captures.append({})
            captures[-1][frame[0]] = frame
    assert [len(c) for c in captures] == [472, 316, 515, 223, 338]
    for i in (0, 2, 4):
        frames = captures[i]
        rows = replay(exe, frames.values(), "longstart", 1, 181)
        assert rows[1][12] >= .438 and rows[181][12] > 1.0
        assert sum(r[13] >= 3 for r in rows.values()) > len(rows)*.80
    print("PASS  Long-straight starts at visit 3, first 181 frames of three boots")
    for i, fid, mode in (
        (1, 847, "transverse"), (3, 743, "transverse"),
        (0, 350, "incoming"), (0, 1243, "incoming"), (0, 1246, "incoming"),
        (2, 1301, "incoming"), (2, 1304, "incoming"),
        (2, 497, "rescan"), (0, 510, "rescan"), (4, 685, "rescan"), (4, 686, "rescan"),
    ):
        frames = captures[i]
        prev = frames[max(k for k in frames if k < fid)]
        r = replay(exe, [frames[fid]], mode, fid, fid, prev)[fid]
        assert r[1] and not r[2] and r[5] == 1
        if mode == "transverse":
            assert r[6] > 0 if fid == 847 else r[6] < 0
        print(f"PASS  {mode} at {fid}, white target {r[3:5]}")
    # This recording followed the loop. Recheck the actual return crossing
    # with sampled odometry, in addition to the isolated frame tests above.
    run = replay(exe, captures[2].values(), "longroute", 1, 1316)
    assert run[1301][0] == 3 and run[1304][0] == 4
    assert all(row[1] and not row[2] for fid, row in run.items() if fid >= 1300)
    assert run[1316][0] == 4 and int(run[1316][8]) & 2
    print("PASS  185656 return crossing confirmed at 1304, still driving at 1316")
    spike = captures[-1][686][5]
    assert spike[1] == -702 and spike[3] == 24 and captures[-1][687][5][9] == 9


def check_finish(exe, path):
    """Check local commands on 191531. Do not extend a recorded trajectory."""
    runs = [[]]
    raw = path.read_bytes()
    consumed = 0
    for packet, frame in Stream().feed(raw):
        consumed += len(packet)
        if runs[-1] and (frame[0] < runs[-1][-1][0] or frame[1] < runs[-1][-1][1]):
            runs.append([])
        runs[-1].append(frame)
    if consumed != len(raw) or len(runs) != 24 or sum(map(len, runs)) != 11824:
        raise ValueError("Expected the complete 20261230_191531 recording")
    # Local tape centre fits from the narrow white rows, transformed by
    # ipm.c. Frame, forward/left mm, tangent degrees, prior observed left mm.
    # Use these as local inputs only. Omitted 10 ms samples are unknown.
    caps = {9: (1383, 125.5, 7.2, -11.2, 15.1),
            17: (1357, 133.0, 73.9, 5.8, 59.0),
            21: (1351, 130.2, 76.3, 4.0, 54.5)}
    data = bytearray()
    locked = []
    for run, frames in enumerate(runs, 1):
        tips = [f for f in frames if f[7].route.state == 8]
        if not tips:
            continue
        locked.append(run)
        last = max(i for i, f in enumerate(tips) if f[5][2] == 0)
        frame = tips[last]
        assert frame[7].route.flags == 11 and frame[7].route.hits >= 4
        assert round(tips[last+1][5][2]) == 120 and abs(tips[last+1][5][3]) < 20
        data += bytes((0, run, frame[3], frame[4]))
        if run in caps:
            fid, x, y, angle, prev_y = caps[run]
            frame = next(f for f in tips if f[0] == fid)
            assert frame[7].route.flags == 11 and not frame[5][16]
            data += bytes((1, run, frame[3], frame[4]))
            data += struct.pack("<4f", x/1000, y/1000, math.radians(angle), prev_y/1000)
            data += frame[-1].tobytes()
    assert set(range(1, 25)) - set(locked) == {2, 3, 14}
    subprocess.run([str(exe), "exit"], input=data, check=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("recording", type=Path)
    parser.add_argument("--turn-recordings", type=Path, help="Parent directory of the two 20261230 recordings")
    parser.add_argument("--long-start-recordings", type=Path, help="Parent of 185533 to 185749 TC01 files")
    parser.add_argument("--finish-recording", type=Path, help="Complete 20261230_191531/run.tc01")
    args = parser.parse_args()
    with TemporaryDirectory(prefix="tc264-observations-") as directory:
        exe = compile_replay(Path(directory))
        verify(exe, args.recording)
        if args.turn_recordings:
            check_fix(exe, args.turn_recordings)
        if args.long_start_recordings:
            check_long_start(exe, args.long_start_recordings)
        if args.finish_recording:
            check_finish(exe, args.finish_recording)
        else:
            subprocess.run([str(exe), "exit"], input=b"", check=True)
