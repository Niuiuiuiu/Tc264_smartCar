"""PC-only route checks. Usage: python -B tools/route_test/check.py --help"""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from tempfile import TemporaryDirectory
import argparse
import csv
import io
import itertools
import os
import shutil
import struct
import subprocess
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
STUBS = ("IfxStm", "IfxStm_reg", "zf_common_interrupt", "zf_device_mt9v03x_double",
         "zf_device_wireless_uart", "zf_driver_encoder", "zf_driver_exti",
         "zf_driver_gpio", "zf_driver_pwm")
MASKS = ("mask", "image3", "image5", "image22", "image2", "image9", "image20", "image23")
STAGES = {"full": 0, "straight": 3, "centre": 31, "top": 32, "hex": 33, "square": 41}
TRACE = ("frame,x_m,y_m,heading_deg,next_gate,state,visit,status,reason,exit_mask,locked_exit,"
         "aim_u,aim_v,left_target,right_target,pixels,ground,junction_m,cmd_v,cmd_w,"
         "hits,flags,progress_cm,age_ms").split(",")
SUMMARY = ("ok,next_gate,hex_laps,square_laps,turned_back,state,visit,reason,frame,"
           "stopped_frames,total_stop_frames,x_m,y_m,heading_deg,travel_m,tip_error_m").split(",")


def compile_model(work, repo=REPO, *, baseline=False, defines=(), capture=False):
    code = repo / "code"
    for stub in STUBS:
        (work / (stub + ".h")).touch()
    for name in ("sim.c", "host.h", "courses.h", "geometry.h"):
        shutil.copyfile(HERE / (name + ".in"), work / name)
    for mask in MASKS:
        im = cv2.imdecode(np.frombuffer((HERE / (mask + ".png")).read_bytes(), np.uint8), 0)
        if im.shape != (1470, 1150):
            raise ValueError("Unexpected mask geometry")
        (work / (mask + ".bin")).write_bytes(im.tobytes())
    exe = work / "route_check.exe"
    cmd = ["gcc", "-std=c11", "-O2", "-fno-strict-aliasing", "-include", "host.h",
           "-I.", "-I" + str(code), f"-DLINE_FOLLOW_IMAGE_TX_ENABLE={int(capture)}"]
    if baseline:
        cmd += ["-DLINE_FOLLOW_ROUTE_ENABLE=0"]
    else:
        cmd += ["-DROUTE_TESTING=1"]
    for sub in (code / "Lib").iterdir():
        if sub.is_dir():
            cmd.append("-I" + str(sub))
    cmd += ["-D" + value for value in defines]
    cmd += ["-o", str(exe), "sim.c"]
    cmd += [str(code / name) for name in ("line_detect.c", "ipm.c", "pure_pursuit.c", "chassis.c")]
    subprocess.run(cmd + ["-lm"], cwd=work, check=True)
    return exe


def replay_bytes(repo, path, begin=0, end=2**31-1):
    """Use raw STM ticks between received images, including wraparound.

    A TC01 recording can skip images while the on-board camera keeps updating.
    A replay timeout therefore describes the recorded stream only.
    """
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(repo / "tools"))
    from track_view import Stream
    data = bytearray()
    last = None
    for _, (fid, _, ts, _, _, diag, _, _, pix) in Stream().feed(path.read_bytes()):
        if begin <= fid <= end:
            dt = 2_000_000 if last is None else (ts-last) & 0xffffffff
            if not 0 < dt <= 2_000_000_000:
                raise ValueError("Unexpected timestamp gap")
            data += struct.pack("<4i", fid, dt, int(diag[1]), int(diag[3])) + pix.tobytes()
            last = ts
    if not data:
        raise ValueError("No frames in selected range")
    return bytes(data)


def validate_capture(work, path, baseline):
    sys.dont_write_bytecode = True
    sys.path.insert(0, str(REPO / "tools"))
    from track_view import Stream
    data = (work / "simulation.tc01").read_bytes()
    stream = Stream()
    consumed = frames = route_frames = 0
    states = set()
    for packet, frame in stream.feed(data):
        consumed += len(packet)
        frames += 1
        route = getattr(frame[7], "route", None)
        if route is not None:
            route_frames += 1
            states.add(route.state)
    if stream.bad or not frames or consumed != len(data):
        raise ValueError("TC01 stream contains corrupt frames or unused bytes")
    if route_frames != (0 if baseline else frames):
        raise ValueError(f"TC01 route extension present on {route_frames}/{frames} packets")
    with path.open("xb") as fp:
        fp.write(data)
    print(f"tc01={frames} route={route_frames} states={sorted(states)}", file=sys.stderr)


def run(exe, *, start="full", source="mask", data=None, trace=False, **options):
    env = {k: v for k, v in os.environ.items() if not k.startswith("SIM_")}
    options.update(start=STAGES[start], mask=source + ".bin", replay=int(data is not None),
                   trace=int(trace), radius=0 if source in MASKS else int(source) // 4)
    env.update({"SIM_" + k.upper(): str(v) for k, v in options.items()})
    result = subprocess.run([str(exe)], cwd=exe.parent, env=env, input=data,
                            check=True, stdout=subprocess.PIPE, timeout=60)
    return list(csv.DictReader(io.StringIO(result.stdout.decode("ascii")),
                               fieldnames=TRACE if trace or data is not None else SUMMARY))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--repo", type=Path, default=REPO)
    ap.add_argument("--start", choices=STAGES, default="full")
    ap.add_argument("--source", choices=(*MASKS, "20", "24", "28", "32"), default="mask",
                    help="Image mask or synthetic tape width (mm)")
    ap.add_argument("--trace", action="store_true", help="Print frame-by-frame diagnostics")
    ap.add_argument("--out", type=Path, help="Save CSV instead of printing it")
    ap.add_argument("--replay", type=Path, help="Optional .tc01 recording")
    ap.add_argument("--capture", type=Path, help="Validate TC01 packets and save as a NEW file")
    ap.add_argument("--begin", type=int, default=0)
    ap.add_argument("--end", type=int, default=2**31-1)
    ap.add_argument("--baseline", action="store_true",
                    help="Disable route control and test hooks, also works with old checkouts")
    ap.add_argument("--require-pass", action="store_true", help="Exit with code 1 for any failed trial")
    ap.add_argument("-D", "--define", action="append", default=[], help="GCC preprocessor define")
    ap.add_argument("--sweep", choices=["quick", "photos", "wide", "synthetic"])
    ap.add_argument("--jobs", type=int, default=3)
    ap.add_argument("--response", type=int, choices=range(3), default=1,
                    help="0/1/2 = steering gain 1/.85/.7, time constant 40/80/120 ms")
    ap.add_argument("--off", type=float, default=0, help="Initial lateral offset, cm")
    ap.add_argument("--yaw", type=float, default=0, help="Initial heading error, degrees")
    ap.add_argument("--back", type=float, help="Distance before selected landmark, m")
    ap.add_argument("--scale", type=float, default=1, help="Geometry scale .85 to 1.15")
    ap.add_argument("--dark", type=int, default=-1, help="First all-black frame")
    ap.add_argument("--freeze", type=int, default=-1, help="First frame without fresh camera data")
    ap.add_argument("--duration", type=int, default=0, help="Frames to black out or freeze, 0 = permanent")
    ap.add_argument("--stall", type=int, default=-1, help="Inject a 110 ms control clock gap here")
    ap.add_argument("--no-tip", action="store_true", help="Remove exit stub")
    ap.add_argument("--limit", type=int, default=4800)
    for name, default in (("pitch", 0), ("x", 0), ("height", 1), ("lateral", 1),
                          ("odom", 1), ("turn", 1)):
        ap.add_argument("--" + name, type=float, default=default)
    a = ap.parse_args()
    if not .85 <= a.scale <= 1.15 or a.limit < 1 or a.jobs < 1:
        ap.error("Invalid scale, frame limit, or number of workers")
    if a.sweep and (a.trace or a.replay or a.capture):
        ap.error("Run either a sweep or a trace/replay/capture")
    if a.capture and (a.capture.exists() or a.capture.suffix.lower() != ".tc01"):
        ap.error("--capture requires a new .tc01 filename")
    if a.capture and a.out and a.out.resolve() == a.capture.resolve():
        ap.error("Choose different names for --out and --capture")
    if a.duration < 0:
        ap.error("Invalid duration")
    if a.require_pass and (a.trace or a.replay):
        ap.error("--require-pass needs a simulation summary or a sweep")
    repo = a.repo.resolve()
    with TemporaryDirectory(prefix="route-check-") as folder:
        exe = compile_model(Path(folder), repo, baseline=a.baseline, defines=a.define, capture=bool(a.capture))
        kwargs = {k: getattr(a, k) for k in ("pitch", "x", "height", "lateral", "odom", "turn",
                                             "limit", "yaw", "dark", "freeze", "duration", "stall", "start")}
        kwargs["no_tip"] = int(a.no_tip)
        if a.back is not None:
            kwargs["back"] = a.back
        if a.sweep:
            masks = {"quick": [a.source], "photos": MASKS, "wide": MASKS,
                     "synthetic": ("20", "24", "28", "32")}[a.sweep]
            scales = [v / 100 for v in range(85, 116, 5)] if a.sweep == "wide" else [a.scale]
            jobs = itertools.product(masks, scales, range(3), [-1, 0, 1])

            def trial(job):
                source, scale, response, off = job
                result, = run(exe, **kwargs, source=source, scale=scale, response=response, off=off)
                return dict(source=source, scale=scale, response=response, off=off, **result)

            with ThreadPoolExecutor(a.jobs) as pool:
                rows = list(pool.map(trial, jobs))
            print(f"n={len(rows)} finish={sum(int(r['ok']) for r in rows)} "
                  f"back={sum(int(r['turned_back']) for r in rows)} "
                  f"guard={sum(r['state']=='10' for r in rows)}", file=sys.stderr)
        else:
            data = replay_bytes(REPO, a.replay, a.begin, a.end) if a.replay else None
            rows = run(exe, **kwargs, source=a.source, trace=a.trace, data=data,
                       scale=a.scale, response=a.response, off=a.off)
            if a.capture:
                validate_capture(Path(folder), a.capture, a.baseline)

    def write(fp):
        writer = csv.DictWriter(fp, fieldnames=rows[0].keys(), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)

    if a.out:
        with a.out.open("w", encoding="utf-8-sig", newline="") as fp:
            write(fp)
    else:
        write(sys.stdout)
    if a.require_pass and any(row["ok"] != "1" for row in rows):
        sys.exit(1)


if __name__ == "__main__":
    main()

