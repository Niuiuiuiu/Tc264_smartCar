"""TC264 live viewer. python tools/track_view.py COM22 | python tools/track_view.py run.tc01"""
import argparse
import binascii
import csv
import math
import queue
import struct
import threading
import time
from collections import deque
from pathlib import Path
from typing import NamedTuple, Optional

import cv2
import numpy as np

HEADER = struct.Struct("<4sHIIIBBB17f")
ROUTE = struct.Struct("<BBBBHH")
TIMING = struct.Struct("<HHHH")
CLEARANCE = struct.Struct("<bbbbBHHH")
LEGACY_MAP = struct.Struct("<BBBBHBB")
ROUTE_STATES = ("DISABLED", "TRACK", "HEX APPROACH", "HEX LOOP", "HEX EXIT",
                "SQUARE APPROACH", "SQUARE LOOP", "FIND TIP", "TIP LOCK",
                "FINISH", "GUARD STOP")
ROUTE_FLAGS = ("ODOM", "LOCK", "PRED", "VISION", "LINE", "EXIT")
FLAG_X = (786, 837, 886, 934, 992, 1037)
MAP_STATES = ("OFF", "TRACK", "PREDICT", "HOLD", "FINISH", "WAIT")
REASONS = ("RUN", "NO LINE", "IPM", "NO TARGET", "EXIT LOST", "ROUTE",
           "CAM TIMEOUT", "CTRL TIMEOUT", "FINISH", "INVALID", "CAM INIT",
           "LINE CONFIRM", "WHEEL OVERRUN", "LEFT STALL", "RIGHT STALL", "BOTH STALLED")
WAIT_REASONS = (10, 11)

CSV_FIELDS = ([f"I{i}" for i in range(17)] +
              ["frame_id", "edge", "stm_tick", "u", "v", "rx_time",
               "using_memory", "path_cause", "memory_points", "memory_ms",
               "map_state", "map_leg", "map_hits", "map_age_ms", "map_progress_cm", "map_scale_pct",
               "route_state", "route_visit", "route_hits", "route_flags", "route_progress_cm", "route_age_ms",
               "detect_us", "route_us", "work_us", "control_us",
               "front_y_mm", "rear_y_mm", "front_gap_mm", "rear_gap_mm",
               "clearance_action", "clearance_frames", "clearance_both", "clearance_risk"])

CAUSES = ("OK", "NO LINE", "SHORT", "NEAR", "REVERSE", "VERIFY", "EXPIRED", "JUMP RESEARCH", "JUMP HOLD", "JUMP EXPIRED")


class RouteTelemetry(NamedTuple):
    state: int
    visit: int
    hits: int
    flags: int
    progress_cm: int
    age_ms: int


class TimingTelemetry(NamedTuple):
    detect_us: int
    route_us: int
    work_us: int
    control_us: int


class ClearanceTelemetry(NamedTuple):
    """Estimated tape positions (left positive) and inner tyre margins in mm."""
    front_y: Optional[int]
    rear_y: Optional[int]
    front_gap: Optional[int]
    rear_gap: Optional[int]
    action: int
    frames: int
    both: int
    risk: int


class FrameMeta(tuple):
    """Keep the five-item memory tuple and nine-item frame API used by replay tools."""
    def __new__(cls, memory, legacy_map=None, route=None, timing=None, clearance=None):
        obj = super().__new__(cls, memory)
        obj.legacy_map = legacy_map
        obj.route = route
        obj.timing = timing
        obj.clearance = clearance
        obj.relative_ms = None
        obj.guard = None
        return obj


def csv_row(frame, rx_time):
    meta = frame[7]
    missing = [None] * 6
    return (frame[5] + list(frame[:5]) + [rx_time] + list(meta[:4]) +
            (list(meta.legacy_map[:6]) if meta.legacy_map else missing) +
            (list(meta.route) if meta.route else missing) +
            (list(meta.timing) if meta.timing else [None] * 4) +
            (list(meta.clearance) if meta.clearance else [None] * 8))


def decode(packet):
    magic, size, fid, edge, tick, mode, u, v, *d = HEADER.unpack_from(packet)
    if magic != b"TC01" or size != len(packet) or not np.isfinite(d).all():
        raise ValueError
    n = int(d[5])
    if not 0 <= n <= 24 or d[5] != n or d[9] not in range(len(REASONS)):
        raise ValueError
    pos = HEADER.size + 2*n
    xy = np.frombuffer(packet, np.uint8, 2*n, HEADER.size).reshape(-1, 2)
    memory = (0, 0, 0, 0, np.empty((0, 2), np.uint8))
    legacy_map = route = timing = clearance = None
    if mode & 0x80:
        mode &= ~0x80
        used, cause, count, age, visible = packet[pos:pos+5]
        if used > 1 or cause >= len(CAUSES) or not visible <= count <= 24:
            raise ValueError
        pos += 5
        memory = (used, cause, count, age,
                  np.frombuffer(packet, np.uint8, 2*visible, pos).reshape(-1, 2))
        pos += 2*visible
    if mode & 0x40:
        mode &= ~0x40
        state, leg, hits, age, cm, scale, visible = LEGACY_MAP.unpack_from(packet, pos)
        if state >= len(MAP_STATES) or visible > 12:
            raise ValueError
        pos += LEGACY_MAP.size
        legacy_map = (state, leg, hits, age, cm, scale,
                      np.frombuffer(packet, np.uint8, 2*visible, pos).reshape(-1, 2))
        pos += 2*visible
    if mode & 0x20:
        mode &= ~0x20
        route = RouteTelemetry(*ROUTE.unpack_from(packet, pos))
        if route.state >= len(ROUTE_STATES) or route.visit > 46:
            raise ValueError
        pos += ROUTE.size
    if mode & 0x10:
        mode &= ~0x10
        timing = TimingTelemetry(*TIMING.unpack_from(packet, pos))
        pos += TIMING.size
    if mode & 0x08:
        mode &= ~0x08
        *mm, action, frames, both, risk = CLEARANCE.unpack_from(packet, pos)
        # Risk can also count frames with just one known axle.
        if action & ~7 or both > frames or risk > frames:
            raise ValueError
        clearance = ClearanceTelemetry(*(None if x == -128 else x for x in mm),
                                       action, frames, both, risk)
        pos += CLEARANCE.size
    meta = FrameMeta(memory, legacy_map, route, timing, clearance)
    data = packet[pos:-2]
    if mode == 1:
        im = np.unpackbits(np.frombuffer(data, np.uint8), bitorder="little").reshape(120, 188)*255
    elif mode == 0:
        im = np.zeros((120, 188), np.uint8)
        p = 0
        for row in im:
            runs = data[p]
            p += 1
            for _ in range(runs):
                a, b = data[p:p+2]
                if not a <= b < 188:
                    raise ValueError
                row[a:b+1] = 255
                p += 2
        if p != len(data):
            raise ValueError
    else:
        raise ValueError
    return fid, edge, tick, u, v, d, xy, meta, im


class Stream:
    def __init__(self):
        self.buf = bytearray()
        self.bad = self.missing = self.skipped = self.resets = 0
        self.guard = None
        self.prev = None

    @staticmethod
    def _crc_ok(packet):
        return binascii.crc_hqx(packet[:-2], 65535) == int.from_bytes(packet[-2:], "little")

    def read_size(self):
        # When the driver has no bytes ready, wait for a header or a bounded
        # block of this packet, without waiting for any part of the next one.
        if len(self.buf) < 6:
            return 6 - len(self.buf)
        remaining = int.from_bytes(self.buf[4:6], "little") - len(self.buf)
        return max(1, min(256, remaining))

    def _next_complete(self):
        # A reboot may cut a large packet short. Only abandon it when the
        # following packet is complete and passes CRC, never on magic alone.
        start = self.buf.find(b"TC01", 6)
        while 0 < start <= len(self.buf) - 211:
            size = int.from_bytes(self.buf[start+4:start+6], "little")
            if (211 <= size <= 3040 and start + size <= len(self.buf)
                    and self._crc_ok(self.buf[start:start+size])):
                return start
            start = self.buf.find(b"TC01", start+4)
        return 0

    def feed(self, data):
        self.buf.extend(data)
        while len(self.buf) >= 6:
            start = self.buf.find(b"TC01")
            if start < 0:
                del self.buf[:-3]
                break
            del self.buf[:start]
            if len(self.buf) < 6:
                break
            size = int.from_bytes(self.buf[4:6], "little")
            if 211 <= size <= 3040:  # Firmware packet capacity, including optional blocks and CRC.
                if len(self.buf) < size:
                    restart = self._next_complete()
                    if not restart:
                        break
                    self.bad += 1
                    del self.buf[:restart]
                    continue
                packet = bytes(self.buf[:size])
                if self._crc_ok(packet):
                    try:
                        frame = decode(packet)
                    except (ValueError, IndexError, struct.error):
                        pass
                    else:
                        del self.buf[:size]
                        fid, edge = frame[:2]
                        if self.prev is not None:
                            delta = (fid - self.prev[0]) & 0xffffffff
                            edges = (edge - self.prev[1]) & 0xffffffff
                            # A board restart can arrive at frame 2 or later. A natural
                            # uint32 wrap still has small positive modular deltas.
                            if delta >= 0x80000000 or edges >= 0x80000000:
                                self.resets += 1
                            elif delta:
                                self.missing += delta - 1
                                self.skipped += max(0, edges//2 - delta)
                        self.prev = fid, edge
                        route = frame[7].route
                        if route and route.state == 10:
                            if self.guard is None or self.guard[0] != self.resets:
                                self.guard = (self.resets, fid, int(frame[5][9]))
                            frame[7].guard = self.guard
                        else:
                            self.guard = None
                        yield packet, frame
                        continue
            self.bad += 1
            del self.buf[:4]


class RelativeArrival:
    """Excess elapsed reception time above the best observed offset in this run."""
    def __init__(self):
        self.prev = None
        self.ms = 0.

    def update(self, run, tick, arrival):
        if self.prev is not None and self.prev[0] == run:
            ticks = (tick - self.prev[1]) & 0xffffffff
            gap = arrival - self.prev[2]
            # 100 MHz STM wraps every 42.95 seconds. Long gaps are ambiguous.
            if 0 <= gap < 21 and ticks < 0x80000000:
                self.ms = max(0., self.ms + gap*1000 - ticks/100000)
            else:
                self.ms = 0.
        else:
            self.ms = 0.
        self.prev = (run, tick, arrival)
        return self.ms


def replay_arrivals(source, frames):
    """A raw TC01 file contains no host clock. Use only a fully matched sidecar."""
    if Path(source).name.lower() != "run.tc01":
        return None
    times = []
    delay = RelativeArrival()
    try:
        with Path(source).with_name("data.csv").open(newline="", encoding="utf-8-sig") as file:
            rows = csv.DictReader(file)
            for packet, _, _, run, *_ in frames:
                row = next(rows, None)
                fid, edge, tick = struct.unpack_from("<III", packet, 6)
                if row is None or (fid, edge, tick) != tuple(int(row[k]) for k in ("frame_id", "edge", "stm_tick")):
                    return None
                received = float(row["rx_time"])
                if not math.isfinite(received):
                    return None
                times.append(delay.update(run, tick, received))
            if next(rows, None) is not None:
                return None
    except (OSError, ValueError, KeyError, TypeError, csv.Error):
        return None
    return times


def write_recording(pending, raw, csv_file):
    """Save every accepted packet in order, including the tail queued at exit."""
    writer = csv.writer(csv_file)
    writer.writerow(CSV_FIELDS)
    flush_at = time.monotonic() + .25
    dirty = True
    while True:
        try:
            item = pending.get(timeout=.25)
        except queue.Empty:
            item = ()
        if item is None:
            raw.flush()
            csv_file.flush()
            return
        if item:
            packet, row = item
            raw.write(packet)
            writer.writerow(row)
            dirty = True
        if dirty and time.monotonic() >= flush_at:
            raw.flush()
            csv_file.flush()
            flush_at = time.monotonic() + .25
            dirty = False


def capture(port, stream, done, add, raw, csv_file, publish=None):
    """One reader publishes the newest complete frame independently of disk and GUI."""
    pending = queue.SimpleQueue()
    failed = []

    def save():
        try:
            write_recording(pending, raw, csv_file)
        except Exception as exc:
            failed.append(exc)
            done.set()

    writer = threading.Thread(target=save, name="TC01 disk")
    writer.start()
    try:
        while not done.is_set():
            chunk = port.read(port.in_waiting or stream.read_size())
            if not chunk:
                continue
            received = time.time()
            arrival = time.monotonic()
            last = None
            for packet, frame in stream.feed(chunk):
                pending.put((packet, csv_row(frame, received)))
                last = add(packet, frame, arrival)
            # Rendering should never walk through every frame in a buffered burst.
            if publish is not None and last is not None:
                publish(last)
    finally:
        pending.put(None)
        writer.join()
    if failed:
        raise failed[0]


def live_title(arrival, now, resets):
    elapsed = max(0., now - arrival)
    if elapsed >= .20:
        return f"NO DATA {elapsed:.1f}s   LAST RECEIVED   RUN {resets+1}"
    return f"LIVE REC   RUN {resets+1}"


BACKGROUND = np.empty((596, 1090, 3), np.uint8)
BACKGROUND[:] = (28, 23, 19)


def draw(frame, title, stats):
    fid, _, _, u, v, d, points, meta, im = frame
    used, cause, count, age, overlay = meta
    route = getattr(meta, "route", None)
    legacy_map = getattr(meta, "legacy_map", None)
    screen = BACKGROUND.copy()
    view = screen[52:532, 16:768]
    cv2.resize(cv2.cvtColor(im, cv2.COLOR_GRAY2BGR), (752, 480), dst=view,
               interpolation=cv2.INTER_NEAREST)
    for x, y in points.astype(int):
        cv2.circle(view, (4*x+2, 4*y+2), 4, (40, 195, 255), -1)
    for x, y in overlay.astype(int):
        cv2.circle(view, (4*x+2, 4*y+2), 5, (255, 220, 40), 2)
    if legacy_map:
        for x, y in legacy_map[6].astype(int):
            cv2.circle(view, (4*x+2, 4*y+2), 5, (125, 235, 185), 2)
    if u < 188 and v < 120:
        cv2.drawMarker(view, (4*u+2, 4*v+2), (50, 50, 255), cv2.MARKER_CROSS, 26, 3)

    def label(x, y, text, color=(225, 226, 223), scale=.55, width=None):
        if width is None:
            width = 1076-x if x >= 786 else 768-x
        length = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, 1)[0][0]
        if length > width:
            scale *= (width-2)/length
        cv2.putText(screen, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    green, orange, red = (125, 235, 185), (40, 195, 255), (70, 100, 255)
    muted = (153, 148, 143)
    label(16, 32, title + f"   FRAME {fid}",
          red if title.startswith("NO DATA") else green, .63, 521)
    delay = getattr(meta, "relative_ms", None)
    if delay is None:
        label(555, 32, "REL RX   --", muted, .58)
    else:
        color = red if delay >= 250 else orange if delay >= 100 else green
        label(555, 32, f"REL RX  +{delay:.0f} ms", color, .58)
    reason = int(d[9])
    color = orange if reason in WAIT_REASONS else (red if reason and reason != 8 else green)
    stale = title.startswith("NO DATA")
    locked = route is not None and route.state == 10
    clearance = getattr(meta, "clearance", None)
    heading = "STOP LATCHED" if locked else REASONS[reason]
    label(786, 32, ("LAST  " if stale else "") + heading, muted if stale else red if locked else color, .72)
    status = "WAIT" if reason in WAIT_REASONS else ("STOP" if reason else ("MEMORY" if used else "LIVE"))
    detail = "" if reason and not cause else "   " + CAUSES[cause]
    for x, header in ((786, "WHEEL"), (868, "TARGET"), (975, "ACTUAL")):
        label(x, 58, header, muted, .47)
    for i, name in enumerate(("LEFT", "RIGHT")):
        label(786, 81+i*23, name, scale=.51)
        label(868, 81+i*23, f"{d[2*i]:.1f}", scale=.52, width=95)
        label(975, 81+i*23, f"{d[2*i+1]:.1f}", scale=.52)
    readings = (("Status", f"{d[4]:.0f}"), ("Pixels / ground", f"{d[5]:.0f} / {d[6]:.0f}"),
                ("Exits / lock", f"{d[7]:.0f} / {d[8]:.0f}"), ("Line lost", f"{d[10]:.0f}"),
                ("Age", f"{d[12]:.1f} ms"), ("Wide rejects", f"{d[13]:.0f}"),
                ("Stop events", f"{d[14]:.0f}"), ("Junction", f"{d[15]:.3f} m"),
                ("Exit lost", f"{d[16]:.0f}"))
    for i, (key, value) in enumerate(readings):
        label(786, 127+i*23, key, scale=.52)
        label(943, 127+i*23, value, scale=.52)
    if locked:
        guard = getattr(meta, "guard", None)
        first_reason = guard[2] if guard else reason
        cause_text = REASONS[first_reason] if first_reason else "UNKNOWN"
        label(786, 334, f"Latched cause   {cause_text}", red, .52)
        label(786, 357, f"First RX lock   #{guard[1]}" if guard else "First RX lock   --", muted, .52)
        label(786, 380, f"This frame   {int(d[5])} white points", orange, .52)
    elif clearance is not None:
        label(786, 334, "Est gap mm", muted, .50, 104)
        for x, axle, gap in ((894, "F", clearance.front_gap), (987, "R", clearance.rear_gap)):
            value = "--" if gap is None else f"{gap:+d}"
            color = muted if gap is None or stale else red if gap < 0 else orange if gap < 10 else green
            label(x, 334, f"{axle} {value}", color, .52, 88)
        label(786, 357, f"Both {clearance.both}/{clearance.frames}", scale=.49, width=170)
        label(960, 357, f"Risk {clearance.risk}", orange if clearance.risk else muted, .49)
        actions = [name for mask, name in ((1, "SLOW"), (2, "NEAR AIM"), (4, "PREVIEW"))
                   if clearance.action & mask]
        note = " / ".join(actions) if actions else status + detail
        label(786, 380, "STALE FRAME" if stale else note, orange if actions and not stale else muted, .5)
    else:
        label(786, 334, "Orange: live   Cyan: memory", muted, .5)
        label(786, 357, "STALE FRAME" if stale else status + detail, scale=.52)
        label(786, 380, f"Memory {count} pts   {age} ms", scale=.52)
    cv2.line(screen, (786, 394), (1074, 394), (95, 88, 85), 1)
    timing = getattr(meta, "timing", None)
    if timing is None:
        label(786, 431, "No on-board timings", muted)
    else:
        for i, (name, us) in enumerate(zip(("Detect", "Route", "Work", "Ctrl"), timing)):
            x = 786 + (i % 2)*149
            y = 419 + (i // 2)*25
            value = "65535+" if us == 65535 else str(us)
            label(x, y, name, muted, .45, 52)
            label(x+54, y, value+" us", orange if us == 65535 else green, .46, 86)
    cv2.line(screen, (786, 461), (1074, 461), (95, 88, 85), 1)
    if route:
        color = red if route.state == 10 else (orange if route.flags & 4 else green)
        label(786, 488, f"ROUTE {route.state}  {ROUTE_STATES[route.state]}", color, .6)
        label(786, 517, f"Visit {route.visit}/46    Hits {route.hits}")
        label(786, 546, f"{route.progress_cm / 100:.2f} m    State {route.age_ms} ms", scale=.52)
        for bit, (x, name) in enumerate(zip(FLAG_X, ROUTE_FLAGS)):
            active = route.flags & (1 << bit)
            tint = orange if bit in (2, 4) else green
            label(x, 578, name, tint if active else (132, 127, 122), .45, 51 if bit == 3 else 40)
            if active:
                cv2.line(screen, (x, 584), (x+(49 if bit == 3 else 37), 584), tint, 2)
    elif legacy_map:
        state, leg, hits, age, cm, scale, _ = legacy_map
        label(786, 488, f"OLD MAP  {MAP_STATES[state]}", green, .6)
        label(786, 517, f"Leg {leg}    Hits {hits}")
        label(786, 546, f"{cm / 100:.2f} m    Age {age} ms")
        label(786, 578, f"Scale {scale}%   Green: map")
    else:
        label(786, 491, "No route telemetry", (172, 168, 164))
    label(16, 555, stats)
    label(16, 582, "SPACE pause   A/D step   P/N prev/next stop   L live   Q quit", (125, 235, 185))
    return screen


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("source", nargs="?", default="COM22")
    parser.add_argument("--baud", type=int, default=460800)
    parser.add_argument("--fps", type=float, default=50)
    parser.add_argument("--out", type=Path, default=Path("E:/TC264_runs"))
    args = parser.parse_args()
    cv2.setNumThreads(1)
    replay = Path(args.source).is_file()
    stream = Stream()
    frames, stops = [], []
    arrivals = deque(maxlen=512)
    live_delay = RelativeArrival()
    replay_times = None
    latest = None
    done = threading.Event()
    errors = []

    def add(packet, frame, arrival=None):
        reason = frame[5][9]
        stopped = bool(reason) and reason not in WAIT_REASONS
        i = len(frames)
        new_stop = stopped and (not i or not frames[-1][1] or frame[5][14] != frames[-1][2]
                               or stream.resets != frames[-1][3])
        if arrival is not None:
            frame[7].relative_ms = live_delay.update(stream.resets, frame[2], arrival)
        frames.append((packet, stopped, frame[5][14], stream.resets, frame[7].relative_ms, frame[7].guard))
        if new_stop:
            stops.append(i)
        if arrival is not None:
            arrivals.append(arrival)
            return i, frame, arrival, stream.resets

    def publish(snapshot):
        nonlocal latest
        latest = snapshot

    def record():
        import serial
        folder = args.out / time.strftime("%Y%m%d_%H%M%S")
        with serial.Serial(args.source, args.baud, timeout=.04) as port:
            folder.mkdir(parents=True, exist_ok=False)
            print("Recording:", folder, flush=True)
            with (folder/"run.tc01").open("wb") as raw, (folder/"data.csv").open("w", newline="") as f:
                capture(port, stream, done, add, raw, f, publish)

    def worker():
        try:
            record()
        except Exception as e:
            errors.append(e)
            done.set()

    if replay:
        with open(args.source, "rb") as f:
            while chunk := f.read(65536):
                for pair in stream.feed(chunk):
                    add(*pair)
        if not frames:
            raise ValueError("No valid TC01 frames")
        replay_times = replay_arrivals(args.source, frames)
    else:
        thread = threading.Thread(target=worker, name="TC01 serial")
        thread.start()
    index, paused, follow = 0, False, not replay
    window = "TC264 | Track viewer"
    last_display = None
    try:
        cv2.namedWindow(window, cv2.WINDOW_NORMAL)
        cv2.resizeWindow(window, 1090, 596)
        while not done.is_set():
            now = time.monotonic()
            while arrivals and arrivals[0] < now-1:
                arrivals.popleft()
            current = latest
            if (follow and current is not None) or (not follow and frames):
                if follow:
                    index, frame, arrival, resets = current
                    title = live_title(arrival, now, resets)
                else:
                    title = ("PAUSED" if paused else "REPLAY") + f"   RUN {frames[index][3]+1}"
                stats = (f"{index+1}/{len(frames)}   RX {len(arrivals)} fps   ID gaps {stream.missing}"
                         f"   Camera skips ~{stream.skipped}   Bad {stream.bad}")
                display = (index, title)
                if display != last_display:
                    if not follow:
                        frame = decode(frames[index][0])
                        frame[7].relative_ms = replay_times[index] if replay_times else frames[index][4]
                        frame[7].guard = frames[index][5]
                    screen = draw(frame, title, stats)
                    cv2.imshow(window, screen)
            else:
                display = ("wait", stream.bad)
                if display != last_display:
                    screen = np.zeros((596,1090,3),np.uint8)
                    cv2.putText(screen, f"Waiting for TC01 on {args.source}   Bad {stream.bad}   Q quit",
                                (40,280),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,255,255),1)
                    cv2.imshow(window, screen)
            last_display = display
            key = cv2.waitKey(max(1,round(1000/max(1,args.fps)))) & 255
            if key in (27,113) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE)<1:
                break
            if not frames:
                continue
            if key == 32:
                paused = not paused
                follow = not paused and not replay
            elif key == ord("l") and not replay:
                paused, follow = False, True
            elif key in b"adpn":
                paused, follow = True, False
                if key in b"ad":
                    index = min(len(frames)-1,max(0,index+(1 if key==100 else -1)))
                elif key == 110:
                    index = next((i for i in stops if i>index),index)
                else:
                    index = next((i for i in reversed(stops) if i<index),index)
            elif not paused and not follow:
                if index < len(frames)-1:
                    index += 1
                elif replay:
                    paused = True
                else:
                    follow = True
    finally:
        done.set()
        if not replay:
            thread.join()
        cv2.destroyAllWindows()
    if errors:
        raise errors[0]


if __name__ == "__main__":
    main()
