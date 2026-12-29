"""TC264 live viewer. python tools/track_view.py COM22 | python tools/track_view.py run.tc01"""
import argparse
import binascii
import csv
import struct
import threading
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np

HEADER = struct.Struct("<4sHIIIBBB17f")
REASONS = ("RUN", "NO LINE", "IPM", "NO TARGET", "EXIT LOST", "ROUTE",
           "CAM TIMEOUT", "CTRL TIMEOUT", "FINISH", "INVALID", "CAM INIT")


CAUSES = ("OK", "NO LINE", "SHORT", "NEAR", "REVERSE", "VERIFY", "EXPIRED", "JUMP RESEARCH", "JUMP HOLD", "JUMP EXPIRED", "TURN HOLD", "TURN EXPIRED")


def decode(packet):
    magic, size, fid, edge, tick, mode, u, v, *d = HEADER.unpack_from(packet)
    if magic != b"TC01" or size != len(packet) or not np.isfinite(d).all():
        raise ValueError
    n = int(d[5])
    if not 0 <= n <= 24 or not 0 <= d[9] < len(REASONS):
        raise ValueError
    pos = HEADER.size + 2*n
    xy = np.frombuffer(packet, np.uint8, 2*n, HEADER.size).reshape(-1, 2)
    meta = (0, 0, 0, 0, np.empty((0, 2), np.uint8))
    if mode & 128:
        mode &= 127
        used, cause, count, age, visible = packet[pos:pos+5]
        if used > 1 or cause >= len(CAUSES) or not visible <= count <= 24:
            raise ValueError
        pos += 5
        meta = (used, cause, count, age,
                np.frombuffer(packet, np.uint8, 2*visible, pos).reshape(-1, 2))
        pos += 2*visible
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
        self.bad = self.missing = self.skipped = 0
        self.prev = None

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
            if 211 <= size <= 3012:
                if len(self.buf) < size:
                    break
                packet = bytes(self.buf[:size])
                if binascii.crc_hqx(packet[:-2], 65535) == int.from_bytes(packet[-2:], "little"):
                    try:
                        frame = decode(packet)
                    except (ValueError, IndexError, struct.error):
                        pass
                    else:
                        del self.buf[:size]
                        fid, edge = frame[:2]
                        if self.prev and fid > self.prev[0]:
                            delta = fid - self.prev[0]
                            self.missing += delta - 1
                            self.skipped += max(0, ((edge - self.prev[1]) & 0xffffffff)//2 - delta)
                        self.prev = fid, edge
                        yield packet, frame
                        continue
            self.bad += 1
            del self.buf[:4]


def draw(frame, title, stats):
    fid, _, _, u, v, d, points, meta, im = frame
    used, cause, count, age, overlay = meta
    screen = np.full((596, 1090, 3), (28, 23, 19), np.uint8)
    view = cv2.resize(cv2.cvtColor(im, cv2.COLOR_GRAY2BGR), (752, 480),
                      interpolation=cv2.INTER_NEAREST)
    for x, y in points.astype(int):
        cv2.circle(view, (4*x+2, 4*y+2), 4, (40, 195, 255), -1)
    for x, y in overlay.astype(int):
        cv2.circle(view, (4*x+2, 4*y+2), 5, (255, 220, 40), 2)
    if u < 188 and v < 120:
        cv2.drawMarker(view, (4*u+2, 4*v+2), (50, 50, 255), cv2.MARKER_CROSS, 26, 3)
    screen[52:532, 16:768] = view

    def label(x, y, text, color=(225, 226, 223), scale=.55):
        cv2.putText(screen, text, (x, y), cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)

    label(16, 32, title + f"   FRAME {fid}", (125, 235, 185), .68)
    label(786, 32, REASONS[int(d[9])], (70, 100, 255) if d[9] else (125, 235, 185), .72)
    lines = ["        TARGET   ACTUAL", f"LEFT   {d[0]:7.1f}  {d[1]:7.1f}",
             f"RIGHT  {d[2]:7.1f}  {d[3]:7.1f}", f"Status            {d[4]:.0f}",
             f"Pixels / ground   {d[5]:.0f} / {d[6]:.0f}", f"Exits / lock      {d[7]:.0f} / {d[8]:.0f}",
             f"Line lost         {d[10]:.0f}", f"Age               {d[12]:.1f} ms",
             f"Wide rejects      {d[13]:.0f}", f"Stop events       {d[14]:.0f}",
             f"Junction          {d[15]:.3f} m", f"Exit lost         {d[16]:.0f}",
             "Orange: live   Cyan: memory",
             ("MEMORY" if used else ("STOP" if d[9] else "LIVE")) + "   " + CAUSES[cause],
             (f"Turn check {age} ms" if cause in (10, 11) else f"Memory {count} pts   {age} ms")]
    for i, line in enumerate(lines):
        label(786, 80+i*35, line)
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
    replay = Path(args.source).is_file()
    stream = Stream()
    frames, stops = [], []
    arrivals = deque()
    done = threading.Event()
    errors = []

    def add(packet, frame):
        if frame[5][9] and (not frames or not frames[-1][1] or frame[5][14] != frames[-1][2]):
            stops.append(len(frames))
        frames.append((packet, frame[5][9], frame[5][14]))

    def record():
        import serial
        folder = args.out / time.strftime("%Y%m%d_%H%M%S")
        with serial.Serial(args.source, args.baud, timeout=.04) as port:
            folder.mkdir(parents=True, exist_ok=False)
            print("Recording:", folder, flush=True)
            with (folder/"run.tc01").open("wb") as raw, (folder/"data.csv").open("w", newline="") as f:
                writer = csv.writer(f)
                writer.writerow([f"I{i}" for i in range(17)] + ["frame_id","edge","stm_tick","u","v","rx_time","using_memory","path_cause","memory_points","memory_ms"])
                while not done.is_set():
                    for packet, frame in stream.feed(port.read(port.in_waiting or 1)):
                        raw.write(packet)
                        writer.writerow(frame[5] + list(frame[:5]) + [time.time()] + list(frame[7][:4]))
                        add(packet, frame)
                        arrivals.append(time.monotonic())
                    raw.flush()
                    f.flush()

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
    else:
        thread = threading.Thread(target=worker, daemon=True)
        thread.start()
    index, paused, follow = 0, False, not replay
    window = "TC264 | Track viewer"
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    cv2.resizeWindow(window, 1090, 596)
    try:
        while not done.is_set():
            now = time.monotonic()
            while arrivals and arrivals[0] < now-1:
                arrivals.popleft()
            if frames:
                if follow:
                    index = len(frames)-1
                title = "PAUSED" if paused else ("LIVE REC" if follow else "REPLAY")
                stats = f"{index+1}/{len(frames)}   RX {len(arrivals)} fps   Missing {stream.missing}   Camera skips ~{stream.skipped}   Bad {stream.bad}"
                screen = draw(decode(frames[index][0]), title, stats)
            else:
                screen = np.zeros((596,1090,3),np.uint8)
                cv2.putText(screen, f"Waiting for TC01 on {args.source}   Bad {stream.bad}   Q quit",
                            (40,280),cv2.FONT_HERSHEY_SIMPLEX,.8,(255,255,255),1)
            cv2.imshow(window, screen)
            key = cv2.waitKey(max(1,round(1000/max(1,args.fps)))) & 255
            if key in (27,113) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE)<1:
                break
            if not frames:
                continue
            if key == 32:
                paused, follow = not paused, False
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
