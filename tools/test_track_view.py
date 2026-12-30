"""Offline protocol tests. No serial port or GUI is opened."""
import binascii
import csv
import io
import struct
import tempfile
import threading
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np

if __package__:
    from . import track_view as tv
else:
    import track_view as tv


def packet(mode=0, extra=b"", *, n=0, reason=0, frame=100, tick=123):
    data = [0.] * 17
    data[5], data[9] = n, reason
    payload = bytearray(tv.HEADER.pack(b"TC01", 0, frame, 2*frame & 0xffffffff, tick, mode, 255, 255, *data))
    payload.extend(bytes((90, 30)) * n)
    payload.extend(extra)
    if mode & 1:
        payload.extend(b"\x01" + bytes(2819))
    else:
        payload.extend(bytes((1, 0, 0)) + bytes(119))
    struct.pack_into("<H", payload, 4, len(payload) + 2)
    payload.extend(struct.pack("<H", binascii.crc_hqx(payload, 65535)))
    return bytes(payload)


class ViewerTests(unittest.TestCase):
    def test_guard_keeps_first_received_cause_and_current_points(self):
        def wire(fid, reason, state=10):
            return packet(0x20, tv.ROUTE.pack(state, 39, 0, 1, 100, 500),
                          n=24, frame=fid, reason=reason)
        raw = wire(2071, 1) + wire(2155, 5) + wire(2, 5) + wire(3, 0, 1) + wire(7, 4)
        frames = [f for _, f in tv.Stream().feed(raw)]
        self.assertEqual([f[7].guard for f in frames],
                         [(0, 2071, 1), (0, 2071, 1), (1, 2, 5), None, (1, 7, 4)])
        with patch.object(tv.cv2, "putText") as put:
            tv.draw(frames[1], "REPLAY", "")
        labels = " ".join(c.args[1] for c in put.call_args_list)
        self.assertIn("STOP LATCHED", labels)
        self.assertIn("Latched cause   NO LINE", labels)
        self.assertIn("First RX lock   #2071", labels)
        self.assertIn("24 white points", labels)
        self.assertNotIn("STOP   OK", labels)

    def test_terminal_guard_keeps_packet_shape_and_legacy_causes(self):
        for visit, flags, reason, cause in (
                (45, 1, 4, "EXIT LOST"), (45, 65, 4, "TIP TIME"),
                (45, 129, 4, "TIP DIST"), (45, 193, 4, "TIP POSE"),
                (44, 193, 4, "EXIT LOST"), (45, 193, 9, "INVALID")):
            raw = packet(0x20, tv.ROUTE.pack(10, visit, 28, flags, 1341, 20), reason=reason)
            [(_, frame)] = tv.Stream().feed(raw)
            self.assertEqual(tv.csv_row(frame, 0)[tv.CSV_FIELDS.index("route_flags")], flags)
            with patch.object(tv.cv2, "putText") as put:
                tv.draw(frame, "REPLAY", "")
            self.assertIn("Latched cause   " + cause, [c.args[1] for c in put.call_args_list])

    def test_timing_after_route_and_jump(self):
        times = (123, 65535, 4711, 98)
        block = struct.pack("<HHHH", *times)
        jump = bytes((0, 8, 0, 75, 0))
        route = tv.ROUTE.pack(4, 39, 19, 63, 243, 30)
        for mode, body in ((0x10, b""), (0x90, jump), (0x30, route), (0xb0, jump + route)):
            for bit in (0, 1):
                data = packet(mode | bit, body + block, n=24)
                [(raw, f)] = tv.Stream().feed(data)
                self.assertEqual(data, raw)
                self.assertEqual(f[7].timing, times)
                self.assertEqual(f[7].timing.control_us, 98)
                self.assertEqual(tv.csv_row(f, 0)[-4:], list(times))
                self.assertEqual(tv.CSV_FIELDS[-4:], ["detect_us", "route_us", "work_us", "control_us"])
                if mode & 0x20:
                    self.assertEqual(f[7].route.flags, 63)
                self.assertEqual(np.count_nonzero(f[-1]), 1)
                self.assertEqual(tv.draw(f, "LIVE REC", "").shape, (596, 1090, 3))

    def test_saturated_panel_leaves_all_camera_pixels_untouched(self):
        route = tv.ROUTE.pack(5, 41, 255, 63, 65535, 65535)
        f = tv.decode(packet(0x30, route + b"\xff"*8))
        f[7].relative_ms = 918.25
        image = tv.draw(f, tv.live_title(2., 14.3, 5), "RX 0 fps")
        expected = np.repeat(np.repeat(f[-1], 4, axis=0), 4, axis=1)
        for channel in range(3):
            np.testing.assert_array_equal(image[52:532, 16:768, channel], expected)

    def test_relative_arrival_wrap_and_reboot(self):
        meter = tv.RelativeArrival()
        self.assertEqual(meter.update(0, 0xfff00000, 20.), 0.)
        t = (0xfff00000 + 4_000_000) & 0xffffffff
        self.assertAlmostEqual(meter.update(0, t, 20.444), 404.)
        self.assertAlmostEqual(meter.update(0, t+4_000_000, 20.464), 384.)
        self.assertEqual(meter.update(1, 123, 23.), 0.)
        self.assertEqual(meter.update(1, 123+4_000_000, 23.020), 0.)
        self.assertAlmostEqual(meter.update(1, 123+8_000_000, 23.080), 20.)
        self.assertEqual(meter.update(1, 123, 55.), 0.)
        self.assertIn("NO DATA", tv.live_title(100, 100.444, 0))

    def test_replay_uses_only_matching_sidecar(self):
        frames = [(packet(frame=1739, tick=1), False, 0, 0, None),
                  (packet(frame=1741, tick=4_000_001), False, 0, 0, None)]
        with tempfile.TemporaryDirectory() as d:
            source = Path(d)/"run.tc01"
            csv_file = Path(d)/"data.csv"
            self.assertIsNone(tv.replay_arrivals(source, frames))
            data = ("frame_id,edge,stm_tick,rx_time\n1739,3478,1,20.000\n"
                    "1741,3482,4000001,20.444\n")
            csv_file.write_text(data)
            self.assertAlmostEqual(tv.replay_arrivals(source, frames)[1], 404.)
            for wrong in ("", data.replace("1741", "1740"), data.replace("20.444", "nan"),
                          data+"1742,3484,6000001,20.5\n"):
                csv_file.write_text(wrong)
                self.assertIsNone(tv.replay_arrivals(source, frames))

    def test_batch_publishes_only_last_frame_but_records_all(self):
        done = threading.Event()
        frames = [987, 989, 991, 993]
        data = b"".join(packet(frame=i) for i in frames)
        class Port:
            in_waiting = len(data)
            def read(self, size):
                done.set()
                return data

        raw, rows = io.BytesIO(), io.StringIO()
        seen, published = [], []
        def accept(packet, frame, arrival):
            seen.append(frame[0])
            return frame[0]
        tv.capture(Port(), tv.Stream(), done, accept, raw, rows, published.append)
        self.assertEqual(seen, frames)
        self.assertEqual(published, [frames[-1]])
        self.assertEqual(raw.getvalue(), data)
        self.assertEqual(len(rows.getvalue().splitlines()), 1+len(frames))

    def test_empty_driver_queue_waits_in_blocks_without_crossing_frame_boundary(self):
        done = threading.Event()
        wire = packet(frame=1) + packet(frame=2, mode=1)
        sizes, received = [], []
        class Port(io.BytesIO):
            in_waiting = 0
            def read(self, size):
                sizes.append(size)
                result = super().read(size)
                if self.tell() == len(wire):
                    done.set()
                return result
        port = Port(wire)
        tv.capture(port, tv.Stream(), done, lambda *_: received.append(port.tell()),
                   io.BytesIO(), io.StringIO())
        self.assertEqual(received, [len(packet(frame=1)), len(wire)])
        self.assertLess(len(sizes), 20)
        self.assertLessEqual(max(sizes), 256)

    def test_first_complete_packet_after_truncated_reboot_is_immediately_visible(self):
        st = tv.Stream()
        old = packet(frame=1483)
        truncated = packet(mode=1, frame=1484)[:93]
        new = packet(frame=2)
        self.assertEqual([f[0] for _, f in st.feed(old + truncated + new[:-1])], [1483])
        self.assertEqual([f[0] for _, f in st.feed(new[-1:])], [2])
        self.assertEqual((st.bad, st.resets, st.missing), (1, 1, 0))
        self.assertFalse(st.buf)

    def test_restart_no_spurious_loss_or_stale_live_frame(self):
        st = tv.Stream()
        frames = [f[0] for _, f in st.feed(b"".join(
            packet(frame=i) for i in (1483, 2, 3, 5)))]
        self.assertEqual(frames, [1483, 2, 3, 5])
        self.assertEqual((st.resets, st.missing, st.skipped), (1, 1, 0))
        self.assertIn("NO DATA 2.3s", tv.live_title(100, 102.315, 0))
        self.assertIn("LIVE REC   RUN 2", tv.live_title(108, 108.01, st.resets))
        st = tv.Stream()
        list(st.feed(packet(frame=0xffffffff) + packet(frame=0)))
        self.assertEqual((st.resets, st.missing, st.skipped), (0, 0, 0))

    def test_slow_disk_never_blocks_live_and_exit_drains_queue(self):
        done = threading.Event()
        blocked = threading.Event()
        received_all = threading.Event()
        frames = [1100, 1101, 1483, 2, 3]
        packets = [packet(frame=i) for i in frames]
        wire = b"".join(packets)
        seen = []

        class SlowFile(io.BytesIO):
            def write(self, data):
                blocked.set()
                if not received_all.wait(2):
                    raise TimeoutError("serial read blocked behind disk write")
                return super().write(data)

        class Port(io.BytesIO):
            @property
            def in_waiting(self):
                if self.tell() == len(packets[0]):
                    if not blocked.wait(2):
                        raise TimeoutError("disk thread never started")
                return len(packets[0]) if self.tell() == 0 else 17

            def read(self, size):
                data = super().read(size)
                if self.tell() == len(wire):
                    done.set()
                return data

        def add(raw, frame, arrival):
            seen.append(frame[0])
            if len(seen) == len(frames):
                received_all.set()

        raw, rows = SlowFile(), io.StringIO()
        tv.capture(Port(wire), tv.Stream(), done, add, raw, rows)
        self.assertEqual(seen, frames)
        self.assertEqual(raw.getvalue(), wire)
        rows.seek(0)
        self.assertEqual([int(r["frame_id"]) for r in csv.DictReader(rows)], frames)

    def test_recording_failure_is_reported(self):
        done = threading.Event()

        class FailingFile(io.BytesIO):
            def write(self, data):
                raise OSError("disk full")

        class Port:
            in_waiting = 1
            def read(self, size):
                done.set()
                return packet()

        with self.assertRaisesRegex(OSError, "disk full"):
            tv.capture(Port(), tv.Stream(), done, lambda *_: None, FailingFile(), io.StringIO())

    def test_line_recovery_flag_and_all_other_indicators(self):
        f = tv.decode(packet(0x20, tv.ROUTE.pack(1, 3, 2, 63, 243, 30)))
        self.assertEqual(tv.csv_row(f, 0)[tv.CSV_FIELDS.index("route_flags")], 63)
        image = tv.draw(f, "TEST", "")
        for x in tv.FLAG_X:
            self.assertGreater(int(image[584, x+6, 1]), 150)

    def test_no_extensions_or_legacy_reason(self):
        for reason in (0, 11, 12):
            f = tv.decode(packet(reason=reason))
            self.assertEqual(len(f), 9)
            self.assertEqual(len(f[7]), 5)
            self.assertIsNone(f[7].route)
            self.assertIsNone(f[7].timing)
            self.assertEqual(tv.csv_row(f, 0)[-16:], [None] * 16)

    def test_route_jump_and_both_image_encodings(self):
        # 0x80 jump fields precede the new route block.
        jump = bytes((0, 8, 0, 75, 0))
        route = bytes((8, 45, 3, 11, 0x31, 0x05, 0x05, 0x01))
        for mode, body in [(0x20, route), (0xA0, jump + route)]:
            for bit in (0, 1):
                wire = packet(mode | bit, body, n=1)
                [(raw, f)] = tv.Stream().feed(wire)
                self.assertEqual(raw, wire)
                self.assertEqual(f[7].route, (8, 45, 3, 11, 1329, 261))
                self.assertEqual(f[7][1], 8 if mode & 0x80 else 0)
                self.assertEqual(f[-1][0, 0], 255)
                self.assertEqual(np.count_nonzero(f[-1]), 1)
                row = tv.csv_row(f, 1.0)
                self.assertEqual(len(row), len(tv.CSV_FIELDS))
                self.assertEqual(row[-10:-4], [8, 45, 3, 11, 1329, 261])
                self.assertEqual(row[-4:], [None] * 4)
                self.assertEqual(tv.draw(f, "TEST", "").shape, (596, 1090, 3))

    def test_old_map_points(self):
        f = tv.decode(packet(0x40, bytes((2, 24, 9, 80, 0x89, 0x03, 100, 1, 80, 40))))
        self.assertIsNone(f[7].route)
        self.assertEqual(tv.csv_row(f, 0)[-16:-10], [2, 24, 9, 80, 905, 100])
        self.assertEqual(f[7].legacy_map[-1].tolist(), [[80, 40]])
        tv.draw(f, "REPLAY", "")

    def test_fragmented_large_frame_and_recovery(self):
        memory = bytes((1, 2, 24, 60, 24)) + bytes((47, 13))*24
        route = bytes((10, 45, 255, 15, 255, 255, 255, 255))
        good = packet(0xB1, memory + route + tv.TIMING.pack(0, 400, 810, 50), n=24)
        corrupt = good[:-1] + bytes((good[-1] ^ 0xff,))
        self.assertEqual(len(good), 3028)
        raw = b"noise" + corrupt + packet(0x20, bytes((1, 47)) + bytes(6)) + good
        st = tv.Stream()
        rows = [f for i in range(0, len(raw), 7) for _, f in st.feed(raw[i:i+7])]
        self.assertEqual(len(rows), 1)
        self.assertEqual(st.bad, 2)
        self.assertEqual(rows[0][7].route.age_ms, 65535)
        self.assertEqual(rows[0][7].timing, (0, 400, 810, 50))
        self.assertEqual(rows[0][7][4].shape, (24, 2))
        self.assertFalse(st.buf)


if __name__ == "__main__":
    unittest.main()
