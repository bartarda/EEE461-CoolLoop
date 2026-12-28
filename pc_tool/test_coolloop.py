"""PC aracının kartsız testleri:  python -m unittest test_coolloop   (pc_tool klasöründe)

Linux'ta tests/build/board derlenmişse (make -C ../tests board) araç ayrıca firmware'in
gerçek C kodunu çalıştıran sanal karta bağlanır ve komutların hepsi uçtan uca denenir.
"""
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

import coolloop as c

BOARD = Path(__file__).resolve().parent.parent / "tests" / "build" / "board"


class Protocol(unittest.TestCase):
    def test_crc_check_value(self):
        self.assertEqual(c.crc16(b"123456789"), 0x29B1)

    def test_decoder_survives_garbage(self):
        good = c.build_frame(1, 5, bytes(14))
        bad = bytearray(good)
        bad[7] ^= 0x10
        dec, out = c.Decoder(), []
        stream = b"SYSCLK = 84000000 Hz\r\n" + good + b"\xa5\xff\x01" + bytes(bad) + good + good[:9]
        for i in range(0, len(stream), 3):                      # parça parça gelsin
            out += dec.feed(stream[i:i + 3])
        self.assertEqual(out[0], ("text", "SYSCLK = 84000000 Hz"))
        self.assertEqual([x[0] for x in out].count("frame"), 2)
        self.assertGreaterEqual(dec.crc_errors, 1)

    def test_telemetry_fields(self):
        r = c.unpack_telemetry(struct.pack("<BBhBBHHHH", 2, 4, 2345, 61, 0b11010, 900, 905, 415, 3301))
        self.assertEqual((r["state"], r["temp_c"], r["t_on_c"], r["duty_pct"]), ("MANUAL", 23.45, 30.5, 41.5))
        self.assertIsNone(r["target_rpm"])                      # sabit duty bayrağı
        self.assertTrue(r["lcd_ok"] and r["watchdog_boot"])

    def test_probe(self):
        r = c.unpack_probe(struct.pack("<IIIII", 1000, 3360000, 3359, 3361, 1680000))
        self.assertAlmostEqual(r["freq_hz"], 25000)
        self.assertAlmostEqual(r["duty_pct"], 50)
        self.assertEqual(c.unpack_probe(bytes(20)), {"n": 0})

    def test_health(self):
        raw = struct.pack("<HHhhBBHHhhBB", 12100, 623, 3412, 2805, 6, 0b1011, 663, 540, 452, 72, 100, 1)
        h = c.unpack_health(raw)
        self.assertEqual((h["supply_v"], h["fan_ma"], h["chip_c"], h["diagnosis"]), (12.1, 62.3, 34.12, "AIRFLOW"))
        self.assertEqual((h["duty_dev"], h["ma_dev"], h["learn_result"], h["learned"]), (4.52, 7.2, "learned", True))
        self.assertIsNone(c.unpack_health(raw[:9] + b"\x02" + raw[10:])["supply_v"])          # akım modülü yok
        self.assertIn("12.10 V", c.fan_line(h))

    def test_curve_parts(self):
        link = c.Link()
        link.add_curve_part(struct.pack("<B8B8H", 0, 15, 20, 30, 40, 50, 60, 80, 100, 335, 485, 770, 975, 1183, 1390, 1740, 2030))
        self.assertFalse(link.curve_ready.is_set())
        link.add_curve_part(struct.pack("<B8HB4H", 1, *range(80, 960, 110), 1, 70, 130, 30, 120))
        self.assertTrue(link.curve_ready.is_set())
        self.assertEqual((link.curve["rpm"][7], link.curve["ma"][0], link.curve["start_pct"], link.curve["tol_duty"]), (2030, 8.0, 13.0, 3.0))

    def test_headline(self):
        r = {"state": "FAULT", "measured_rpm": 0, "target_rpm": 2100, "temp_c": 31.0, "t_on_c": 30.0, "faults": 4, "diagnosis": "TACH WIRE"}
        self.assertIn("TACH WIRE (fan turns, speed wire broken)", c.headline(r)[0])
        self.assertIn("alarm 1.1 s after the last fan pulse", c.headline(r, 1.09)[0])
        self.assertNotIn("alarm", c.headline(dict(r, faults=1), 1.09)[0])
        self.assertIn("SENSOR, FAN", c.headline(dict(r, faults=5, diagnosis=None))[0])
        self.assertIn("WARNING: AIRFLOW", c.headline(dict(r, state="AUTO", faults=0, diagnosis="AIRFLOW"))[0])
        self.assertNotIn("\n", c.headline(dict(r, state="AUTO", faults=0, diagnosis="OK"))[0])


class Analysis(unittest.TestCase):
    def test_step(self):
        t = [i / 10 for i in range(121)]
        n = [600 + 900 * (1 - 2.718281828 ** (-x / 1.5)) for x in t]
        r = c.analyse_step(t, n, 600, 1500)
        self.assertAlmostEqual(r["settle_s"], 4.5, delta=0.11)  # 1.5 * ln(900/45)
        self.assertEqual(r["overshoot_pct"], 0)
        self.assertLess(r["error_pct"], 0.2)
        self.assertIsNone(c.analyse_step(t, [600] * 121, 600, 1500)["settle_s"])

    def test_text_line(self):
        r = c.parse("d=65 rpm=1503 st=MANUAL  T=39.78 Ton=30.5 n*=1500 flt=0x00 alm=0")
        self.assertEqual((r["duty_pct"], r["measured_rpm"], r["t_on_c"], r["target_rpm"]), (65, 1503, 30.5, 1500))

    def test_csv_round_trip(self):
        folder = Path(tempfile.mkdtemp())
        rec = c.Recorder(folder, 30)
        for i in range(30):
            rec.add(c.unpack_telemetry(struct.pack("<BBhBBHHHH", 2, 0, 2400, 60, 8 if i > 20 else 0, 600, 600 + i, 245, 3300)), i / 10)
        rec.close()
        rows = c.load_rows(rec.csv_path)
        self.assertEqual(len(rows), 30)
        self.assertEqual((rows[5]["target_rpm"], rows[25]["target_rpm"], rows[29]["measured_rpm"]), (600, None, 629))
        shutil.rmtree(folder)


class BoardCase(unittest.TestCase):
    """Sanal kartı başlatır, PC aracını ona bağlar."""
    bad_packets = 0

    def setUp(self):
        if not (sys.platform == "linux" and BOARD.exists()):
            self.skipTest("sanal kart derlenmemiş")
        self.board = subprocess.Popen([str(BOARD), str(self.bad_packets)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        port = self.board.stdout.readline().strip()
        self.folder = Path(tempfile.mkdtemp())
        self.rec, self.link, self.stop = c.Recorder(self.folder, 60), c.Link(), threading.Event()
        self.link.quiet = True
        self.thread = threading.Thread(target=c.read_serial, args=(port, self.rec, self.link, self.stop), daemon=True)
        self.thread.start()
        self.assertTrue(self.until(lambda r: r["state"] == "STANDBY", 8))

    def tearDown(self):
        self.stop.set()
        self.thread.join(timeout=2)
        self.rec.close()
        self.board.kill()
        self.board.wait()
        self.board.stdin.close()
        self.board.stdout.close()
        shutil.rmtree(self.folder)

    def until(self, cond, timeout=5, hold=1):
        return c.wait_until(self.rec, cond, timeout, self.stop, hold)

    def world(self, text):
        self.board.stdin.write(text + "\n")
        self.board.stdin.flush()


class WithVirtualBoard(BoardCase):
    def test_commands(self):
        link = self.link
        self.assertFalse(link.rpm(900))                         # STANDBY'da reddedilir
        self.assertTrue(link.mode(1) and link.rpm(900))
        self.assertTrue(self.until(lambda r: r["state"] == "MANUAL" and r["target_rpm"] == 900))
        self.assertFalse(link.rpm(3000))
        self.assertTrue(link.t_on(28.5))
        self.assertTrue(self.until(lambda r: r["t_on_c"] == 28.5))
        self.assertFalse(link.t_on(28.3) or link.t_on(41))
        self.assertTrue(link.gains(0.1, 0.05))
        self.assertFalse(link.command("unknown", 0x33))
        self.assertTrue(link.duty(50))
        self.assertTrue(self.until(lambda r: r["duty_pct"] == 50 and r["target_rpm"] is None))
        self.assertTrue(link.duty(None))
        self.assertTrue(self.until(lambda r: abs(r["measured_rpm"] - 900) < 27, 15, hold=20))
        self.assertTrue(link.mode(0))
        self.assertTrue(self.until(lambda r: r["state"] == "STANDBY"))
        d = self.rec.last_diag()
        self.assertEqual((d["lcd_hz"], d["missed"], d["rejected"], self.rec.lost), (5, 0, 0, 0))
        self.assertEqual(link.probe(100)["n"], 0)               # A1 boş

    def test_step_and_watchdog(self):
        save = threading.Event()
        c.auto_step_test(self.link, self.rec, self.stop, save)
        self.assertTrue(save.is_set(), self.link.message)
        self.assertIn("600 to 1500", self.rec.step_text)
        self.rec.step_text = ""
        seconds, cause = c.watchdog_test(self.link, self.rec, self.stop)
        self.assertLess(seconds, 6)
        self.assertEqual((cause, self.rec.boots, self.rec.lost), ("watchdog", 1, 0))
        self.assertEqual(self.rec.step_text, "")                # açılıştaki fan testi basamak sayılmaz


class WithNoisyLine(BoardCase):
    bad_packets = 3

    def test_corrupted_packets(self):
        """Karttan gelen paketlerin %3'ü bozuk: hiçbir bozuk satır kaydedilmez, komutlar yine geçer."""
        for i in range(40):
            self.assertTrue(self.link.t_on(25 + i % 30 / 2))
        time.sleep(3)
        rows, _, _ = self.rec.snapshot()
        self.assertTrue(all(r["state"] in c.STATES and abs(r["temp_c"] - 24) < 0.05 for r in rows))
        self.assertGreater(self.rec.lost, 0)


if __name__ == "__main__":
    unittest.main()
