"""CoolLoop PC tool: live plot, CSV log, commands, fault diagnosis, fan learning, step and watchdog tests.

Kurulum :  python -m pip install -r requirements.txt
Çalıştır:  python coolloop.py              (kartı kendisi bulur)
           python coolloop.py --port COM5  (portu elle seç)
           python coolloop.py --list       (portları göster)
           python coolloop.py --replay logs/coolloop_....csv   (kartsız, kayıttan)
Pencerede:  alttaki düğmeler karta komut gönderir.
            P = grafiği PNG olarak kaydet,  Q = çık
"""
import argparse
import csv
import queue
import re
import struct
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import serial
from serial.tools import list_ports

BAUD = 115200
ST_VID = 0x0483                 # ST-LINK'in USB üretici numarası
STEP_MIN_RPM = 200              # hedef bundan çok değişirse basamak say
STEP_RECORD_S = 12.0            # basamaktan sonra incelenecek süre
BAND = 0.03                     # ±%3 oturma bandı
FIELDS = ["time_s", "state", "temp_c", "t_on_c", "target_rpm",
          "measured_rpm", "duty_pct", "faults", "vdda_mv",
          "diagnosis", "supply_v", "fan_ma", "duty_dev", "ma_dev", "chip_c", "backup"]
DIAG_FIELDS = ["time_s", "ticks", "missed", "reset", "lcd_hz", "period_min_us", "period_max_us", "loop_max_ms",
               "cpu_pct", "ui_latency_ms", "a0_mv", "ripple_mv", "spread_c", "rejected", "detect_ms", "fw"]

# Paket: 0xA5 | LEN | TYPE | SEQ | payload | CRC-16/CCITT-FALSE (LEN..payload), little-endian
SOF, MAX_PAYLOAD = 0xA5, 32
MSG_TELEMETRY, MSG_DIAG, MSG_PROBE, MSG_HEALTH, MSG_CURVE, MSG_ACK = 0x01, 0x02, 0x03, 0x04, 0x05, 0x7F
CMD_SET_MODE, CMD_SET_RPM, CMD_SET_TON, CMD_SET_GAINS = 0x10, 0x11, 0x12, 0x13
CMD_TEST_HANG, CMD_OPEN_LOOP, CMD_PROBE, CMD_LEARN, CMD_AIRFLOW = 0x14, 0x15, 0x16, 0x17, 0x18
TELEMETRY = struct.Struct("<BBhBBHHHH")
DIAG = struct.Struct("<IHBBhhHHHHHHHHH")
PROBE = struct.Struct("<IIIII")
HEALTH = struct.Struct("<HHhhBBHHhhBB")
CURVE_1, CURVE_2 = struct.Struct("<B8B8H"), struct.Struct("<B8HB4H")
PROBE_HZ = 84e6                 # TIM5 saati
STATES = ["INIT", "AUTO", "MANUAL", "STANDBY", "FAULT", "LEARN"]
# Arıza nedenleri: karttaki diag_t sırasıyla (LCD'deki kısa ad, penceredeki açıklama)
DIAGNOSES = [("OK", ""), ("NO 12V", "no 12 V supply"), ("NO FAN", "fan not connected"),
             ("TACH WIRE", "fan turns, speed wire broken"), ("JAMMED", "fan is jammed"),
             ("FAN", "fan not turning"), ("AIRFLOW", "airflow blocked")]
DIAG_TEXT = dict(DIAGNOSES)
LEARN_RESULTS = ["", "learned", "fan did not spin", "speed does not follow PWM", "stopped"]
FAULTS = ((1, "SENSOR"), (2, "OVERTEMP"), (4, "FAN"))
RESETS = ["other", "power-on", "reset button", "software", "watchdog"]
ACK_TEXT = {0: "OK", 1: "bad length", 2: "value out of range", 3: "not allowed in this state", 4: "unknown command"}
ACK_TIMEOUT_S, RETRIES = 0.3, 3

LINE = re.compile(
    r"d=(?P<d>\d+) rpm=(?P<rpm>\d+) st=(?P<st>\w+)\s+T=(?P<t>-?[\d.]+) "
    r"Ton=(?P<ton>[\d.]+) n\*=(?P<ref>\d+) flt=0x(?P<flt>[0-9A-Fa-f]{2})")


# ---------------------------------------------------------------- Protokol
def crc16(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def build_frame(kind, seq, payload=b""):
    body = bytes([len(payload), kind, seq]) + payload
    return bytes([SOF]) + body + struct.pack("<H", crc16(body))


def unpack_telemetry(p):
    state, faults, temp, ton, flags, ref, rpm, duty, vdda = TELEMETRY.unpack(p)
    return {"state": STATES[state] if state < len(STATES) else "?", "temp_c": temp / 100,
            "t_on_c": ton / 2, "target_rpm": None if flags & 8 else ref,      # sabit duty: hedef hız yok
            "measured_rpm": rpm, "duty_pct": duty / 10, "faults": faults, "vdda_mv": vdda,
            "lcd_ok": not flags & 4, "open_loop": bool(flags & 8), "watchdog_boot": bool(flags & 16),
            "backup": bool(flags & 32)}


def unpack_diag(p):
    v = DIAG.unpack(p)
    return {"ticks": v[0], "missed": v[1], "reset": RESETS[v[2]] if v[2] < len(RESETS) else "?", "lcd_hz": v[3],
            "period_min_us": 100000 + v[4], "period_max_us": 100000 + v[5], "loop_max_ms": v[6] / 1000,
            "cpu_pct": v[7] / 10, "ui_latency_ms": v[8] / 10, "a0_mv": v[9] / 10, "ripple_mv": v[10] / 10,
            "spread_c": v[11] / 100, "rejected": v[12], "detect_ms": v[13], "fw": f"{v[14] >> 8}.{v[14] & 255}"}


def unpack_probe(p):
    """A1'deki sinyal: frekans, 1'de kalma oranı ve periyodun en küçük/en büyük değeri."""
    n, total, low, high, on = PROBE.unpack(p)
    if not n:
        return {"n": 0}
    return {"n": n, "freq_hz": PROBE_HZ * n / total, "duty_pct": 100 * on / total, "high_us": on / n / 84,
            "min_us": low / 84, "max_us": high / 84}


def unpack_health(p):
    v = HEALTH.unpack(p)
    return {"supply_v": v[0] / 1000 if v[5] & 1 else None, "fan_ma": v[1] / 10 if v[5] & 1 else None,
            "chip_c": v[2] / 100, "backup_c": v[3] / 100, "diagnosis": DIAGNOSES[v[4]][0] if v[4] < len(DIAGNOSES) else "?",
            "learned": bool(v[5] & 2), "steady": bool(v[5] & 8), "backup_ready": bool(v[5] & 16), "learning": bool(v[5] & 32),
            "duty_want": v[6] / 10, "ma_want": v[7] / 10, "duty_dev": v[8] / 100, "ma_dev": v[9] / 10,
            "learn_pct": v[10], "learn_result": LEARN_RESULTS[v[11]] if v[11] < len(LEARN_RESULTS) else "?"}


class Decoder:
    """Byte akışını paketlere ve (açılıştaki) metin satırlarına ayırır."""

    def __init__(self):
        self.buf = bytearray()
        self.text = bytearray()
        self.crc_errors = 0

    def feed(self, data):
        self.buf += data
        out = []
        while self.buf:
            if self.buf[0] != SOF:
                ch = self.buf.pop(0)
                if ch == 10:
                    out.append(("text", self.text.decode("ascii", "ignore").strip()))
                    self.text.clear()
                elif len(self.text) < 200:
                    self.text.append(ch)
                continue
            if len(self.buf) < 2:
                break
            size = self.buf[1] + 6
            if self.buf[1] > MAX_PAYLOAD:
                self.buf.pop(0)
                continue
            if len(self.buf) < size:
                break
            body, crc = bytes(self.buf[1:size - 2]), struct.unpack("<H", self.buf[size - 2:size])[0]
            if crc != crc16(body):
                self.crc_errors += 1
                self.buf.pop(0)
                continue
            del self.buf[:size]
            self.text.clear()
            out.append(("frame", body[1], body[2], body[3:]))
        return out


class Link:
    """Karta komut gönderir, ACK bekler, gelmezse aynı SEQ ile tekrarlar."""

    def __init__(self):
        self.ser = None
        self.seq = 0
        self.acks = queue.Queue()
        self.probes = queue.Queue()
        self.curve = {}                 # karttaki fan eğrisi
        self.curve_ready = threading.Event()
        self.lock = threading.Lock()
        self.message = ""
        self.quiet = False
        self.binary = False             # kart paket gönderiyor mu

    def command(self, name, kind, payload=b""):
        with self.lock:
            ser = self.ser
            if ser is None or not self.binary:
                return self._say(f"{name}: " + ("no connection" if ser is None else "firmware has no packet protocol"), False)
            self.seq = (self.seq + 1) & 0xFF
            while not self.acks.empty():
                self.acks.get_nowait()
            for _ in range(RETRIES):
                if not self.write(build_frame(kind, self.seq, payload)):
                    return self._say(f"{name}: no connection", False)
                end = time.monotonic() + ACK_TIMEOUT_S
                while (left := end - time.monotonic()) > 0:
                    try:
                        ack = self.acks.get(timeout=left)
                    except queue.Empty:
                        break
                    if ack[:2] == (kind, self.seq):
                        return self._say(f"{name}: {ACK_TEXT.get(ack[2], ack[2])}", ack[2] == 0)
            return self._say(f"{name}: no answer", False)

    def write(self, data):
        try:
            self.ser.write(data)
            return True
        except (serial.SerialException, OSError, AttributeError):
            return False

    def _say(self, text, ok):
        self.message = text
        if not self.quiet:
            print("komut:", text)
        return ok

    def mode(self, manual):
        return self.command("Manual" if manual else "Auto", CMD_SET_MODE, bytes([manual]))

    def rpm(self, value):
        return self.command(f"Target {value} rpm", CMD_SET_RPM, struct.pack("<H", value))

    def t_on(self, value):
        return self.command(f"T_on {value:g} °C", CMD_SET_TON, struct.pack("<H", round(value * 10)))

    def gains(self, kp, ki):
        return self.command(f"Gains Kp {kp:g}, Ki {ki:g}", CMD_SET_GAINS,
                            struct.pack("<HH", round(kp * 1000), round(ki * 1000)))

    def duty(self, pct):
        """Sabit duty (yalnız MANUAL); None = PI'ye dön."""
        name = "Closed loop" if pct is None else f"Fixed duty {pct:g} %"
        return self.command(name, CMD_OPEN_LOOP, struct.pack("<H", 0xFFFF if pct is None else round(pct * 10)))

    def hang(self):
        return self.command("Watchdog test", CMD_TEST_HANG)

    def learn(self, on=True):
        """Takılı fanı öğrenmeyi başlatır (yaklaşık 1 dakika) ya da durdurur."""
        self.curve_ready.clear()
        return self.command("Learn fan" if on else "Stop learning", CMD_LEARN, bytes([on]))

    def forget_curve(self):
        return self.command("Default fan table", CMD_LEARN, bytes([3]))

    def get_curve(self):
        """Karttaki eğri: points = [(duty %, rpm, mA)], start/stop %, uyarı sınırları."""
        self.curve_ready.clear()
        if self.command("Read fan curve", CMD_LEARN, bytes([2])) and self.curve_ready.wait(1.0):
            return self.curve
        return None

    def add_curve_part(self, p):
        if p[0] == 0 and len(p) == CURVE_1.size:
            v = CURVE_1.unpack(p)
            self.curve = {"duty": v[1:9], "rpm": v[9:17]}
        elif p[0] == 1 and len(p) == CURVE_2.size and "rpm" in self.curve:
            v = CURVE_2.unpack(p)
            self.curve |= {"ma": [x / 10 for x in v[1:9]], "learned": bool(v[9]), "stop_pct": v[10] / 10,
                           "start_pct": v[11] / 10, "tol_duty": v[12] / 10, "tol_ma": v[13] / 10}
            self.curve_ready.set()

    def airflow_limits(self, duty_points, ma_pct):
        """Hava yolu uyarısının sınırları: duty farkı (puan) ve akım farkı (%). Kartta kalıcıdır."""
        return self.command(f"Airflow limits {duty_points:g} points, {ma_pct:g} %", CMD_AIRFLOW,
                            struct.pack("<HH", round(duty_points * 10), round(ma_pct * 10)))

    def probe(self, window_ms, slow=False):
        """A1'e takılı sinyali ölçer. slow: tach gibi yavaş ve parazitli hatlar için 3 µs süzgeç."""
        while not self.probes.empty():
            self.probes.get_nowait()
        if not self.command(f"Measure A1 for {window_ms} ms", CMD_PROBE, struct.pack("<BH", 15 if slow else 2, window_ms)):
            return None
        try:
            return self.probes.get(timeout=window_ms / 1000 + 2)
        except queue.Empty:
            return None


# ---------------------------------------------------------------- Kayıt ve basamak analizi
def parse(line):
    """TELEMETRY_TEXT 1 iken gelen satırı sözlüğe çevirir; tanımadığı satırda None döner."""
    m = LINE.search(line)
    if not m:
        return None
    return {"state": m["st"], "temp_c": float(m["t"]), "t_on_c": float(m["ton"]),
            "target_rpm": int(m["ref"]), "measured_rpm": int(m["rpm"]),
            "duty_pct": int(m["d"]), "faults": int(m["flt"], 16)}


def analyse_step(t, rpm, start, goal, band=BAND):
    """Basamak cevabı. t: basamaktan beri geçen saniyeler."""
    outside = [i for i, n in enumerate(rpm) if abs(n - goal) > band * goal]
    if not outside:
        settle = 0.0
    elif outside[-1] == len(rpm) - 1:
        settle = None                                       # hiç oturmadı
    else:
        settle = t[outside[-1] + 1]
    past = max(rpm) - goal if goal > start else goal - min(rpm)
    tail = [n for ti, n in zip(t, rpm) if ti >= t[-1] - 2.0]
    mean = sum(tail) / len(tail)
    return {"settle_s": settle, "overshoot_pct": max(0.0, 100 * past / goal),
            "error_pct": 100 * abs(mean - goal) / goal, "mean_rpm": mean}


class Recorder:
    """Telemetriyi CSV'ye yazar, basamakları, kayıp paketleri ve yeniden başlamaları bulur."""

    def __init__(self, folder, window_s, name="coolloop"):
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = folder / f"{name}_{stamp}.csv"
        self.file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, FIELDS, extrasaction="ignore")
        self.writer.writeheader()
        self.diag_file = open(folder / f"{name}_{stamp}_diag.csv", "w", newline="", encoding="utf-8")
        self.diag_writer = csv.DictWriter(self.diag_file, DIAG_FIELDS)
        self.diag_writer.writeheader()
        self.lock = threading.Lock()
        self.rows = deque(maxlen=int(window_s * 20))
        self.diags = deque(maxlen=int(window_s * 2) + 10)
        self.health = {}                # son akım/teşhis paketi
        self.t0 = self.last_t = None
        self.count = 0
        self.lost = 0
        self.boots = 0                  # kayıt sırasında kaç kez yeniden başladı
        self.last_seq = None
        self.step_done = threading.Event()
        self.step = None
        self.step_text = ""
        self.last_step = None
        self.status = "Waiting for data..."

    def feed(self, line, now):
        row = parse(line)
        if row is not None:
            self.add(row, now)
        elif line.strip() and not line.startswith("d="):
            print("kart:", line.strip())

    def count_seq(self, seq):
        """Her karttan gelen pakette SEQ 1 artar; atlama = kayıp paket."""
        if self.last_seq is not None:
            self.lost += (seq - self.last_seq - 1) & 0xFF
        self.last_seq = seq

    def restarted(self):
        self.last_seq = None            # SEQ sıfırdan başlar, kayıp sayılmasın
        if self.count:
            self.boots += 1

    def add(self, row, now):
        if self.t0 is None:
            self.t0 = now
        row["time_s"] = round(now - self.t0, 3)
        for key in ("diagnosis", "supply_v", "fan_ma", "duty_dev", "ma_dev", "chip_c"):
            row.setdefault(key, self.health.get(key))       # 0.5 s'de bir gelir, arada son değer yazılır
        with self.lock:
            prev = self.rows[-1] if self.rows else None
            self.rows.append(row)
            self.count += 1
            self.last_t = row["time_s"]
            self.status = ""
            if not self.file.closed:
                self.writer.writerow(row)
                if self.count % 10 == 0:
                    self.file.flush()
            self._track_step(prev, row)

    def add_diag(self, d, now):
        d["time_s"] = round(now - self.t0, 3) if self.t0 is not None else 0.0
        with self.lock:
            self.diags.append(d)
            if not self.diag_file.closed:
                self.diag_writer.writerow(d)
                self.diag_file.flush()

    def _track_step(self, prev, row):
        steady = ("AUTO", "MANUAL")                         # açılış testi ve FAULT basamak sayılmaz
        if prev and prev["target_rpm"] and row["target_rpm"] \
                and abs(row["target_rpm"] - prev["target_rpm"]) >= STEP_MIN_RPM \
                and row["state"] in steady and prev["state"] in steady \
                and abs(prev["measured_rpm"] - prev["target_rpm"]) <= 0.1 * prev["target_rpm"]:   # önce oturmuş olmalı
            self.step = {"t0": row["time_s"], "start": prev["target_rpm"],
                         "goal": row["target_rpm"], "t": [], "n": []}
        s = self.step
        if s is None:
            return
        if row["target_rpm"] != s["goal"] or row["state"] == "FAULT":
            self.step = None                                # yarıda kesildi
            return
        s["t"].append(row["time_s"] - s["t0"])
        s["n"].append(row["measured_rpm"])
        if s["t"][-1] >= STEP_RECORD_S:
            r = analyse_step(s["t"], s["n"], s["start"], s["goal"])
            settle = "not settled" if r["settle_s"] is None else f"{r['settle_s']:.1f} s"
            self.step_text = (f"Step {s['start']} to {s['goal']} rpm: settling {settle}, "
                              f"overshoot {r['overshoot_pct']:.1f} %, final error {r['error_pct']:.1f} %")
            print(self.step_text)
            self.last_step = s
            self.step = None
            self.step_done.set()

    def snapshot(self):
        with self.lock:
            return list(self.rows), self.status, self.step_text

    def last(self, key, default=None):
        with self.lock:
            return self.rows[-1].get(key, default) if self.rows else default

    def last_diag(self):
        with self.lock:
            return self.diags[-1] if self.diags else None

    def close(self):
        with self.lock:
            self.file.close()
            self.diag_file.close()
        print(f"\n{self.count} satır kaydedildi: {self.csv_path.resolve()}")
        if self.last_seq is not None:
            print(f"Kayıp paket: {self.lost}   Yeniden başlama: {self.boots}")
        if self.count > 100:
            print(f"Ortalama satır aralığı (bilgisayar saatiyle): "
                  f"{1000 * self.last_t / (self.count - 1):.2f} ms")


# ---------------------------------------------------------------- Veri kaynakları
def find_port():
    ports = list(list_ports.comports())
    st = [p for p in ports if p.vid == ST_VID]
    if len(st) == 1:
        return st[0].device
    print("Kart bulunamadı." if not st else "Birden fazla ST-LINK var.")
    print("Portlar:", ", ".join(f"{p.device} ({p.description})" for p in ports) or "yok")
    sys.exit("USB'yi kontrol edin ya da portu elle verin: python coolloop.py --port COM5")


def read_serial(port, rec, link, stop):
    """Portu okur; kart çıkarılırsa geri gelmesini bekler."""
    warned = False
    while not stop.is_set():
        try:
            with serial.Serial(port, BAUD, timeout=0.5) as ser:
                print(f"{port} açıldı.")
                warned = False
                ser.reset_input_buffer()
                dec, link.ser, rec.last_seq = Decoder(), ser, None
                ticks = 0
                while not stop.is_set():
                    data = ser.read(max(1, ser.in_waiting))
                    now = time.perf_counter()
                    for item in dec.feed(data):
                        if item[0] == "text":
                            if "SYSCLK" in item[1]:         # açılış satırı: kart yeniden başladı
                                rec.restarted()
                                ticks = 0
                            rec.feed(item[1], now)
                            continue
                        _, kind, seq, payload = item
                        link.binary = True
                        rec.count_seq(seq)
                        if kind == MSG_TELEMETRY and len(payload) == TELEMETRY.size:
                            rec.add(unpack_telemetry(payload), now)
                        elif kind == MSG_DIAG and len(payload) == DIAG.size:
                            d = unpack_diag(payload)
                            if d["ticks"] < ticks:          # açılış satırı kaçmış
                                rec.restarted()
                            ticks = d["ticks"]
                            rec.add_diag(d, now)
                        elif kind == MSG_HEALTH and len(payload) == HEALTH.size:
                            rec.health = unpack_health(payload)
                        elif kind == MSG_CURVE and payload:
                            link.add_curve_part(payload)
                        elif kind == MSG_PROBE and len(payload) == PROBE.size:
                            link.probes.put(unpack_probe(payload))
                        elif kind == MSG_ACK and len(payload) == 3:
                            link.acks.put(tuple(payload))
        except (serial.SerialException, OSError) as e:
            link.ser = None
            rec.status = "Serial port not available"
            if not warned:
                print(f"{port} açılamadı ya da bağlantı koptu: {e}")
                print("PuTTY açıksa KAPATIN (portu aynı anda tek program kullanabilir), USB'yi kontrol edin.")
                warned = True
            stop.wait(1.0)


def load_rows(path):
    """Bu programın CSV'sini ya da PuTTY kaydını okur."""
    text = Path(path).read_text(encoding="utf-8", errors="ignore")
    if not text.startswith("time_s,"):
        return [dict(row, time_s=0.1 * i) for i, row in enumerate(filter(None, map(parse, text.splitlines())))]
    rows = []
    for r in csv.DictReader(text.splitlines()):
        rows.append({"time_s": float(r["time_s"]), "state": r["state"], "temp_c": float(r["temp_c"]),
                     "t_on_c": float(r["t_on_c"]), "target_rpm": int(r["target_rpm"]) if r["target_rpm"] else None,
                     "measured_rpm": int(r["measured_rpm"]), "duty_pct": float(r["duty_pct"]),
                     "faults": int(r["faults"]), "diagnosis": r.get("diagnosis") or None,
                     "backup": r.get("backup") == "True"})
        for key in ("supply_v", "fan_ma", "duty_dev", "ma_dev", "chip_c"):
            rows[-1][key] = float(r[key]) if r.get(key) else None
    return rows


def read_replay(path, rec, stop):
    """Kaydı gerçek hızında oynatır (kartsız deneme, demoda yedek)."""
    start = time.perf_counter()
    for row in load_rows(path):
        t = row["time_s"]
        if stop.wait(max(0.0, start + t - time.perf_counter())):
            return
        rec.add(row, start + t)


# ---------------------------------------------------------------- Otomatik testler
def wait_until(rec, condition, timeout, stop, hold=1):
    """condition(son satır) art arda `hold` satır doğru olana kadar bekler."""
    end, good, seen = time.monotonic() + timeout, 0, rec.count
    while time.monotonic() < end and not stop.is_set():
        if rec.count != seen:
            seen = rec.count
            rows, _, _ = rec.snapshot()
            good = good + 1 if condition(rows[-1]) else 0
            if good >= hold:
                return True
        stop.wait(0.02)
    return False


def auto_step_test(link, rec, stop, save, start=600, goal=1500):
    """MANUAL -> 600 rpm -> bekle -> 1500 rpm -> sonucu hesapla ve grafiği kaydet."""
    if not (link.mode(1) and link.rpm(start)):
        return
    if not wait_until(rec, lambda r: abs(r["measured_rpm"] - start) <= BAND * start, 20, stop, hold=30):
        link.message = f"Step test: fan did not settle at {start} rpm"
        return
    rec.step_done.clear()
    if link.rpm(goal) and rec.step_done.wait(STEP_RECORD_S + 5):
        stop.wait(0.5)
        save.set()
        link.message = "Step test finished, plot saved"


def watchdog_test(link, rec, stop):
    """Ana döngüyü kilitler, watchdog'un kartı toparlamasını bekler. (süre, reset sebebi) döner."""
    boots, t0 = rec.boots, time.monotonic()
    if not link.hang():
        return None
    while rec.boots == boots:
        if time.monotonic() - t0 > 10 or stop.wait(0.02):
            link.message = "Watchdog test: board did not restart"
            return None
    normal = wait_until(rec, lambda r: r["state"] in ("AUTO", "STANDBY"), 15, stop)
    seconds = time.monotonic() - t0
    cause = "watchdog" if rec.last("watchdog_boot") else "not watchdog"
    link.message = (f"Watchdog test: normal operation {seconds:.1f} s after the hang, reset cause: {cause}"
                    if normal else "Watchdog test: board restarted but did not reach AUTO or STANDBY")
    print(link.message)
    return (seconds, cause) if normal else None


def learn_fan(link, rec, stop, timeout=180):
    """Kart takılı fanı kendisi ölçer. Bitince eğriyi döndürür."""
    if not link.learn():
        return None
    end = time.monotonic() + timeout
    stop.wait(1.2)                                          # ilk "öğreniyor" paketi gelsin
    while rec.health.get("learning") and time.monotonic() < end and not stop.wait(0.2):
        link.message = f"Learning the fan: {rec.health['learn_pct']} %"
    result = rec.health.get("learn_result", "no answer")
    if result != "learned" or not link.curve_ready.wait(2):
        link.message = f"Fan not learned: {result}"
        return None
    c = link.curve
    link.message = (f"Fan learned: {min(n for n in c['rpm'] if n)}-{max(c['rpm'])} rpm, starts at {c['start_pct']:g} % duty, "
                    f"stops below {c['stop_pct']:g} %")
    print(link.message)
    return c


# ---------------------------------------------------------------- Pencere
def fan_line(h):
    """12 V hattı, akım ve öğrenilen eğriden fark."""
    if not h:
        return ""
    parts = ["current sensor not connected" if h["supply_v"] is None else
             f"{h['supply_v']:.2f} V   {h['fan_ma']:.1f} mA   {h['supply_v'] * h['fan_ma'] / 1000:.2f} W"]
    if h["learning"]:
        parts.append(f"learning the fan: {h['learn_pct']} %")
    elif h["duty_want"]:
        text = f"duty {h['duty_dev']:+.1f} points"
        if h["ma_want"]:
            text += f", current {h['ma_dev']:+.0f} %"
        parts.append(text + (" from learned" if h["learned"] else " from default table (fan not learned)"))
    parts.append(f"chip {h['chip_c']:.1f} °C")
    return "   |   ".join(parts)


def headline(r, detect_s=None):
    """Pencerenin üst satırı ve rengi: çalışıyorsa ölçümler, arıza varsa nedeni ve ne kadar sürede anlaşıldığı."""
    goal = "fixed duty" if r["target_rpm"] is None else f"{r['target_rpm']} rpm"
    text = (f"{r['state']}   {r['measured_rpm']} / {goal}   {r['temp_c']:.1f} °C" + (" (backup sensor)" if r.get("backup") else "")
            + f"   T_on {r['t_on_c']:.1f} °C")
    diagnosis = r.get("diagnosis") or "OK"
    names = [n for bit, n in FAULTS if r["faults"] & bit]
    if "FAN" in names and DIAG_TEXT.get(diagnosis):
        names[names.index("FAN")] = f"{diagnosis} ({DIAG_TEXT[diagnosis]})"
    if names:
        found = f"   alarm {detect_s:.1f} s after the last fan pulse" if detect_s and r["faults"] & 4 else ""
        return f"{text}\nFAULT: {', '.join(names)}{found}", "#b3261e"
    if diagnosis != "OK":
        return f"{text}\nWARNING: {diagnosis} ({DIAG_TEXT.get(diagnosis, '')})", "#a15c00"
    return text, "#1f1f1e"


def diag_line(d, rec):
    if d is None:
        return ""
    period = "" if d["ticks"] < 20 else \
        f"control period {d['period_min_us'] / 1000:.3f}-{d['period_max_us'] / 1000:.3f} ms   "
    return (period + f"CPU {d['cpu_pct']:.1f} %   LCD {d['lcd_hz']} Hz   A0 {d['a0_mv']:.1f} mV   "
            f"lost {rec.lost}   rejected {d['rejected']}   missed ticks {d['missed']}   last reset: {d['reset']}")


def main():
    ap = argparse.ArgumentParser(description="CoolLoop canlı izleme")
    ap.add_argument("--port")
    ap.add_argument("--list", action="store_true", help="seri portları göster")
    ap.add_argument("--replay", metavar="DOSYA", help="kaydı oynat (bu programın CSV'si ya da PuTTY kaydı)")
    ap.add_argument("--window", type=float, default=30, help="grafikteki süre, s")
    ap.add_argument("--seconds", type=float, help="bu kadar saniye sonra kaydedip çık")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            print(p.device, "-", p.description, "<-- Nucleo" if p.vid == ST_VID else "")
        return

    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation
    from matplotlib.widgets import Button

    port = None if args.replay else (args.port or find_port())
    folder = Path(__file__).resolve().parent / "logs"
    rec = Recorder(folder, args.window, "replay" if args.replay else "coolloop")
    link = Link()
    stop = threading.Event()
    save_request = threading.Event()
    target = (read_replay, (args.replay, rec, stop)) if args.replay else (read_serial, (port, rec, link, stop))
    worker = threading.Thread(target=target[0], args=target[1], daemon=True)

    for key in ("keymap.pan", "keymap.quit"):               # P ve Q'yu biz kullanıyoruz
        plt.rcParams[key] = []
    fig, (a, b, c) = plt.subplots(3, 1, figsize=(10, 7.8), sharex=True,
                                  gridspec_kw={"height_ratios": [3, 1.3, 1.3]})
    blue, gray = "#257de0", "#5f5e5a"
    ref, = a.plot([], [], color=gray, ls="--", lw=1.4, drawstyle="steps-post", label="Target")
    meas, = a.plot([], [], color=blue, lw=2, label="Measured")
    duty, = b.plot([], [], color=blue, lw=1.6)
    temp, = c.plot([], [], color=blue, lw=1.6)
    a.set_ylabel("Fan speed (rpm)")
    b.set_ylabel("PWM duty (%)")
    c.set_ylabel("Temperature (°C)")
    c.set_xlabel("Time (s)")
    a.set_ylim(0, 2400)
    b.set_ylim(0, 105)
    a.legend(frameon=False, loc="upper left", ncols=2)
    for ax in (a, b, c):
        ax.grid(axis="y", color="#e4e3df", lw=0.7)
        ax.spines[["top", "right"]].set_visible(False)
    title = fig.suptitle("Waiting for data...", fontsize=12)
    note = fig.text(0.5, 0.130, "", ha="center", fontsize=10)
    fan = fig.text(0.5, 0.104, "", ha="center", fontsize=9.5)
    reply = fig.text(0.5, 0.033, "", ha="center", fontsize=9, color=gray)
    health = fig.text(0.5, 0.010, "", ha="center", fontsize=8, color=gray)
    fig.tight_layout(rect=(0, 0.150, 1, 0.955))

    jobs = queue.Queue()

    def run_jobs():
        while not stop.is_set():
            try:
                jobs.get(timeout=0.3)()
            except queue.Empty:
                pass

    def change_rpm(delta):
        goal = max(500, min(1700, round(((rec.last("target_rpm") or 1000) + delta) / 50) * 50))
        if rec.last("state") == "MANUAL" or link.mode(1):
            link.rpm(goal)

    def change_t_on(delta):
        link.t_on(max(25, min(40, rec.last("t_on_c", 30) + delta)))

    actions = [("Auto", lambda: link.mode(0)), ("Manual", lambda: link.mode(1)),
               ("Speed −50", lambda: change_rpm(-50)), ("Speed +50", lambda: change_rpm(50)),
               ("T_on −0.5", lambda: change_t_on(-0.5)), ("T_on +0.5", lambda: change_t_on(0.5)),
               ("Learn fan", lambda: learn_fan(link, rec, stop)),
               ("Step test", lambda: auto_step_test(link, rec, stop, save_request)),
               ("Watchdog test", lambda: watchdog_test(link, rec, stop))]
    buttons = []
    if not args.replay:
        for i, (label, job) in enumerate(actions):
            ax = fig.add_axes((0.035 + i * 0.1035, 0.058, 0.097, 0.034))
            button = Button(ax, label, color="#f2f1ec", hovercolor="#e4e3df")
            button.label.set_fontsize(9)
            button.on_clicked(lambda _event, j=job: jobs.put(j) if jobs.empty() else None)
            buttons.append(button)
        threading.Thread(target=run_jobs, daemon=True).start()

    def save_png():
        path = folder / f"coolloop_{datetime.now():%Y%m%d_%H%M%S}.png"
        fig.savefig(path, dpi=200)
        print("Grafik kaydedildi:", path.resolve())

    def on_key(event):
        if event.key in ("p", "P"):
            save_png()
        elif event.key in ("q", "Q"):
            plt.close(fig)

    drawn = [0, None]                                       # çizim sayısı, ilk çizim anı

    def update(_frame):
        drawn[0] += 1
        drawn[1] = drawn[1] or time.perf_counter()
        rows, status, step = rec.snapshot()
        note.set_text(step)
        reply.set_text(link.message)
        health.set_text(diag_line(rec.last_diag(), rec))
        fan.set_text(fan_line(rec.health))
        if save_request.is_set():
            save_request.clear()
            save_png()
        if status:
            title.set_text(status)
        if not rows:
            return
        t = [r["time_s"] for r in rows]
        for line, key in ((ref, "target_rpm"), (meas, "measured_rpm"),
                          (duty, "duty_pct"), (temp, "temp_c")):
            line.set_data(t, [float("nan") if r[key] is None else r[key] for r in rows])
        end = max(t[-1], args.window)
        a.set_xlim(end - args.window, end)
        temps = [r["temp_c"] for r in rows if r["time_s"] >= end - args.window]
        c.set_ylim(min(temps) - 1, max(temps) + 1)
        r = rows[-1]
        if not status:
            diag, since = rec.last_diag(), next((x["time_s"] for x in reversed(rows) if not x["faults"] & 4), 0.0)
            fresh = diag is not None and diag["time_s"] > since + 0.2          # bu arızadan sonra gelen tanı paketi
            text, color = headline(r, diag["detect_ms"] / 1000 if fresh else None)
            title.set_text(text)
            title.set_color(color)

    fig.canvas.mpl_connect("key_press_event", on_key)
    worker.start()
    try:
        if args.seconds:
            time.sleep(args.seconds)
            update(0)
            save_png()
        else:
            _anim = FuncAnimation(fig, update, interval=200, cache_frame_data=False)
            plt.show()
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        worker.join(timeout=2)
        rec.close()
        if drawn[0] > 20:
            print(f"Grafik saniyede {(drawn[0] - 1) / (time.perf_counter() - drawn[1]):.1f} kez yenilendi")


if __name__ == "__main__":
    main()
