"""CoolLoop PC tool: live plot, CSV log, commands and automatic step test.

Kurulum :  python -m pip install pyserial matplotlib
Çalıştır:  python coolloop.py              (kartı kendisi bulur)
           python coolloop.py --port COM5  (portu elle seç)
           python coolloop.py --list       (portları göster)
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

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation
from matplotlib.widgets import Button
from serial.tools import list_ports

BAUD = 115200
ST_VID = 0x0483                 # ST-LINK'in USB üretici numarası
STEP_MIN_RPM = 200              # hedef bundan çok değişirse basamak say
STEP_RECORD_S = 12.0            # basamaktan sonra incelenecek süre
BAND = 0.03                     # +-%3 oturma bandı
FIELDS = ["time_s", "state", "temp_c", "t_on_c", "target_rpm",
          "measured_rpm", "duty_pct", "faults"]

# Paket: 0xA5 | LEN | TYPE | SEQ | payload | CRC-16/CCITT-FALSE (LEN..payload), little-endian
SOF, MAX_PAYLOAD = 0xA5, 14
MSG_TELEMETRY, MSG_ACK = 0x01, 0x7F
CMD_SET_MODE, CMD_SET_RPM, CMD_SET_TON = 0x10, 0x11, 0x12
CMD_SET_GAINS, CMD_OPEN_LOOP = 0x13, 0x15
STATES = ["INIT", "AUTO", "MANUAL", "STANDBY", "FAULT"]
ACK_TEXT = {0: "OK", 1: "bad length", 2: "value out of range", 3: "not allowed in this state", 4: "unknown command"}
ACK_TIMEOUT_S, RETRIES = 0.3, 3

LINE = re.compile(
    r"d=(?P<d>\d+) rpm=(?P<rpm>\d+) st=(?P<st>\w+)\s+T=(?P<t>-?[\d.]+) "
    r"Ton=(?P<ton>[\d.]+) n\*=(?P<ref>\d+) flt=0x(?P<flt>[0-9A-Fa-f]{2})")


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
    state, faults, temp, ton, _flags, ref, rpm, duty, _vdda = struct.unpack("<BBhBBHHHH", p)
    return {"state": STATES[state] if state < len(STATES) else "?", "temp_c": temp / 100,
            "t_on_c": ton / 2, "target_rpm": ref, "measured_rpm": rpm,
            "duty_pct": duty / 10, "faults": faults}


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
        self.lock = threading.Lock()
        self.message = ""
        self.binary = False             # kart paket gönderiyor mu

    def command(self, name, kind, payload):
        with self.lock:
            ser = self.ser
            if ser is None or not self.binary:
                return self._say(f"{name}: " + ("no connection" if ser is None else "firmware has no packet protocol"), False)
            self.seq = (self.seq + 1) & 0xFF
            while not self.acks.empty():
                self.acks.get_nowait()
            for _ in range(RETRIES):
                try:
                    ser.write(build_frame(kind, self.seq, payload))
                except (serial.SerialException, OSError):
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

    def _say(self, text, ok):
        self.message = text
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


def parse(line):
    """Karttan gelen bir satırı sözlüğe çevirir; tanımadığı satırda None döner."""
    m = LINE.search(line)
    if not m:
        return None
    return {"state": m["st"], "temp_c": float(m["t"]), "t_on_c": float(m["ton"]),
            "target_rpm": int(m["ref"]), "measured_rpm": int(m["rpm"]),
            "duty_pct": int(m["d"]), "faults": int(m["flt"], 16)}


def analyse_step(t, rpm, start, goal):
    """Basamak cevabı. t: basamaktan beri geçen saniyeler."""
    band = BAND * goal
    outside = [i for i, n in enumerate(rpm) if abs(n - goal) > band]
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
    """Satırları ayrıştırır, CSV'ye yazar, basamakları bulur."""

    def __init__(self, folder, window_s):
        folder.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.csv_path = folder / f"coolloop_{stamp}.csv"
        self.file = open(self.csv_path, "w", newline="", encoding="utf-8")
        self.writer = csv.DictWriter(self.file, FIELDS)
        self.writer.writeheader()
        self.lock = threading.Lock()
        self.rows = deque(maxlen=int(window_s * 20))
        self.t0 = self.last_t = None
        self.count = 0
        self.lost = 0
        self.last_seq = None
        self.step_done = threading.Event()
        self.step = None
        self.step_text = ""
        self.status = "Waiting for data..."

    def feed(self, line, now):
        row = parse(line)
        if row is not None:
            self.add(row, now)
        elif line.strip() and not line.startswith("d="):
            print("kart:", line.strip())

    def feed_frame(self, seq, payload, now):
        self.add(unpack_telemetry(payload), now)

    def count_seq(self, seq):
        """Her karttan gelen pakette SEQ 1 artar; atlama = kayıp paket."""
        if self.last_seq is not None:
            self.lost += (seq - self.last_seq - 1) & 0xFF
        self.last_seq = seq

    def add(self, row, now):
        if self.t0 is None:
            self.t0 = now
        row["time_s"] = round(now - self.t0, 3)
        with self.lock:
            prev = self.rows[-1] if self.rows else None
            self.rows.append(row)
            self.count += 1
            self.last_t = row["time_s"]
            self.status = ""
            self.writer.writerow(row)
            if self.count % 10 == 0:
                self.file.flush()
            self._track_step(prev, row)

    def _track_step(self, prev, row):
        if prev and abs(row["target_rpm"] - prev["target_rpm"]) >= STEP_MIN_RPM \
                and min(row["target_rpm"], prev["target_rpm"]) > 0 \
                and row["state"] != "FAULT" and prev["state"] != "FAULT":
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
            self.step = None
            self.step_done.set()

    def snapshot(self):
        with self.lock:
            return list(self.rows), self.status, self.step_text

    def close(self):
        with self.lock:
            self.file.close()
        print(f"\n{self.count} satır kaydedildi: {self.csv_path.resolve()}")
        if self.last_seq is not None:
            print(f"Kayıp paket: {self.lost}")
        if self.count > 100:
            print(f"Ortalama satır aralığı (bilgisayar saatiyle): "
                  f"{1000 * self.last_t / (self.count - 1):.2f} ms")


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
                while not stop.is_set():
                    data = ser.read(max(1, ser.in_waiting))
                    now = time.perf_counter()
                    for item in dec.feed(data):
                        if item[0] == "text":
                            if "SYSCLK" in item[1]:         # kart yeniden başladı, SEQ sıfırlandı
                                rec.last_seq = None
                            rec.feed(item[1], now)
                            continue
                        _, kind, seq, payload = item
                        link.binary = True
                        rec.count_seq(seq)
                        if kind == MSG_TELEMETRY and len(payload) == 14:
                            rec.feed_frame(seq, payload, now)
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


def read_replay(path, rec, stop):
    """Kayıtlı PuTTY satırlarını 100 ms arayla oynatır (kartsız deneme)."""
    for line in Path(path).read_text(encoding="utf-8", errors="ignore").splitlines():
        if stop.is_set():
            return
        rec.feed(line, time.perf_counter())
        stop.wait(0.1)


def auto_step_test(link, rec, stop, save):
    """MANUAL -> 600 rpm -> bekle -> 1500 rpm -> sonucu hesapla ve grafiği kaydet."""
    if not (link.mode(1) and link.rpm(600)):
        return
    steady = 0
    for _ in range(200):                                    # en çok 20 s: 600'e otursun
        if stop.wait(0.1):
            return
        rows, _, _ = rec.snapshot()
        steady = steady + 1 if rows and abs(rows[-1]["measured_rpm"] - 600) <= 18 else 0
        if steady >= 30:
            break
    else:
        link.message = "Step test: fan did not settle at 600 rpm"
        return
    rec.step_done.clear()
    if link.rpm(1500) and rec.step_done.wait(STEP_RECORD_S + 5):
        stop.wait(0.5)
        save.set()
        link.message = "Step test finished, plot saved"


def main():
    ap = argparse.ArgumentParser(description="CoolLoop canlı izleme")
    ap.add_argument("--port")
    ap.add_argument("--list", action="store_true", help="seri portları göster")
    ap.add_argument("--replay", metavar="DOSYA", help="PuTTY kaydını oynat")
    ap.add_argument("--window", type=float, default=30, help="grafikteki süre, s")
    ap.add_argument("--seconds", type=float, help="bu kadar saniye sonra kaydedip çık")
    args = ap.parse_args()

    if args.list:
        for p in list_ports.comports():
            print(p.device, "-", p.description, "<-- Nucleo" if p.vid == ST_VID else "")
        return

    port = None if args.replay else (args.port or find_port())
    folder = Path(__file__).resolve().parent / "logs"
    rec = Recorder(folder, args.window)
    link = Link()
    stop = threading.Event()
    save_request = threading.Event()
    target = (read_replay, (args.replay, rec, stop)) if args.replay else (read_serial, (port, rec, link, stop))
    worker = threading.Thread(target=target[0], args=target[1], daemon=True)

    for key in ("keymap.pan", "keymap.quit"):               # P ve Q'yu biz kullanıyoruz
        plt.rcParams[key] = []
    fig, (a, b, c) = plt.subplots(3, 1, figsize=(9, 7.6), sharex=True,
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
    a.set_ylim(0, 2200)
    b.set_ylim(0, 105)
    a.legend(frameon=False, loc="upper left", ncols=2)
    for ax in (a, b, c):
        ax.grid(axis="y", color="#e4e3df", lw=0.7)
        ax.spines[["top", "right"]].set_visible(False)
    title = fig.suptitle("Waiting for data...", fontsize=12)
    note = fig.text(0.5, 0.085, "", ha="center", fontsize=10)
    reply = fig.text(0.5, 0.012, "", ha="center", fontsize=9, color=gray)
    fig.tight_layout(rect=(0, 0.11, 1, 0.97))

    jobs = queue.Queue()

    def run_jobs():
        while not stop.is_set():
            try:
                jobs.get(timeout=0.3)()
            except queue.Empty:
                pass

    def last(key, default):
        rows, _, _ = rec.snapshot()
        return rows[-1][key] if rows else default

    def change_rpm(delta):
        goal = max(500, min(1700, round((last("target_rpm", 1000) + delta) / 50) * 50))
        if last("state", "") == "MANUAL" or link.mode(1):
            link.rpm(goal)

    def change_t_on(delta):
        link.t_on(max(25, min(40, round(last("t_on_c", 30)) + delta)))

    actions = [("Auto", lambda: link.mode(0)), ("Manual", lambda: link.mode(1)),
               ("Speed −50", lambda: change_rpm(-50)), ("Speed +50", lambda: change_rpm(50)),
               ("T_on −1", lambda: change_t_on(-1)), ("T_on +1", lambda: change_t_on(1)),
               ("Step test", lambda: auto_step_test(link, rec, stop, save_request))]
    buttons = []
    if not args.replay:
        for i, (label, job) in enumerate(actions):
            ax = fig.add_axes((0.06 + i * 0.128, 0.037, 0.118, 0.036))
            button = Button(ax, label, color="#f2f1ec", hovercolor="#e4e3df")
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

    def update(_frame):
        rows, status, step = rec.snapshot()
        note.set_text(step)
        reply.set_text(link.message)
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
            line.set_data(t, [r[key] for r in rows])
        end = max(t[-1], args.window)
        a.set_xlim(end - args.window, end)
        temps = [r["temp_c"] for r in rows if r["time_s"] >= end - args.window]
        c.set_ylim(min(temps) - 1, max(temps) + 1)
        r = rows[-1]
        if not status:
            names = [n for bit, n in ((1, "SENSOR"), (2, "OVERTEMP"), (4, "FAN")) if r["faults"] & bit]
            title.set_text(f"{r['state']}   {r['measured_rpm']} / {r['target_rpm']} rpm   "
                           f"{r['temp_c']:.1f} °C" + (f"   FAULT: {', '.join(names)}" if names else ""))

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


if __name__ == "__main__":
    main()
