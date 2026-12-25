"""CoolLoop PC tool: live plot, CSV log and automatic step-response analysis.

Kurulum :  python -m pip install pyserial matplotlib
Çalıştır:  python coolloop.py              (kartı kendisi bulur)
           python coolloop.py --port COM5  (portu elle seç)
           python coolloop.py --list       (portları göster)
Pencerede:  P = grafiği PNG olarak kaydet,  Q = çık
"""
import argparse
import csv
import re
import sys
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib.pyplot as plt
import serial
from matplotlib.animation import FuncAnimation
from serial.tools import list_ports

BAUD = 115200
ST_VID = 0x0483                 # ST-LINK'in USB üretici numarası
STEP_MIN_RPM = 200              # hedef bundan çok değişirse basamak say
STEP_RECORD_S = 12.0            # basamaktan sonra incelenecek süre
BAND = 0.03                     # +-%3 oturma bandı
FIELDS = ["time_s", "state", "temp_c", "t_on_c", "target_rpm",
          "measured_rpm", "duty_pct", "faults"]

LINE = re.compile(
    r"d=(?P<d>\d+) rpm=(?P<rpm>\d+) st=(?P<st>\w+)\s+T=(?P<t>-?[\d.]+) "
    r"Ton=(?P<ton>[\d.]+) n\*=(?P<ref>\d+) flt=0x(?P<flt>[0-9A-Fa-f]{2})")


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
        self.step = None
        self.step_text = ""
        self.status = "Waiting for data..."

    def feed(self, line, now):
        row = parse(line)
        if row is None:
            if line.strip() and not line.startswith("d="):
                print("kart:", line.strip())
            return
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

    def snapshot(self):
        with self.lock:
            return list(self.rows), self.status, self.step_text

    def close(self):
        with self.lock:
            self.file.close()
        print(f"\n{self.count} satır kaydedildi: {self.csv_path.resolve()}")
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


def read_serial(port, rec, stop):
    """Portu okur; kart çıkarılırsa geri gelmesini bekler."""
    warned = False
    while not stop.is_set():
        try:
            with serial.Serial(port, BAUD, timeout=0.5) as ser:
                print(f"{port} açıldı.")
                warned = False
                ser.reset_input_buffer()
                ser.readline()                              # ilk satır yarım olabilir
                while not stop.is_set():
                    raw = ser.readline()
                    if raw.endswith(b"\n"):
                        rec.feed(raw.decode("ascii", "ignore"), time.perf_counter())
        except (serial.SerialException, OSError) as e:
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
    stop = threading.Event()
    target = (read_replay, (args.replay, rec, stop)) if args.replay else (read_serial, (port, rec, stop))
    worker = threading.Thread(target=target[0], args=target[1], daemon=True)

    for key in ("keymap.pan", "keymap.quit"):               # P ve Q'yu biz kullanıyoruz
        plt.rcParams[key] = []
    fig, (a, b, c) = plt.subplots(3, 1, figsize=(9, 7), sharex=True,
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
    note = fig.text(0.5, 0.01, "", ha="center", fontsize=10)
    fig.tight_layout(rect=(0, 0.03, 1, 0.97))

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
