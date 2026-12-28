"""CoolLoop requirement tests: her gereksinimi adım adım ölçer, sonuçları rapor tablosuna yazar.

    python coolloop_test.py              menü
    python coolloop_test.py 5 9 15       yalnız bu testler, sırayla
    python coolloop_test.py --minutes 5  16. testi 30 yerine 5 dakika koştur (deneme için)

Sonuçlar results/ klasöründe:  RESULTS.md (rapordaki test tablosu), results.json, grafikler, CSV'ler.
Aynı testi tekrar koşturmak eski sonucun üstüne yazar.
"""
import argparse
import json
import random
import statistics
import struct
import threading
import time
from datetime import datetime
from pathlib import Path

import coolloop as c

RESULTS = Path(__file__).resolve().parent / "results"

# Gereksinim: (başlık, sınır, gereken parçalar). Metinler rapora girdiği için İngilizce.
REQUIREMENTS = {
    "FR-1": ("LM35 sampled by a timer-triggered ADC and averaged", "1 kHz ± 0.1 %; 10 Hz update", ["rate"]),
    "FR-2": ("Air temperature measurement", "±1.0 °C from 15 to 60 °C; 0.1 °C resolution", ["accuracy"]),
    "FR-3": ("Fan PWM generation", "25 kHz ± 1 %; duty step ≤ 0.1 %", ["pwm"]),
    "FR-4": ("Fan speed from the tachometer", "300–1800 rpm; ±2 %", ["speed"]),
    "FR-5": ("Closed-loop speed control", "Error ≤ ±3 % (500–1700 rpm); 600→1500 rpm within ±5 % in ≤ 8 s; overshoot ≤ 10 %", ["step", "hold"]),
    "FR-6": ("AUTO fan curve", "Starts at T_on, off below T_on − 2 °C; 500 rpm at T_on, 1700 rpm at T_on + 15 °C; T_on 25–40 °C in 0.5 °C steps", ["start", "curve", "stop", "range"]),
    "FR-7": ("Stall alarm with 100 % duty", "Detection ≤ 2.0 s; recovery ≤ 5 s", ["stall"]),
    "FR-8": ("LCD and encoder interface", "LCD refresh 5 Hz; MANUAL 500–1700 rpm in 50 rpm steps", ["lcd", "encoder"]),
    "FR-9": ("UART frames with CRC-16", "10 frames/s at 115,200 bit/s; corrupted frames rejected", ["rate", "crc"]),
    "FR-10": ("Over-temperature and sensor-fault alarms", "OVT at ≥ 60 °C within 1 s, clears at 58 °C; sensor fault flagged ≤ 2 s", ["overtemp", "sensor"]),
    "FR-11": ("PC tool", "CSV 10 rows/s; plot ≥ 2 Hz; automated step test", ["csv", "plot", "step"]),
    "NFR-1": ("Control-loop period", "100 ms ± 1 ms", ["period"]),
    "NFR-2": ("LCD update after an input", "≤ 100 ms", ["latency"]),
    "NFR-3": ("Average MCU current, AUTO mode", "≤ 12 mA", ["current"]),
    "NFR-4": ("12 V rail current", "≤ 20 mA in STANDBY; ≤ 150 mA at full speed", ["standby", "full"]),
    "NFR-5": ("Size and mass without the adapter", "≤ 250 × 200 × 150 mm; ≤ 700 g", ["size"]),
    "NFR-6": ("Total cost with VAT and shipping", "≤ 3,000 TL", ["cost"]),
    "NFR-7": ("Fail-safe in reset; watchdog recovery", "≥ 1500 rpm within 5 s of reset; normal operation ≤ 6 s after a hang", ["reset", "watchdog"]),
    "NFR-8": ("30 min continuous run", "0 resets; 0 missed ticks; frame loss ≤ 0.1 %", ["run"]),
}
# Proposal'da olmayan, sonradan eklenen özellikler: raporda ayrı tablo
EXTRAS = {
    "X-1": ("Learns the connected fan by itself", "≤ 120 s; then speed error ≤ ±3 %", ["learn", "hold"]),
    "X-2": ("Blocked-airflow warning without an airflow sensor", "Within 15 s; clears when the path is free", ["block"]),
    "X-3": ("Names the cause of a fan fault", "NO 12V, NO FAN and TACH WIRE told apart within 10 s", ["12v", "fan", "tach"]),
    "X-4": ("Backup temperature sensor inside the MCU", "AUTO continues after the alarm is acknowledged; within ±3 °C", ["backup"]),
}


class Stop(Exception):
    """Test tamamlanamadı; sonuç yazılmaz."""


class User:
    """Ekrandaki kişiyle konuşur. key, otomatik denemede soruyu tanımak içindir."""

    def enter(self, key, text):
        input(f"\n>> {text}\n   Hazır olunca Enter... ")

    def say(self, key, text):
        print(f"\n>> {text}")

    def yes(self, key, text):
        return input(f"\n>> {text} (e/h) ").strip().lower().startswith("e")

    def number(self, key, text):
        while True:
            answer = input(f"\n>> {text} (boş = atla) ").strip().replace(",", ".")
            if not answer:
                return None
            try:
                return float(answer)
            except ValueError:
                print("   Sayı yazın, örneğin 23.4")


class Results:
    def __init__(self, folder):
        self.folder = folder
        folder.mkdir(parents=True, exist_ok=True)
        self.path = folder / "results.json"
        self.data = json.loads(self.path.read_text(encoding="utf-8")) if self.path.exists() else {}

    def put(self, req, part, text, passed, **raw):
        self.data.setdefault(req, {})[part] = {
            "measured": text, "pass": bool(passed), "date": f"{datetime.now():%d.%m.%Y %H:%M}", **raw}
        print(f"   {'GEÇTİ ' if passed else 'KALDI '} {req} {part}: {text}")
        self.save()

    def save(self):
        self.path.write_text(json.dumps(self.data, indent=1, ensure_ascii=False), encoding="utf-8")
        text = "# CoolLoop test results\n\n" + self.table(REQUIREMENTS, "Requirement")
        text += "\n## Additional features (beyond the proposal)\n\n" + self.table(EXTRAS, "Feature")
        (self.folder / "RESULTS.md").write_text(text, encoding="utf-8")

    def table(self, requirements, heading):
        lines = [f"| ID | {heading} | Target | Measured | Result | Date |", "| --- | --- | --- | --- | --- | --- |"]
        for req, (title, limit, parts) in requirements.items():
            done = self.data.get(req, {})
            missing = [p for p in parts if p not in done]
            text = "; ".join(done[p]["measured"] for p in parts if p in done)
            verdict = "Pass" if not missing and all(done[p]["pass"] for p in parts) else \
                "Fail" if any(not done[p]["pass"] for p in parts if p in done) else \
                "to do: " + ", ".join(missing)
            date = max((done[p]["date"].split()[0] for p in parts if p in done), default="", key=lambda d: d.split(".")[::-1])
            lines.append(f"| {req} | {title} | {limit} | {text} | {verdict} | {date} |")
        return "\n".join(lines) + "\n"


class Bench:
    """Kart bağlantısı, kayıt ve testlerde ortak işler."""

    def __init__(self, port, user, folder=RESULTS, minutes=30):
        self.user, self.minutes = user, minutes
        self.results = Results(folder)
        self.rec, self.link, self.stop = c.Recorder(folder, 3600, "test"), c.Link(), threading.Event()
        self.link.quiet = True
        self.thread = threading.Thread(target=c.read_serial, args=(port, self.rec, self.link, self.stop), daemon=True)
        self.thread.start()
        if not self.until(lambda r: True, 10):
            raise Stop("Karttan veri gelmiyor. USB'yi, PuTTY'nin kapalı olduğunu ve portu kontrol edin.")
        if not self.link.binary:
            raise Stop("Kart metin gönderiyor: comm.c içinde TELEMETRY_TEXT 0 olmalı.")

    def close(self):
        self.stop.set()
        self.thread.join(timeout=2)
        self.rec.close()

    # ---- veri
    def until(self, cond, timeout, hold=1):
        return c.wait_until(self.rec, cond, timeout, self.stop, hold)

    def need(self, cond, timeout, message, hold=1):
        if not self.until(cond, timeout, hold):
            raise Stop(message)

    def now(self):
        return self.rec.last("time_s", 0.0)

    def rows(self, since=0.0):
        rows, _, _ = self.rec.snapshot()
        return [r for r in rows if r["time_s"] >= since]

    def diags(self, since=0.0):
        with self.rec.lock:
            return [d for d in self.rec.diags if d["time_s"] >= since]

    def collect(self, seconds):
        t0 = self.now()
        self.need(lambda r: r["time_s"] >= t0 + seconds, seconds + 10, "Karttan veri kesildi.")
        return self.rows(t0 + 1e-6)

    # ---- komutlar
    def ok(self, done, what):
        if not done:
            raise Stop(f"{what}: {self.link.message}")

    def manual(self, rpm):
        self.ready()
        self.ok(self.link.mode(1), "MANUAL")
        self.ok(self.link.rpm(rpm), "Hedef")
        if not self.until(lambda r: r["target_rpm"] and abs(r["measured_rpm"] - rpm) <= 0.03 * rpm, 25, hold=20):
            r = self.rec.last
            raise Stop(f"Fan {rpm} rpm'e oturmadı: durum {r('state')}, hedef {r('target_rpm')}, hız {r('measured_rpm')} rpm, "
                       f"duty %{r('duty_pct')}, arıza {self.faults()}.")

    def duty(self, pct, seconds):
        self.ready()
        self.ok(self.link.mode(1), "MANUAL")
        self.ok(self.link.duty(pct), "Sabit duty")
        self.collect(seconds)

    def ready(self):
        self.need(lambda r: r["state"] not in ("INIT", "FAULT"), 12,
                  f"Kart FAULT durumunda ({self.faults()}). Önce arızayı giderin.")

    def faults(self):
        f = self.rec.last("faults", 0)
        return ", ".join(n for bit, n in c.FAULTS if f & bit) or "yok"

    def put(self, *args, **kw):
        self.results.put(*args, **kw)


def curve(t, t_on):
    return max(500.0, min(1700.0, 500 + 80 * (t - t_on)))


def slope(rows):
    """Satır başına düşen süre (s): geliş zamanlarına en iyi doğru, USB gecikmeleri sönümlenir."""
    n = len(rows)
    mi, mt = (n - 1) / 2, sum(r["time_s"] for r in rows) / n
    return sum((i - mi) * (r["time_s"] - mt) for i, r in enumerate(rows)) / sum((i - mi) ** 2 for i in range(n))


# ---------------------------------------------------------------- Testler
def long_run(b, seconds, req8):
    """T-1 ve T-16: periyot, paket kaybı, reset. Kayıp paket varsa eğim yanlış olur, o yüzden tick'ten hesaplanır."""
    first = b.rec.last_diag()
    lost, boots, t0 = b.rec.lost, b.rec.boots, b.now()
    rows = b.collect(seconds)
    d = b.diags(t0 + 1.5)
    if len(d) < 3:
        raise Stop("Tanı paketi gelmedi.")
    lost, boots = b.rec.lost - lost, b.rec.boots - boots
    missed = d[-1]["missed"] - (first["missed"] if first and not boots else 0)
    n = d[-1]["ticks"] - d[0]["ticks"]
    if n <= 0:
        raise Stop(f"Kart ölçüm sırasında yeniden başladı ({d[-1]['reset']}).")
    mean = 1000 * (slope(rows) if not lost else (d[-1]["time_s"] - d[0]["time_s"]) / n)
    low, high = min(x["period_min_us"] for x in d) / 1000, max(x["period_max_us"] for x in d) / 1000
    cpu = statistics.mean(x["cpu_pct"] for x in d)
    rate = len(rows) / (rows[-1]["time_s"] - rows[0]["time_s"]) if len(rows) > 1 else 0
    b.put("FR-1", "rate", f"{100000 / mean:.2f} Hz sampling, {1000 / mean:.4f} Hz update ({n} ticks against the PC clock)",
          abs(mean - 100) <= 0.1, mean_ms=mean)
    b.put("NFR-1", "period", f"{low:.3f} to {high:.3f} ms over {n} ticks (1 µs MCU counter)", low >= 99 and high <= 101, cpu_pct=cpu)
    b.put("FR-9", "rate", f"{rate:.2f} frames/s", 9.9 <= rate <= 10.1)
    b.put("FR-11", "csv", f"{rate:.2f} CSV rows/s", 9.9 <= rate <= 10.1)
    print(f"   İşlemci yükü ortalama %{cpu:.1f}")
    if req8:
        loss = 100 * lost / (len(rows) + len(d) + lost)
        b.put("NFR-8", "run", f"{seconds / 60:.0f} min: {boots} resets, {missed} missed ticks, {lost} of {len(rows) + len(d) + lost} frames lost",
              boots == 0 and missed == 0 and loss <= 0.1 and seconds >= 1795, loss_pct=loss)


def t1(b):
    b.user.say("t1", "2 dakika kayıt alınıyor, karta dokunmayın.")
    long_run(b, 120, False)
    if b.user.yes("t1_probe", "Bağımsız ölçüm için Nucleo'da D4 ile A1 arasına erkek-erkek kablo taktınız mı?"):
        r = b.link.probe(20000, slow=True)
        if not r or r["n"] < 50:
            raise Stop("A1'e sinyal gelmiyor: kablo D4 ile A1 arasında olmalı.")
        print(f"   D4: {r['n']} periyot, {r['min_us'] / 1000:.4f}-{r['max_us'] / 1000:.4f} ms (iki tick = 200 ms)")
        old = b.results.data["NFR-1"]["period"]
        b.put("NFR-1", "period", old["measured"].split("; test pin")[0] +
              f"; test pin PB5: two ticks take {r['min_us'] / 1000:.4f} to {r['max_us'] / 1000:.4f} ms (TIM5 capture)",
              old["pass"] and r["min_us"] >= 198000 and r["max_us"] <= 202000)


def t2(b):
    points = b.results.data.get("FR-2", {}).get("accuracy", {}).get("points", [])
    if points and not b.user.yes("t2_keep", f"{len(points)} eski nokta var. Onlara ekleyelim mi? (h = sil, baştan)"):
        points = []
    b.user.say("t2", "Sensör ile referans termometreyi ince bir poşete koyup aynı suya batırın; yaklaşık 15, 22, 35, 50, 60 °C.\n"
                     "   Her noktada 5 dakika bekleyin, sonra termometredeki değeri yazın. 60 °C'de alarm çalması normal; topuza basınca susar.")
    while True:
        ref = b.user.number("t2_ref", f"Sensör şu an {b.rec.last('temp_c'):.2f} °C okuyor. Referans termometre kaç °C?")
        if ref is None:
            break
        got = statistics.mean(r["temp_c"] for r in b.collect(10))
        points.append([ref, round(got, 2)])
        print(f"   Referans {ref:.1f}, sensör {got:.2f}, fark {got - ref:+.2f} °C")
    used = [p for p in points if 14 <= p[0] <= 61]
    if not used:
        raise Stop("15-60 °C arasında nokta yok.")
    worst = max(abs(m - r) for r, m in used)
    room = min(used, key=lambda p: abs(p[0] - 25))
    offset = room[0] - room[1]
    after = max(abs(m + offset - r) for r, m in used)
    b.put("FR-2", "accuracy", f"Largest error {worst:.2f} °C at {len(used)} points from {min(p[0] for p in used):.0f} to {max(p[0] for p in used):.0f} °C",
          worst <= 1.0 and len(used) >= 5, points=points)
    if worst > 0.3:
        print(f"   Tek nokta kalibrasyonu: temp.c içinde T_OFFSET_C değerine {offset:+.2f} ekleyin; en büyük fark {after:.2f} °C olur.\n"
              "   Yeniden yükledikten sonra testi baştan yapın.")
    if len(used) < 5:
        print("   En az 5 nokta gerekiyor; testi yeniden açınca kaldığı yerden devam eder.")


def t3(b):
    b.user.enter("t3", "Nucleo A1 ile breadboard c12 (12. satır, PWM) arasına erkek-erkek kablo takın.")
    got = []
    for pct in (10, 50, 90):
        b.duty(pct, 1)
        r = b.link.probe(200)
        if not r or not r["n"]:
            raise Stop("A1'e sinyal gelmiyor: kablo A1 ile 12. satır arasında mı?")
        got.append(r)
        print(f"   Komut %{pct}: {r['freq_hz'] / 1000:.3f} kHz, duty %{r['duty_pct']:.2f}")
    width = []
    for k in range(6):
        b.duty(50 + k / 10, 0.3)
        width.append(b.link.probe(200)["high_us"] * 1000)
    steps = [y - x for x, y in zip(width, width[1:])]
    b.ok(b.link.duty(None), "PI")
    f = [r["freq_hz"] for r in got]
    err = max(abs(r["duty_pct"] - p) for r, p in zip(got, (10, 50, 90)))
    b.put("FR-3", "pwm", f"{min(f) / 1000:.3f} to {max(f) / 1000:.3f} kHz; duty within {err:.2f} points of 10, 50, 90 %; "
          f"each 0.1 % step adds {statistics.mean(steps):.0f} ns to the pulse (TIM5 capture at 84 MHz)",
          24750 <= min(f) and max(f) <= 25250 and err <= 1.0 and min(steps) > 0, duty=[r["duty_pct"] for r in got], pulse_ns=width)


def t4(b):
    b.user.enter("t4", "Nucleo A1 ile breadboard c10 (10. satır, tach) arasına erkek-erkek kablo takın.")
    worst, texts, data = 0, [], []
    for name, start in (("15 % duty", lambda: b.duty(15, 12)), ("600 rpm", lambda: b.manual(600)),
                        ("1200 rpm", lambda: b.manual(1200)), ("100 % duty", lambda: b.duty(100, 12))):
        start()
        t0 = b.now()
        r = b.link.probe(5000, slow=True)
        if not r or r["n"] < 5:
            raise Stop("A1'e sinyal gelmiyor: kablo A1 ile 10. satır arasında mı?")
        shown = statistics.mean(x["measured_rpm"] for x in b.rows(t0))
        real = 30 * r["freq_hz"]                            # tur başına 2 darbe
        e = 100 * (shown - real) / real
        worst = max(worst, abs(e))
        texts.append(f"{real:.0f}")
        data.append([real, shown])
        print(f"   {name}: tach {r['freq_hz']:.2f} Hz = {real:.1f} rpm, ekrandaki {shown:.1f} rpm, fark %{e:+.2f}")
    b.ok(b.link.duty(None), "PI")
    b.put("FR-4", "speed", f"Within {worst:.2f} % of 30 × tachometer frequency at {', '.join(texts)} rpm (TIM5 capture)", worst <= 2, points=data)
    print("   Tur başına 2 darbe varsayımını bir kez ağır çekim videoyla da doğrulayın (menüde V).")


def video(b):
    """Tek kanadı işaretli fanı telefonla ağır çekimde çekip tur saymak: karttan bağımsız kontrol."""
    b.manual(600)
    t0 = b.now()
    b.user.enter("video", "Fan 600 rpm'de. İşaretli kanadı telefonla ağır çekimde en az 3 s çekin.")
    shown = statistics.mean(x["measured_rpm"] for x in b.rows(t0))
    turns = b.user.number("video_turns", "Videoda saydığınız tam tur sayısı")
    frames = b.user.number("video_frames", "Bu turlar kaç kare sürdü")
    fps = b.user.number("video_fps", "Videonun kare hızı (telefonda yazan, örneğin 240)")
    if not (turns and frames and fps):
        raise Stop("Sayılar girilmedi.")
    real = 60 * turns * fps / frames
    print(f"   Video: {real:.1f} rpm, kart: {shown:.1f} rpm, fark %{100 * (shown - real) / real:+.2f}")
    if "speed" in b.results.data.get("FR-4", {}):
        old = b.results.data["FR-4"]["speed"]
        b.put("FR-4", "speed", old["measured"].split("; slow-motion")[0] +
              f"; slow-motion video: {real:.0f} rpm against {shown:.0f} rpm shown",
              old["pass"] and abs(shown - real) <= (0.02 + 2 / frames) * real, points=old.get("points"))


def t5(b):
    b.user.say("t5", "Basamaklar ve sabit hızlar deneniyor, yaklaşık 4 dakika. Fana dokunmayın.")
    b.manual(600)
    b.collect(4)
    t0 = b.now()
    b.ok(b.link.rpm(1500), "Hedef")
    b.collect(14)
    up = [r for r in b.rows(t0) if r["target_rpm"] == 1500]
    before = [r for r in b.rows(t0 - 3) if r["target_rpm"] == 600]
    s0 = up[0]["time_s"]
    r = c.analyse_step([x["time_s"] - s0 for x in up], [x["measured_rpm"] for x in up], 600, 1500, 0.05)
    r3 = c.analyse_step([x["time_s"] - s0 for x in up], [x["measured_rpm"] for x in up], 600, 1500, 0.03)
    b.ok(b.link.rpm(600), "Hedef")
    b.collect(12)
    settle = "not settled" if r["settle_s"] is None else f"{r['settle_s']:.1f} s"
    b.put("FR-5", "step", f"600→1500 rpm: within ±5 % after {settle} (±3 % after {r3['settle_s'] or 0:.1f} s), overshoot {r['overshoot_pct']:.1f} %",
          r["settle_s"] is not None and r["settle_s"] <= 8 and r["overshoot_pct"] <= 10)
    b.put("FR-11", "step", f"automated step test, {len(up)} rows", True)
    plot_step(before + up, s0, b.results.folder / "figure_step.png")

    errors = {}
    for rpm in (500, 800, 1100, 1400, 1700):
        b.ok(b.link.rpm(rpm), "Hedef")
        b.collect(12)
        rows = b.collect(18)
        errors[rpm] = 100 * (statistics.mean(x["measured_rpm"] for x in rows) - rpm) / rpm
        print(f"   {rpm} rpm: ortalama hata %{errors[rpm]:+.2f}")
    worst = max(errors.values(), key=abs)
    b.put("FR-5", "hold", f"mean error at most {abs(worst):.2f} % at 500, 800, 1100, 1400, 1700 rpm (18 s each)", abs(worst) <= 3, errors=errors)


def start_at(b, t_on):
    """T_on ayarlanır, sıcaklık yükselirken fanın kalktığı an yakalanır."""
    b.ok(b.link.t_on(t_on), "T_on")
    b.need(lambda r: r["state"] == "STANDBY", 5, f"T_on {t_on} iken STANDBY olmadı (sensör sıcak kalmış olabilir).")
    b.user.say("heat", f"T_on = {t_on} °C. Sensörü YAVAŞ ısıtın (saç kurutma makinesi 30-40 cm uzaktan).")
    b.need(lambda r: r["state"] == "AUTO", 600, "Fan kalkmadı.")
    t = b.rec.last("temp_c")
    print(f"   Fan {t:.2f} °C'de kalktı")
    return t


def t6(b):
    b.ready()
    b.ok(b.link.t_on(40), "T_on")
    b.ok(b.link.mode(0), "AUTO")
    b.need(lambda r: r["temp_c"] < 24.7, 900, "Sensör 24.7 °C'nin altına inmedi; soğuk bir yere alın.")
    starts = {25: start_at(b, 25)}
    b.need(lambda r: r["temp_c"] >= 25.5, 300, "Sıcaklık 25.5 °C'yi geçmedi.")
    starts[30] = start_at(b, 30)
    t0 = b.now() + 5                                        # kalkış anı eğri karşılaştırmasına girmesin
    b.user.say("heat45", "Isıtmaya yavaşça devam edin, 46 °C'ye kadar.")
    b.need(lambda r: r["temp_c"] >= 46, 900, "46 °C'ye ulaşılmadı.")
    b.user.say("cool", "Isıtmayı bırakın, sensör kendi kendine soğusun.")
    b.need(lambda r: r["temp_c"] < 37.5, 900, "Sensör soğumadı.")
    rows = b.rows(t0)
    starts[40] = start_at(b, 40)
    b.ok(b.link.t_on(30), "T_on")
    t1_ = b.now() + 8                                       # hedef 500'den 1300'e sıçradı, otursun
    b.user.say("cool2", "Isıtmayı bırakın, 28 °C'nin altına kadar soğusun.")
    b.need(lambda r: r["temp_c"] < 28 and r["state"] == "STANDBY", 1200, "28 °C'nin altına inmedi.")
    below = b.now()
    b.need(lambda r: r["measured_rpm"] == 0, 20, "Fan durmadı.")
    stopped = b.now() - below
    rows += b.rows(t1_)

    err = max(abs(t - k) for k, t in starts.items())
    b.put("FR-6", "start", "fan started at " + ", ".join(f"{t:.1f} °C for T_on = {k} °C" for k, t in starts.items()), err <= 0.5)
    pairs = [(rows[i - 20], rows[i]) for i in range(20, len(rows)) if rows[i]["state"] == "AUTO"]
    calm = [r for p, r in pairs if r["time_s"] - p["time_s"] < 2.5 and abs(r["temp_c"] - p["temp_c"]) <= 0.4]
    errors = {}
    for ti in (31, 34, 37.5, 41, 44):
        near = [r for r in calm if abs(r["temp_c"] - ti) <= 0.5]
        if len(near) >= 10:
            want = statistics.mean(curve(r["temp_c"], r["t_on_c"]) for r in near)
            errors[ti] = 100 * (statistics.mean(r["measured_rpm"] for r in near) - want) / want
            print(f"   {ti} °C: eğri {want:.0f} rpm, fark %{errors[ti]:+.2f}")
    worst = max((abs(e) for e in errors.values()), default=99)
    b.put("FR-6", "curve", f"speed within {worst:.1f} % of the curve at {', '.join(f'{t:g}' for t in errors)} °C", worst <= 3 and len(errors) == 5, errors=errors)
    b.put("FR-6", "stop", f"stopped {stopped:.1f} s after T fell below T_on − 2 °C", stopped <= 10)
    plot_curve(calm, b.results.folder / "figure_fan_curve.png")

    t0 = b.now()
    b.user.enter("t6_range", "Topuzu önce sola sonuna kadar, sonra sağa sonuna kadar çevirin (T_on ekranda 25.0 ve 40.0'da durmalı).")
    seen = sorted({r["t_on_c"] for r in b.rows(t0)})
    step = min((y - x for x, y in zip(seen, seen[1:])), default=0)
    b.put("FR-6", "range", f"T_on {seen[0]:.1f} to {seen[-1]:.1f} °C, smallest step {step:.1f} °C", seen[0] == 25 and seen[-1] == 40 and step == 0.5)


def t7(b):
    detect, recover = [], []
    for i in range(3):
        b.manual(1000)
        b.user.say("t7_out", f"{i + 1}/3: Fanın tach kablosunu a10'dan çekin (fanın 3. deliğinden gelen).")
        b.need(lambda r: r["faults"] & 4, 60, "FAN arızası gelmedi.")
        t0 = b.now()
        b.need(lambda r: r["duty_pct"] == 100, 2, "Duty %100 olmadı.")
        b.collect(1.5)
        detect.append(b.diags(t0)[-1]["detect_ms"] / 1000)
        print(f"   Son darbeden {detect[-1]:.2f} s sonra alarm, duty %100. Buzzer ötmeli, ekranda ERR: FAN (akım modülü varsa ERR: TACH WIRE) yazmalı.")
        b.user.say("t7_in", "Kabloyu a10'a geri takın.")
        b.need(lambda r: r["measured_rpm"] > 0 or not r["faults"], 60, "Darbeler geri gelmedi.")
        t1_ = b.now()
        b.need(lambda r: not r["faults"], 10, "Arıza kalkmadı.")
        recover.append(b.now() - t1_)
    b.put("FR-7", "stall", f"alarm at most {max(detect):.2f} s after the last tachometer pulse, 100 % duty; "
          f"normal operation at most {max(recover) + 0.1:.1f} s after the pulses returned (3 trials)", max(detect) <= 2 and max(recover) <= 5)


def t8(b):
    t0 = b.now()
    b.collect(10.5)
    hz = statistics.mean(d["lcd_hz"] for d in b.diags(t0)[1:])
    b.put("FR-8", "lcd", f"LCD refresh {hz:.1f} Hz (firmware counter)", 4.5 <= hz <= 5.5)
    b.manual(1000)
    t0 = b.now()
    b.user.enter("t8_10", "Topuzu TAM 10 çentik sağa çevirin (hedef 1500 rpm olmalı).")
    up = [r["target_rpm"] for r in b.rows(t0)]
    b.user.enter("t8_max", "Topuzu sağa birkaç tur daha çevirin (1700'de durmalı).")
    b.user.enter("t8_min", "Topuzu sola sonuna kadar çevirin (500'de durmalı).")
    seen = sorted({r["target_rpm"] for r in b.rows(t0)})
    r = b.rec.snapshot()[0][-1]
    same = b.user.yes("t8_lcd", f"Ekranda MANUAL, {r['temp_c']:.1f} °C ve hedef {r['target_rpm']} rpm yazıyor mu?")
    good = up[-1] - up[0] == 500 and seen[0] == 500 and seen[-1] == 1700 and all(x % 50 == 0 for x in seen) and same
    b.put("FR-8", "encoder", f"10 detents changed the target by {up[-1] - up[0]} rpm; limits {seen[0]} and {seen[-1]} rpm; "
          f"display {'matches' if same else 'does not match'} telemetry", good)


def t9(b):
    b.ready()
    b.user.say("t9", "100 sağlam, 100 bozuk komut gönderiliyor.")
    b.collect(1.2)
    t_on, before = b.rec.last("t_on_c"), b.rec.last_diag()["rejected"]
    good = struct.pack("<H", round(t_on * 10))
    acks = b.link.acks

    def send(frame, wait):
        while not acks.empty():
            acks.get_nowait()
        b.link.write(frame)
        try:
            return acks.get(timeout=wait)
        except c.queue.Empty:
            return None

    with b.link.lock:
        accepted = sum(send(c.build_frame(c.CMD_SET_TON, i, good), 0.3) == (c.CMD_SET_TON, i, 0) for i in range(100))
        answered = 0
        for i in range(100):                                # başka bir T_on, ama tek biti bozuk
            f = bytearray(c.build_frame(c.CMD_SET_TON, 100 + i, struct.pack("<H", 390)))
            f[random.randrange(1, len(f))] ^= 1 << random.randrange(8)
            answered += send(bytes(f), 0.08) is not None
    b.collect(2.2)
    rejected = b.rec.last_diag()["rejected"] - before
    safe = b.rec.last("t_on_c") == t_on
    b.put("FR-9", "crc", f"{accepted} of 100 valid commands acknowledged; {100 - answered} of 100 corrupted frames rejected (firmware counter +{rejected})",
          accepted == 100 and answered == 0 and safe)


def t10(b):
    b.ready()
    b.user.say("t10_heat", "Saç kurutma makinesiyle sensörü 60 °C'nin üstüne çıkarın (yakından, ama plastikleri eritmeyin).")
    b.need(lambda r: r["temp_c"] >= 60, 600, "60 °C'ye ulaşılmadı.")
    hot = b.now()
    b.need(lambda r: r["faults"] & 2 and r["duty_pct"] == 100, 3, "Aşırı sıcaklık alarmı gelmedi.")
    delay = b.now() - hot
    b.user.say("t10_cool", "Alarm geldi. Isıtmayı bırakın, soğusun.")
    b.need(lambda r: not r["faults"] & 2, 900, "Alarm kalkmadı.")
    clear = b.rec.last("temp_c")
    b.put("FR-10", "overtemp", f"alarm and 100 % duty {max(delay, 0.1):.1f} s after 60 °C; cleared at {clear:.1f} °C", delay <= 1 and clear <= 58.0)

    detect, recover = [], []
    for i in range(2):
        b.collect(3)
        level = b.rec.last("temp_c")
        b.user.say("t10_out", f"{i + 1}/2: Sensörün OUT kablosunu 15. satırdan çekin (100 kΩ yerinde kalsın).")
        b.need(lambda r: r["temp_c"] < level - 1.5, 60, "Okuma düşmedi.")
        t0 = b.now()
        b.need(lambda r: r["faults"] & 1, 5, "Sensör arızası gelmedi.")
        detect.append(b.now() - t0 + 0.1)
        b.user.say("t10_in", f"{detect[-1]:.1f} s'de algılandı. Kabloyu geri takın.")
        low = b.rec.last("temp_c")
        b.need(lambda r: r["temp_c"] > low + 0.5 or not r["faults"] & 1, 60, "Okuma geri gelmedi.")
        t0 = b.now()
        b.need(lambda r: not r["faults"] & 1, 10, "Sensör arızası kalkmadı.")
        recover.append(b.now() - t0 + 0.1)
    b.put("FR-10", "sensor", f"open sensor line flagged in {max(detect):.1f} s, cleared {max(recover):.1f} s after reconnecting", max(detect) <= 2 and max(recover) <= 5)


def t11(b):
    b.ready()
    t0 = b.now()
    b.user.say("t11", "Topuza 10 kez basın; her basıştan sonra yaklaşık 1 saniye bekleyin.")
    presses, state = 0, b.rec.last("state")
    while presses < 10:
        old = state
        b.need(lambda r: (r["state"] == "MANUAL") != (old == "MANUAL"), 60, f"{presses} basış görüldü, devamı gelmedi.")
        state = b.rec.last("state")
        presses += 1
        print(f"   {presses}. basış: {state}")
    b.collect(1.5)
    worst = max(d["ui_latency_ms"] for d in b.diags(t0))
    b.put("NFR-2", "latency", f"at most {worst:.1f} ms over 10 presses (firmware time stamps, from the last sample before the press to the end of the LCD write)",
          0 < worst <= 100)


def t12(b):
    b.user.enter("t12", "USB'yi çekin. Nucleo'daki JP6 (IDD) jumper'ını çıkarın, iki iğneye multimetreyi seri bağlayın\n"
                        "   (DC 200 mA kademesi). Sonra USB'yi takın.")
    b.ready()
    b.manual(1000)
    ma = b.user.number("t12_ma", "Fan 1000 rpm'de. Multimetre kaç mA gösteriyor (bir dakikanın ortalaması)?")
    if ma is None:
        raise Stop("Değer girilmedi.")
    d = b.rec.last_diag()
    b.put("NFR-3", "current", f"{ma:.1f} mA at 1000 rpm (multimeter at JP6; CPU active {d['cpu_pct']:.1f} % of the time)", ma <= 12)


def t13(b):
    if b.rec.last("supply_v") is not None:              # akım modülü takılı: multimetre gerekmez
        b.user.say("t13_ina", "Akım, kartın kendi modülüyle ölçülüyor, yaklaşık 40 saniye.")
        b.duty(100, 8)
        full = statistics.mean(r["fan_ma"] for r in b.collect(6))
        b.ok(b.link.duty(0), "Fanı durdurma")
        b.need(lambda r: r["measured_rpm"] == 0, 30, "Fan durmadı.")
        b.collect(3)
        off = statistics.mean(r["fan_ma"] for r in b.collect(6))
        b.ok(b.link.duty(None), "PI")
        b.put("NFR-4", "full", f"{full:.0f} mA at full speed", full <= 150)
        b.put("NFR-4", "standby", f"{off:.1f} mA with the fan stopped", off <= 20)
        return
    b.user.enter("t13", "Adaptörü çekin. Jak + ile fanın 2 numaralı deliği arasındaki kabloyu çıkarıp yerine multimetreyi seri bağlayın\n"
                        "   (önce 10 A girişi ve kademesi). Sonra adaptörü takın, gerekirse RESET'e basın.")
    b.duty(100, 10)
    full = b.user.number("t13_full", "Fan tam hızda. Kaç mA? (0.12 A = 120)")
    b.ok(b.link.duty(0), "Fanı durdurma")
    b.need(lambda r: r["measured_rpm"] == 0, 30, "Fan durmadı.")
    off = b.user.number("t13_off", "Fan durdu. Kademeyi 200 mA'e alın (kırmızı uç mA girişine). Kaç mA?")
    b.user.enter("t13_back", "Adaptörü çekin, multimetreyi söküp kabloyu eski yerine takın, adaptörü geri takın.\n"
                             "   (Multimetre mA'deyken fanı çalıştırmayın, kalkış akımı sigortasını attırabilir.)")
    b.ok(b.link.duty(None), "PI")
    if full is not None:
        b.put("NFR-4", "full", f"{full:.0f} mA at full speed", full <= 150)
    if off is not None:
        b.put("NFR-4", "standby", f"{off:.1f} mA with the fan stopped", off <= 20)


def t14(b):
    size = [b.user.number(f"t14_{k}", f"Prototipin {name} (mm), adaptör hariç") for k, name in (("w", "eni"), ("d", "boyu"), ("h", "yüksekliği"))]
    mass = b.user.number("t14_g", "Ağırlığı (g), adaptör hariç")
    if None not in size and mass is not None:
        w, d, h = sorted(size[:2], reverse=True) + size[2:]
        b.put("NFR-5", "size", f"{w:.0f} × {d:.0f} × {h:.0f} mm, {mass:.0f} g", w <= 250 and d <= 200 and h <= 150 and mass <= 700)
    cost = b.user.number("t14_tl", "Makbuzların toplamı (TL, KDV ve kargo dahil)")
    if cost is not None:
        b.put("NFR-6", "cost", f"{cost:,.2f} TL (receipts)", cost <= 3000)


def t15(b):
    b.manual(600)
    b.user.say("t15_hold", "Nucleo'daki SİYAH RESET butonuna basın ve basılı tutun; 'BIRAKIN' yazınca bırakın.")
    boots, end = b.rec.boots, time.monotonic() + 60
    last = b.now()
    quiet = time.monotonic()
    while time.monotonic() - quiet < 0.5:                   # telemetri kesilince buton basılmış demektir
        if b.now() != last:
            last, quiet = b.now(), time.monotonic()
        if time.monotonic() > end:
            raise Stop("RESET'e basıldığı görülmedi.")
        time.sleep(0.02)
    left = 5.0 - (time.monotonic() - quiet)
    time.sleep(max(0, left))
    b.user.say("t15_release", "BIRAKIN\a")
    b.need(lambda r: b.rec.boots > boots and r["measured_rpm"] > 0, 15, "Kart geri gelmedi.")
    first = next(r for r in b.rows(last + 1) if r["measured_rpm"] > 0)
    held = first["time_s"] - last
    b.put("NFR-7", "reset", f"{first['measured_rpm']} rpm measured right after a {held:.1f} s reset, from 600 rpm", first["measured_rpm"] >= 1500 and held <= 7)
    b.ready()
    b.collect(2)
    r = c.watchdog_test(b.link, b.rec, b.stop)
    if r is None:
        raise Stop(b.link.message)
    b.put("NFR-7", "watchdog", f"normal operation {r[0]:.1f} s after a forced hang, reset cause: {r[1]}", r[0] <= 6 and r[1] == "watchdog")


def t16(b):
    b.user.say("t16", f"{b.minutes:g} dakikalık kesintisiz çalışma başlıyor. Karta, kablolara ve bilgisayarın uykuya geçmesine dikkat edin.")
    b.ready()
    long_run(b, b.minutes * 60, True)


def plot_rate(b):
    hz = b.user.number("plot", "coolloop.py'yi 1 dakika çalıştırıp Q ile kapatınca yazan 'Grafik saniyede ... kez' değeri")
    if hz is not None:
        b.put("FR-11", "plot", f"plot refresh {hz:.1f} Hz", hz >= 2)


def sensor_check(b):
    """Fan dururken ve tam hızdayken A0: RC filtre gerekli mi, toprak hattı iyi mi?"""
    out = []
    for pct in (0, 100):
        b.duty(pct, 12)
        t0 = b.now()
        b.collect(10)
        d = b.diags(t0)
        out.append((statistics.mean(x["a0_mv"] for x in d), max(x["ripple_mv"] for x in d), max(x["spread_c"] for x in d)))
        print(f"   Duty %{pct}: A0 {out[-1][0]:.2f} mV, anlık oynama {out[-1][1]:.1f} mV, 100 ms ortalamalarda {out[-1][2]:.2f} °C")
    b.ok(b.link.duty(None), "PI")
    shift = (out[1][0] - out[0][0]) / 10
    spread = max(x[2] for x in out)
    good = abs(shift) <= 0.3 and spread <= 0.3
    print(f"   Fan tam hıza çıkınca okuma {shift:+.2f} °C kayıyor. " +
          ("RC filtre gerekmez." if good else "RC filtre takın; kayma sürerse fan GND'sini sensör GND'sinden uzağa alın."))
    b.results.data["sensor_check"] = {"shift_c": shift, "spread_c": spread, "rows": out, "date": f"{datetime.now():%d.%m.%Y %H:%M}"}
    b.results.save()


def fan_sweep(b):
    """Duty-hız eğrisi, artan ve azalan: rapordaki Figure 4b."""
    b.user.say("sweep", "Fan bütün duty değerlerinde deneniyor, yaklaşık 4 dakika.")
    duties = [0, 5, 10, 15, 20, 30, 40, 50, 60, 70, 80, 90, 100]
    out = {"up": [], "down": []}
    for name, order in (("up", duties), ("down", duties[::-1])):
        for pct in order:
            b.duty(pct, 7)
            out[name].append([pct, statistics.mean(r["measured_rpm"] for r in b.collect(2))])
            print(f"   {'artarken' if name == 'up' else 'azalırken'} %{pct}: {out[name][-1][1]:.0f} rpm")
    b.ok(b.link.duty(None), "PI")
    with open(b.results.folder / "fan_sweep.csv", "w", encoding="utf-8") as f:
        f.write("duty_pct,rpm_rising,rpm_falling\n")
        for (d, up), (_, down) in zip(out["up"], out["down"][::-1]):
            f.write(f"{d},{up:.0f},{down:.0f}\n")
    plot_sweep(out, b.results.folder / "figure_duty_speed.png")


# ---------------------------------------------------------------- Proposal'a ek özellikler
def t17(b):
    """X-1: kart takılı fanı kendisi ölçer, sonra onunla hız tutar."""
    b.ready()
    b.user.say("learn", "Kart fanı kendisi ölçüyor, yaklaşık 1 dakika. Fana ve hava yoluna dokunmayın.")
    t0 = b.now()
    fan = c.learn_fan(b.link, b.rec, b.stop)
    if fan is None:
        raise Stop(b.link.message)
    seconds = b.now() - t0
    with open(b.results.folder / "learned_curve.csv", "w", encoding="utf-8") as f:
        f.write("duty_pct,rpm,current_ma\n")
        f.writelines(f"{d},{n},{ma:.1f}\n" for d, n, ma in zip(fan["duty"], fan["rpm"], fan["ma"]))
    plot_learned(fan, b.results.folder / "figure_learned_curve.png")
    low, high = min(n for n in fan["rpm"] if n), max(fan["rpm"])
    b.put("X-1", "learn", f"{low} to {high} rpm learned in {seconds:.0f} s; starts at {fan['start_pct']:g} % duty, keeps turning down to {fan['stop_pct']:g} %",
          seconds <= 120)
    errors = {}
    for rpm in (600, 1000, 1500):
        if rpm > 0.95 * high or rpm < 1.1 * low:
            continue
        b.manual(rpm)
        b.collect(4)
        errors[rpm] = 100 * (statistics.mean(r["measured_rpm"] for r in b.collect(8)) - rpm) / rpm
    worst = max(errors.values(), key=abs)
    b.put("X-1", "hold", f"mean error at most {abs(worst):.2f} % at {', '.join(map(str, errors))} rpm", abs(worst) <= 3, errors=errors)


def t18(b):
    """X-2: karton deneyi. Farkı ölçer, sınırı ona göre ayarlar, sonra uyarıyı üç kez dener."""
    if not b.rec.health.get("learned"):
        raise Stop("Önce 17. testi koşturun: karşılaştırma öğrenilen eğriyle yapılır.")
    b.ok(b.link.airflow_limits(50, 100), "Sınır")               # ölçüm sırasında uyarı vermesin
    b.manual(1500)
    has_ma = b.rec.last("fan_ma") is not None

    def level(rows):
        return statistics.mean(r["duty_pct"] for r in rows), statistics.mean(r["fan_ma"] for r in rows) if has_ma else 0.0

    free, blocked = [], []
    for i in range(2):
        b.collect(10)
        free.append(level(b.collect(8)))
        b.user.enter("air_on", f"{i + 1}/2: Düz kartonu fanın ÇITALI tarafına, çerçeveye yaslayıp tutun (açık taraftan değil, kanada değer).")
        b.collect(12)
        blocked.append(level(b.collect(8)))
        b.user.enter("air_off", "Kartonu çekin.")
    d_duty = statistics.mean(y[0] - x[0] for x, y in zip(free, blocked))
    d_ma = statistics.mean(100 * (y[1] - x[1]) / x[1] for x, y in zip(free, blocked)) if has_ma else 0.0
    spread = abs(free[0][0] - free[1][0])
    print(f"   Aynı hız (1500 rpm) için karton takılınca: duty {d_duty:+.1f} puan" + (f", akım %{d_ma:+.1f}" if has_ma else ""))
    by_duty, by_ma = abs(d_duty) >= max(1.5, 4 * spread), has_ma and abs(d_ma) >= 6
    change = f"duty {d_duty:+.1f} points" + (f", current {d_ma:+.1f} %" if has_ma else "")
    if not (by_duty or by_ma):
        b.ok(b.link.airflow_limits(3, 12), "Sınır")
        b.put("X-2", "block", f"change with the outlet covered is too small to detect ({change} at 1500 rpm)", False)
        print("   Bu fanda tıkanıklık ayırt edilemiyor: bu özelliği demoya ve rapora çalışan özellik olarak koymayın.")
        return
    limits = (max(1.0, abs(d_duty) / 2) if by_duty else 50, max(4.0, abs(d_ma) / 2) if by_ma else 100)
    b.ok(b.link.airflow_limits(*limits), "Sınır")
    print(f"   Uyarı sınırı farkın yarısı: duty {limits[0]:.1f} puan" + (f", akım %{limits[1]:.0f}" if has_ma else "") + " (karta kaydedildi)")
    b.collect(12)
    if b.rec.last("diagnosis") != "OK":
        raise Stop("Hava yolu açıkken uyarı var. 17. testi yeniden koşturun, sonra bunu.")

    t_first, on, off = b.now(), [], []
    for i in range(3):
        b.user.enter("air_on", f"{i + 1}/3: Enter'a basıp HEMEN kartonu yaslayın.")
        t0 = b.now()
        b.need(lambda r: r["diagnosis"] == "AIRFLOW", 40, "Uyarı gelmedi.")
        on.append(b.now() - t0)
        print(f"   {on[-1]:.1f} s'de uyarı. Ekranda AIR BLOCKED yazmalı.")
        b.collect(3)
        b.user.enter("air_off", "Enter'a basıp HEMEN kartonu çekin.")
        t0 = b.now()
        b.need(lambda r: r["diagnosis"] == "OK", 40, "Uyarı kalkmadı.")
        off.append(b.now() - t0)
        b.collect(6)
    plot_airflow(b.rows(t_first - 5), b.results.folder / "figure_airflow.png")
    b.put("X-2", "block", f"outlet covered at 1500 rpm: {change}; warning at most {max(on):.1f} s after covering, cleared {max(off):.1f} s after opening (3 trials)",
          max(on) <= 15, limits=limits)


def t19(b):
    """X-3: adaptör, 12 V kablosu ve tach kablosu sırayla çekilir; kart nedeni kendisi söyler."""
    if b.rec.last("supply_v") is None:
        raise Stop("Akım modülü bağlı değil: neden yalnız onunla ayrılır.")

    def wait_for(name, first_sign):
        """İlk belirtiden adın ekrana gelmesine kadar geçen süre."""
        b.need(first_sign, 120, "Belirti görülmedi.")
        t0 = b.now()
        b.need(lambda r: r["diagnosis"] == name, 20, f"{name} teşhisi gelmedi, kart {b.rec.last('diagnosis')} diyor.")
        b.collect(2)
        if b.rec.last("diagnosis") != name:
            raise Stop(f"Teşhis {name} iken {b.rec.last('diagnosis')} oldu.")
        seconds = b.now() - t0 - 2
        print(f"   {seconds:.1f} s'de: {name} ({c.DIAG_TEXT[name]})")
        return seconds

    def healthy():
        b.need(lambda r: r["diagnosis"] == "OK" and not r["faults"], 120, "Arıza kalkmadı.", hold=20)

    b.manual(1000)
    b.user.say("cause_tach", "Fanın tach kablosunu a10'dan çekin (fanın 3. deliğinden gelen).")
    s = wait_for("TACH WIRE", lambda r: r["measured_rpm"] == 0 or r["faults"] & 4)
    b.put("X-3", "tach", f"TACH WIRE in {s:.1f} s", s <= 10)
    b.user.say("cause_tach_in", "Tach kablosunu geri takın.")
    healthy()

    b.manual(1000)
    b.user.say("cause_12v", "Adaptörü PRİZDEN çekin.")
    s = wait_for("NO 12V", lambda r: r["supply_v"] is not None and r["supply_v"] < 9)
    b.put("X-3", "12v", f"NO 12V in {s:.1f} s", s <= 10)
    b.user.say("cause_fan", "Adaptör prizden çekiliyken modülün VIN- klemensindeki kabloyu sökün, sonra adaptörü takın.\n"
                            "   (Bu sırayla yapın: açıkta kalan kabloda 12 V olmasın.)")
    s = wait_for("NO FAN", lambda r: r["supply_v"] is not None and r["supply_v"] > 9)
    b.put("X-3", "fan", f"NO FAN in {s:.1f} s", s <= 10)
    b.user.say("cause_fan_in", "Adaptörü prizden çekin, kabloyu VIN- klemensine geri takın, adaptörü takın.")
    healthy()


def t20(b):
    """X-4: LM35 kablosu çekilir, topuza basılınca kart kendi iç sensörüyle AUTO'da devam eder."""
    b.ready()
    if b.rec.last("state") == "MANUAL":
        b.ok(b.link.mode(0), "AUTO")
    b.need(lambda r: b.rec.health.get("backup_ready"), 30, "LM35 sağlam okunmuyor, fark öğrenilemedi.")
    before = statistics.mean(r["temp_c"] for r in b.collect(20))
    b.user.say("backup_out", "Sensörün OUT kablosunu 15. satırdan çekin (100 kΩ yerinde kalsın).")
    b.need(lambda r: r["faults"] & 1 and r["duty_pct"] == 100, 60, "Sensör arızası gelmedi.")
    b.user.say("backup_key", "Alarm çalıyor, fan tam hızda. Şimdi topuza bir kez basın.")
    b.need(lambda r: r["backup"] and not r["faults"], 60, "Yedek sensöre geçmedi.")
    b.collect(2)
    estimate = statistics.mean(r["temp_c"] for r in b.collect(20))
    b.user.say("backup_in", "Kabloyu geri takın.")
    b.need(lambda r: not r["backup"] and not r["faults"], 60, "LM35'e dönmedi.")
    b.collect(3)
    after = statistics.mean(r["temp_c"] for r in b.collect(10))
    lm35 = (before + after) / 2
    b.put("X-4", "backup", f"AUTO continued on the MCU sensor at {estimate:.1f} °C; LM35 read {before:.1f} °C before and {after:.1f} °C after",
          abs(estimate - lm35) <= 3)


# ---------------------------------------------------------------- Rapor grafikleri
BLUE, ORANGE, GRAY, GRID = "#2a78d6", "#eb6834", "#5f5e5a", "#e4e3df"


def figure(ylabel, xlabel, size=(5.2, 3.1)):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#8f8d84"})
    fig, ax = plt.subplots(figsize=size)
    ax.set_ylabel(ylabel)
    ax.set_xlabel(xlabel)
    ax.grid(axis="y", color=GRID, lw=0.7)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    return plt, fig, ax


def finish(plt, fig, path):
    fig.tight_layout()
    fig.savefig(path, dpi=300)
    plt.close(fig)
    print("   Grafik:", path.name)


def plot_step(rows, s0, path):
    plt, fig, ax = figure("Fan speed (rpm)", "Time after the step (s)")
    t = [r["time_s"] - s0 for r in rows]
    ax.axhspan(1500 * 0.95, 1500 * 1.05, color=BLUE, alpha=0.10, lw=0)
    ax.plot(t, [r["target_rpm"] for r in rows], color=GRAY, ls="--", lw=1.2, drawstyle="steps-post", label="Target")
    ax.plot(t, [r["measured_rpm"] for r in rows], color=BLUE, lw=1.8, label="Measured")
    ax.set_xlim(t[0], t[-1])
    ax.set_ylim(0, 1800)
    ax.text(t[-1], 1500 * 1.05 + 20, "±5 % band", ha="right", va="bottom", color=GRAY, fontsize=8)
    ax.legend(frameon=False, loc="lower right")
    finish(plt, fig, path)


def plot_curve(rows, path):
    if not rows:
        return
    plt, fig, ax = figure("Fan speed (rpm)", "Temperature above $T_{on}$ (°C)")
    ax.plot([r["temp_c"] - r["t_on_c"] for r in rows], [r["measured_rpm"] for r in rows], ".", ms=3, color=BLUE, label="Measured")
    ax.plot([-2, 0, 15, 17], [500, 500, 1700, 1700], color="#1a1a19", ls="--", lw=1, label="Fan curve")
    ax.set_xlim(-3, 17.5)
    ax.set_xticks([0, 5, 10, 15])
    ax.set_ylim(0, 1900)
    ax.legend(frameon=False, loc="lower right")
    finish(plt, fig, path)


def plot_sweep(out, path):
    plt, fig, ax = figure("Fan speed (rpm)", "PWM duty (%)")
    ax.plot(*zip(*out["up"]), "o-", color=BLUE, lw=1.6, ms=4.5, label="Duty rising")
    ax.plot(*zip(*out["down"]), "s--", color=ORANGE, lw=1.4, ms=4, label="Duty falling")
    ax.set_xlim(0, 101)
    ax.set_ylim(0, 2200)
    ax.legend(frameon=False, loc="upper left")
    finish(plt, fig, path)


def plot_learned(fan, path):
    points = [(d, n, ma) for d, n, ma in zip(fan["duty"], fan["rpm"], fan["ma"]) if n]
    plt, fig, ax = figure("Fan speed (rpm)", "PWM duty (%)")
    ax.plot([p[0] for p in points], [p[1] for p in points], "o-", color=BLUE, lw=1.6, ms=4.5)
    ax.set_xlim(0, 101)
    ax.set_ylim(0, 1.1 * max(p[1] for p in points))
    ax.annotate(f"starts at {fan['start_pct']:g} %", (fan["start_pct"], 0), xytext=(fan["start_pct"] + 4, 0.06 * points[-1][1]), color=GRAY, fontsize=8)
    ax.axvline(fan["start_pct"], color=GRAY, lw=0.9, ls="--")
    finish(plt, fig, path)


def plot_airflow(rows, path):
    """Duty ve (varsa) akım ayrı eksenlerde; uyarı verilen süre taralı."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.rcParams.update({"font.size": 9, "axes.edgecolor": "#8f8d84"})
    series = [("duty_pct", "PWM duty (%)")]
    if rows[-1].get("fan_ma") is not None:
        series.append(("fan_ma", "Fan current (mA)"))
    fig, axes = plt.subplots(len(series), 1, figsize=(5.2, 1.0 + 1.6 * len(series)), sharex=True, squeeze=False)
    t0 = rows[0]["time_s"]
    t = [r["time_s"] - t0 for r in rows]
    spans, start = [], None
    for ti, r in zip(t, rows):
        warn = r["diagnosis"] == "AIRFLOW"
        if warn and start is None:
            start = ti
        if not warn and start is not None:
            spans.append((start, ti))
            start = None
    if start is not None:
        spans.append((start, t[-1]))
    for (key, label), ax in zip(series, axes[:, 0]):
        for i, (x0, x1) in enumerate(spans):
            ax.axvspan(x0, x1, color=ORANGE, alpha=0.18, lw=0, label="Airflow warning" if i == 0 else None)
        y = [r[key] for r in rows]
        ax.plot(t, y, color=BLUE, lw=1.4)
        pad = max(1.0, 0.25 * (max(y) - min(y)))
        ax.set_ylim(min(y) - pad, max(y) + pad)
        ax.set_ylabel(label)
        ax.grid(axis="y", color=GRID, lw=0.7)
        ax.set_axisbelow(True)
        ax.spines[["top", "right"]].set_visible(False)
    axes[0, 0].legend(frameon=False, loc="lower left", bbox_to_anchor=(0, 1.0), borderaxespad=0.2)
    axes[-1, 0].set_xlabel("Time (s)")
    axes[-1, 0].set_xlim(t[0], t[-1])
    finish(plt, fig, path)


TESTS = {
    "1": (t1, "Kontrol periyodu (FR-1, NFR-1)", "2 dk"),
    "2": (t2, "Sıcaklık doğruluğu (FR-2)", "referans termometre, su"),
    "3": (t3, "PWM frekansı ve duty (FR-3)", "A1 - c12 kablosu"),
    "4": (t4, "Hız ölçümü (FR-4)", "A1 - c10 kablosu"),
    "5": (t5, "Basamak ve sabit hızlar (FR-5)", "4 dk"),
    "6": (t6, "AUTO fan eğrisi (FR-6)", "saç kurutma makinesi, 15 dk"),
    "7": (t7, "Fan arızası (FR-7)", "tach kablosunu çekip takma"),
    "8": (t8, "Ekran ve encoder (FR-8)", "2 dk"),
    "9": (t9, "Sağlam ve bozuk komutlar (FR-9)", "1 dk"),
    "10": (t10, "Aşırı sıcaklık ve kopuk sensör (FR-10)", "saç kurutma makinesi"),
    "11": (t11, "Girdi - ekran gecikmesi (NFR-2)", "10 basış"),
    "12": (t12, "MCU akımı (NFR-3)", "multimetre, JP6"),
    "13": (t13, "12 V akımı (NFR-4)", "akım modülü, yoksa multimetre"),
    "14": (t14, "Boyut, ağırlık, maliyet (NFR-5, NFR-6)", "cetvel, tartı, makbuzlar"),
    "15": (t15, "RESET ve watchdog (NFR-7)", "1 dk"),
    "16": (t16, "30 dakika kesintisiz (NFR-8, FR-1, NFR-1, FR-9 hızı)", "30 dk"),
    "17": (t17, "EK: fanı kendisi öğrenme", "2 dk"),
    "18": (t18, "EK: tıkalı hava yolu, karton deneyi (önce 17)", "12 cm'den büyük düz karton, 5 dk"),
    "19": (t19, "EK: arıza nedenini söyleme", "akım modülü, 5 dk"),
    "20": (t20, "EK: yedek sıcaklık sensörü", "2 dk"),
    "s": (sensor_check, "Sensör gürültüsü, RC filtre kararı", "yeni LM35 takılınca"),
    "f": (fan_sweep, "Duty - hız eğrisi (rapor Figure 4b)", "4 dk"),
    "p": (plot_rate, "Grafik yenileme hızı (FR-11)", "coolloop.py'den okunur"),
    "v": (video, "Ağır çekim videoyla hız (FR-4 kontrolü)", "telefon, işaretli kanat"),
}


def show_menu(results):
    print("\n--- CoolLoop testleri ---")
    for key, (_, name, needs) in TESTS.items():
        print(f"  {key:>2}  {name:<62} [{needs}]")
    done = sum(all(p in results.data.get(r, {}) and results.data[r][p]["pass"] for p in parts) for r, (_, _, parts) in REQUIREMENTS.items())
    extra = sum(all(p in results.data.get(r, {}) and results.data[r][p]["pass"] for p in parts) for r, (_, _, parts) in EXTRAS.items())
    print(f"  Geçen gereksinim: {done}/{len(REQUIREMENTS)}   Ek özellik: {extra}/{len(EXTRAS)}   Tablo: {results.folder / 'RESULTS.md'}")


def run(b, key):
    fn, name, _ = TESTS[key]
    print(f"\n=== {key}. {name} ===")
    try:
        fn(b)
    except Stop as e:
        print(f"   YARIM KALDI: {e}")
        return False
    return True


def main():
    ap = argparse.ArgumentParser(description="CoolLoop gereksinim testleri")
    ap.add_argument("tests", nargs="*", help="test numaraları; boşsa menü açılır")
    ap.add_argument("--port")
    ap.add_argument("--minutes", type=float, default=30, help="16. testin süresi")
    args = ap.parse_args()
    b = None
    try:
        b = Bench(args.port or c.find_port(), User(), minutes=args.minutes)
        if args.tests:
            for key in args.tests:
                run(b, key.lower()) if key.lower() in TESTS else print("Böyle bir test yok:", key)
            return
        while True:
            show_menu(b.results)
            key = input("Test numarası (q = çık): ").strip().lower()
            if key == "q":
                return
            if key in TESTS:
                run(b, key)
    except Stop as e:
        print(e)
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        if b:
            if b.rec.last("state") == "MANUAL":
                b.link.mode(0)
            b.close()


if __name__ == "__main__":
    main()
