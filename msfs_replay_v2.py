"""
MSFS Replay - nagrywa lot i pozwala odtworzyć powtórkę zaraz po lądowaniu.
Działa z MSFS 2024 (i 2020) przez SimConnect.

Instalacja:   pip install SimConnect
Uruchomienie: python msfs_replay_v2.py   (najpierw uruchom MSFS i wejdź w lot)

WAŻNE: w ustawieniach MSFS wyłącz "wykrywanie rozbicia" (crash detection)
i awarie od przeciążeń, inaczej odtwarzanie może wywołać reset lotu.
"""
import json
import math
import os
import re
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox

from SimConnect import AircraftEvents, AircraftRequests, SimConnect

RATE_HZ = 30
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
ANGLE_VARS = {"PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES", "PLANE_HEADING_DEGREES_TRUE"}
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION", "SIM_ON_GROUND",
              "GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT",
              "AIRSPEED_INDICATED"]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def catmull_rom(p0, p1, p2, p3, t):
    t2, t3 = t * t, t * t * t
    return 0.5 * (
        2 * p1
        + (-p0 + p2) * t
        + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
        + (-p0 + 3 * p1 - 3 * p2 + p3) * t3
    )


# Kąty z SimConnect (PLANE_*_DEGREES) są w RADIANACH. Pochylenie: dodatnie = nos w dół,
# przechył: dodatni = w lewo. Interpolujemy je kwaternionami, bo to zawsze najkrótszy
# obrót i działa przy beczkach, pętlach i przejściu kursu przez północ.
def euler_to_quat(psi, theta, phi):
    pitch, roll = -theta, -phi
    cy, sy = math.cos(psi / 2), math.sin(psi / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return yaw % (2 * math.pi), -pitch, -roll  # kurs, pochylenie, przechył


def slerp(q0, q1, t):
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0:
        q1 = tuple(-c for c in q1)
        dot = -dot
    if dot > 0.9995:
        r = tuple(a + t * (b - a) for a, b in zip(q0, q1))
    else:
        th = math.acos(dot)
        s0 = math.sin((1 - t) * th) / math.sin(th)
        s1 = math.sin(t * th) / math.sin(th)
        r = tuple(s0 * a + s1 * b for a, b in zip(q0, q1))
    n = math.sqrt(sum(c * c for c in r)) or 1.0
    return tuple(c / n for c in r)


class Replay:
    def __init__(self):
        self.sm = self.aq = self.ae = None
        self.frames = []
        self.state = "idle"  # idle / armed / recording / playing / paused
        self.pos = 0.0
        self.speed = 1.0
        self.snapshot = None
        self.thread = None
        self.landed_event = False
        self.auto = False
        self.tel = (None, None)  # (wysokość ft, prędkość kt)
        self.rec_hz = 0.0  # ile próbek na sekundę faktycznie nagrywamy

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)

    def get(self, name):
        try:
            return self.aq.get(name)
        except Exception:
            return None

    def read_frame_vars(self):
        return {n: self.get(n) for n in ALL_VARS}

    def duration(self):
        return self.frames[-1]["t"] if self.frames else 0.0

    # ---------- nagrywanie ----------
    def start_record(self, auto=False):
        self.stop()
        self.frames = []
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self.thread = threading.Thread(target=self._record_loop, daemon=True)
        self.thread.start()

    def _record_loop(self):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        last_t = None
        while self.state in ("armed", "recording"):
            if self.state == "armed":
                on_ground = self.get("SIM_ON_GROUND")
                self.tel = (self.get("PLANE_ALTITUDE"), self.get("AIRSPEED_INDICATED"))
                if on_ground is not None and not on_ground:
                    airborne_since = airborne_since or time.perf_counter()
                    if time.perf_counter() - airborne_since > 1.0:
                        self.state = "recording"
                else:
                    airborne_since = None
                time.sleep(1 / RATE_HZ)
                continue

            # poza (6 zmiennych) w każdej próbce, jedna "wolna" zmienna na próbkę
            v = {n: self.get(n) for n in POS_VARS}
            name = SLOW_CYCLE[cycle % len(SLOW_CYCLE)]
            slow[name] = self.get(name)
            cycle += 1
            v.update(slow)

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else now
                self.frames.append({"t": now - t0, "v": v})
                self.tel = (v.get("PLANE_ALTITUDE"), v.get("AIRSPEED_INDICATED"))
                if last_t is not None and now > last_t:
                    self.rec_hz = 0.8 * self.rec_hz + 0.2 * (1.0 / (now - last_t))
                last_t = now

            on_ground = slow.get("SIM_ON_GROUND")
            gs = slow.get("GROUND_VELOCITY") or 0  # węzły
            if self.auto:
                if on_ground is not None and not on_ground:
                    was_airborne = True
                # koniec: po locie, na ziemi, prędkość poniżej 20 kt przez 3 s
                if was_airborne and on_ground and gs < 20:
                    slow_since = slow_since or now
                    if now - slow_since > 3.0:
                        self.state = "idle"
                        self.autosave()
                        self.landed_event = True
                        return
                else:
                    slow_since = None

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                self.ae.find(ev)(1 if on else 0)
            except Exception:
                pass

    def start_play(self):
        if self.state == "paused":
            self.state = "playing"
            return
        if len(self.frames) < 2:
            return
        self.stop()
        self.snapshot = self.read_frame_vars()  # gdzie stoi samolot teraz
        self.pos = 0.0
        self.state = "playing"
        self.thread = threading.Thread(target=self._play_loop, daemon=True)
        self.thread.start()

    def _set(self, name, val):
        try:
            self.aq.set(name, val)
        except Exception:
            pass

    def _apply(self, t):
        fr = self.frames
        lo, hi = 0, len(fr) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if fr[mid]["t"] <= t:
                lo = mid
            else:
                hi = mid
        i0 = max(lo - 1, 0)
        i3 = min(hi + 1, len(fr) - 1)
        a, b = fr[lo], fr[hi]
        k = min(max((t - a["t"]) / ((b["t"] - a["t"]) or 1e-6), 0.0), 1.0)

        # pozycja i stery: gładka krzywa
        for name in ("PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE") + tuple(SMOOTH_EXTRA):
            p = [fr[i]["v"].get(name) for i in (i0, lo, hi, i3)]
            if any(x is None for x in p):
                continue
            self._set(name, catmull_rom(*p, k))

        # orientacja: kwaterniony (najkrótszy obrót, bez fałszywych beczek)
        try:
            ka, kb = a["v"], b["v"]
            qa = euler_to_quat(ka["PLANE_HEADING_DEGREES_TRUE"], ka["PLANE_PITCH_DEGREES"], ka["PLANE_BANK_DEGREES"])
            qb = euler_to_quat(kb["PLANE_HEADING_DEGREES_TRUE"], kb["PLANE_PITCH_DEGREES"], kb["PLANE_BANK_DEGREES"])
            psi, theta, phi = quat_to_euler(slerp(qa, qb, k))
            self._set("PLANE_HEADING_DEGREES_TRUE", psi)
            self._set("PLANE_PITCH_DEGREES", theta)
            self._set("PLANE_BANK_DEGREES", phi)
        except (KeyError, TypeError):
            pass
        for name in STEP_EXTRA:
            val = a["v"].get(name)
            if val is not None:
                self._set(name, val)
        self.tel = (a["v"].get("PLANE_ALTITUDE"), a["v"].get("AIRSPEED_INDICATED"))

    def _play_loop(self):
        self._freeze(True)
        last = time.perf_counter()
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break
            time.sleep(1 / RATE_HZ)
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot tam, gdzie stał, i odmroź fizykę."""
        if self.snapshot:
            for n in POS_VARS:
                if self.snapshot.get(n) is not None:
                    self._set(n, self.snapshot[n])
            time.sleep(0.2)
        self._freeze(False)
        self.state = "idle"

    def stop(self):
        was = self.state
        self.state = "idle"
        if was in ("playing", "paused") and self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            self.frames = json.load(f)["frames"]
        self.pos = 0.0


# ======================= INTERFEJS =======================
BG = "#f1efe8"          # tło okna
CARD = "#ffffff"        # karta
NEUTRAL = "#f4f3ee"     # pola wewnątrz karty
BORDER = "#dcdad2"
TEXT = "#1f1f1e"
MUTED = "#6b6a65"
ACCENT = "#185fa5"
ACCENT_BG = "#e6f1fb"
DANGER = "#d93025"
BTN = "#e9e7df"
OK_BG, OK_FG = "#eaf3de", "#27500a"
BAD_BG, BAD_FG = "#fcebeb", "#791f1f"
FONT = "Segoe UI"


def fmt(sec):
    sec = int(max(sec, 0))
    return f"{sec // 60:02d}:{sec % 60:02d}"


class RoundButton(tk.Canvas):
    def __init__(self, parent, size, fill, fg, text, command, font_size=14):
        super().__init__(parent, width=size, height=size, bg=CARD, highlightthickness=0, cursor="hand2")
        self.cmd = command
        self.oval = self.create_oval(2, 2, size - 2, size - 2, fill=fill, outline=fill)
        self.txt = self.create_text(size / 2, size / 2, text=text, fill=fg,
                                    font=("Segoe UI Symbol", font_size))
        self.bind("<Button-1>", lambda e: self.cmd())

    def set_text(self, t):
        self.itemconfig(self.txt, text=t)


class Progress(tk.Canvas):
    def __init__(self, parent, on_seek):
        super().__init__(parent, height=16, bg=CARD, highlightthickness=0, cursor="hand2")
        self.on_seek = on_seek
        self.frac = 0.0
        self.dragging = False
        self.bind("<Configure>", lambda e: self.draw())
        self.bind("<Button-1>", self._press)
        self.bind("<B1-Motion>", self._move)
        self.bind("<ButtonRelease-1>", self._release)

    def draw(self):
        w = max(self.winfo_width(), 20)
        self.delete("all")
        x = 7 + (w - 14) * self.frac
        self.create_rectangle(7, 6, w - 7, 10, fill=NEUTRAL, outline=BORDER)
        self.create_rectangle(7, 6, x, 10, fill=ACCENT, outline=ACCENT)
        self.create_oval(x - 6, 2, x + 6, 14, fill=ACCENT, outline=ACCENT)

    def set(self, frac):
        if not self.dragging:
            self.frac = min(max(frac, 0.0), 1.0)
            self.draw()

    def _pos(self, e):
        w = max(self.winfo_width() - 14, 1)
        self.frac = min(max((e.x - 7) / w, 0.0), 1.0)
        self.draw()
        self.on_seek(self.frac)

    def _press(self, e):
        self.dragging = True
        self._pos(e)

    def _move(self, e):
        if self.dragging:
            self._pos(e)

    def _release(self, e):
        self.dragging = False


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MSFS Replay")
        self.geometry("400x730")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.files = []
        self.speed_labels = {}

        card = tk.Frame(self, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        card.pack(fill="both", expand=True, padx=14, pady=14)
        box = tk.Frame(card, bg=CARD)
        box.pack(fill="both", expand=True, padx=16, pady=14)

        # nagłówek
        head = tk.Frame(box, bg=CARD)
        head.pack(fill="x", pady=(0, 12))
        tk.Label(head, text="\u2708  MSFS Replay", bg=CARD, fg=TEXT,
                 font=(FONT, 13, "bold")).pack(side="left")
        self.badge = tk.Label(head, text="Niepołączono", bg=BAD_BG, fg=BAD_FG,
                              font=(FONT, 9), padx=10, pady=3, cursor="hand2")
        self.badge.pack(side="right")
        self.badge.bind("<Button-1>", lambda e: self.try_connect())

        # status
        st = tk.Frame(box, bg=NEUTRAL)
        st.pack(fill="x", pady=(0, 14))
        tk.Label(st, text="Status", bg=NEUTRAL, fg=MUTED, font=(FONT, 9)).pack(pady=(10, 0))
        self.status = tk.Label(st, text="Połącz z MSFS", bg=NEUTRAL, fg=TEXT, font=(FONT, 16, "bold"))
        self.status.pack()
        self.tel = tk.Label(st, text="", bg=NEUTRAL, fg=MUTED, font=(FONT, 10))
        self.tel.pack(pady=(2, 10))

        # przyciski
        row = tk.Frame(box, bg=CARD)
        row.pack(pady=(0, 14))
        self.b_stop = RoundButton(row, 48, BTN, TEXT, "\u25A0", self.on_stop, 14)
        self.b_stop.pack(side="left", padx=9)
        self.b_rec = RoundButton(row, 64, DANGER, "#ffffff", "\u25CF", self.on_record, 22)
        self.b_rec.pack(side="left", padx=9)
        self.b_play = RoundButton(row, 48, BTN, TEXT, "\u25B6", self.on_play, 14)
        self.b_play.pack(side="left", padx=9)

        # pasek postępu
        self.bar = Progress(box, self.on_seek)
        self.bar.pack(fill="x")
        times = tk.Frame(box, bg=CARD)
        times.pack(fill="x", pady=(2, 10))
        self.t_left = tk.Label(times, text="00:00", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.t_left.pack(side="left")
        self.t_right = tk.Label(times, text="00:00", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.t_right.pack(side="right")

        # prędkość
        sp = tk.Frame(box, bg=CARD)
        sp.pack(pady=(0, 8))
        for label, val in [("0.5x", 0.5), ("1x", 1.0), ("2x", 2.0), ("4x", 4.0)]:
            lb = tk.Label(sp, text=label, font=(FONT, 10), padx=11, pady=4, cursor="hand2",
                          highlightthickness=1)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, v=val: self.set_speed(v))
            self.speed_labels[val] = lb
        self.set_speed(1.0)

        # auto
        self.auto = tk.BooleanVar(value=True)
        tk.Checkbutton(box, text="Auto: nagrywaj od startu do lądowania", variable=self.auto,
                       bg=CARD, fg=TEXT, activebackground=CARD, selectcolor=CARD,
                       font=(FONT, 9)).pack(pady=(0, 10))

        # lista lotów
        tk.Label(box, text="Zapisane loty", bg=CARD, fg=MUTED, font=(FONT, 9),
                 anchor="w").pack(fill="x")
        self.lb = tk.Listbox(box, height=6, bd=0, relief="flat", font=(FONT, 10),
                             bg=CARD, fg=TEXT, highlightthickness=1,
                             highlightbackground=BORDER, highlightcolor=ACCENT,
                             selectbackground=ACCENT_BG, selectforeground=TEXT, activestyle="none")
        self.lb.pack(fill="both", expand=True, pady=(4, 8))
        self.lb.bind("<Double-Button-1>", self.on_pick)
        self.lb.bind("<Return>", self.on_pick)

        bot = tk.Frame(box, bg=CARD)
        bot.pack()
        tk.Button(bot, text="Zapisz jako…", command=self.on_save, relief="flat", bg=BTN,
                  fg=TEXT, font=(FONT, 9), padx=10, pady=3).pack(side="left", padx=4)
        tk.Button(bot, text="Wczytaj…", command=self.on_load, relief="flat", bg=BTN,
                  fg=TEXT, font=(FONT, 9), padx=10, pady=3).pack(side="left", padx=4)

        self.refresh_list()
        self.after(500, lambda: self.try_connect(silent=True))
        self.tick()

    # ---------- lista lotów ----------
    def refresh_list(self):
        self.lb.delete(0, "end")
        self.files = []
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json"):
                continue
            m = re.match(r"lot_(\d{4})-(\d\d)-(\d\d)_(\d\d)-(\d\d)-(\d\d)(?:_(\d+)s)?\.json", n)
            if m:
                y, mo, d, h, mi, _, secs = m.groups()
                dur = fmt(int(secs)) if secs else "--:--"
                text = f"  {d}.{mo}.{y}, {h}:{mi}        {dur}"
            else:
                text = f"  {n}"
            self.files.append(os.path.join(SAVE_DIR, n))
            self.lb.insert("end", text)

    def on_pick(self, _=None):
        sel = self.lb.curselection()
        if sel:
            self.r.stop()
            self.r.load(self.files[sel[0]])

    # ---------- akcje ----------
    def try_connect(self, silent=False):
        if self.r.sm:
            return
        try:
            self.r.connect()
        except Exception as e:
            if not silent:
                messagebox.showerror(
                    "Błąd",
                    f"Nie udało się połączyć z MSFS.\nUruchom symulator i lot, potem kliknij znaczek "
                    f"\"Niepołączono\" u góry.\n\n{e}")

    def need(self):
        if not self.r.sm:
            self.try_connect()
        return bool(self.r.sm)

    def on_record(self):
        if not self.need():
            return
        if self.r.state in ("armed", "recording"):
            self.on_stop()
        else:
            self.r.start_record(auto=self.auto.get())

    def on_stop(self):
        was_rec = self.r.state in ("recording", "armed")
        self.r.stop()
        if was_rec:
            self.r.autosave()
            self.refresh_list()

    def on_play(self):
        if not self.need():
            return
        if self.r.state == "playing":
            self.r.state = "paused"
        elif self.r.state == "paused":
            self.r.state = "playing"
        else:
            self.r.start_play()

    def set_speed(self, v):
        self.r.speed = v if hasattr(self, "r") else 1.0
        for val, lb in self.speed_labels.items():
            if val == v:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT)
            else:
                lb.config(bg=CARD, fg=TEXT, highlightbackground=BORDER)

    def on_seek(self, frac):
        if self.r.duration():
            self.r.pos = frac * self.r.duration()

    def on_save(self):
        if not self.r.frames:
            return
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = filedialog.asksaveasfilename(initialdir=SAVE_DIR, defaultextension=".json",
                                         filetypes=[("Replay", "*.json")])
        if p:
            self.r.save(p)
            self.refresh_list()

    def on_load(self):
        p = filedialog.askopenfilename(initialdir=SAVE_DIR, filetypes=[("Replay", "*.json")])
        if p:
            self.r.stop()
            self.r.load(p)

    # ---------- odświeżanie ----------
    def tick(self):
        r = self.r
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            if messagebox.askyesno("Lądowanie", f"Lot zapisany ({fmt(r.duration())}).\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm:
            self.badge.config(text="Połączono", bg=OK_BG, fg=OK_FG)
        else:
            self.badge.config(text="Niepołączono", bg=BAD_BG, fg=BAD_FG)

        dur = r.duration()
        if r.state == "armed":
            self.status.config(text="Czekam na start")
        elif r.state == "recording":
            self.status.config(text=f"Nagrywanie {fmt(dur)}")
        elif r.state == "playing":
            self.status.config(text=f"Powtórka {fmt(r.pos)}")
        elif r.state == "paused":
            self.status.config(text=f"Pauza {fmt(r.pos)}")
        elif dur:
            self.status.config(text=f"Gotowe, nagranie {fmt(dur)}")
        else:
            self.status.config(text="Gotowy" if r.sm else "Połącz z MSFS")

        alt, ias = r.tel
        if r.state != "idle" and alt is not None:
            a = f"{alt:,.0f}".replace(",", " ")
            s = f"{ias:.0f} kt" if ias is not None else "-"
            extra = f"      {r.rec_hz:.0f} próbek/s" if r.state == "recording" else ""
            self.tel.config(text=f"Wysokość {a} ft      Prędkość {s}{extra}")
        else:
            self.tel.config(text="")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))
        self.after(100, self.tick)


if __name__ == "__main__":
    App().mainloop()
"""
MSFS Replay - nagrywa lot i pozwala odtworzyć powtórkę zaraz po lądowaniu.
Działa z MSFS 2024 (i 2020) przez SimConnect.

Instalacja:   pip install SimConnect
Uruchomienie: python msfs_replay_v2.py   (najpierw uruchom MSFS i wejdź w lot)

WAŻNE: w ustawieniach MSFS wyłącz "wykrywanie rozbicia" (crash detection)
i awarie od przeciążeń, inaczej odtwarzanie może wywołać reset lotu.
"""
import json
import math
import os
import re
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox

from SimConnect import AircraftEvents, AircraftRequests, SimConnect

RATE_HZ = 30
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
ANGLE_VARS = {"PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES", "PLANE_HEADING_DEGREES_TRUE"}
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION", "SIM_ON_GROUND",
              "GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT",
              "AIRSPEED_INDICATED"]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def catmull_rom(p0, p1, p2, p3, t):
    t2, t3 = t * t, t * t * t
    return 0.5 * (
        2 * p1
        + (-p0 + p2) * t
        + (2 * p0 - 5 * p1 + 4 * p2 - p3) * t2
        + (-p0 + 3 * p1 - 3 * p2 + p3) * t3
    )


# Kąty z SimConnect (PLANE_*_DEGREES) są w RADIANACH. Pochylenie: dodatnie = nos w dół,
# przechył: dodatni = w lewo. Interpolujemy je kwaternionami, bo to zawsze najkrótszy
# obrót i działa przy beczkach, pętlach i przejściu kursu przez północ.
def euler_to_quat(psi, theta, phi):
    pitch, roll = -theta, -phi
    cy, sy = math.cos(psi / 2), math.sin(psi / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def quat_to_euler(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return yaw % (2 * math.pi), -pitch, -roll  # kurs, pochylenie, przechył


def slerp(q0, q1, t):
    dot = sum(a * b for a, b in zip(q0, q1))
    if dot < 0:
        q1 = tuple(-c for c in q1)
        dot = -dot
    if dot > 0.9995:
        r = tuple(a + t * (b - a) for a, b in zip(q0, q1))
    else:
        th = math.acos(dot)
        s0 = math.sin((1 - t) * th) / math.sin(th)
        s1 = math.sin(t * th) / math.sin(th)
        r = tuple(s0 * a + s1 * b for a, b in zip(q0, q1))
    n = math.sqrt(sum(c * c for c in r)) or 1.0
    return tuple(c / n for c in r)


class Replay:
    def __init__(self):
        self.sm = self.aq = self.ae = None
        self.frames = []
        self.state = "idle"  # idle / armed / recording / playing / paused
        self.pos = 0.0
        self.speed = 1.0
        self.snapshot = None
        self.thread = None
        self.landed_event = False
        self.auto = False
        self.tel = (None, None)  # (wysokość ft, prędkość kt)
        self.rec_hz = 0.0  # ile próbek na sekundę faktycznie nagrywamy

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)

    def get(self, name):
        try:
            return self.aq.get(name)
        except Exception:
            return None

    def read_frame_vars(self):
        return {n: self.get(n) for n in ALL_VARS}

    def duration(self):
        return self.frames[-1]["t"] if self.frames else 0.0

    # ---------- nagrywanie ----------
    def start_record(self, auto=False):
        self.stop()
        self.frames = []
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self.thread = threading.Thread(target=self._record_loop, daemon=True)
        self.thread.start()

    def _record_loop(self):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        last_t = None
        while self.state in ("armed", "recording"):
            if self.state == "armed":
                on_ground = self.get("SIM_ON_GROUND")
                self.tel = (self.get("PLANE_ALTITUDE"), self.get("AIRSPEED_INDICATED"))
                if on_ground is not None and not on_ground:
                    airborne_since = airborne_since or time.perf_counter()
                    if time.perf_counter() - airborne_since > 1.0:
                        self.state = "recording"
                else:
                    airborne_since = None
                time.sleep(1 / RATE_HZ)
                continue

            # poza (6 zmiennych) w każdej próbce, jedna "wolna" zmienna na próbkę
            v = {n: self.get(n) for n in POS_VARS}
            name = SLOW_CYCLE[cycle % len(SLOW_CYCLE)]
            slow[name] = self.get(name)
            cycle += 1
            v.update(slow)

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else now
                self.frames.append({"t": now - t0, "v": v})
                self.tel = (v.get("PLANE_ALTITUDE"), v.get("AIRSPEED_INDICATED"))
                if last_t is not None and now > last_t:
                    self.rec_hz = 0.8 * self.rec_hz + 0.2 * (1.0 / (now - last_t))
                last_t = now

            on_ground = slow.get("SIM_ON_GROUND")
            gs = slow.get("GROUND_VELOCITY") or 0  # węzły
            if self.auto:
                if on_ground is not None and not on_ground:
                    was_airborne = True
                # koniec: po locie, na ziemi, prędkość poniżej 20 kt przez 3 s
                if was_airborne and on_ground and gs < 20:
                    slow_since = slow_since or now
                    if now - slow_since > 3.0:
                        self.state = "idle"
                        self.autosave()
                        self.landed_event = True
                        return
                else:
                    slow_since = None

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                self.ae.find(ev)(1 if on else 0)
            except Exception:
                pass

    def start_play(self):
        if self.state == "paused":
            self.state = "playing"
            return
        if len(self.frames) < 2:
            return
        self.stop()
        self.snapshot = self.read_frame_vars()  # gdzie stoi samolot teraz
        self.pos = 0.0
        self.state = "playing"
        self.thread = threading.Thread(target=self._play_loop, daemon=True)
        self.thread.start()

    def _set(self, name, val):
        try:
            self.aq.set(name, val)
        except Exception:
            pass

    def _apply(self, t):
        fr = self.frames
        lo, hi = 0, len(fr) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if fr[mid]["t"] <= t:
                lo = mid
            else:
                hi = mid
        i0 = max(lo - 1, 0)
        i3 = min(hi + 1, len(fr) - 1)
        a, b = fr[lo], fr[hi]
        k = min(max((t - a["t"]) / ((b["t"] - a["t"]) or 1e-6), 0.0), 1.0)

        # pozycja i stery: gładka krzywa
        for name in ("PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE") + tuple(SMOOTH_EXTRA):
            p = [fr[i]["v"].get(name) for i in (i0, lo, hi, i3)]
            if any(x is None for x in p):
                continue
            self._set(name, catmull_rom(*p, k))

        # orientacja: kwaterniony (najkrótszy obrót, bez fałszywych beczek)
        try:
            ka, kb = a["v"], b["v"]
            qa = euler_to_quat(ka["PLANE_HEADING_DEGREES_TRUE"], ka["PLANE_PITCH_DEGREES"], ka["PLANE_BANK_DEGREES"])
            qb = euler_to_quat(kb["PLANE_HEADING_DEGREES_TRUE"], kb["PLANE_PITCH_DEGREES"], kb["PLANE_BANK_DEGREES"])
            psi, theta, phi = quat_to_euler(slerp(qa, qb, k))
            self._set("PLANE_HEADING_DEGREES_TRUE", psi)
            self._set("PLANE_PITCH_DEGREES", theta)
            self._set("PLANE_BANK_DEGREES", phi)
        except (KeyError, TypeError):
            pass
        for name in STEP_EXTRA:
            val = a["v"].get(name)
            if val is not None:
                self._set(name, val)
        self.tel = (a["v"].get("PLANE_ALTITUDE"), a["v"].get("AIRSPEED_INDICATED"))

    def _play_loop(self):
        self._freeze(True)
        last = time.perf_counter()
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break
            time.sleep(1 / RATE_HZ)
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot tam, gdzie stał, i odmroź fizykę."""
        if self.snapshot:
            for n in POS_VARS:
                if self.snapshot.get(n) is not None:
                    self._set(n, self.snapshot[n])
            time.sleep(0.2)
        self._freeze(False)
        self.state = "idle"

    def stop(self):
        was = self.state
        self.state = "idle"
        if was in ("playing", "paused") and self.thread and self.thread is not threading.current_thread():
            self.thread.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            self.frames = json.load(f)["frames"]
        self.pos = 0.0


# ======================= INTERFEJS =======================
BG = "#f1efe8"          # tło okna
CARD = "#ffffff"        # karta
NEUTRAL = "#f4f3ee"     # pola wewnątrz karty
BORDER = "#dcdad2"
TEXT = "#1f1f1e"
MUTED = "#6b6a65"
ACCENT = "#185fa5"
ACCENT_BG = "#e6f1fb"
DANGER = "#d93025"
BTN = "#e9e7df"
OK_BG, OK_FG = "#eaf3de", "#27500a"
BAD_BG, BAD_FG = "#fcebeb", "#791f1f"
FONT = "Segoe UI"


def fmt(sec):
    sec = int(max(sec, 0))
    return f"{sec // 60:02d}:{sec % 60:02d}"


class RoundButton(tk.Canvas):
    def __init__(self, parent, size, fill, fg, text, command, font_size=14):
        super().__init__(parent, width=size, height=size, bg=CARD, highlightthickness=0, cursor="hand2")
        self.cmd = command
        self.oval = self.create_oval(2, 2, size - 2, size - 2, fill=fill, outline=fill)
        self.txt = self.create_text(size / 2, size / 2, text=text, fill=fg,
                                    font=("Segoe UI Symbol", font_size))
        self.bind("<Button-1>", lambda e: self.cmd())

    def set_text(self, t):
        self.itemconfig(self.txt, text=t)


class Progress(tk.Canvas):
    def __init__(self, parent, on_seek):
        super().__init__(parent, height=16, bg=CARD, highlightthickness=0, cursor="hand2")
        self.on_seek = on_seek
        self.frac = 0.0
        self.dragging = False
        self.bind("<Configure>", lambda e: self.draw())
        self.bind("<Button-1>", self._press)
        self.bind("<B1-Motion>", self._move)
        self.bind("<ButtonRelease-1>", self._release)

    def draw(self):
        w = max(self.winfo_width(), 20)
        self.delete("all")
        x = 7 + (w - 14) * self.frac
        self.create_rectangle(7, 6, w - 7, 10, fill=NEUTRAL, outline=BORDER)
        self.create_rectangle(7, 6, x, 10, fill=ACCENT, outline=ACCENT)
        self.create_oval(x - 6, 2, x + 6, 14, fill=ACCENT, outline=ACCENT)

    def set(self, frac):
        if not self.dragging:
            self.frac = min(max(frac, 0.0), 1.0)
            self.draw()

    def _pos(self, e):
        w = max(self.winfo_width() - 14, 1)
        self.frac = min(max((e.x - 7) / w, 0.0), 1.0)
        self.draw()
        self.on_seek(self.frac)

    def _press(self, e):
        self.dragging = True
        self._pos(e)

    def _move(self, e):
        if self.dragging:
            self._pos(e)

    def _release(self, e):
        self.dragging = False


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MSFS Replay")
        self.geometry("400x730")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.files = []
        self.speed_labels = {}

        card = tk.Frame(self, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        card.pack(fill="both", expand=True, padx=14, pady=14)
        box = tk.Frame(card, bg=CARD)
        box.pack(fill="both", expand=True, padx=16, pady=14)

        # nagłówek
        head = tk.Frame(box, bg=CARD)
        head.pack(fill="x", pady=(0, 12))
        tk.Label(head, text="\u2708  MSFS Replay", bg=CARD, fg=TEXT,
                 font=(FONT, 13, "bold")).pack(side="left")
        self.badge = tk.Label(head, text="Niepołączono", bg=BAD_BG, fg=BAD_FG,
                              font=(FONT, 9), padx=10, pady=3, cursor="hand2")
        self.badge.pack(side="right")
        self.badge.bind("<Button-1>", lambda e: self.try_connect())

        # status
        st = tk.Frame(box, bg=NEUTRAL)
        st.pack(fill="x", pady=(0, 14))
        tk.Label(st, text="Status", bg=NEUTRAL, fg=MUTED, font=(FONT, 9)).pack(pady=(10, 0))
        self.status = tk.Label(st, text="Połącz z MSFS", bg=NEUTRAL, fg=TEXT, font=(FONT, 16, "bold"))
        self.status.pack()
        self.tel = tk.Label(st, text="", bg=NEUTRAL, fg=MUTED, font=(FONT, 10))
        self.tel.pack(pady=(2, 10))

        # przyciski
        row = tk.Frame(box, bg=CARD)
        row.pack(pady=(0, 14))
        self.b_stop = RoundButton(row, 48, BTN, TEXT, "\u25A0", self.on_stop, 14)
        self.b_stop.pack(side="left", padx=9)
        self.b_rec = RoundButton(row, 64, DANGER, "#ffffff", "\u25CF", self.on_record, 22)
        self.b_rec.pack(side="left", padx=9)
        self.b_play = RoundButton(row, 48, BTN, TEXT, "\u25B6", self.on_play, 14)
        self.b_play.pack(side="left", padx=9)

        # pasek postępu
        self.bar = Progress(box, self.on_seek)
        self.bar.pack(fill="x")
        times = tk.Frame(box, bg=CARD)
        times.pack(fill="x", pady=(2, 10))
        self.t_left = tk.Label(times, text="00:00", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.t_left.pack(side="left")
        self.t_right = tk.Label(times, text="00:00", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.t_right.pack(side="right")

        # prędkość
        sp = tk.Frame(box, bg=CARD)
        sp.pack(pady=(0, 8))
        for label, val in [("0.5x", 0.5), ("1x", 1.0), ("2x", 2.0), ("4x", 4.0)]:
            lb = tk.Label(sp, text=label, font=(FONT, 10), padx=11, pady=4, cursor="hand2",
                          highlightthickness=1)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, v=val: self.set_speed(v))
            self.speed_labels[val] = lb
        self.set_speed(1.0)

        # auto
        self.auto = tk.BooleanVar(value=True)
        tk.Checkbutton(box, text="Auto: nagrywaj od startu do lądowania", variable=self.auto,
                       bg=CARD, fg=TEXT, activebackground=CARD, selectcolor=CARD,
                       font=(FONT, 9)).pack(pady=(0, 10))

        # lista lotów
        tk.Label(box, text="Zapisane loty", bg=CARD, fg=MUTED, font=(FONT, 9),
                 anchor="w").pack(fill="x")
        self.lb = tk.Listbox(box, height=6, bd=0, relief="flat", font=(FONT, 10),
                             bg=CARD, fg=TEXT, highlightthickness=1,
                             highlightbackground=BORDER, highlightcolor=ACCENT,
                             selectbackground=ACCENT_BG, selectforeground=TEXT, activestyle="none")
        self.lb.pack(fill="both", expand=True, pady=(4, 8))
        self.lb.bind("<Double-Button-1>", self.on_pick)
        self.lb.bind("<Return>", self.on_pick)

        bot = tk.Frame(box, bg=CARD)
        bot.pack()
        tk.Button(bot, text="Zapisz jako…", command=self.on_save, relief="flat", bg=BTN,
                  fg=TEXT, font=(FONT, 9), padx=10, pady=3).pack(side="left", padx=4)
        tk.Button(bot, text="Wczytaj…", command=self.on_load, relief="flat", bg=BTN,
                  fg=TEXT, font=(FONT, 9), padx=10, pady=3).pack(side="left", padx=4)

        self.refresh_list()
        self.after(500, lambda: self.try_connect(silent=True))
        self.tick()

    # ---------- lista lotów ----------
    def refresh_list(self):
        self.lb.delete(0, "end")
        self.files = []
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json"):
                continue
            m = re.match(r"lot_(\d{4})-(\d\d)-(\d\d)_(\d\d)-(\d\d)-(\d\d)(?:_(\d+)s)?\.json", n)
            if m:
                y, mo, d, h, mi, _, secs = m.groups()
                dur = fmt(int(secs)) if secs else "--:--"
                text = f"  {d}.{mo}.{y}, {h}:{mi}        {dur}"
            else:
                text = f"  {n}"
            self.files.append(os.path.join(SAVE_DIR, n))
            self.lb.insert("end", text)

    def on_pick(self, _=None):
        sel = self.lb.curselection()
        if sel:
            self.r.stop()
            self.r.load(self.files[sel[0]])

    # ---------- akcje ----------
    def try_connect(self, silent=False):
        if self.r.sm:
            return
        try:
            self.r.connect()
        except Exception as e:
            if not silent:
                messagebox.showerror(
                    "Błąd",
                    f"Nie udało się połączyć z MSFS.\nUruchom symulator i lot, potem kliknij znaczek "
                    f"\"Niepołączono\" u góry.\n\n{e}")

    def need(self):
        if not self.r.sm:
            self.try_connect()
        return bool(self.r.sm)

    def on_record(self):
        if not self.need():
            return
        if self.r.state in ("armed", "recording"):
            self.on_stop()
        else:
            self.r.start_record(auto=self.auto.get())

    def on_stop(self):
        was_rec = self.r.state in ("recording", "armed")
        self.r.stop()
        if was_rec:
            self.r.autosave()
            self.refresh_list()

    def on_play(self):
        if not self.need():
            return
        if self.r.state == "playing":
            self.r.state = "paused"
        elif self.r.state == "paused":
            self.r.state = "playing"
        else:
            self.r.start_play()

    def set_speed(self, v):
        self.r.speed = v if hasattr(self, "r") else 1.0
        for val, lb in self.speed_labels.items():
            if val == v:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT)
            else:
                lb.config(bg=CARD, fg=TEXT, highlightbackground=BORDER)

    def on_seek(self, frac):
        if self.r.duration():
            self.r.pos = frac * self.r.duration()

    def on_save(self):
        if not self.r.frames:
            return
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = filedialog.asksaveasfilename(initialdir=SAVE_DIR, defaultextension=".json",
                                         filetypes=[("Replay", "*.json")])
        if p:
            self.r.save(p)
            self.refresh_list()

    def on_load(self):
        p = filedialog.askopenfilename(initialdir=SAVE_DIR, filetypes=[("Replay", "*.json")])
        if p:
            self.r.stop()
            self.r.load(p)

    # ---------- odświeżanie ----------
    def tick(self):
        r = self.r
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            if messagebox.askyesno("Lądowanie", f"Lot zapisany ({fmt(r.duration())}).\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm:
            self.badge.config(text="Połączono", bg=OK_BG, fg=OK_FG)
        else:
            self.badge.config(text="Niepołączono", bg=BAD_BG, fg=BAD_FG)

        dur = r.duration()
        if r.state == "armed":
            self.status.config(text="Czekam na start")
        elif r.state == "recording":
            self.status.config(text=f"Nagrywanie {fmt(dur)}")
        elif r.state == "playing":
            self.status.config(text=f"Powtórka {fmt(r.pos)}")
        elif r.state == "paused":
            self.status.config(text=f"Pauza {fmt(r.pos)}")
        elif dur:
            self.status.config(text=f"Gotowe, nagranie {fmt(dur)}")
        else:
            self.status.config(text="Gotowy" if r.sm else "Połącz z MSFS")

        alt, ias = r.tel
        if r.state != "idle" and alt is not None:
            a = f"{alt:,.0f}".replace(",", " ")
            s = f"{ias:.0f} kt" if ias is not None else "-"
            extra = f"      {r.rec_hz:.0f} próbek/s" if r.state == "recording" else ""
            self.tel.config(text=f"Wysokość {a} ft      Prędkość {s}{extra}")
        else:
            self.tel.config(text="")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))
        self.after(100, self.tick)


if __name__ == "__main__":
    App().mainloop()
