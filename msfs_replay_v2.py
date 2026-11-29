"""
MSFS Replay - nagrywa lot i pozwala odtworzyć powtórkę zaraz po lądowaniu.
Działa z MSFS 2024 (i 2020) przez SimConnect.

Instalacja:   pip install SimConnect
Uruchomienie: python msfs_replay_v2.py   (najpierw uruchom MSFS i wejdź w lot)

WAŻNE: w ustawieniach MSFS wyłącz "wykrywanie rozbicia" (crash detection)
i awarie od przeciążeń, inaczej odtwarzanie może wywołać reset lotu.
"""
import bisect
import json
import math
import os
import re
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import filedialog, messagebox, ttk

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
def pchip(ts, ys, t):
    """Gładka interpolacja BEZ przestrzelenia: wynik nigdy nie wyjdzie poza wartości
    dwóch sąsiednich próbek (ważne przy wysokości, żeby samolot nie wszedł pod ziemię).
    ts, ys: cztery kolejne próbki, t leży między 2. a 3."""
    h = (ts[2] - ts[1]) or 1e-6
    d1 = (ys[2] - ys[1]) / h
    d0 = (ys[1] - ys[0]) / (ts[1] - ts[0]) if ts[1] > ts[0] else d1
    d2 = (ys[3] - ys[2]) / (ts[3] - ts[2]) if ts[3] > ts[2] else d1

    def tangent(da, db):
        return 0.0 if da * db <= 0 else 2 * da * db / (da + db)

    m1, m2 = tangent(d0, d1), tangent(d1, d2)
    u = min(max((t - ts[1]) / h, 0.0), 1.0)
    return ((2 * u**3 - 3 * u**2 + 1) * ys[1] + (u**3 - 2 * u**2 + u) * h * m1
            + (-2 * u**3 + 3 * u**2) * ys[2] + (u**3 - u**2) * h * m2)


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
        self._series = {}
        self._series_src = None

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
                    if time.perf_counter() - airborne_since > 1.0 and self.state == "armed":
                        self.state = "recording"
                else:
                    airborne_since = None
                time.sleep(1 / RATE_HZ)
                continue

            # poza (6 zmiennych) w każdej próbce, jedna "wolna" zmienna na próbkę
            v = {n: self.get(n) for n in POS_VARS}
            name = SLOW_CYCLE[cycle % len(SLOW_CYCLE)]
            val = self.get(name)
            slow[name] = val
            if val is not None:
                v[name] = val
            cycle += 1

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else now
                self.frames.append({"t": now - t0, "v": v})
                self.tel = (v.get("PLANE_ALTITUDE"), slow.get("AIRSPEED_INDICATED"))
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

    def build_series(self):
        """Dla każdej zmiennej zbierz tylko próbki, w których została faktycznie odczytana."""
        self._series = {}
        for n in SLOW_CYCLE:
            pts = [(f["t"], f["v"][n]) for f in self.frames if f["v"].get(n) is not None]
            self._series[n] = ([p[0] for p in pts], [p[1] for p in pts])
        self._series_src = (id(self.frames), len(self.frames))

    def sample(self, name, t, step=False):
        if self._series_src != (id(self.frames), len(self.frames)):
            self.build_series()
        ts, vs = self._series.get(name, ([], []))
        if not ts:
            return None
        i = bisect.bisect_right(ts, t)
        if i == 0:
            return vs[0]
        if i >= len(ts):
            return vs[-1]
        if step:
            return vs[i - 1]
        k = (t - ts[i - 1]) / ((ts[i] - ts[i - 1]) or 1e-6)
        return vs[i - 1] + (vs[i] - vs[i - 1]) * k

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

        # pozycja: gładka krzywa bez przestrzelenia (nie schodzi pod ziemię)
        ts4 = [fr[i]["t"] for i in (i0, lo, hi, i3)]
        alt_now = None
        for name in ("PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE"):
            ys = [fr[i]["v"].get(name) for i in (i0, lo, hi, i3)]
            if any(y is None for y in ys):
                continue
            val = pchip(ts4, ys, t)
            if name == "PLANE_ALTITUDE":
                alt_now = val
            self._set(name, val)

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
        for name in SMOOTH_EXTRA:
            val = self.sample(name, t)
            if val is not None:
                self._set(name, val)
        for name in STEP_EXTRA:
            val = self.sample(name, t, step=True)
            if val is not None:
                self._set(name, val)
        self.tel = (alt_now, self.sample("AIRSPEED_INDICATED", t, step=True))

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
        self.state = "idle"
        th = self.thread
        if th and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            self.frames = json.load(f)["frames"]
        self.pos = 0.0


# ======================= INTERFEJS (ciemny motyw) =======================
BG = "#0b1220"
CARD = "#121c2e"
CARD2 = "#15243b"
BORDER = "#1f2d45"
TEXT = "#e6edf7"
MUTED = "#7f8ea6"
SOFT = "#9fb0c8"
ACCENT = "#38bdf8"
ACCENT_BG = "#12304f"
ACCENT_BORDER = "#1d5a8c"
DANGER = "#ef4444"
DANGER_DARK = "#7f1d1d"
AMBER = "#fbbf24"
BTN = "#16233a"
BTN_BORDER = "#26364f"
TRACK = "#1a2740"
OK_BG, OK_FG = "#0f2f24", "#34d399"
BAD_BG, BAD_FG = "#3a1620", "#f87171"
FONT = "Segoe UI"
MONO = "Consolas"


def fmt(sec):
    sec = int(max(sec, 0))
    return f"{sec // 60:02d}:{sec % 60:02d}"


class RoundButton(tk.Canvas):
    def __init__(self, parent, size, fill, fg, text, command, font_size=14, ring=None, ring_w=3):
        super().__init__(parent, width=size, height=size, bg=BG, highlightthickness=0, cursor="hand2")
        self.cmd = command
        pad = 2
        self.create_oval(pad, pad, size - pad, size - pad, fill=fill,
                         outline=ring or fill, width=ring_w if ring else 1)
        self.txt = self.create_text(size / 2, size / 2, text=text, fill=fg,
                                    font=("Segoe UI Symbol", font_size))
        self.bind("<Button-1>", lambda e: self.cmd())

    def set_text(self, t):
        self.itemconfig(self.txt, text=t)


class Progress(tk.Canvas):
    def __init__(self, parent, on_seek):
        super().__init__(parent, height=18, bg=BG, highlightthickness=0, cursor="hand2")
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
        x = 8 + (w - 16) * self.frac
        self.create_rectangle(8, 7, w - 8, 11, fill=TRACK, outline=TRACK)
        self.create_rectangle(8, 7, x, 11, fill=ACCENT, outline=ACCENT)
        self.create_oval(x - 8, 1, x + 8, 17, fill="#0e3a57", outline="")
        self.create_oval(x - 6, 3, x + 6, 15, fill=ACCENT, outline=ACCENT)

    def set(self, frac):
        if not self.dragging:
            self.frac = min(max(frac, 0.0), 1.0)
            self.draw()

    def _pos(self, e):
        w = max(self.winfo_width() - 16, 1)
        self.frac = min(max((e.x - 8) / w, 0.0), 1.0)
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


def card(parent, **kw):
    return tk.Frame(parent, bg=CARD, highlightbackground=BORDER, highlightthickness=1, **kw)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MSFS Replay")
        self.geometry("420x790")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.files = []
        self.speed_labels = {}

        box = tk.Frame(self, bg=BG)
        box.pack(fill="both", expand=True, padx=18, pady=16)

        # ----- nagłówek -----
        head = tk.Frame(box, bg=BG)
        head.pack(fill="x", pady=(0, 14))
        tk.Label(head, text="\u2708", bg=ACCENT_BG, fg=ACCENT, font=("Segoe UI Symbol", 14),
                 width=3, pady=4).pack(side="left")
        names = tk.Frame(head, bg=BG)
        names.pack(side="left", padx=10)
        tk.Label(names, text="MSFS Replay", bg=BG, fg=TEXT, font=(FONT, 13, "bold")).pack(anchor="w")
        tk.Label(names, text="Flight recorder", bg=BG, fg=MUTED, font=(FONT, 8)).pack(anchor="w")
        self.badge = tk.Label(head, text="Niepołączono", bg=BAD_BG, fg=BAD_FG,
                              font=(FONT, 9), padx=12, pady=4, cursor="hand2")
        self.badge.pack(side="right")
        self.badge.bind("<Button-1>", lambda e: self.try_connect())

        # ----- duży zegar -----
        st = card(box)
        st.pack(fill="x", pady=(0, 10))
        self.state_lbl = tk.Label(st, text="", bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        self.state_lbl.pack(pady=(14, 0))
        self.timer = tk.Label(st, text="00:00", bg=CARD, fg=TEXT, font=(MONO, 40, "bold"))
        self.timer.pack()
        self.sub = tk.Label(st, text="", bg=CARD, fg=MUTED, font=(FONT, 9))
        self.sub.pack(pady=(0, 14))

        # ----- kafelki: wysokość i prędkość -----
        tiles = tk.Frame(box, bg=BG)
        tiles.pack(fill="x", pady=(0, 16))
        tiles.columnconfigure(0, weight=1, uniform="t")
        tiles.columnconfigure(1, weight=1, uniform="t")
        self.alt_val = self._tile(tiles, 0, "WYSOKOŚĆ", "ft")
        self.spd_val = self._tile(tiles, 1, "PRĘDKOŚĆ", "kt")

        # ----- przyciski -----
        row = tk.Frame(box, bg=BG)
        row.pack(pady=(0, 16))
        self.b_stop = RoundButton(row, 50, BTN, TEXT, "\u25A0", self.on_stop, 13, ring=BTN_BORDER, ring_w=1)
        self.b_stop.pack(side="left", padx=12)
        self.b_rec = RoundButton(row, 72, DANGER, "#ffffff", "\u25CF", self.on_record, 24,
                                 ring=DANGER_DARK, ring_w=4)
        self.b_rec.pack(side="left", padx=12)
        self.b_play = RoundButton(row, 50, BTN, TEXT, "\u25B6", self.on_play, 13, ring=BTN_BORDER, ring_w=1)
        self.b_play.pack(side="left", padx=12)

        # ----- pasek postępu -----
        self.bar = Progress(box, self.on_seek)
        self.bar.pack(fill="x")
        times = tk.Frame(box, bg=BG)
        times.pack(fill="x", pady=(2, 10))
        self.t_left = tk.Label(times, text="00:00", bg=BG, fg=MUTED, font=(MONO, 9))
        self.t_left.pack(side="left")
        self.t_right = tk.Label(times, text="00:00", bg=BG, fg=MUTED, font=(MONO, 9))
        self.t_right.pack(side="right")

        # ----- prędkość odtwarzania -----
        sp = tk.Frame(box, bg=BG)
        sp.pack(pady=(0, 10))
        for label, val in [("0.5x", 0.5), ("1x", 1.0), ("2x", 2.0), ("4x", 4.0)]:
            lb = tk.Label(sp, text=label, font=(FONT, 10), padx=13, pady=4, cursor="hand2",
                          highlightthickness=1, bd=0)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, v=val: self.set_speed(v))
            self.speed_labels[val] = lb
        self.set_speed(1.0)

        # ----- auto -----
        self.auto = tk.BooleanVar(value=True)
        tk.Checkbutton(box, text="Auto: nagrywaj od startu do lądowania", variable=self.auto,
                       bg=BG, fg=SOFT, activebackground=BG, activeforeground=TEXT,
                       selectcolor=CARD, font=(FONT, 9), bd=0, highlightthickness=0).pack(pady=(0, 12))

        # ----- lista lotów -----
        tk.Label(box, text="ZAPISANE LOTY", bg=BG, fg=MUTED, font=(FONT, 8, "bold"),
                 anchor="w").pack(fill="x", pady=(0, 4))
        style = ttk.Style(self)
        try:
            style.theme_use("clam")
        except tk.TclError:
            pass
        style.layout("Dark.Treeview", [("Treeview.treearea", {"sticky": "nswe"})])
        style.configure("Dark.Treeview", background=CARD, fieldbackground=CARD, foreground=TEXT,
                        rowheight=32, borderwidth=0, font=(FONT, 10))
        style.map("Dark.Treeview", background=[("selected", CARD2)], foreground=[("selected", ACCENT)])
        lf = tk.Frame(box, bg=CARD, highlightbackground=BORDER, highlightthickness=1)
        lf.pack(fill="both", expand=True, pady=(0, 10))
        self.tree = ttk.Treeview(lf, columns=("d", "t"), show="", style="Dark.Treeview",
                                 selectmode="browse", height=5)
        self.tree.column("d", width=270, anchor="w")
        self.tree.column("t", width=70, anchor="e")
        self.tree.pack(fill="both", expand=True)
        self.tree.bind("<Double-1>", self.on_pick)
        self.tree.bind("<Return>", self.on_pick)

        bot = tk.Frame(box, bg=BG)
        bot.pack()
        for text, cmd in (("Zapisz jako…", self.on_save), ("Wczytaj…", self.on_load)):
            tk.Button(bot, text=text, command=cmd, relief="flat", bd=0, bg=BTN, fg=TEXT,
                      activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                      font=(FONT, 9), padx=14, pady=6).pack(side="left", padx=4)

        self.refresh_list()
        self.after(500, lambda: self.try_connect(silent=True))
        self.tick()

    def _tile(self, parent, col, title, unit):
        f = card(parent)
        f.grid(row=0, column=col, sticky="nsew", padx=(0, 5) if col == 0 else (5, 0))
        tk.Label(f, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=14, pady=(10, 0))
        line = tk.Frame(f, bg=CARD)
        line.pack(anchor="w", padx=14, pady=(0, 10))
        val = tk.Label(line, text="—", bg=CARD, fg=TEXT, font=(MONO, 20))
        val.pack(side="left")
        tk.Label(line, text=" " + unit, bg=CARD, fg=MUTED, font=(FONT, 10)).pack(side="left", pady=(7, 0))
        return val

    # ---------- lista lotów ----------
    def refresh_list(self):
        self.tree.delete(*self.tree.get_children())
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
                text = f"\u2708   {d}.{mo}.{y}, {h}:{mi}"
            else:
                text, dur = f"\u2708   {n}", ""
            self.tree.insert("", "end", iid=str(len(self.files)), values=(text, dur))
            self.files.append(os.path.join(SAVE_DIR, n))

    def on_pick(self, _=None):
        sel = self.tree.selection()
        if sel:
            self.r.stop()
            self.r.load(self.files[int(sel[0])])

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
            if self.r.state in ("armed", "recording"):
                self.on_stop()
            self.r.start_play()

    def set_speed(self, v):
        if hasattr(self, "r"):
            self.r.speed = v
        for val, lb in self.speed_labels.items():
            if val == v:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT_BORDER,
                          highlightcolor=ACCENT_BORDER)
            else:
                lb.config(bg=BG, fg=SOFT, highlightbackground=BTN_BORDER, highlightcolor=BTN_BORDER)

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
            self.badge.config(text="\u25CF  Połączono", bg=OK_BG, fg=OK_FG)
        else:
            self.badge.config(text="Niepołączono", bg=BAD_BG, fg=BAD_FG)

        dur = r.duration()
        if r.state == "armed":
            label, color, big, sub = "\u25CF  CZEKAM NA START", AMBER, "00:00", "Nagrywanie ruszy po oderwaniu od ziemi"
        elif r.state == "recording":
            label, color, big = "\u25CF  NAGRYWANIE", DANGER, fmt(dur)
            sub = f"{r.rec_hz:.0f} próbek / s"
        elif r.state == "playing":
            label, color, big, sub = "\u25B6  POWTÓRKA", ACCENT, fmt(r.pos), f"z {fmt(dur)}"
        elif r.state == "paused":
            label, color, big, sub = "\u275A\u275A  PAUZA", AMBER, fmt(r.pos), f"z {fmt(dur)}"
        elif dur:
            label, color, big, sub = "\u25CF  GOTOWE", OK_FG, fmt(dur), "Nagranie w pamięci, kliknij \u25B6"
        elif r.sm:
            label, color, big, sub = "\u25CF  GOTOWY", OK_FG, "00:00", "Kliknij czerwony przycisk, żeby nagrywać"
        else:
            label, color, big, sub = "\u25CF  BRAK POŁĄCZENIA", BAD_FG, "00:00", "Uruchom MSFS i kliknij znaczek u góry"
        self.state_lbl.config(text=label, fg=color)
        self.timer.config(text=big)
        self.sub.config(text=sub)

        alt, ias = r.tel
        if r.state != "idle" and alt is not None:
            self.alt_val.config(text=f"{alt:,.0f}".replace(",", " "))
            self.spd_val.config(text=f"{ias:.0f}" if ias is not None else "—")
        else:
            self.alt_val.config(text="—")
            self.spd_val.config(text="—")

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
