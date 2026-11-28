"""
MSFS Replay v2 - nagrywa lot i pozwala odtworzyć powtórkę zaraz po lądowaniu.
Działa z MSFS 2024 (i 2020) przez SimConnect.

Instalacja:   pip install SimConnect
Uruchomienie: python msfs_replay_v2.py   (najpierw uruchom MSFS i wejdź w lot)

WAŻNE: w ustawieniach MSFS wyłącz "wykrywanie rozbicia" (crash detection)
i awarie od przeciążeń, inaczej odtwarzanie może wywołać reset lotu.
"""
import json
import os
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
ANGLE_VARS = {"PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES", "PLANE_HEADING_DEGREES_TRUE"}
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA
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


def unwrap(ref, ang):
    """Przesuń kąt o wielokrotność 360, żeby był blisko ref (bez skoku 359->1)."""
    return ref + (ang - ref + 180) % 360 - 180


class Replay:
    def __init__(self):
        self.sm = self.aq = self.ae = None
        self.frames = []
        self.state = "idle"  # idle / armed / recording / playing / paused
        self.pos = 0.0
        self.speed = 1.0
        self.snapshot = None
        self.thread = None
        self.landed_event = False  # flaga dla GUI: lot zakończony lądowaniem
        self.auto = False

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
        while self.state in ("armed", "recording"):
            on_ground = self.get("SIM_ON_GROUND")
            gs = self.get("GROUND_VELOCITY") or 0  # węzły

            if self.state == "armed":
                # czekamy na start: samolot odrywa się od ziemi
                if on_ground is not None and not on_ground:
                    airborne_since = airborne_since or time.perf_counter()
                    if time.perf_counter() - airborne_since > 1.0:
                        self.state = "recording"
                else:
                    airborne_since = None
                time.sleep(1 / RATE_HZ)
                continue

            v = self.read_frame_vars()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else time.perf_counter()
                self.frames.append({"t": time.perf_counter() - t0, "v": v})

            if self.auto:
                if on_ground is not None and not on_ground:
                    was_airborne = True
                # koniec: po locie, na ziemi, prędkość spadła poniżej 20 kt przez 3 s
                if was_airborne and on_ground and gs < 20:
                    slow_since = slow_since or time.perf_counter()
                    if time.perf_counter() - slow_since > 3.0:
                        self.state = "idle"
                        self.autosave()
                        self.landed_event = True
                        return
                else:
                    slow_since = None
            time.sleep(1 / RATE_HZ)

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        path = os.path.join(SAVE_DIR, datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S.json"))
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

        for name in POS_VARS + SMOOTH_EXTRA:
            p = [fr[i]["v"].get(name) for i in (i0, lo, hi, i3)]
            if any(x is None for x in p):
                continue
            if name in ANGLE_VARS:
                p = [unwrap(p[1], x) for x in p]
            val = catmull_rom(*p, k)
            if name == "PLANE_HEADING_DEGREES_TRUE":
                val %= 360
            self._set(name, val)
        for name in STEP_EXTRA:
            val = a["v"].get(name)
            if val is not None:
                self._set(name, val)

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


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title("MSFS Replay v2")
        self.geometry("520x420")
        self.r = Replay()
        self._seeking = False

        self.status = tk.StringVar(value="Niepołączono")
        ttk.Label(self, textvariable=self.status, font=("Segoe UI", 11)).pack(pady=8)

        ttk.Button(self, text="Połącz z MSFS", command=self.on_connect).pack()

        self.auto = tk.BooleanVar(value=True)
        ttk.Checkbutton(
            self,
            text="Auto: nagrywaj od startu do lądowania, potem zapytaj o powtórkę",
            variable=self.auto,
        ).pack(pady=6)

        row = ttk.Frame(self)
        row.pack()
        for text, cmd in [
            ("● Nagrywaj", self.on_record),
            ("■ Stop", self.on_stop),
            ("▶ Odtwórz", self.on_play),
            ("❚❚ Pauza", self.on_pause),
        ]:
            ttk.Button(row, text=text, command=cmd).pack(side="left", padx=3, pady=4)

        self.seek = ttk.Scale(self, from_=0, to=1, orient="horizontal", command=self.on_seek)
        self.seek.pack(fill="x", padx=16, pady=8)
        self.seek.bind("<ButtonPress-1>", lambda e: setattr(self, "_seeking", True))
        self.seek.bind("<ButtonRelease-1>", lambda e: setattr(self, "_seeking", False))

        sp = ttk.Frame(self)
        sp.pack()
        ttk.Label(sp, text="Prędkość:").pack(side="left")
        self.speed = tk.StringVar(value="1x")
        cb = ttk.Combobox(sp, textvariable=self.speed, width=6, state="readonly",
                          values=["0.25x", "0.5x", "1x", "2x", "4x", "8x"])
        cb.pack(side="left", padx=6)
        cb.bind("<<ComboboxSelected>>", self.on_speed)

        ttk.Label(self, text="Zapisane loty (dwuklik = wczytaj):").pack(pady=(12, 2))
        self.lb = tk.Listbox(self, height=7)
        self.lb.pack(fill="both", expand=True, padx=16)
        self.lb.bind("<Double-Button-1>", self.on_pick)
        f = ttk.Frame(self)
        f.pack(pady=6)
        ttk.Button(f, text="Zapisz jako…", command=self.on_save).pack(side="left", padx=4)
        ttk.Button(f, text="Wczytaj…", command=self.on_load).pack(side="left", padx=4)
        self.refresh_list()
        self.tick()

    def refresh_list(self):
        self.lb.delete(0, "end")
        if os.path.isdir(SAVE_DIR):
            for n in sorted(os.listdir(SAVE_DIR), reverse=True):
                if n.endswith(".json"):
                    self.lb.insert("end", n)

    def on_pick(self, _=None):
        sel = self.lb.curselection()
        if sel:
            self.r.stop()
            self.r.load(os.path.join(SAVE_DIR, self.lb.get(sel[0])))

    def on_connect(self):
        try:
            self.r.connect()
            self.status.set("Połączono z MSFS")
        except Exception as e:
            messagebox.showerror("Błąd", f"Nie udało się połączyć z MSFS.\nUruchom symulator i lot.\n\n{e}")

    def need(self):
        if not self.r.sm:
            messagebox.showinfo("Info", "Najpierw kliknij Połącz z MSFS.")
            return False
        return True

    def on_record(self):
        if self.need():
            self.r.start_record(auto=self.auto.get())

    def on_stop(self):
        was_rec = self.r.state in ("recording", "armed")
        self.r.stop()
        if was_rec:
            self.r.autosave()
            self.refresh_list()

    def on_play(self):
        if self.need():
            self.r.start_play()

    def on_pause(self):
        if self.r.state == "playing":
            self.r.state = "paused"
        elif self.r.state == "paused":
            self.r.state = "playing"

    def on_speed(self, _=None):
        self.r.speed = float(self.speed.get().rstrip("x"))

    def on_seek(self, val):
        if self._seeking and self.r.duration():
            self.r.pos = float(val) * self.r.duration()

    def on_save(self):
        if not self.r.frames:
            return
        p = filedialog.asksaveasfilename(defaultextension=".json", filetypes=[("Replay", "*.json")])
        if p:
            self.r.save(p)

    def on_load(self):
        p = filedialog.askopenfilename(initialdir=SAVE_DIR, filetypes=[("Replay", "*.json")])
        if p:
            self.r.stop()
            self.r.load(p)

    def tick(self):
        r = self.r
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            if messagebox.askyesno("Lądowanie", f"Lot zapisany ({r.duration():.0f} s).\nOdtworzyć powtórkę?"):
                r.start_play()
        if r.state == "armed":
            self.status.set("Czekam na start…")
        elif r.state == "recording":
            self.status.set(f"● Nagrywanie… {r.duration():.0f} s")
        elif r.state in ("playing", "paused"):
            icon = "▶" if r.state == "playing" else "❚❚"
            self.status.set(f"{icon} {r.pos:.1f} / {r.duration():.1f} s")
            if not self._seeking and r.duration():
                self.seek.set(r.pos / r.duration())
        elif r.sm:
            self.status.set(f"Gotowe. Nagranie w pamięci: {r.duration():.0f} s")
        self.after(100, self.tick)


if __name__ == "__main__":
    App().mainloop()
