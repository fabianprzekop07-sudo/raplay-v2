"""
MSFS Checklist - asystent list kontrolnych z głosem dla Microsoft Flight Simulator 2020/2024.

* czyta pozycje list na głos (polski lub angielski, głos systemowy Windows),
* sam odhacza pozycje, które da się sprawdzić w symulatorze (hamulec, światła, mieszanka, klapy...),
* podpowiada, kiedy zacząć daną listę (przed startem, przed lądowaniem...),
* skróty klawiszowe działają także wtedy, gdy aktywne jest okno MSFS (domyślnie Ctrl+Alt+1 / 2 / 3),
* aplikacja TYLKO CZYTA dane z symulatora - niczego w nim nie zmienia ani nie zamraża.

Listy są w pliku JSON w  Dokumenty\\MSFS Checklist  - można je edytować.
"""
import base64
import ctypes
import json
import collections
import os
import queue
import subprocess
import sys
import threading
import time
import tkinter as tk
from datetime import datetime
from tkinter import ttk

try:
    from SimConnect import AircraftEvents, AircraftRequests, SimConnect
except Exception:          # brak biblioteki (np. w testach) - aplikacja wystartuje bez symulatora
    AircraftEvents = AircraftRequests = SimConnect = None
try:
    import vosk                    # wbudowane, offline rozpoznawanie mowy (bez instalowania czegokolwiek w Windows)
except Exception:
    vosk = None

VERSION = "8"
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Checklist")
SETTINGS_PATH = os.path.join(SAVE_DIR, "settings.json")
POLL_S = 0.35            # co ile sekund odczytujemy stan samolotu

# ----------------------------------------------------------------------------------------------
#  wygląd (taki sam jak w MSFS Replay)
# ----------------------------------------------------------------------------------------------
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
AMBER = "#fbbf24"
BTN = "#16233a"
BTN_BORDER = "#26364f"
OK_BG, OK_FG = "#0f2f24", "#34d399"
FONT = "Segoe UI"


def dbg(msg):
    """Krótki dziennik diagnostyczny: Dokumenty\\MSFS Checklist\\debug.txt"""
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = os.path.join(SAVE_DIR, "debug.txt")
        if os.path.exists(p) and os.path.getsize(p) > 200000:
            os.remove(p)
        with open(p, "a", encoding="utf-8") as f:
            f.write(datetime.now().strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


# ----------------------------------------------------------------------------------------------
#  domyślne listy (ogólny samolot tłokowy)
#  pozycja: (polski wyzwanie, polska odpowiedź, angielski wyzwanie, angielska odpowiedź, zmienna, operator, wartość)
#  zmienna None = pozycję potwierdzasz ręcznie (F8)
# ----------------------------------------------------------------------------------------------
PHASES = [
    ("before_start", "Przed uruchomieniem", "Before start", [
        ("Hamulec postojowy", "włączony", "Parking brake", "set", "BRAKE_PARKING_POSITION", ">", 0.5),
        ("Akumulator", "włączony", "Battery master", "on", "ELECTRICAL_MASTER_BATTERY", ">", 0.5),
        ("Awionika", "wyłączona", "Avionics", "off", "AVIONICS_MASTER_SWITCH", "<", 0.5),
        ("Mieszanka", "bogata", "Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Światło błyskowe beacon", "włączone", "Beacon light", "on", "LIGHT_BEACON", ">", 0.5),
        ("Przed śmigłem", "czysto", "Propeller area", "clear", None, None, None),
    ]),
    ("after_start", "Po uruchomieniu", "After start", [
        ("Silnik", "pracuje", "Engine", "running", "GENERAL_ENG_COMBUSTION_1", ">", 0.5),
        ("Ciśnienie oleju", "w zielonym", "Oil pressure", "green", None, None, None),
        ("Awionika", "włączona", "Avionics", "on", "AVIONICS_MASTER_SWITCH", ">", 0.5),
        ("Klapy", "schowane", "Flaps", "up", "FLAPS_HANDLE_PERCENT", "<", 5),
        ("Transponder", "ustawiony", "Transponder", "set", None, None, None),
    ]),
    ("before_taxi", "Przed kołowaniem", "Before taxi", [
        ("Wysokościomierz", "ustawiony", "Altimeter", "set", None, None, None),
        ("Światło do kołowania", "włączone", "Taxi light", "on", "LIGHT_TAXI", ">", 0.5),
        ("Hamulec postojowy", "zwolniony", "Parking brake", "released", "BRAKE_PARKING_POSITION", "<", 0.5),
        ("Hamulce", "sprawne", "Brakes", "checked", None, None, None),
    ]),
    ("before_takeoff", "Przed startem", "Before takeoff", [
        ("Stery", "swobodne", "Flight controls", "free", None, None, None),
        ("Trymer", "do startu", "Trim", "takeoff", None, None, None),
        ("Mieszanka", "bogata", "Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Klapy", "do startu", "Flaps", "set for takeoff", None, None, None),
        ("Światła lądowania i strobo", "włączone", "Landing light and strobe", "on", "LIGHT_STROBE", ">", 0.5),
        ("Drzwi i kabina", "zamknięte", "Doors and canopy", "closed", None, None, None),
    ]),
    ("after_takeoff", "Po starcie", "After takeoff", [
        ("Podwozie", "schowane, jeśli chowane", "Gear", "up if retractable", None, None, None),
        ("Klapy", "schowane", "Flaps", "up", "FLAPS_HANDLE_PERCENT", "<", 5),
        ("Moc", "ustawiona", "Power", "set", None, None, None),
    ]),
    ("cruise", "Przelot", "Cruise", [
        ("Mieszanka", "zubożona", "Mixture", "leaned", None, None, None),
        ("Paliwo", "sprawdzone", "Fuel", "checked", None, None, None),
        ("Przyrządy silnika", "w normie", "Engine instruments", "normal", None, None, None),
    ]),
    ("descent", "Zniżanie", "Descent", [
        ("Wysokościomierz", "ustawiony", "Altimeter", "set", None, None, None),
        ("Mieszanka", "bogata", "Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Pasy", "zapięte", "Seat belts", "fastened", None, None, None),
    ]),
    ("before_landing", "Przed lądowaniem", "Before landing", [
        ("Podwozie", "wypuszczone, jeśli chowane", "Gear", "down if retractable", None, None, None),
        ("Mieszanka", "bogata", "Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Światło lądowania", "włączone", "Landing light", "on", "LIGHT_LANDING", ">", 0.5),
        ("Klapy", "do lądowania", "Flaps", "set for landing", None, None, None),
    ]),
    ("after_landing", "Po lądowaniu", "After landing", [
        ("Klapy", "schowane", "Flaps", "up", "FLAPS_HANDLE_PERCENT", "<", 5),
        ("Światło strobo", "wyłączone", "Strobe light", "off", "LIGHT_STROBE", "<", 0.5),
        ("Transponder", "w trybie czuwania", "Transponder", "standby", None, None, None),
    ]),
    ("shutdown", "Wyłączanie", "Shutdown", [
        ("Hamulec postojowy", "włączony", "Parking brake", "set", "BRAKE_PARKING_POSITION", ">", 0.5),
        ("Awionika", "wyłączona", "Avionics", "off", "AVIONICS_MASTER_SWITCH", "<", 0.5),
        ("Mieszanka", "odcięta", "Mixture", "cut off", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", "<", 5),
        ("Silnik", "zatrzymany", "Engine", "stopped", "GENERAL_ENG_COMBUSTION_1", "<", 0.5),
        ("Akumulator", "wyłączony", "Battery master", "off", "ELECTRICAL_MASTER_BATTERY", "<", 0.5),
        ("Światło beacon", "wyłączone", "Beacon light", "off", "LIGHT_BEACON", "<", 0.5),
    ]),
]


def build_default(lang):
    """Zwraca domyślną listę w danym języku ("pl" / "en") w formacie pliku JSON."""
    i = 0 if lang == "pl" else 2
    phases = []
    for pid, name_pl, name_en, items in PHASES:
        out = []
        for it in items:
            entry = {"challenge": it[i], "response": it[i + 1]}
            if it[4]:
                entry["check"] = {"var": it[4], "op": it[5], "value": it[6]}
            out.append(entry)
        phases.append({"id": pid, "name": name_pl if lang == "pl" else name_en, "items": out})
    title = "Ogólny samolot tłokowy" if lang == "pl" else "General piston aircraft"
    return {"name": title, "lang": lang, "phases": phases}


# ----------------------------------------------------------------------------------------------
#  Cessna 152 (WB-Sim) - lista wg standardowej instrukcji C152 (Normal Procedures)
#  pozycja: (challenge, response, zmienna, operator, wartość)
# ----------------------------------------------------------------------------------------------
C152_PHASES = [
    ("before_start", "Before start", [
        ("Preflight inspection", "complete", None, None, None),
        ("Control lock", "removed", None, None, None),
        ("Seats, belts, harnesses", "adjusted and locked", None, None, None),
        ("Fuel shutoff valve", "on", None, None, None),
        ("Radios, electrical equipment", "off", "AVIONICS_MASTER_SWITCH", "<", 0.5),
        ("Circuit breakers", "checked in", None, None, None),
        ("Brakes", "test and hold", None, None, None),
        ("Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Carburetor heat", "cold", None, None, None),
        ("Primer", "as required", None, None, None),
        ("Throttle", "open quarter inch", None, None, None),
        ("Master switch", "on", "ELECTRICAL_MASTER_BATTERY", ">", 0.5),
        ("Beacon", "on", "LIGHT_BEACON", ">", 0.5),
        ("Propeller area", "clear", None, None, None),
        ("Ignition switch", "start", "GENERAL_ENG_COMBUSTION_1", ">", 0.5),
    ]),
    ("after_start", "After start", [
        ("Engine", "running", "GENERAL_ENG_COMBUSTION_1", ">", 0.5),
        ("Oil pressure", "in the green", None, None, None),
        ("Ammeter", "checked", None, None, None),
        ("Navigation lights", "as required", None, None, None),
        ("Radios", "on and set", "AVIONICS_MASTER_SWITCH", ">", 0.5),
    ]),
    ("before_taxi", "Taxi", [
        ("Parking brake", "released", "BRAKE_PARKING_POSITION", "<", 0.5),
        ("Brakes", "checked", None, None, None),
        ("Flight instruments", "checked", None, None, None),
        ("Taxi light", "as required", None, None, None),
    ]),
    ("before_takeoff", "Before takeoff", [
        ("Parking brake", "set", "BRAKE_PARKING_POSITION", ">", 0.5),
        ("Cabin doors", "closed and latched", None, None, None),
        ("Flight controls", "free and correct", None, None, None),
        ("Flight instruments", "set", None, None, None),
        ("Fuel shutoff valve", "on", None, None, None),
        ("Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Elevator trim", "takeoff", None, None, None),
        ("Throttle", "seventeen hundred rpm", None, None, None),
        ("Magnetos", "checked, max drop 125, differential 50", None, None, None),
        ("Carburetor heat", "checked", None, None, None),
        ("Engine instruments and ammeter", "checked", None, None, None),
        ("Suction gauge", "checked", None, None, None),
        ("Throttle", "1000 rpm or less", None, None, None),
        ("Radios", "set", None, None, None),
        ("Strobe lights", "on", "LIGHT_STROBE", ">", 0.5),
        ("Wing flaps", "set for takeoff", None, None, None),
        ("Parking brake", "released", "BRAKE_PARKING_POSITION", "<", 0.5),
    ]),
    ("after_takeoff", "Takeoff and climb", [
        ("Wing flaps", "up", "FLAPS_HANDLE_PERCENT", "<", 5),
        ("Throttle", "full open", None, None, None),
        ("Climb speed", "70 to 80 knots", None, None, None),
        ("Carburetor heat", "cold", None, None, None),
    ]),
    ("cruise", "Cruise", [
        ("Power", "2100 to 2700 rpm", None, None, None),
        ("Elevator trim", "adjusted", None, None, None),
        ("Mixture", "lean as required", None, None, None),
        ("Engine instruments", "monitored", None, None, None),
    ]),
    ("descent", "Descent", [
        ("Fuel quantity", "checked", None, None, None),
        ("Altimeter", "set", None, None, None),
        ("Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Carburetor heat", "as required", None, None, None),
    ]),
    ("before_landing", "Before landing", [
        ("Seats, belts, harnesses", "secured", None, None, None),
        ("Mixture", "rich", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", ">", 90),
        ("Carburetor heat", "on", None, None, None),
        ("Landing light", "on", "LIGHT_LANDING", ">", 0.5),
        ("Airspeed", "60 to 70 knots", None, None, None),
        ("Wing flaps", "as desired, below 85 knots", None, None, None),
    ]),
    ("after_landing", "After landing", [
        ("Wing flaps", "up", "FLAPS_HANDLE_PERCENT", "<", 5),
        ("Carburetor heat", "cold", None, None, None),
        ("Landing light", "off", "LIGHT_LANDING", "<", 0.5),
        ("Strobe lights", "off", "LIGHT_STROBE", "<", 0.5),
    ]),
    ("shutdown", "Shutdown", [
        ("Parking brake", "set", "BRAKE_PARKING_POSITION", ">", 0.5),
        ("Throttle", "idle", "GENERAL_ENG_THROTTLE_LEVER_POSITION_1", "<", 10),
        ("Radios, electrical equipment", "off", "AVIONICS_MASTER_SWITCH", "<", 0.5),
        ("Mixture", "idle cut off", "GENERAL_ENG_MIXTURE_LEVER_POSITION_1", "<", 10),
        ("Ignition switch", "off", "GENERAL_ENG_COMBUSTION_1", "<", 0.5),
        ("Master switch", "off", "ELECTRICAL_MASTER_BATTERY", "<", 0.5),
        ("Control lock", "installed", None, None, None),
    ]),
]


def build_c152():
    phases = []
    for pid, name, items in C152_PHASES:
        out = []
        for ch, rs, var, op, val in items:
            e = {"challenge": ch, "response": rs}
            if var:
                e["check"] = {"var": var, "op": op, "value": val}
            out.append(e)
        phases.append({"id": pid, "name": name, "items": out})
    return {"name": "Cessna 152 (WB-Sim)", "lang": "en", "phases": phases}


def ensure_default_files():
    os.makedirs(SAVE_DIR, exist_ok=True)
    for lang, fname in (("pl", "Ogolny_tlokowy_PL.json"), ("en", "General_piston_EN.json")):
        p = os.path.join(SAVE_DIR, fname)
        if not os.path.exists(p):
            with open(p, "w", encoding="utf-8") as f:
                json.dump(build_default(lang), f, ensure_ascii=False, indent=2)
    p = os.path.join(SAVE_DIR, "Cessna_152_WBSim_EN.json")
    if not os.path.exists(p):
        with open(p, "w", encoding="utf-8") as f:
            json.dump(build_c152(), f, ensure_ascii=False, indent=2)


def list_checklists():
    out = []
    try:
        for fn in sorted(os.listdir(SAVE_DIR)):
            if fn.lower().endswith(".json") and fn.lower() != "settings.json" and not fn.lower().startswith("copilot"):
                out.append(fn)
    except OSError:
        pass
    return out


def load_checklist(fname):
    with open(os.path.join(SAVE_DIR, fname), encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict) or not isinstance(data.get("phases"), list):
        raise ValueError("To nie jest poprawny plik listy.")
    for ph in data["phases"]:
        ph.setdefault("id", ph.get("name", "faza"))
        ph.setdefault("items", [])
    data.setdefault("lang", "pl")
    return data


# ----------------------------------------------------------------------------------------------
#  warunki automatycznego odhaczania
# ----------------------------------------------------------------------------------------------
def check_ok(check, state):
    """True / False, a gdy nie da się ocenić (brak odczytu) - None."""
    if not check:
        return None
    val = state.get(check.get("var"))
    if val is None:
        return None
    try:
        v = float(val)
        ref = float(check.get("value", 0))
    except (TypeError, ValueError):
        return None
    op = check.get("op", ">")
    if op == ">":
        return v > ref
    if op == ">=":
        return v >= ref
    if op == "<":
        return v < ref
    if op == "<=":
        return v <= ref
    if op == "==":
        return abs(v - ref) < 1e-6
    if op == "!=":
        return abs(v - ref) >= 1e-6
    return None


class Runner:
    """Przebieg jednej listy: pozycje, odhaczanie (automatyczne i ręczne), przechodzenie do następnej."""

    PENDING, DONE, AUTO, SKIPPED = "pending", "done", "auto", "skipped"

    def __init__(self, speak, beep=None):
        self.speak = speak                # funkcja (tekst) -> None
        self.beep = beep or (lambda: None)
        self.phase = None                 # słownik fazy
        self.status = []                  # status każdej pozycji
        self.cur = 0
        self.finished = False
        self.say_response = False         # czy czytać też odpowiedź po odhaczeniu
        self.skip_satisfied = True        # pozycje już spełnione odhaczaj po cichu
        self.done_text = "Lista zakończona"
        self._hits = {}                   # ile kolejnych odczytów spełniało warunek (odporność na migotanie)
        self._buf = []

    # ---- mowa: kilka zdań z jednej akcji czytamy jednym ciągiem (nowa wypowiedź przerywa poprzednią) ----
    def _say(self, text):
        if text:
            self._buf.append(text)

    def _flush(self):
        if self._buf:
            text = ". ".join(self._buf)
            self._buf = []
            self.speak(text)

    # ---- sterowanie ----
    def start(self, phase, state=None, announce=True):
        self.phase = phase
        self.status = [self.PENDING] * len(phase["items"])
        self.cur = 0
        self.finished = False
        self._hits = {}
        self._buf = []
        if announce:
            self._say(phase["name"])
        if state and self.skip_satisfied:          # pozycje, które już są spełnione, odhaczamy od razu po cichu
            for i, item in enumerate(phase["items"]):
                if check_ok(item.get("check"), state):
                    self.status[i] = self.AUTO
        self._advance()
        self._flush()

    def active(self):
        return self.phase is not None and not self.finished

    def _announce_current(self):
        if self.cur < len(self.status):
            self._say(self.phase["items"][self.cur]["challenge"])

    def _advance(self):
        n = len(self.status)
        while self.cur < n and self.status[self.cur] != self.PENDING:
            self.cur += 1
        if self.cur >= n:
            self.finished = True
            self.cur = n
            self._say(self.done_text)
        else:
            self._announce_current()

    def confirm(self):
        """Manual confirmation of the current item."""
        if not self.active() or self.cur >= len(self.status):
            return
        self.status[self.cur] = self.DONE
        self.beep()
        if self.say_response:
            self._say(self.phase["items"][self.cur].get("response", ""))
        self.cur += 1
        self._advance()
        self._flush()

    def skip(self):
        if not self.active() or self.cur >= len(self.status):
            return
        self.status[self.cur] = self.SKIPPED
        self.cur += 1
        self._advance()
        self._flush()

    def repeat(self):
        if self.active():
            self._announce_current()
            self._flush()

    # ---- aktualizacja ze stanu samolotu ----
    def update(self, state):
        if not self.active():
            return
        changed_cur = False
        for i, item in enumerate(self.phase["items"]):
            if self.status[i] != self.PENDING:
                continue
            ok = check_ok(item.get("check"), state)
            if ok:
                self._hits[i] = self._hits.get(i, 0) + 1
                if self._hits[i] >= 2:            # warunek musi być spełniony w 2 kolejnych odczytach
                    self.status[i] = self.AUTO
                    if i == self.cur:
                        changed_cur = True
                        self.beep()
                        if self.say_response or not self.skip_satisfied:
                            self._say(item.get("response", ""))
            else:
                self._hits[i] = 0
        if changed_cur or (self.cur < len(self.status) and self.status[self.cur] != self.PENDING):
            self._advance()
        self._flush()


# ----------------------------------------------------------------------------------------------
#  podpowiadanie, którą listę zacząć
# ----------------------------------------------------------------------------------------------
class PhaseDetector:
    """Zgaduje fazę lotu po stanie samolotu. Zwraca id fazy, gdy utrzymuje się ona kilka sekund."""

    HOLD = 4.0
    NEW_CYCLE_S = 20.0      # tyle sekund z wyłączonym silnikiem po locie = zaczynamy kolejny lot

    def __init__(self):
        self.moved = False          # czy po uruchomieniu silnika samolot się toczył
        self.flew = False           # czy w tym cyklu był w powietrzu
        self.air_since = None
        self.off_since = None
        self._cand = None
        self._cand_since = 0.0
        self.last = None

    def reset(self):
        self.__init__()

    def _raw(self, s, now):
        on_ground = s.get("SIM_ON_GROUND")
        gs = s.get("GROUND_VELOCITY") or 0.0
        eng = s.get("GENERAL_ENG_COMBUSTION_1")
        agl = s.get("PLANE_ALT_ABOVE_GROUND")
        vs = s.get("VERTICAL_SPEED") or 0.0
        if on_ground is None:
            return None
        engine_on = (eng > 0.5) if eng is not None else None
        if on_ground:
            self.air_since = None
            if self.flew:
                if gs >= 30:
                    return None                       # dobieg po lądowaniu
                if engine_on is False:
                    if self.off_since is None:
                        self.off_since = now
                    if now - self.off_since > self.NEW_CYCLE_S:
                        self.flew = self.moved = False   # kolejny lot
                        self.off_since = None
                        return "before_start"
                    return "shutdown"
                self.off_since = None
                if engine_on is None:
                    return "shutdown" if gs < 1 else "after_landing"
                return "shutdown" if gs < 1 and self._cand == "shutdown" else "after_landing"
            if engine_on is False:
                self.moved = False
                return "before_start"
            if gs > 5:
                self.moved = True
            if engine_on and gs < 2:
                return "before_takeoff" if self.moved else "after_start"
            return None
        # w powietrzu
        self.flew = True
        self.moved = False
        self.off_since = None
        if self.air_since is None:
            self.air_since = now
        if agl is not None and 150 < agl < 2500 and vs < -150:
            return "before_landing"
        if vs < -300 and (agl is None or agl > 2500):
            return "descent"
        if now - self.air_since < 90 and (vs > 200 or (agl is not None and agl < 1500)):
            return "after_takeoff"
        if abs(vs) < 300 and now - self.air_since > 60:
            return "cruise"
        return None

    def update(self, state, now=None):
        now = time.time() if now is None else now
        raw = self._raw(state, now)
        if raw != self._cand:
            self._cand, self._cand_since = raw, now
            return None
        if raw and raw != self.last and now - self._cand_since >= self.HOLD:
            self.last = raw
            return raw
        return None


# ----------------------------------------------------------------------------------------------
#  głos (systemowy syntezator Windows przez PowerShell - bez dodatkowych bibliotek)
# ----------------------------------------------------------------------------------------------
class Speaker:
    def __init__(self):
        self.enabled = True
        self.rate = 0       # -10 .. 10
        self.volume = 100   # 0 .. 100
        self.lang = "pl-PL"
        self._p = None
        self._lock = threading.RLock()
        self.ok = None

    def _start(self):
        if sys.platform != "win32":
            self.ok = False
            return
        try:
            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            self._p = subprocess.Popen(
                ["powershell", "-NoProfile", "-NoLogo", "-NonInteractive", "-Command", "-"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                creationflags=flags, text=True, encoding="ascii")
            self._send("Add-Type -AssemblyName System.Speech; $s = New-Object System.Speech.Synthesis.SpeechSynthesizer")
            self.ok = True
            self.configure(self.lang, self.rate, self.volume)
        except Exception as e:
            dbg(f"glos: nie mozna uruchomic syntezatora: {e}")
            self._p = None
            self.ok = False

    def _send(self, line):
        try:
            self._p.stdin.write(line + "\n")
            self._p.stdin.flush()
        except Exception:
            self._p = None
            self.ok = False

    def configure(self, lang=None, rate=None, volume=None):
        self.lang = lang or self.lang
        self.rate = self.rate if rate is None else int(rate)
        self.volume = self.volume if volume is None else int(volume)
        with self._lock:
            if self._p is None:
                return
            self._send("try { $s.SelectVoiceByHints([System.Speech.Synthesis.VoiceGender]::NotSet, "
                       "[System.Speech.Synthesis.VoiceAge]::NotSet, 0, [System.Globalization.CultureInfo]'%s') } catch {}"
                       % self.lang)
            self._send("$s.Rate = %d; $s.Volume = %d" % (max(-10, min(10, self.rate)), max(0, min(100, self.volume))))

    def say(self, text):
        if not self.enabled or not text:
            return
        with self._lock:
            if self.ok is None:
                self._start()
            if not self._p:
                return
            b64 = base64.b64encode(text.encode("utf-8")).decode("ascii")        # polskie znaki bez kłopotów z kodowaniem
            self._send("$s.SpeakAsyncCancelAll(); $s.SpeakAsync([Text.Encoding]::UTF8.GetString("
                       "[Convert]::FromBase64String('%s'))) | Out-Null" % b64)

    def close(self):
        with self._lock:
            if self._p:
                try:
                    self._p.stdin.close()
                    self._p.terminate()
                except Exception:
                    pass
                self._p = None


def beep():
    if sys.platform == "win32":
        def _b():
            try:
                import winsound
                winsound.Beep(1000, 70)
            except Exception:
                pass
        threading.Thread(target=_b, daemon=True).start()


# ----------------------------------------------------------------------------------------------
#  odczyt z symulatora (JEDEN wątek, odczyty po kolei - biblioteka nie lubi równoległych)
# ----------------------------------------------------------------------------------------------
BASE_VARS = ["SIM_ON_GROUND", "GROUND_VELOCITY", "PLANE_ALT_ABOVE_GROUND", "VERTICAL_SPEED",
             "GENERAL_ENG_COMBUSTION_1"]


class SimReader:
    def __init__(self):
        self.sm = None
        self.aq = None
        self.state = {}
        self.avail = {}
        self.connected = False
        self.names = []
        self.stop_flag = False
        self.thread = None
        self.ae = None
        self.ev_q = queue.Queue()
        self.ev_cache = {}

    def send_event(self, name, param=None):
        """Zdarzenie SimConnect (wysyłane z wątku odczytu - biblioteka nie lubi równoległości)."""
        if not self.connected or self.ae is None:
            return False
        self.ev_q.put((name, param))
        return True

    def _run_events(self):
        while True:
            try:
                name, param = self.ev_q.get_nowait()
            except queue.Empty:
                return
            try:
                ev = self.ev_cache.get(name)
                if ev is None:
                    ev = self.ae.find(name)
                    self.ev_cache[name] = ev
                if ev is None:
                    dbg(f"zdarzenie nieznane: {name}")
                elif param is None:
                    ev()
                else:
                    ev(int(param))
                dbg(f"zdarzenie wyslane: {name}")
            except Exception as e:
                dbg(f"zdarzenie {name} blad: {e}")

    def set_names(self, names):
        self.names = sorted(set(BASE_VARS) | set(n for n in names if n))

    def start(self):
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=200)
        try:
            self.ae = AircraftEvents(self.sm)
        except Exception:
            self.ae = None
        self.ev_cache = {}
        self.avail = {}
        for n in self.names:
            try:
                self.avail[n] = self.aq.find(n) is not None
            except Exception:
                self.avail[n] = False
        self.connected = True
        dbg("polaczono z MSFS; niedostepne zmienne: " + ", ".join(n for n, ok in self.avail.items() if not ok))

    def _loop(self):
        while not self.stop_flag:
            if not self.connected:
                if SimConnect is None:
                    time.sleep(2.0)
                    continue
                try:
                    self._connect()
                except Exception:
                    self.sm = None
                    time.sleep(3.0)
                    continue
            st, none_count = {}, 0
            for n in list(self.names):
                if self.stop_flag:
                    return
                self._run_events()
                try:
                    v = self.aq.get(n)
                except Exception:
                    v = None
                if v is None:
                    none_count += 1
                st[n] = v
            self.state = st
            if self.names and none_count == len(self.names):       # symulator nie odpowiada - spróbuj połączyć od nowa
                self.connected = False
                self.state = {}
                dbg("brak odczytow - ponowne laczenie")
                time.sleep(2.0)
                continue
            t_end = time.time() + POLL_S
            while time.time() < t_end and not self.stop_flag:
                self._run_events()
                time.sleep(0.04)


# ----------------------------------------------------------------------------------------------
#  okno aplikacji
# ----------------------------------------------------------------------------------------------
# ----------------------------------------------------------------------------------------------
#  klawisze: skróty globalne (kombinacje) i wysyłanie klawiszy do MSFS
# ----------------------------------------------------------------------------------------------
VK_NAMES = {"ctrl": 0x11, "shift": 0x10, "alt": 0x12, "space": 0x20, "enter": 0x0D, "tab": 0x09, "esc": 0x1B,
            "up": 0x26, "down": 0x28, "left": 0x25, "right": 0x27, "home": 0x24, "end": 0x23, "pgup": 0x21,
            "pgdn": 0x22, "ins": 0x2D, "del": 0x2E, "-": 0xBD, "=": 0xBB, ",": 0xBC, ".": 0xBE, "/": 0xBF,
            ";": 0xBA, "[": 0xDB, "]": 0xDD, "`": 0xC0}
MODS = (0x11, 0x10, 0x12)

DEFAULT_HOTKEYS = {"confirm": "ctrl+alt+1", "repeat": "ctrl+alt+2", "skip": "ctrl+alt+3", "talk": "ctrl+alt+4"}


def parse_keys(spec):
    """'ctrl+shift+f1' -> [0x11, 0x10, 0x70]; None gdy zapis jest błędny."""
    out = []
    for p in str(spec or "").lower().replace(" ", "").split("+"):
        if not p:
            return None
        if p in VK_NAMES:
            out.append(VK_NAMES[p])
        elif len(p) == 1 and p.isalnum():
            out.append(ord(p.upper()))
        elif p[0] == "f" and p[1:].isdigit() and 1 <= int(p[1:]) <= 24:
            out.append(0x70 + int(p[1:]) - 1)
        elif p.startswith("num") and p[3:].isdigit() and 0 <= int(p[3:]) <= 9:
            out.append(0x60 + int(p[3:]))
        else:
            return None
    if not out:
        return None
    out.sort(key=lambda v: 0 if v in MODS else 1)       # modyfikatory najpierw
    return out


def key_down(vk):
    if sys.platform != "win32":
        return False
    try:
        return bool(ctypes.windll.user32.GetAsyncKeyState(vk) & 0x8000)
    except Exception:
        return False


def combo_down(vks):
    return bool(vks) and all(key_down(v) for v in vks)


def send_keys(vks):
    """Naciska kombinację klawiszy (do aktywnego okna)."""
    if sys.platform != "win32" or not vks:
        return False
    try:
        u = ctypes.windll.user32
        for v in vks:
            u.keybd_event(v, u.MapVirtualKeyW(v, 0), 0, 0)
            time.sleep(0.02)
        time.sleep(0.06)
        for v in reversed(vks):
            u.keybd_event(v, u.MapVirtualKeyW(v, 0), 2, 0)
            time.sleep(0.02)
        return True
    except Exception as e:
        dbg(f"send_keys blad: {e}")
        return False


def foreground_title():
    if sys.platform != "win32":
        return ""
    try:
        u = ctypes.windll.user32
        h = u.GetForegroundWindow()
        buf = ctypes.create_unicode_buffer(256)
        u.GetWindowTextW(h, buf, 256)
        return buf.value
    except Exception:
        return ""


# ----------------------------------------------------------------------------------------------
#  DRUGI PILOT (głosowy) - rozpoznawanie mowy Windows (System.Speech), po angielsku
# ----------------------------------------------------------------------------------------------
COPILOT_PATH = os.path.join(SAVE_DIR, "Copilot_A320_Fenix.json")
# Domyślne klawisze dla MSFS: Ctrl+Shift+F1..F12 oraz Ctrl+Alt+F1..F5 - trzeba je przypisać w
# MSFS: Opcje > Sterowanie > Klawiatura  (patrz opis w oknie "Drugi pilot").
DEFAULT_COPILOT = {
    "version": 2,
    "commands": [
        {"id": "gear_down", "label": "Gear down", "phrases": ["gear down", "landing gear down"],
         "event": "GEAR_DOWN", "keys": "ctrl+shift+f1", "reply": "Gear down",
         "verify": {"var": "GEAR_HANDLE_POSITION", "op": ">", "value": 0.5}},
        {"id": "gear_up", "label": "Gear up", "phrases": ["gear up", "landing gear up"],
         "event": "GEAR_UP", "keys": "ctrl+shift+f2", "reply": "Gear up",
         "verify": {"var": "GEAR_HANDLE_POSITION", "op": "<", "value": 0.5}},
        {"id": "flaps_up", "label": "Flaps up", "phrases": ["flaps up", "flaps zero"],
         "event": "FLAPS_UP", "keys": "ctrl+shift+f3", "reply": "Flaps up",
         "verify": {"var": "FLAPS_HANDLE_INDEX", "op": "==", "value": 0}},
        {"id": "flaps_1", "label": "Flaps 1", "phrases": ["flaps one"],
         "event": "FLAPS_1", "keys": "ctrl+alt+f1", "reply": "Flaps one",
         "verify": {"var": "FLAPS_HANDLE_INDEX", "op": "==", "value": 1}},
        {"id": "flaps_2", "label": "Flaps 2", "phrases": ["flaps two"],
         "event": "FLAPS_2", "keys": "ctrl+alt+f2", "reply": "Flaps two",
         "verify": {"var": "FLAPS_HANDLE_INDEX", "op": "==", "value": 2}},
        {"id": "flaps_3", "label": "Flaps 3", "phrases": ["flaps three"],
         "event": "FLAPS_3", "keys": "ctrl+alt+f3", "reply": "Flaps three",
         "verify": {"var": "FLAPS_HANDLE_INDEX", "op": "==", "value": 3}},
        {"id": "flaps_full", "label": "Flaps full", "phrases": ["flaps full"],
         "event": "FLAPS_DOWN", "keys": "ctrl+alt+f4", "reply": "Flaps full",
         "verify": {"var": "FLAPS_HANDLE_INDEX", "op": "==", "value": 4}},
        {"id": "spoilers_arm", "label": "Spoilers armed", "phrases": ["arm spoilers", "spoilers armed"],
         "event": "SPOILERS_ARM_ON", "keys": "ctrl+shift+f6", "reply": "Spoilers armed"},
        {"id": "spoilers_off", "label": "Spoilers disarm", "phrases": ["disarm spoilers", "spoilers retract"],
         "event": "SPOILERS_ARM_OFF", "keys": "ctrl+shift+f7", "reply": "Spoilers disarmed"},
        {"id": "land_on", "label": "Landing lights on", "phrases": ["landing lights on"],
         "event": "LANDING_LIGHTS_ON", "keys": "ctrl+shift+f8", "reply": "Landing lights on"},
        {"id": "land_off", "label": "Landing lights off", "phrases": ["landing lights off"],
         "event": "LANDING_LIGHTS_OFF", "keys": "ctrl+shift+f9", "reply": "Landing lights off"},
        {"id": "strobe_on", "label": "Strobes on", "phrases": ["strobes on", "strobe lights on"],
         "event": "STROBES_ON", "keys": "ctrl+shift+f10", "reply": "Strobes on"},
        {"id": "strobe_off", "label": "Strobes off", "phrases": ["strobes off", "strobe lights off"],
         "event": "STROBES_OFF", "keys": "ctrl+shift+f11", "reply": "Strobes off"},
        {"id": "cl_confirm", "label": "Checklist: confirm", "phrases": ["checklist confirmed", "checklist check", "checked", "check", "set", "done", "confirmed", "roger", "next"],
         "action": "confirm", "reply": ""},
        {"id": "cl_repeat", "label": "Checklist: repeat", "phrases": ["checklist repeat", "say again", "repeat"],
         "action": "repeat", "reply": ""},
        {"id": "cl_skip", "label": "Checklist: skip", "phrases": ["checklist skip", "skip"],
         "action": "skip", "reply": ""},
    ],
}

COPILOT_VARS = ["AIRSPEED_INDICATED", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_INDEX"]

# skrypt PowerShell (tylko ASCII); frazy i tryb wejscia sa wstawiane w miejsce znacznikow
REC_SCRIPT = r"""
$ErrorActionPreference = 'Stop'
function Out1($s) { [Console]::Out.WriteLine($s); [Console]::Out.Flush() }
try {
  Add-Type -AssemblyName System.Speech
  $stream = '__STREAM__'
  if ($stream -eq '1') {
    Add-Type -TypeDefinition @"
using System;
using System.IO;
public class StdinStream : Stream {
  Stream s = Console.OpenStandardInput();
  public override bool CanRead { get { return true; } }
  public override bool CanSeek { get { return false; } }
  public override bool CanWrite { get { return false; } }
  public override long Length { get { throw new NotSupportedException(); } }
  public override long Position { get { throw new NotSupportedException(); } set { throw new NotSupportedException(); } }
  public override int Read(byte[] b, int o, int c) { return s.Read(b, o, c); }
  public override void Flush() { }
  public override long Seek(long o, SeekOrigin r) { throw new NotSupportedException(); }
  public override void SetLength(long v) { throw new NotSupportedException(); }
  public override void Write(byte[] b, int o, int c) { throw new NotSupportedException(); }
}
"@
  }
  $ci = $null
  $inst = [System.Speech.Recognition.SpeechRecognitionEngine]::InstalledRecognizers()
  foreach ($r in $inst) { if ($r.Culture.Name -eq 'en-US') { $ci = $r.Culture } }
  if ($ci -eq $null) { foreach ($r in $inst) { if ($r.Culture.TwoLetterISOLanguageName -eq 'en') { $ci = $r.Culture } } }
  if ($ci -eq $null) { Out1 'ERR|norec'; exit }
  try { $e = New-Object System.Speech.Recognition.SpeechRecognitionEngine($ci) } catch { Out1 'ERR|norec'; exit }
  try {
    if ($stream -eq '1') {
      $fmt = New-Object System.Speech.AudioFormat.SpeechAudioFormatInfo(16000, [System.Speech.AudioFormat.AudioBitsPerSample]::Sixteen, [System.Speech.AudioFormat.AudioChannel]::Mono)
      $e.SetInputToAudioStream((New-Object StdinStream), $fmt)
    } else { $e.SetInputToDefaultAudioDevice() }
  } catch { Out1 'ERR|nomic'; exit }
  $line = '__PHRASES__'
  $txt = [Text.Encoding]::UTF8.GetString([Convert]::FromBase64String($line))
  $c = New-Object System.Speech.Recognition.Choices
  foreach ($p in ($txt -split "`n")) { if ($p.Trim().Length -gt 0) { $c.Add($p.Trim()) } }
  $gb = New-Object System.Speech.Recognition.GrammarBuilder
  $gb.Culture = $ci
  $gb.Append($c)
  $e.LoadGrammar((New-Object System.Speech.Recognition.Grammar($gb)))
  Out1 'READY'
  while ($true) {
    $r = $e.Recognize([TimeSpan]::FromSeconds(30))
    if ($r -ne $null) { Out1 ('R|' + $r.Confidence.ToString([Globalization.CultureInfo]::InvariantCulture) + '|' + $r.Text) }
  }
} catch { Out1 ('ERR|' + $_.Exception.Message) }
"""


# ----------------------------------------------------------------------------------------------
#  mikrofon: lista urzadzen i przechwytywanie (winmm) - test poziomu i wybor urzadzenia
# ----------------------------------------------------------------------------------------------
DEFAULT_MIC = "Windows default"


def list_mics():
    """Nazwy urządzeń wejściowych (winmm). Pusta lista poza Windows."""
    if sys.platform != "win32":
        return []
    try:
        w = ctypes.windll.winmm

        class CAPS(ctypes.Structure):
            _fields_ = [("wMid", ctypes.c_ushort), ("wPid", ctypes.c_ushort), ("ver", ctypes.c_uint),
                        ("name", ctypes.c_wchar * 32), ("formats", ctypes.c_uint), ("ch", ctypes.c_ushort),
                        ("res", ctypes.c_ushort)]
        out = []
        for i in range(w.waveInGetNumDevs()):
            c = CAPS()
            if w.waveInGetDevCapsW(i, ctypes.byref(c), ctypes.sizeof(c)) == 0:
                out.append(c.name)
        return out
    except Exception as e:
        dbg(f"list_mics blad: {e}")
        return []


class MicCapture:
    """Przechwytuje dźwięk (16 kHz, 16 bit, mono) z wybranego mikrofonu; on_data(bytes) i poziom 0..1."""

    def __init__(self, device_name=None, on_data=None):
        self.device_name = device_name
        self.on_data = on_data
        self.level = 0.0
        self.error = ""
        self.running = False
        self.thread = None

    def start(self):
        if sys.platform != "win32":
            self.error = "Windows only"
            return
        self.running = True
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self.running = False

    def _run(self):
        import array
        try:
            w = ctypes.windll.winmm

            class FMT(ctypes.Structure):
                _fields_ = [("tag", ctypes.c_ushort), ("ch", ctypes.c_ushort), ("rate", ctypes.c_uint),
                            ("avg", ctypes.c_uint), ("align", ctypes.c_ushort), ("bits", ctypes.c_ushort),
                            ("cb", ctypes.c_ushort)]

            class HDR(ctypes.Structure):
                _fields_ = [("data", ctypes.c_void_p), ("len", ctypes.c_uint), ("rec", ctypes.c_uint),
                            ("user", ctypes.c_size_t), ("flags", ctypes.c_uint), ("loops", ctypes.c_uint),
                            ("next", ctypes.c_void_p), ("res", ctypes.c_size_t)]
            dev = 0xFFFFFFFF                      # WAVE_MAPPER = domyślne urządzenie
            if self.device_name and self.device_name != DEFAULT_MIC:
                names = list_mics()
                if self.device_name in names:
                    dev = names.index(self.device_name)
            fmt = FMT(1, 1, 16000, 32000, 2, 16, 0)
            h = ctypes.c_void_p()
            r = w.waveInOpen(ctypes.byref(h), ctypes.c_uint(dev), ctypes.byref(fmt), 0, 0, 0)
            if r != 0:
                self.error = f"cannot open the microphone (code {r})"
                return
            n, size = 6, 3200                     # 6 buforów po 100 ms
            bufs = [ctypes.create_string_buffer(size) for _ in range(n)]
            hdrs = [HDR() for _ in range(n)]
            for b, hd in zip(bufs, hdrs):
                hd.data = ctypes.cast(b, ctypes.c_void_p).value
                hd.len = size
                w.waveInPrepareHeader(h, ctypes.byref(hd), ctypes.sizeof(hd))
                w.waveInAddBuffer(h, ctypes.byref(hd), ctypes.sizeof(hd))
            w.waveInStart(h)
            while self.running:
                got = False
                for b, hd in zip(bufs, hdrs):
                    if hd.flags & 1:                # WHDR_DONE
                        got = True
                        data = ctypes.string_at(b, hd.rec)
                        if data:
                            a = array.array("h")
                            a.frombytes(data[:len(data) // 2 * 2])
                            pk = max((abs(x) for x in a), default=0) / 32768.0
                            self.level = max(pk, self.level * 0.6)
                            if self.on_data:
                                try:
                                    self.on_data(data)
                                except Exception:
                                    self.running = False
                        hd.rec = 0
                        w.waveInAddBuffer(h, ctypes.byref(hd), ctypes.sizeof(hd))
                if not got:
                    time.sleep(0.02)
            w.waveInReset(h)
            for hd in hdrs:
                w.waveInUnprepareHeader(h, ctypes.byref(hd), ctypes.sizeof(hd))
            w.waveInClose(h)
        except Exception as e:
            self.error = str(e)
            dbg(f"MicCapture blad: {e}")
        finally:
            self.running = False
            self.level = 0.0


def find_vosk_model():
    """Folder z modelem Vosk (wbudowany w .exe albo obok programu / w Dokumentach)."""
    cands = []
    base = getattr(sys, "_MEIPASS", None)
    if base:
        cands.append(os.path.join(base, "vosk-model"))
    cands.append(os.path.join(os.path.dirname(os.path.abspath(sys.argv[0])), "vosk-model"))
    cands.append(os.path.join(SAVE_DIR, "vosk-model"))
    for c in cands:
        if os.path.isdir(os.path.join(c, "am")):
            return c
    return None


def load_copilot():
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        old = None
        if os.path.exists(COPILOT_PATH):
            try:
                with open(COPILOT_PATH, encoding="utf-8") as f:
                    old = json.load(f).get("version", 1)
            except Exception:
                old = 1
            if old < DEFAULT_COPILOT["version"]:          # starsza wersja pliku: zachowaj kopię i zapisz nową
                try:
                    os.replace(COPILOT_PATH, COPILOT_PATH + ".old")
                except OSError:
                    pass
                old = None
        if old is None:
            with open(COPILOT_PATH, "w", encoding="utf-8") as f:
                json.dump(DEFAULT_COPILOT, f, ensure_ascii=False, indent=2)
    except Exception:
        pass
    try:
        with open(COPILOT_PATH, encoding="utf-8") as f:
            data = json.load(f)
        cmds = [c for c in data.get("commands", []) if isinstance(c, dict) and c.get("phrases")]
        return cmds
    except Exception as e:
        dbg(f"blad pliku copilota: {e}")
        return list(DEFAULT_COPILOT["commands"])


class Copilot:
    """Rozpoznaje komendy głosowe i wykonuje je w symulatorze (zdarzenie SimConnect i/lub klawisze)."""

    def __init__(self, speaker, sim, actions):
        self.speaker = speaker            # osobny Speaker (en-US)
        self.sim = sim
        self.actions = actions            # {"confirm": fn, "repeat": fn, "skip": fn} - wołane w wątku UI
        self.cmds = []
        self.map = {}
        self.proc = None
        self.status = "off"               # off / starting / listening / error
        self.status_msg = ""
        self.q = queue.Queue()
        self.log = collections.deque(maxlen=300)
        self.log_n = 0
        self.method = "auto"              # auto / event / keys
        self.min_conf = 0.60
        self.ptt = False
        self.mic_name = DEFAULT_MIC
        self.cap = None
        self.extra = []
        self.ptt_ts = 0.0
        self.mute_until = 0.0
        self.last_heard = ""
        self.callouts = False
        self._co = {"ias_prev": None, "last_gnd": 0.0, "said100": False, "said_pos": False}
        self.reload()

    # ---- log ----
    def say_log(self, msg):
        self.log.append(time.strftime("%H:%M:%S  ") + msg)
        self.log_n += 1
        dbg("copilot: " + msg)

    # ---- komendy ----
    def reload(self):
        self.cmds = load_copilot()
        self.map = {}
        for c in self.cmds:
            for p in c.get("phrases", []):
                self.map[str(p).strip().lower()] = c
        for c in self.extra:                                 # frazy z aktualnej listy (nie nadpisują komend)
            for p in c.get("phrases", []):
                self.map.setdefault(str(p).strip().lower(), c)

    def set_extra(self, extra):
        """Dodatkowe frazy zależne od wczytanej listy; restartuje rozpoznawanie, jeśli działa."""
        if [e.get("phrases") for e in extra] == [e.get("phrases") for e in self.extra]:
            return
        self.extra = extra
        self.reload()
        if self.status in ("starting", "listening"):
            self.stop()
            self.start()

    def all_vars(self):
        v = set(COPILOT_VARS)
        for c in self.cmds:
            vr = (c.get("verify") or {}).get("var")
            if vr:
                v.add(vr)
        return sorted(v)

    # ---- rozpoznawanie ----
    _model = None

    def start(self):
        if self.proc is not None or self.status in ("starting", "listening"):
            return
        if sys.platform != "win32":
            self.status, self.status_msg = "error", "Speech recognition works on Windows only."
            return
        if vosk is not None and find_vosk_model():           # preferowane: wbudowany silnik offline
            self._start_vosk()
            return
        self.status, self.status_msg = "starting", "starting speech recognition…"
        try:
            phrases = "\n".join(sorted(self.map.keys()))
            stream = bool(self.mic_name and self.mic_name != DEFAULT_MIC)
            script = (REC_SCRIPT.replace("__STREAM__", "1" if stream else "0")
                      .replace("__PHRASES__", base64.b64encode(phrases.encode("utf-8")).decode("ascii")))
            enc = base64.b64encode(script.encode("utf-16-le")).decode("ascii")
            flags = getattr(subprocess, "CREATE_NO_WINDOW", 0)
            self.proc = subprocess.Popen(
                ["powershell", "-NoProfile", "-NoLogo", "-NonInteractive", "-EncodedCommand", enc],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                creationflags=flags, text=True, encoding="utf-8", errors="replace")
            threading.Thread(target=self._err_reader, args=(self.proc,), daemon=True).start()
            if stream:                    # wybrany mikrofon: dźwięk przekazujemy do rozpoznawania przez stdin
                pin = self.proc.stdin.buffer

                def feed(data, pin=pin):
                    pin.write(data)
                    pin.flush()
                self.cap = MicCapture(self.mic_name, feed)
                self.cap.start()
            threading.Thread(target=self._reader, args=(self.proc,), daemon=True).start()
        except Exception as e:
            self.proc = None
            self.status, self.status_msg = "error", f"cannot start: {e}"
            dbg(f"copilot start blad: {e}")

    def _start_vosk(self):
        self.status, self.status_msg = "starting", "loading the built-in speech model…"
        self._gen = getattr(self, "_gen", 0) + 1
        gen = self._gen
        path = find_vosk_model()
        phrases = sorted(self.map.keys())
        threading.Thread(target=self._vosk_run, args=(gen, path, phrases), daemon=True).start()

    def _vosk_run(self, gen, path, phrases):
        try:
            if Copilot._model is None:
                try:
                    vosk.SetLogLevel(-1)
                except Exception:
                    pass
                Copilot._model = vosk.Model(path)
            rec = vosk.KaldiRecognizer(Copilot._model, 16000, json.dumps(phrases + ["[unk]"]))
            try:
                rec.SetWords(True)
            except Exception:
                pass
            audio = queue.Queue(maxsize=200)

            def feed(data):
                if self._gen != gen:
                    raise RuntimeError("stopped")
                try:
                    audio.put_nowait(data)
                except queue.Full:
                    pass
            cap = MicCapture(self.mic_name, feed)
            self.cap = cap
            cap.start()
            self.q.put((time.time(), "READY"))
            self.q.put((time.time(), "PS|engine: built-in offline recognizer (Vosk)"))
            while self._gen == gen:
                try:
                    data = audio.get(timeout=0.5)
                except queue.Empty:
                    if not cap.running and self._gen == gen:
                        self.q.put((time.time(), "ERR|" + ("nomic" if not cap.error else "mic: " + cap.error)))
                        return
                    continue
                if rec.AcceptWaveform(data):
                    res = json.loads(rec.Result())
                    text = (res.get("text") or "").strip()
                    if text and text != "[unk]":
                        confs = [w.get("conf", 1.0) for w in (res.get("result") or []) if isinstance(w, dict)]
                        conf = sum(confs) / len(confs) if confs else 0.9
                        self.q.put((time.time(), f"R|{conf:.3f}|{text}"))
        except Exception as e:
            if self._gen == gen:
                self.q.put((time.time(), "ERR|" + str(e)[:160]))

    def stop(self):
        self._gen = getattr(self, "_gen", 0) + 1
        if self.cap is not None:
            self.cap.stop()
            self.cap = None
        p, self.proc = self.proc, None
        if p:
            try:
                p.stdin.close()
            except Exception:
                pass
            try:
                p.terminate()
            except Exception:
                pass
        self.status, self.status_msg = "off", ""

    def _err_reader(self, proc):
        try:
            for line in proc.stderr:
                line = line.strip()
                if line:
                    self.q.put((time.time(), "PS|" + line[:200]))
        except Exception:
            pass

    def _reader(self, proc):
        try:
            for line in proc.stdout:
                self.q.put((time.time(), line.strip()))
        except Exception:
            pass
        self.q.put((time.time(), "EOF|" + str(id(proc))))

    ERR_TEXT = {"norec": "No English (US) speech recognition installed. Windows: Settings > Time & language > Language & region > "
                         "Add a language > English (United States), with the 'speech recognition' feature. Then restart the PC and the app.",
                "nomic": "Microphone not available. Windows: Settings > Privacy & security > Microphone > allow desktop apps, "
                         "and make sure a default microphone is set (Settings > System > Sound > Input)."}

    def pump(self):
        """Wołać z wątku UI - obsługa wyników rozpoznawania."""
        while True:
            try:
                ts, line = self.q.get_nowait()
            except queue.Empty:
                break
            if line == "READY":
                self.status, self.status_msg = "listening", "listening…"
                self.say_log("speech recognition ready")
            elif line.startswith("ERR|"):
                key = line[4:]
                self.status = "error"
                self.status_msg = self.ERR_TEXT.get(key, "error: " + key)
                self.say_log("ERROR: " + self.status_msg)
                self.stop_keep_error()
            elif line.startswith("PS|"):
                self.say_log("PowerShell: " + line[3:])
            elif line.startswith("EOF|"):
                if self.status in ("starting", "listening"):
                    self.status, self.status_msg = "error", "speech recognition stopped"
                    self.proc = None
            elif line.startswith("R|"):
                try:
                    _, conf, text = line.split("|", 2)
                    self.handle(text, float(conf), ts)
                except Exception as e:
                    dbg(f"copilot pump blad: {e}")

    def stop_keep_error(self):
        msg = self.status_msg
        self.stop()
        self.status, self.status_msg = "error", msg

    def handle(self, text, conf, ts):
        self.last_heard = f"{text}  ({conf:.2f})"
        self.say_log(f"recognized '{text}' (confidence {conf:.2f})")
        if ts < self.mute_until:
            self.say_log(f"'{text}' ignored (could be the co-pilot's own voice)")
            return
        if self.ptt and self.ptt_ts < ts - 2.0:
            self.say_log(f"'{text}' ignored (push-to-talk key not held)")
            return
        if conf < self.min_conf:
            self.say_log(f"'{text}' confidence too low {conf:.2f} < {self.min_conf:.2f}")
            return
        cmd = self.map.get(text.strip().lower())
        if not cmd:
            return
        self.say_log(f"heard: '{text}' ({conf:.2f})")
        act = cmd.get("action")
        if act:
            if act.startswith("start:"):
                fn = self.actions.get("start")
                if fn:
                    fn(act[6:])
            else:
                fn = self.actions.get(act)
                if fn:
                    fn()
            return
        threading.Thread(target=self.execute, args=(cmd,), daemon=True).start()

    # ---- wykonanie ----
    def _verify(self, cmd, wait):
        v = cmd.get("verify")
        if not v:
            return None
        t_end = time.time() + wait
        res = None
        while time.time() < t_end:
            res = check_ok(v, self.sim.state)
            if res:
                return True
            time.sleep(0.15)
        return res

    def _keys(self, cmd):
        vks = parse_keys(cmd.get("keys"))
        if not vks:
            self.say_log("no (valid) keys for command " + cmd.get("id", "?"))
            return False
        title = foreground_title()
        if "flight simulator" not in title.lower():
            self.say_log(f"MSFS window is not active ('{title[:40]}') - keys NOT sent")
            return False
        send_keys(vks)
        self.say_log("sent keys " + cmd["keys"])
        return True

    def _event(self, cmd):
        ok = self.sim.send_event(cmd["event"], cmd.get("param"))
        self.say_log(("sent event " if ok else "event NOT sent (no connection) ") + cmd["event"])
        return ok

    def execute(self, cmd, method=None):
        method = method or self.method
        done_by = None
        if method in ("auto", "event") and cmd.get("event"):
            if self._event(cmd):
                done_by = "event"
        if method == "auto" and cmd.get("keys"):
            res = self._verify(cmd, 2.0) if done_by else None
            if res is not True:            # zdarzenie nie zadziałało (lub nie da się tego sprawdzić) - klawisze
                if cmd.get("verify") or not done_by:
                    if self._keys(cmd):
                        done_by = "keys"
        elif method == "keys":
            if self._keys(cmd):
                done_by = "keys"
        res = self._verify(cmd, 3.0) if cmd.get("verify") else None
        if res is True:
            self.say_log(f"✔ {cmd.get('label', cmd['id'])}: confirmed by the sim ({done_by})")
        elif res is False:
            self.say_log(f"✖ {cmd.get('label', cmd['id'])}: the sim did NOT confirm the state "
                         "(the aircraft may not update this variable, or the command does not work)")
        elif done_by:
            self.say_log(f"▶ {cmd.get('label', cmd['id'])}: sent ({done_by}), cannot be verified")
        else:
            self.say_log(f"✖ {cmd.get('label', cmd['id'])}: nothing was sent")
            return
        self.reply(cmd.get("reply"))

    def reply(self, text):
        if text:
            self.mute_until = time.time() + 2.5 + 0.12 * len(text)       # nie słuchaj własnego głosu
            self.speaker.say(text)

    # ---- automatyczne komunikaty (opcjonalne) ----
    def update_callouts(self, st):
        if not self.callouts or not st:
            return
        co = self._co
        now = time.time()
        gnd, ias, vs = st.get("SIM_ON_GROUND"), st.get("AIRSPEED_INDICATED"), st.get("VERTICAL_SPEED")
        agl = st.get("PLANE_ALT_ABOVE_GROUND")
        if gnd is None or ias is None:
            return
        if gnd:
            co["last_gnd"] = now
            co["said_pos"] = False
            if ias < 60:
                co["said100"] = False
            elif ias >= 100 and not co["said100"] and (co["ias_prev"] or 0) < 100 and (st.get("GROUND_VELOCITY") or 0) > 60:
                co["said100"] = True
                self.reply("One hundred knots")
        elif not co["said_pos"] and now - co["last_gnd"] < 30 and (vs or 0) > 100 and (agl or 0) > 10:
            co["said_pos"] = True
            self.reply("Positive rate")
        co["ias_prev"] = ias

    def close(self):
        self.stop()


def load_settings():
    try:
        with open(SETTINGS_PATH, encoding="utf-8") as f:
            data = json.load(f)
        return data if isinstance(data, dict) else {}
    except Exception:
        return {}


def save_settings(d):
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        with open(SETTINGS_PATH, "w", encoding="utf-8") as f:
            json.dump(d, f, ensure_ascii=False, indent=2)
    except Exception:
        pass


def hk_label(spec):
    return "+".join(p.capitalize() if len(p) > 1 else p.upper() for p in str(spec).split("+"))


class CopilotWindow(tk.Toplevel):
    def __init__(self, app):
        super().__init__(app)
        self.app = app
        self.cp = app.copilot
        self.title("Co-pilot – Fenix A320")
        self.configure(bg=BG)
        self.geometry("720x820")
        self.minsize(640, 560)
        self._log_seen = 0
        self.protocol("WM_DELETE_WINDOW", self._hide)
        self._build()
        self.after(200, self._tick)

    def _hide(self):
        self.stop_mic_test()
        self.withdraw()

    def _btn(self, parent, text, cmd, primary=False):
        return tk.Button(parent, text=text, command=cmd, relief="flat", bd=0, cursor="hand2",
                         bg=ACCENT_BG if primary else BTN, fg=ACCENT if primary else TEXT,
                         activebackground=ACCENT_BORDER if primary else BTN_BORDER, activeforeground=TEXT,
                         font=(FONT, 10, "bold"), padx=12, pady=6, highlightthickness=1,
                         highlightbackground=ACCENT_BORDER if primary else BTN_BORDER)

    def _build(self):
        cp = self.cp
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x", padx=16, pady=(14, 4))
        tk.Label(top, text="Drugi pilot", bg=BG, fg=TEXT, font=(FONT, 15, "bold")).pack(side="left")
        self.status = tk.Label(top, text="", bg=BG, fg=MUTED, font=(FONT, 10, "bold"), wraplength=420, justify="right")
        self.status.pack(side="right")

        row = tk.Frame(self, bg=BG)
        row.pack(fill="x", padx=16, pady=4)
        self.btn_listen = self._btn(row, "Start listening", self.toggle, primary=True)
        self.btn_listen.pack(side="left")
        self._btn(row, "Test co-pilot voice", self.test_voice).pack(side="left", padx=8)
        self._btn(row, "Reload commands from file", self.reload).pack(side="left")
        self._btn(row, "Open folder", self.app.open_folder).pack(side="left", padx=8)

        self.heard = tk.Label(self, text="Last heard: –", bg=BG, fg=SOFT, font=(FONT, 11), anchor="w")
        self.heard.pack(fill="x", padx=16, pady=(6, 2))

        st = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        st.pack(fill="x", padx=16, pady=6)
        r1 = tk.Frame(st, bg=CARD)
        r1.pack(fill="x", padx=10, pady=8)
        self.v_ptt = tk.BooleanVar(value=self.app.cfg.get("cp_ptt", False))
        self.v_call = tk.BooleanVar(value=self.app.cfg.get("cp_callouts", False))
        talk = hk_label(self.app.hotkeys_spec["talk"])
        for txt, var in ((f"Push-to-talk: speak only while holding {talk}", self.v_ptt), ("Automatic callouts (100 knots, positive rate)", self.v_call)):
            tk.Checkbutton(r1, text=txt, variable=var, command=self.apply, bg=CARD, fg=SOFT, selectcolor=BG,
                           activebackground=CARD, activeforeground=TEXT, font=(FONT, 9)).pack(side="left", padx=(0, 12))
        r2 = tk.Frame(st, bg=CARD)
        r2.pack(fill="x", padx=10, pady=(0, 8))
        tk.Label(r2, text="Control method:", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.v_method = tk.StringVar(value=self.app.cfg.get("cp_method", "auto"))
        for txt, val in (("auto (event, then keys)", "auto"), ("SimConnect events only", "event"),
                         ("keys only", "keys")):
            tk.Radiobutton(r2, text=txt, value=val, variable=self.v_method, command=self.apply, bg=CARD, fg=SOFT,
                           selectcolor=BG, activebackground=CARD, activeforeground=TEXT, font=(FONT, 9)).pack(side="left", padx=6)
        r3 = tk.Frame(st, bg=CARD)
        r3.pack(fill="x", padx=10, pady=(0, 8))
        tk.Label(r3, text="Sensitivity (min. confidence):", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.v_conf = tk.IntVar(value=self.app.cfg.get("cp_conf", 60))
        tk.Scale(r3, from_=20, to=95, orient="horizontal", variable=self.v_conf, command=lambda v: self.apply(),
                 length=160, bg=CARD, fg=SOFT, troughcolor=BG, highlightthickness=0).pack(side="left", padx=8)
        self.v_cpvoice = tk.BooleanVar(value=self.app.cfg.get("cp_voice", True))
        tk.Checkbutton(r3, text="Co-pilot voice", variable=self.v_cpvoice, command=self.apply, bg=CARD, fg=SOFT,
                       selectcolor=BG, activebackground=CARD, activeforeground=TEXT, font=(FONT, 9)).pack(side="left", padx=12)

        mic = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        mic.pack(fill="x", padx=16, pady=6)
        m1 = tk.Frame(mic, bg=CARD)
        m1.pack(fill="x", padx=10, pady=(8, 4))
        tk.Label(m1, text="Microphone:", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.v_mic = tk.StringVar(value=self.app.cfg.get("cp_mic", DEFAULT_MIC))
        self.mic_cb = ttk.Combobox(m1, textvariable=self.v_mic, state="readonly", width=44,
                                   values=[DEFAULT_MIC] + list_mics())
        self.mic_cb.pack(side="left", padx=8)
        self.mic_cb.bind("<<ComboboxSelected>>", lambda e: self.on_mic())
        self._btn(m1, "Refresh", self.refresh_mics).pack(side="left")
        m2 = tk.Frame(mic, bg=CARD)
        m2.pack(fill="x", padx=10, pady=(0, 8))
        self.btn_mic = self._btn(m2, "Test microphone", self.toggle_mic_test)
        self.btn_mic.pack(side="left")
        self.level = tk.Canvas(m2, width=260, height=16, bg=BG, highlightthickness=1, highlightbackground=BORDER)
        self.level.pack(side="left", padx=10)
        self._btn(m2, "Windows sound settings", self.open_sound).pack(side="left")
        self.mic_msg = tk.Label(mic, text="Press 'Test microphone' and speak - the bar should move.", bg=CARD, fg=MUTED,
                                font=(FONT, 8), anchor="w")
        self.mic_msg.pack(fill="x", padx=10, pady=(0, 6))
        self._test = None

        tk.Label(self, text="Commands – the test buttons show what your aircraft reacts to:",
                 bg=BG, fg=MUTED, font=(FONT, 9), anchor="w").pack(fill="x", padx=16, pady=(6, 2))
        self.cmd_frame = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        self.cmd_frame.pack(fill="x", padx=16, pady=2)
        self._fill_cmds()

        tk.Label(self, text="Log:", bg=BG, fg=MUTED, font=(FONT, 9), anchor="w").pack(fill="x", padx=16, pady=(8, 2))
        self.logbox = tk.Text(self, height=10, bg=CARD, fg=SOFT, relief="flat", font=("Consolas", 9), wrap="word",
                              highlightthickness=1, highlightbackground=BORDER)
        self.logbox.pack(fill="both", expand=True, padx=16, pady=(0, 6))
        tk.Label(self, text="Key method: assign the keys in MSFS (Options > Controls > Keyboard) - see Copilot_A320_Fenix.json in "
                            "Documents\\MSFS Checklist. The MSFS window must be active.",
                 bg=BG, fg=MUTED, font=(FONT, 8), wraplength=680, justify="left").pack(fill="x", padx=16, pady=(0, 10))

    def test_voice(self):
        if not self.v_cpvoice.get():
            self.v_cpvoice.set(True)
            self.apply()
        self.cp.reply("Co-pilot voice check. I am ready.")
        self.cp.say_log("voice test played - if you heard nothing, check the Windows output device and the Volume slider")

    def refresh_mics(self):
        self.mic_cb.config(values=[DEFAULT_MIC] + list_mics())

    def on_mic(self):
        self.stop_mic_test()
        self.apply()
        if self.cp.status in ("starting", "listening"):          # nowy mikrofon = restart rozpoznawania
            self.cp.stop()
            self.cp.start()

    def open_sound(self):
        try:
            os.startfile("ms-settings:sound")
        except Exception:
            pass

    def toggle_mic_test(self):
        if self._test is not None and self._test.running:
            self.stop_mic_test()
            return
        self._test = MicCapture(self.v_mic.get())
        self._test.start()
        self.btn_mic.config(text="Stop test")

    def stop_mic_test(self):
        if self._test is not None:
            self._test.stop()
            self._test = None
        self.btn_mic.config(text="Test microphone")
        self.level.delete("all")

    def _draw_level(self):
        t = self._test
        if t is None:
            return
        if not t.running:
            msg = t.error or "microphone stopped"
            self.mic_msg.config(text="Test failed: " + msg, fg=AMBER)
            self.stop_mic_test()
            return
        lv = min(1.0, t.level * 2.5)
        self.level.delete("all")
        self.level.create_rectangle(0, 0, int(260 * lv), 16, fill=OK_FG if lv < 0.85 else AMBER, width=0)
        self.mic_msg.config(text=("Signal OK - the microphone works." if lv > 0.05 else
                                  "No signal yet - speak, or check the selected device / Windows input volume."),
                            fg=OK_FG if lv > 0.05 else MUTED)

    def _fill_cmds(self):
        for w in self.cmd_frame.winfo_children():
            w.destroy()
        cmds = [c for c in self.cp.cmds if not c.get("action")]
        for i, c in enumerate(cmds):
            f = tk.Frame(self.cmd_frame, bg=CARD)
            f.grid(row=i // 2, column=i % 2, sticky="ew", padx=8, pady=2)
            tk.Label(f, text=c["phrases"][0], bg=CARD, fg=TEXT, font=(FONT, 9, "bold"), width=17, anchor="w").pack(side="left")
            if c.get("event"):
                tk.Button(f, text="event", command=lambda c=c: self.test(c, "event"), relief="flat", bd=0, bg=BTN,
                          fg=SOFT, font=(FONT, 8), padx=6, cursor="hand2").pack(side="left", padx=2)
            if c.get("keys"):
                tk.Button(f, text=f"keys ({hk_label(c['keys'])})", command=lambda c=c: self.test(c, "keys"), relief="flat",
                          bd=0, bg=BTN, fg=SOFT, font=(FONT, 8), padx=6, cursor="hand2").pack(side="left", padx=2)
        self.cmd_frame.grid_columnconfigure(0, weight=1)
        self.cmd_frame.grid_columnconfigure(1, weight=1)

    def test(self, cmd, how):
        if how == "keys":
            self.cp.say_log("KEY TEST in 4 s - switch to the MSFS window now!")
            self.after(4000, lambda: threading.Thread(target=self.cp.execute, args=(cmd, "keys"), daemon=True).start())
        else:
            threading.Thread(target=self.cp.execute, args=(cmd, "event"), daemon=True).start()

    def reload(self):
        was = self.cp.status in ("starting", "listening")
        self.cp.stop()
        self.cp.reload()
        self.app.refresh_names()
        self._fill_cmds()
        self.cp.say_log(f"loaded {len(self.cp.cmds)} commands")
        if was:
            self.cp.start()

    def toggle(self):
        if self.cp.status in ("starting", "listening"):
            self.cp.stop()
        else:
            self.cp.start()

    def apply(self):
        cfg = self.app.cfg
        cfg.update({"cp_ptt": self.v_ptt.get(), "cp_callouts": self.v_call.get(), "cp_method": self.v_method.get(),
                    "cp_conf": self.v_conf.get(), "cp_voice": self.v_cpvoice.get(), "cp_mic": self.v_mic.get()})
        save_settings(cfg)
        self.app.apply_copilot_settings()

    def _tick(self):
        try:
            cp = self.cp
            txt = {"off": "● off", "starting": "● starting…", "listening": "● listening…", "error": "● error"}[cp.status]
            if cp.status_msg and cp.status in ("error",):
                txt += "\n" + cp.status_msg
            self._draw_level()
            self.status.config(text=txt, fg={"listening": OK_FG, "error": AMBER}.get(cp.status, MUTED))
            self.btn_listen.config(text="Stop listening" if cp.status in ("starting", "listening") else "Start listening")
            self.heard.config(text="Last heard: " + (cp.last_heard or "–"))
            if cp.log_n != self._log_seen:
                self._log_seen = cp.log_n
                self.logbox.delete("1.0", "end")
                self.logbox.insert("end", "\n".join(list(cp.log)[-60:]))
                self.logbox.see("end")
        except Exception:
            import traceback
            dbg("BLAD okno copilota: " + traceback.format_exc())
        finally:
            self.after(100, self._tick)


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        self.title(f"MSFS Checklist  v{VERSION}")
        self.configure(bg=BG)
        self.geometry("760x640")
        self.minsize(640, 520)
        ensure_default_files()
        self.cfg = load_settings()
        if self.cfg.get("ui_ver", 0) < 6:
            self.cfg["cp_conf"] = 60
        if self.cfg.get("ui_ver", 0) < 4:               # po aktualizacji wróć do angielskiej listy
            self.cfg["file"] = "General_piston_EN.json"
            self.cfg["ui_ver"] = 4
        if self.cfg.get("ui_ver", 0) < 6:
            self.cfg["ui_ver"] = 6
            save_settings(self.cfg)
            save_settings(self.cfg)
        self.speaker = Speaker()
        self.cp_speaker = Speaker()
        self.cp_speaker.lang = "en-US"
        self.hotkeys_spec = dict(DEFAULT_HOTKEYS)
        for k, v in (self.cfg.get("hotkeys") or {}).items():
            if k in self.hotkeys_spec and parse_keys(v):
                self.hotkeys_spec[k] = v
        self.hotkeys = {k: parse_keys(v) for k, v in self.hotkeys_spec.items()}
        self.cp_win = None
        self.runner = Runner(self.say_checklist, beep if self.cfg.get("beep", True) else None)
        self.detector = PhaseDetector()
        self.sim = SimReader()
        self.copilot = Copilot(self.cp_speaker, self.sim, {"confirm": self.on_confirm, "repeat": self.on_repeat, "skip": self.on_skip,
                                                          "start": self.start_by_id})
        self.apply_copilot_settings()
        self.data = None
        self.suggest = None                 # id podpowiedzianej fazy
        self._keys_prev = {}
        self._rows = []
        self._phase_btns = {}
        self._last_render = None

        self._build()
        self.load_file(self.cfg.get("file") or ("General_piston_EN.json" if "General_piston_EN.json" in list_checklists() else (list_checklists() or [""])[0]))
        self.apply_settings()
        self.sim.start()
        self.after(100, self.tick)
        self.protocol("WM_DELETE_WINDOW", self.on_close)

    # ---------- budowa interfejsu ----------
    def _btn(self, parent, text, cmd, primary=False, width=None):
        b = tk.Button(parent, text=text, command=cmd, relief="flat", bd=0, cursor="hand2",
                      bg=ACCENT_BG if primary else BTN, fg=ACCENT if primary else TEXT,
                      activebackground=ACCENT_BORDER if primary else BTN_BORDER, activeforeground=TEXT,
                      font=(FONT, 10, "bold"), padx=14, pady=8, width=width,
                      highlightthickness=1, highlightbackground=ACCENT_BORDER if primary else BTN_BORDER)
        return b

    def _build(self):
        top = tk.Frame(self, bg=BG)
        top.pack(fill="x", padx=18, pady=(16, 6))
        tk.Label(top, text="MSFS Checklist", bg=BG, fg=TEXT, font=(FONT, 16, "bold")).pack(side="left")
        self.conn_lbl = tk.Label(top, text="● not connected to MSFS", bg=BG, fg=MUTED, font=(FONT, 10, "bold"))
        self.conn_lbl.pack(side="right")

        # pasek wyboru listy
        bar = tk.Frame(self, bg=BG)
        bar.pack(fill="x", padx=18, pady=(0, 6))
        tk.Label(bar, text="List:", bg=BG, fg=MUTED, font=(FONT, 10)).pack(side="left")
        self.file_var = tk.StringVar()
        self.file_cb = ttk.Combobox(bar, textvariable=self.file_var, state="readonly", width=34,
                                    values=list_checklists())
        self.file_cb.pack(side="left", padx=8)
        self.file_cb.bind("<<ComboboxSelected>>", lambda e: self.on_file())
        self._btn(bar, "Open checklists folder", self.open_folder).pack(side="right")
        self._btn(bar, "Co-pilot (A320)", self.open_copilot, primary=True).pack(side="right", padx=8)

        # podpowiedź fazy
        self.hint = tk.Label(self, text="", bg=ACCENT_BG, fg=ACCENT, font=(FONT, 11, "bold"), pady=8, anchor="w",
                             padx=14)
        self.hint_visible = False

        # fazy
        self.phase_bar = tk.Frame(self, bg=BG)
        self.phase_bar.pack(fill="x", padx=18, pady=(4, 6))

        # pozycje
        self.card = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        self.card.pack(fill="both", expand=True, padx=18, pady=6)
        self.title_lbl = tk.Label(self.card, text="", bg=CARD, fg=TEXT, font=(FONT, 14, "bold"), anchor="w")
        self.title_lbl.pack(fill="x", padx=16, pady=(12, 6))
        self.items_frame = tk.Frame(self.card, bg=CARD)
        self.items_frame.pack(fill="both", expand=True, padx=10, pady=(0, 10))

        # przyciski
        row = tk.Frame(self, bg=BG)
        row.pack(fill="x", padx=18, pady=6)
        self.btn_confirm = self._btn(row, f"Confirm  ({hk_label(self.hotkeys_spec['confirm'])})", self.on_confirm, primary=True)
        self.btn_confirm.pack(side="left", padx=(0, 6))
        self._btn(row, f"Repeat  ({hk_label(self.hotkeys_spec['repeat'])})", self.on_repeat).pack(side="left", padx=6)
        self._btn(row, f"Skip  ({hk_label(self.hotkeys_spec['skip'])})", self.on_skip).pack(side="left", padx=6)
        self._btn(row, "Restart list", self.on_restart).pack(side="right")
        self._btn(row, "Test voice", self.test_voice).pack(side="right", padx=6)
        self.btn_voice = self._btn(row, "Voice control: OFF", self.toggle_voice_control)
        self.btn_voice.pack(side="right", padx=6)

        # ustawienia
        st = tk.Frame(self, bg=CARD, highlightthickness=1, highlightbackground=BORDER)
        st.pack(fill="x", padx=18, pady=(6, 14))
        inner = tk.Frame(st, bg=CARD)
        inner.pack(fill="x", padx=12, pady=10)
        self.v_voice = tk.BooleanVar(value=self.cfg.get("voice", True))
        self.v_resp = tk.BooleanVar(value=self.cfg.get("say_response", False))
        self.v_skip = tk.BooleanVar(value=self.cfg.get("skip_satisfied", True))
        self.v_suggest = tk.BooleanVar(value=self.cfg.get("suggest", True))
        self.v_beep = tk.BooleanVar(value=self.cfg.get("beep", True))
        for i, (txt, var) in enumerate((("Voice", self.v_voice), ("Read responses too", self.v_resp),
                                        ("Silently skip satisfied items", self.v_skip),
                                        ("Suggest list", self.v_suggest), ("Beep on check", self.v_beep))):
            tk.Checkbutton(inner, text=txt, variable=var, command=self.apply_settings, bg=CARD, fg=SOFT,
                           selectcolor=BG, activebackground=CARD, activeforeground=TEXT,
                           font=(FONT, 9)).grid(row=0, column=i, sticky="w", padx=(0, 10))
        r2 = tk.Frame(st, bg=CARD)
        r2.pack(fill="x", padx=12, pady=(0, 10))
        tk.Label(r2, text="Volume", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left")
        self.v_vol = tk.IntVar(value=self.cfg.get("volume", 100))
        tk.Scale(r2, from_=0, to=100, orient="horizontal", variable=self.v_vol, command=lambda v: self.apply_settings(),
                 length=130, bg=CARD, fg=SOFT, troughcolor=BG, highlightthickness=0, showvalue=False).pack(side="left", padx=6)
        tk.Label(r2, text="Speed", bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(10, 0))
        self.v_rate = tk.IntVar(value=self.cfg.get("rate", 0))
        tk.Scale(r2, from_=-5, to=5, orient="horizontal", variable=self.v_rate, command=lambda v: self.apply_settings(),
                 length=110, bg=CARD, fg=SOFT, troughcolor=BG, highlightthickness=0, showvalue=False).pack(side="left", padx=6)
        tk.Label(r2, text="Hotkeys:  {} confirm · {} repeat · {} skip".format(*(hk_label(self.hotkeys_spec[k]) for k in ("confirm", "repeat", "skip"))), bg=CARD, fg=MUTED,
                 font=(FONT, 9)).pack(side="right")

    # ---------- listy ----------
    def open_folder(self):
        try:
            os.startfile(SAVE_DIR)           # tylko Windows
        except Exception:
            pass

    def on_file(self):
        self.load_file(self.file_var.get())

    def load_file(self, fname):
        if not fname:
            return
        try:
            self.data = load_checklist(fname)
        except Exception as e:
            dbg(f"blad listy {fname}: {e}")
            self.title_lbl.config(text=f"Checklist error: {e}")
            return
        self.file_var.set(fname)
        self.cfg["file"] = fname
        save_settings(self.cfg)
        names = [it["check"]["var"] for ph in self.data["phases"] for it in ph["items"] if it.get("check")]
        self._names = names
        self.refresh_names()
        self.update_voice_extras()
        self.speaker.configure(lang="pl-PL" if self.data.get("lang", "pl") == "pl" else "en-US")
        self.detector.reset()
        self.suggest = None
        for w in self.phase_bar.winfo_children():
            w.destroy()
        self._phase_btns = {}
        row = tk.Frame(self.phase_bar, bg=BG)
        row.pack(fill="x")
        for i, ph in enumerate(self.data["phases"]):
            b = tk.Button(row, text=ph["name"], command=lambda p=ph: self.start_phase(p), relief="flat", bd=0,
                          bg=BTN, fg=SOFT, activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                          font=(FONT, 9, "bold"), padx=8, pady=5, highlightthickness=1, highlightbackground=BTN_BORDER)
            b.grid(row=i // 5, column=i % 5, sticky="ew", padx=2, pady=2)
            self._phase_btns[ph["id"]] = b
        for c in range(5):
            row.grid_columnconfigure(c, weight=1)
        self.runner.phase = None
        self.runner.finished = False
        self.title_lbl.config(text="Pick a list above, or wait for a suggestion")
        self._render(force=True)

    def say_checklist(self, text):
        """Głos listy; w czasie mówienia wyciszamy rozpoznawanie, żeby nie słyszało samo siebie."""
        self.copilot.mute_until = time.time() + 0.6 + 0.07 * len(text or "")
        self.speaker.say(text)

    def start_by_id(self, pid):
        ph = next((p for p in (self.data or {}).get("phases", []) if p["id"] == pid), None)
        if ph:
            self.start_phase(ph)

    def toggle_voice_control(self):
        cp = self.copilot
        if cp.status in ("starting", "listening"):
            cp.stop()
        else:
            cp.start()

    def update_voice_extras(self):
        """Frazy głosowe z aktualnej listy: nazwy list i odpowiedzi (tylko angielskie listy)."""
        extra = []
        if self.data and self.data.get("lang", "pl") == "en":
            import re
            for ph in self.data["phases"]:
                nm = " ".join(re.sub(r"[^a-z' ]", " ", ph["name"].lower()).split())
                extra.append({"phrases": [f"{nm} checklist"], "action": "start:" + ph["id"]})
            resp = set()
            for ph in self.data["phases"]:
                for it in ph["items"]:
                    r = re.sub(r"[^a-z' ]", " ", str(it.get("response", "")).lower())
                    r = " ".join(r.split())
                    if r and len(r) <= 40 and not any(ch.isdigit() for ch in str(it.get("response", ""))):
                        resp.add(r)
            if resp:
                extra.append({"phrases": sorted(resp), "action": "confirm"})
        self.copilot.set_extra(extra)

    def refresh_names(self):
        self.sim.set_names(list(getattr(self, "_names", [])) + self.copilot.all_vars())

    def test_voice(self):
        if not self.v_voice.get():
            self.v_voice.set(True)
            self.apply_settings()
        en = self.data.get("lang", "pl") != "pl" if self.data else True
        self.speaker.say("Voice test. Checklist voice is working." if en else "Test głosu. Głos listy kontrolnej działa.")

    def open_copilot(self):
        if self.cp_win is None or not self.cp_win.winfo_exists():
            self.cp_win = CopilotWindow(self)
        else:
            self.cp_win.deiconify()
            self.cp_win.lift()

    def apply_copilot_settings(self):
        cp = self.copilot
        cp.method = self.cfg.get("cp_method", "auto")
        cp.min_conf = self.cfg.get("cp_conf", 60) / 100.0
        cp.ptt = bool(self.cfg.get("cp_ptt", False))
        cp.callouts = bool(self.cfg.get("cp_callouts", False))
        cp.mic_name = self.cfg.get("cp_mic", DEFAULT_MIC)
        self.cp_speaker.enabled = bool(self.cfg.get("cp_voice", True))
        self.cp_speaker.configure(volume=self.cfg.get("volume", 100))

    def start_phase(self, phase):
        self.suggest = None
        self.runner.say_response = self.v_resp.get()
        self.runner.skip_satisfied = self.v_skip.get()
        self.runner.done_text = "Lista zakończona" if self.data.get("lang", "pl") == "pl" else "Checklist complete"
        self.runner.start(phase, self.sim.state)
        self._render(force=True)

    def on_restart(self):
        if self.runner.phase:
            self.start_phase(self.runner.phase)

    # ---------- ustawienia ----------
    def apply_settings(self):
        self.speaker.enabled = self.v_voice.get()
        self.speaker.configure(rate=self.v_rate.get(), volume=self.v_vol.get())
        self.runner.say_response = self.v_resp.get()
        self.runner.skip_satisfied = self.v_skip.get()
        self.runner.beep = beep if self.v_beep.get() else (lambda: None)
        self.cfg.update({"voice": self.v_voice.get(), "say_response": self.v_resp.get(),
                         "skip_satisfied": self.v_skip.get(), "suggest": self.v_suggest.get(),
                         "beep": self.v_beep.get(), "volume": self.v_vol.get(), "rate": self.v_rate.get()})
        save_settings(self.cfg)

    # ---------- przyciski ----------
    def on_confirm(self):
        if self.runner.active():
            self.runner.confirm()
        elif self.suggest:                   # F8 bez aktywnej listy = zacznij podpowiedzianą
            ph = next((p for p in self.data["phases"] if p["id"] == self.suggest), None)
            if ph:
                self.start_phase(ph)
        self._render(force=True)

    def on_repeat(self):
        self.runner.repeat()

    def on_skip(self):
        self.runner.skip()
        self._render(force=True)

    # ---------- rysowanie pozycji ----------
    def _render(self, force=False):
        r = self.runner
        sig = (id(r.phase), tuple(r.status), r.cur, r.finished, self.suggest)
        if sig == self._last_render and not force:
            return
        self._last_render = sig
        for w in self.items_frame.winfo_children():
            w.destroy()
        for pid, b in self._phase_btns.items():
            active = r.phase is not None and r.phase["id"] == pid
            hint = (self.suggest == pid)
            b.config(bg=ACCENT_BG if active else (OK_BG if hint else BTN), fg=ACCENT if active else (OK_FG if hint else SOFT))
        if r.phase is None:
            return
        done_n = sum(1 for s in r.status if s != r.PENDING)
        self.title_lbl.config(text=f"{r.phase['name']}   ·   {done_n}/{len(r.status)}" + ("   ✓ done" if r.finished else ""))
        for i, item in enumerate(r.phase["items"]):
            stt = r.status[i]
            is_cur = (i == r.cur and r.active())
            bg = CARD2 if is_cur else CARD
            row = tk.Frame(self.items_frame, bg=bg, highlightthickness=1 if is_cur else 0, highlightbackground=ACCENT_BORDER)
            row.pack(fill="x", pady=2, padx=4)
            icon, col = {"pending": ("○", MUTED), "done": ("✓", OK_FG), "auto": ("✓", OK_FG), "skipped": ("–", AMBER)}[stt]
            if is_cur:
                icon, col = "▶", ACCENT
            tk.Label(row, text=icon, bg=bg, fg=col, font=(FONT, 12, "bold"), width=3).pack(side="left", pady=6)
            tk.Label(row, text=item["challenge"], bg=bg, fg=TEXT if stt == "pending" else MUTED,
                     font=(FONT, 12, "bold" if is_cur else "normal"), anchor="w").pack(side="left")
            chk = item.get("check")
            watched = bool(chk and self.sim.avail.get(chk.get("var")))
            tag = "automatic" if (stt == "auto") else ("checked in sim" if watched and stt == "pending" else "")
            tk.Label(row, text=item.get("response", ""), bg=bg, fg=SOFT, font=(FONT, 11)).pack(side="right", padx=12)
            if tag:
                tk.Label(row, text=tag, bg=bg, fg=MUTED, font=(FONT, 8)).pack(side="right", padx=4)

    # ---------- pętla główna ----------
    def tick(self):
        try:
            self._tick_body()
        except Exception:
            import traceback
            dbg("BLAD tick: " + traceback.format_exc())
        finally:
            self.after(100, self.tick)

    def _tick_body(self):
        st = self.sim.state
        # połączenie
        if self.sim.connected and st and any(v is not None for v in st.values()):
            self.conn_lbl.config(text="● connected to MSFS", fg=OK_FG)
        else:
            self.conn_lbl.config(text="● not connected to MSFS", fg=MUTED)
        # odhaczanie
        self.runner.update(st)
        # podpowiedź fazy
        if self.v_suggest.get() and st and not self.runner.active():
            sug = self.detector.update(st)
            if sug and self.data:
                ph = next((p for p in self.data["phases"] if p["id"] == sug), None)
                if ph:
                    self.suggest = sug
                    self.speaker.say(("Lista: " if self.data.get("lang", "pl") == "pl" else "Checklist: ") + ph["name"])
        elif st and self.runner.active():
            self.detector.update(st)         # śledzimy fazę, ale nie przeszkadzamy w trakcie listy
        if self.suggest and self.data:
            ph = next((p for p in self.data["phases"] if p["id"] == self.suggest), None)
            if ph and not self.runner.active():
                self.hint.config(text=f"Suggestion: list \"{ph['name']}\" - press {hk_label(self.hotkeys_spec['confirm'])} to start")
                if not self.hint_visible:
                    self.hint.pack(fill="x", padx=18, pady=(0, 6), before=self.phase_bar)
                    self.hint_visible = True
            elif self.hint_visible:
                self.hint.pack_forget()
                self.hint_visible = False
        elif self.hint_visible:
            self.hint.pack_forget()
            self.hint_visible = False
        # skróty klawiszowe (działają globalnie, także w MSFS)
        for name, fn in (("confirm", self.on_confirm), ("repeat", self.on_repeat), ("skip", self.on_skip)):
            down = combo_down(self.hotkeys[name])
            if down and not self._keys_prev.get(name):
                fn()
            self._keys_prev[name] = down
        if combo_down(self.hotkeys["talk"]):
            self.copilot.ptt_ts = time.time()
        self.copilot.pump()
        stt = self.copilot.status
        self.btn_voice.config(text={"off": "Voice control: OFF", "starting": "Voice control: starting…",
                                    "listening": "Voice control: ON", "error": "Voice control: ERROR (see Co-pilot)"}[stt],
                              fg=OK_FG if stt == "listening" else (AMBER if stt == "error" else TEXT))
        self.copilot.update_callouts(st)
        self._render()

    def on_close(self):
        self.sim.stop_flag = True
        self.speaker.close()
        self.cp_speaker.close()
        self.copilot.close()
        self.destroy()


if __name__ == "__main__":
    App().mainloop()
