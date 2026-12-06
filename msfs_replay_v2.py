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

RATE_HZ = 30      # tempo pętli czekania na start
DENOISE_PASSES = 1  # ile razy wygładzić szum odczytu (pozycja pozioma i orientacja); 0 = wyłączone
PLAY_HZ = 60      # ile razy na sekundę ustawiamy samolot podczas powtórki
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")
LOG_PATH = os.path.join(SAVE_DIR, "landings.json")   # historia lądowań (ostatnie 100)

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
RESTORE_VARS = ["VELOCITY_BODY_X", "VELOCITY_BODY_Y", "VELOCITY_BODY_Z"]
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
POS_READ_ORDER = ["PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE",
                  "PLANE_HEADING_DEGREES_TRUE", "PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES"]
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT", "AIRSPEED_INDICATED"]
EXTRA_PAIRS = [["AILERON_POSITION", "ELEVATOR_POSITION"], ["RUDDER_POSITION", "VERTICAL_SPEED"]]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def hermite(ts, ys, t, clamp=None):
    """Gładka krzywa (ciągła prędkość) przez cztery kolejne próbki; t leży między 2. a 3.
    clamp: np. 0.15 = wynik może wyjść poza wartości dwóch środkowych próbek najwyżej
    o 15% ich różnicy. Dla wysokości chroni przed zejściem pod ziemię."""
    h = (ts[2] - ts[1]) or 1e-6
    m1 = (ys[2] - ys[0]) / (ts[2] - ts[0]) if ts[2] > ts[0] else (ys[2] - ys[1]) / h
    m2 = (ys[3] - ys[1]) / (ts[3] - ts[1]) if ts[3] > ts[1] else (ys[2] - ys[1]) / h
    u = min(max((t - ts[1]) / h, 0.0), 1.0)
    val = ((2 * u**3 - 3 * u**2 + 1) * ys[1] + (u**3 - 2 * u**2 + u) * h * m1
           + (-2 * u**3 + 3 * u**2) * ys[2] + (u**3 - u**2) * h * m2)
    if clamp is not None:
        slack = clamp * abs(ys[2] - ys[1])
        val = min(max(val, min(ys[1], ys[2]) - slack), max(ys[1], ys[2]) + slack)
    return val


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


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q_conj(a):
    return (a[0], -a[1], -a[2], -a[3])


def q_log(q):
    w, x, y, z = q
    v = math.sqrt(x * x + y * y + z * z)
    if v < 1e-9:
        return (0.0, 0.0, 0.0)
    k = math.atan2(v, w) / v
    return (x * k, y * k, z * k)


def q_exp(v):
    x, y, z = v
    th = math.sqrt(x * x + y * y + z * z)
    if th < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    k = math.sin(th) / th
    return (math.cos(th), x * k, y * k, z * k)


def _same_side(ref, q):
    return q if sum(a * b for a, b in zip(ref, q)) >= 0 else tuple(-c for c in q)


def _squad_inner(qp, q, qn):
    qi = q_conj(q)
    a, b = q_log(q_mul(qi, qn)), q_log(q_mul(qi, qp))
    return q_mul(q, q_exp(tuple(-(x + y) / 4 for x, y in zip(a, b))))


def squad(q0, q1, q2, q3, t):
    """Gładka (ciągła prędkość obrotu) interpolacja orientacji między q1 a q2."""
    q0, q2 = _same_side(q1, q0), _same_side(q1, q2)
    q3 = _same_side(q2, q3)
    s1, s2 = _squad_inner(q0, q1, q2), _squad_inner(q1, q2, q3)
    return slerp(slerp(q1, q2, t), slerp(s1, s2, t), 2 * t * (1 - t))


TD_VAR = "PLANE_TOUCHDOWN_NORMAL_VELOCITY"   # zmienna MSFS: prędkość pionowa przy dotknięciu (ft/s)
VS_VAR = "VERTICAL_SPEED"                    # prędkość pionowa z symulatora (jednostkę rozpoznajemy sami)

# (górna granica fpm, nazwa, klucz koloru)
LANDING_GRADES = [
    (100, "Idealnie", "good"),
    (200, "Gładko", "good"),
    (300, "Dobrze", "fine"),
    (450, "Twardo", "warn"),
    (650, "Bardzo twardo", "bad"),
    (10**9, "Uderzenie", "bad"),
]


def landing_grade(fpm):
    for limit, name, color in LANDING_GRADES:
        if fpm <= limit:
            return name, color
    return LANDING_GRADES[-1][1], LANDING_GRADES[-1][2]


FLOAT_FT = 10.0   # "unoszenie": czas spędzony niżej niż tyle stóp nad miejscem dotknięcia
OVERLAY_LANG = "en"   # język okienka w stylu X-Plane 12: "en" (jak w grze) albo "pl"
MODERN_LANG = "pl"    # język okienka w stylu nowoczesnym
VERSION = "11"
BLINK_ENABLED = True  # napis oceny (BUTTER! itd.) miga jak w X-Plane 12
BLINK_MS = 450        # co ile ms napis oceny gaśnie / zapala się
OVERLAY_SCALE = 1.0   # wielkość napisu na ekranie (np. 1.4 = większy)

OVERLAY_TEXT = {
    "en": {"vs": "Vertical Speed", "nose": "Nose", "float": "Float", "deg": "deg/sec", "secs": "secs",
           "g": "G",
           "flares": ["No flare", "Weak flare", "Good flare", "Very good flare", "Perfect flare"],
           "verdicts": ["BUTTER!", "VERY GOOD LANDING!", "GREAT LANDING!", "GOOD LANDING", "ACCEPTABLE",
                 "HARD LANDING!", "VERY HARD LANDING!", "WASTED!"],
           "title": "LANDING", "stats": ["G-FORCE", "NOSE", "FLOAT"],
           "src": {"sim": "exact reading from the simulator", "vs": "vertical speed from the simulator",
                   "est": "estimated from altitude (error about 50 fpm)", "test": "preview"}},
    "pl": {"vs": "Prędkość pionowa", "nose": "Nos", "float": "Unoszenie", "deg": "°/s", "secs": "s",
           "g": " G",
           "flares": ["Brak wyrównania", "Słabe wyrównanie", "Dobre wyrównanie",
                      "Bardzo dobre wyrównanie", "Idealne wyrównanie"],
           "verdicts": ["MASŁO!", "BARDZO DOBRE LĄDOWANIE!", "ŚWIETNE LĄDOWANIE!", "DOBRE LĄDOWANIE",
                 "AKCEPTOWALNE", "TWARDE LĄDOWANIE!", "BARDZO TWARDE LĄDOWANIE!", "ROZBITY!"],
           "title": "LĄDOWANIE", "stats": ["PRZECIĄŻENIE", "NOS", "UNOSZENIE"],
           "src": {"sim": "dokładny odczyt z symulatora", "vs": "prędkość pionowa z symulatora",
                   "est": "szacunek z wysokości (błąd ok. 50 fpm)", "test": "podgląd"}},
}
VERDICT_LIMITS = [100, 150, 200, 250, 300, 450, 650]  # fpm: do 100 = pierwszy napis itd.
VERDICT_COLORS = ["#ffff00", "#3ddc5a", "#ffff00", "#ffffff", "#ffffff", "#ffa500", "#ff7a30", "#ff4040"]
FLARE_LIMITS = [0.15, 0.40, 0.65, 0.85]               # o ile zmniejszyło się opadanie przed dotknięciem


def _landing_details(frames, T, ground, fpm):
    """Unoszenie, zmiana nosa i jakość wyrównania, liczone z nagrania/bufora."""
    out = {}
    alts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and T - 25.0 <= f["t"] <= T]
    if len(alts) >= 2:
        t_f = next((t for t, a in reversed(alts) if a - ground > FLOAT_FT), None)
        out["float"] = round(T - (t_f if t_f is not None else alts[0][0]), 2)
    pitch = [(f["t"], -math.degrees(f["v"]["PLANE_PITCH_DEGREES"])) for f in frames
             if f["v"].get("PLANE_PITCH_DEGREES") is not None and T - 0.5 <= f["t"] <= T]
    if len(pitch) >= 2:                                   # stopnie/s, dodatnie = nos w górę
        (t1, p1), (t2, p2) = pitch[0], pitch[-1]
        out["nose"] = round((p2 - p1) / ((t2 - t1) or 1e-6), 2)
    # wyrównanie: opadanie tuż przed wyrównaniem (15-55 ft nad miejscem dotknięcia) kontra opadanie przy dotknięciu
    band = []
    for t, a in reversed(alts):
        h = a - ground
        if h > 55.0:
            break
        if h >= 15.0:
            band.append((t, a))
    band.reverse()
    if len(band) >= 2 and band[-1][0] - band[0][0] >= 0.3:
        ref = (band[0][1] - band[-1][1]) / (band[-1][0] - band[0][0]) * 60.0
        if ref >= 150.0:
            out["flare"] = sum(1.0 - fpm / ref >= lim for lim in FLARE_LIMITS)
    if "flare" not in out:     # brak danych z podejścia: oceń wyrównanie po samej prędkości dotknięcia
        out["flare"] = 4 if fpm <= 60 else 3 if fpm <= 120 else 2 if fpm <= 200 else 1 if fpm <= 350 else 0
    return out


def _quad_rate(pts, ground, min_h=0.3):
    """Opadanie (fpm) w ostatniej próbce w powietrzu: parabola dopasowana do ostatnich 1,5 s wysokości.
    Na modelu lądowania daje błąd rzędu 5 fpm (prosta różnica dwóch próbek ok. 10 fpm)."""
    air = [(t, a - ground) for t, a in pts if a - ground > min_h]
    if not air:
        return None
    t_last = air[-1][0]
    air = [(t - t_last, h) for t, h in air if t_last - t <= 1.5]
    if len(air) < 4:
        return None
    n = len(air)
    sx = sum(x for x, _ in air)
    sx2 = sum(x * x for x, _ in air)
    sx3 = sum(x ** 3 for x, _ in air)
    sx4 = sum(x ** 4 for x, _ in air)
    sy = sum(y for _, y in air)
    sxy = sum(x * y for x, y in air)
    sx2y = sum(x * x * y for x, y in air)
    # równania normalne dla y = c0 + c1*x + c2*x^2, rozwiązane regułą Cramera
    A = [[n, sx, sx2], [sx, sx2, sx3], [sx2, sx3, sx4]]
    b = [sy, sxy, sx2y]

    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    c1_mat = [[A[0][0], b[0], A[0][2]], [A[1][0], b[1], A[1][2]], [A[2][0], b[2], A[2][2]]]
    c1 = det(c1_mat) / d                         # ft/s w ostatniej próbce (ujemne = opadanie)
    return max(0.0, -c1 * 60.0)


def _vs_scale(frames):
    """Biblioteka nie mówi pewnie, w jakich jednostkach jest VERTICAL_SPEED, więc porównujemy ją
    z pochodną wysokości i dobieramy mnożnik do fpm (1 = fpm, 60 = ft/s, 196,85 = m/s)."""
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"], f["v"][VS_VAR]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get(VS_VAR) is not None]
    ratios = []
    for i in range(1, len(pts) - 1):
        dt = pts[i + 1][0] - pts[i - 1][0]
        if dt <= 0:
            continue
        rate = (pts[i + 1][1] - pts[i - 1][1]) / dt * 60.0          # fpm z wysokości
        if abs(rate) >= 120.0 and abs(pts[i][2]) > 1e-6:
            ratios.append(pts[i][2] / rate)
    if len(ratios) < 5:
        return None
    ratios.sort()
    k = ratios[len(ratios) // 2]
    for target in (1.0, 1.0 / 60.0, 0.00508):
        if 0.75 * target <= k <= 1.33 * target:
            return 1.0 / target
    return None


def analyze_landing(frames, which="first", vs_mult=None):
    """Wyznacz parametry lądowania (which: "first" = pierwsze dotknięcie, "last" = ostatnie) z nagrania
    lub bufora. Prędkość opadania, od najdokładniejszej: (1) odczyt dotknięcia z symulatora, (2) ostatnia
    prędkość pionowa z symulatora tuż przed dotknięciem, (3) szacunek z wysokości.
    Zwraca słownik: fpm, fpm_f, source ("sim" | "vs" | "est"), t, oraz g, nose, float, flare
    (gdy da się policzyć), albo None, gdy nie było lądowania."""
    trans, air, t_air = [], False, None                 # przejścia powietrze -> ziemia: (t_air, t_on)
    for f in frames:
        og = f["v"].get("SIM_ON_GROUND")
        if og is None:
            continue
        if not og:
            air, t_air = True, f["t"]
        elif air:
            trans.append((t_air, f["t"]))
            air = False
    if not trans:
        return None
    k_sel = 0 if which == "first" else len(trans) - 1
    t_air, t_on = trans[k_sel]
    t_end = trans[k_sel + 1][0] if k_sel + 1 < len(trans) else float("inf")   # początek następnego odbicia

    sim_fpm = None
    for f in frames:
        if t_on <= f["t"] < t_end:
            val = f["v"].get(TD_VAR)
            if val is not None:
                fpm = abs(val) * 60.0                      # ft/s -> ft/min
                if 1.0 <= fpm <= 4000.0:                   # odrzuć wartości śmieciowe / puste
                    sim_fpm = fpm
                    break

    lo = min(t_air if t_air is not None else t_on, t_on) - 1.0
    hi = min(t_on + 1.0, t_end)
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and lo <= f["t"] <= hi]
    wide = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and lo - 1.5 <= f["t"] <= hi]
    ground, touch, est_fpm, lin_fpm = None, t_on, None, None
    if len(pts) >= 3:
        ground = min(a for _, a in pts)
        touch = next((t for t, a in pts if t >= t_air - 0.3 and a <= ground + 0.6), t_on)   # nie wcześniej niż ostatni odczyt "w powietrzu"
        seg = []
        for width in (0.2, 0.5):          # gęste dane: krótkie okno; rzadkie: dłuższe
            seg = [(t, a) for t, a in pts if touch - width <= t < touch]
            if len(seg) >= 3 or width == 0.5:
                break
        if len(seg) < 2:
            seg = [(t, a) for t, a in pts if touch - 0.5 <= t <= touch]
        if len(seg) >= 2:
            (t1, a1), (t2, a2) = seg[0], seg[-1]
            lin_fpm = max(0.0, -(a2 - a1) / ((t2 - t1) or 1e-6) * 60.0)
            est_fpm = lin_fpm
        pre = [(t, a) for t, a in wide if t <= touch]
        quad = _quad_rate(pre, ground)
        # parabola jest dokładniejsza, ale tylko gdy zgadza się z prostą różnicą (inaczej okno zawiera np. odbicie)
        if quad is not None and (lin_fpm is None or abs(quad - lin_fpm) <= max(40.0, 0.35 * lin_fpm)):
            est_fpm = quad

    # ostatnia prędkość pionowa z symulatora tuż przed dotknięciem (jak robi to FSUIPC)
    vs_fpm = None
    mult = vs_mult or _vs_scale([f for f in frames if lo - 25.0 <= f["t"] <= hi])
    if mult:
        cand = [(f["t"], f["v"][VS_VAR] * mult) for f in frames
                if f["v"].get(VS_VAR) is not None and touch - 0.3 <= f["t"] <= touch + 0.02]
        cand = [c for c in cand if c[1] < -10.0]           # tylko próbki, w których jeszcze opadamy
        if cand:
            vs_fpm = -cand[-1][1]
            if lin_fpm is not None and lin_fpm > 0 and not (0.4 * lin_fpm <= vs_fpm <= 2.5 * lin_fpm):
                vs_fpm = None                              # sprzeczne z wysokością: odrzuć

    # Odczyt "VERTICAL_SPEED" to wskaźnik pionowej prędkości (opóźniony, wygładzony), więc przy zmianie opadania
    # (wyrównanie, odbicie) potrafi mylić się nawet dwukrotnie. Prawdziwą prędkość daje zmiana wysokości tuż przed
    # dotknięciem: bierzemy średnią z (A) nachylenia ostatnich ~0,5 s w powietrzu i (B) zejścia z ostatniej
    # próbki w powietrzu do pierwszej próbki na ziemi.
    air_pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
               if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get("SIM_ON_GROUND") is not None
               and not f["v"]["SIM_ON_GROUND"] and f["t"] < t_on]
    air_pts = [(t, a) for t, a in air_pts if t >= t_on - 0.55]
    gnd = next((f["v"]["PLANE_ALTITUDE"] for f in frames
                if f["t"] >= t_on and f["v"].get("PLANE_ALTITUDE") is not None), None)
    rate_a = rate_b = None
    if len(air_pts) >= 2 and air_pts[-1][0] - air_pts[0][0] >= 0.15:
        (ta1, aa1), (ta2, aa2) = air_pts[0], air_pts[-1]
        rate_a = -(aa2 - aa1) / (ta2 - ta1) * 60.0
    if air_pts and gnd is not None and t_on - air_pts[-1][0] > 0.01:
        rate_b = (air_pts[-1][1] - gnd) / (t_on - air_pts[-1][0]) * 60.0
    if air_pts and gnd is not None and abs(air_pts[-1][1] - gnd) > 250.0 and sim_fpm is None:
        return None                      # skok wysokości (np. przestawienie samolotu po powtórce), to nie lądowanie
    alt_rates = [r for r in (rate_a, rate_b) if r is not None and r > 0.0]
    alt_fpm = sum(alt_rates) / len(alt_rates) if alt_rates else None
    cand_info = {"vs": vs_fpm, "lin": rate_a, "last_step": rate_b, "quad": est_fpm}
    cand_info = {k: (round(x, 1) if x is not None else None) for k, x in cand_info.items()}

    if sim_fpm is not None:
        value, source = sim_fpm, "sim"
    elif alt_fpm is not None:
        value, source = alt_fpm, "est"
    elif vs_fpm is not None:
        value, source = vs_fpm, "vs"
    elif est_fpm is not None:
        value, source = est_fpm, "est"
    else:
        return None
    if source != "sim" and value < 5.0:
        return None                      # praktycznie zerowe opadanie to drgania podwozia, nie lądowanie
    res = {"fpm": round(value), "fpm_f": round(value, 2), "source": source, "t": touch, "cand": cand_info}
    gs = [f["v"]["G_FORCE"] for f in frames
          if f["v"].get("G_FORCE") is not None and t_on - 0.1 <= f["t"] <= hi]
    if gs:
        res["g"] = round(max(gs), 2)
    if ground is not None:
        res.update(_landing_details([f for f in frames if f["t"] < t_end], touch, ground, value))
    return res


def overlay_lines(ld, lang=None, mark=True):
    """Teksty okienka po lądowaniu (układ jak w X-Plane 12): (linie, napis oceny, kolor oceny)."""
    T = OVERLAY_TEXT[lang or OVERLAY_LANG]
    src = ld.get("source")
    fpm_i = ld["fpm"]
    shown = f"{ld.get('fpm_f', fpm_i):.2f}" if src in ("sim", "test") else f"{fpm_i}"   # "vs" i "est": całkowite
    line1 = f"{T['vs']}: {'≈' if (src == 'est' and mark) else ''}{'-' if fpm_i else ''}{shown}FPM"
    if ld.get("g") is not None:
        line1 += f" / {ld['g']:.2f}{T['g']}"
    lines = [line1]
    if ld.get("flare") is not None:
        lines.append(T["flares"][ld["flare"]])
    parts = []
    if ld.get("nose") is not None:
        parts.append(f"{T['nose']}: {ld['nose']:.2f} {T['deg']}")
    if ld.get("float") is not None:
        parts.append(f"{T['float']}: {ld['float']:.2f} {T['secs']}")
    if parts:
        lines.append(" | ".join(parts))
    k = sum(fpm_i > lim for lim in VERDICT_LIMITS)
    return lines, T["verdicts"][k], VERDICT_COLORS[k]


def _hires_timer():
    """Windows domyślnie 'tyka' co ~15,6 ms; to ustawia 1 ms, żeby powtórka była równa."""
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


def dbg(msg):
    """Krótki dziennik diagnostyczny (Dokumenty\\MSFS Replay\\debug.txt) - pomaga znaleźć przyczynę, gdy coś nie działa."""
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = os.path.join(SAVE_DIR, "debug.txt")
        if os.path.exists(p) and os.path.getsize(p) > 200000:
            os.remove(p)
        with open(p, "a", encoding="utf-8") as f:
            f.write(datetime.now().strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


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
        self._sent = {}
        self.play_hz = 0.0
        self._pre = None
        self._pre_src = None
        self.landing = None   # wynik analyze_landing
        self.td_event = None  # ustawiane przy dotknięciu, odbiera je okno (nakładka)
        self.sim_lock = threading.RLock()   # tylko jeden wątek naraz rozmawia z SimConnect
        self._mon = None
        self.closing = False
        self.vs_mult = None            # mnożnik jednostek VERTICAL_SPEED -> fpm (rozpoznawany z danych)
        self.avail = {}                # które zmienne lądowania udostępnia biblioteka
        self._td_seq = 0
        self._rec_gen = 0
        self._quiet_until = 0.0        # tuż po powtórce (przestawienie samolotu) nie wykrywamy lądowań
        self._emit_lock = threading.Lock()
        self._last_emit_t = 0.0
        self.landing_log = self._read_log()

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)
        self.avail = {}
        for n in (TD_VAR, VS_VAR, "G_FORCE"):
            try:
                self.avail[n] = self.aq.find(n) is not None
            except Exception:
                self.avail[n] = False
        if self._mon is None:
            self._mon = threading.Thread(target=self._monitor_loop, daemon=True)
            self._mon.start()

    @staticmethod
    def _read_log():
        try:
            with open(LOG_PATH, encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, list) else []
        except Exception:
            return []

    def _calibrate(self, frames):
        m = _vs_scale(frames)
        if m:
            self.vs_mult = m

    def _emit_landing(self, res, raw=None, debug=None):
        """Zapisz dotknięcie do historii i zgłoś je oknu (nakładka na ekranie).
        raw = próbki z ostatnich sekund, zapisywane do pliku, żeby dało się sprawdzić dokładność."""
        with self._emit_lock:
            if time.perf_counter() - self._last_emit_t < 1.0:
                dbg("emit pominiety (duplikat w ciagu 1 s)")
                return
            self._last_emit_t = time.perf_counter()
            self._td_seq += 1
            res["id"] = self._td_seq
        dbg(f"emit id={self._td_seq} fpm={res.get('fpm')} zrodlo={res.get('source')}")
        self.landing = res
        self.td_event = dict(res)
        stamp = datetime.now()
        entry = dict(res)
        entry["when"] = stamp.strftime("%Y-%m-%d %H:%M:%S")
        entry["debug"] = dict(debug or {}, vs_mult=self.vs_mult, avail=self.avail)
        self.landing_log = (self.landing_log + [entry])[-100:]
        try:
            os.makedirs(SAVE_DIR, exist_ok=True)
            with open(LOG_PATH, "w", encoding="utf-8") as f:
                json.dump(self.landing_log, f)
            if raw:
                path = os.path.join(SAVE_DIR, stamp.strftime("landing_raw_%Y-%m-%d_%H-%M-%S.json"))
                t_end = raw[-1]["t"]
                with open(path, "w", encoding="utf-8") as f:
                    json.dump({"result": res, "debug": entry["debug"],
                               "frames": [x for x in raw if x["t"] >= t_end - 12.0]}, f)
                old = sorted(n for n in os.listdir(SAVE_DIR) if n.startswith("landing_raw_"))
                for n in old[:-5]:                  # zostaw 5 ostatnich
                    os.remove(os.path.join(SAVE_DIR, n))
        except Exception:
            pass

    def get(self, name):
        try:
            with self.sim_lock:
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
        self.landing = None
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self._rec_gen += 1
        self.thread = threading.Thread(target=self._record_loop, args=(self._rec_gen,), daemon=True)
        self.thread.start()

    def _record_loop(self, gen=0):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        td_pending = False
        air_t = None
        last_emit = 0.0
        last_t = None
        while self.state in ("armed", "recording") and gen == self._rec_gen:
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

            # Odczyt jednej zmiennej trwa kilkanaście ms (biblioteka nie znosi czytania równolegle - próba
            # zepsuła połączenie), więc czytamy po kolei i oszczędnie: pozycja (6) + znacznik "na ziemi" w każdej
            # próbce, a prędkość pionową i jedną "wolną" zmienną na zmianę (pionową zawsze, gdy samolot opada).
            cycle += 1
            t_loop = time.perf_counter()
            v = {}
            tp = ta = t_loop
            for n in POS_READ_ORDER:
                v[n] = self.get(n)
                if n == "PLANE_LONGITUDE":
                    tp = time.perf_counter()
                elif n == "PLANE_PITCH_DEGREES":
                    ta = time.perf_counter()
            og_val = self.get("SIM_ON_GROUND")
            if og_val is not None:
                v["SIM_ON_GROUND"] = og_val
            # dwie "dodatkowe" zmienne na próbkę: stery (lotki, wysokość, ster kierunku) i prędkość pionowa po kolei,
            # co 9. próbka zamiast nich - jedna z rzadkich (podwozie, klapy, prędkość)
            if cycle % 9 == 0:
                extra = [SLOW_CYCLE[(cycle // 9) % len(SLOW_CYCLE)]]
            else:
                extra = EXTRA_PAIRS[cycle % len(EXTRA_PAIRS)]
            for name in extra:
                val = self.get(name)
                if val is not None:
                    v[name] = val
                    slow[name] = val
            og_now = v.get("SIM_ON_GROUND")
            if og_now is not None:
                slow["SIM_ON_GROUND"] = og_now
            touch_now = False
            tn = time.perf_counter()
            if og_now is not None and not og_now:
                air_t = air_t or tn
                td_pending = True
            elif og_now:
                if td_pending and air_t is not None and tn - air_t > 0.4 and tn - last_emit > 1.0:
                    td_val = self.get(TD_VAR)
                    if td_val is not None:
                        v[TD_VAR] = td_val
                    g_val = self.get("G_FORCE")
                    if g_val is not None:
                        v["G_FORCE"] = g_val
                    touch_now = True
                    last_emit = tn
                if td_pending or air_t is not None:
                    td_pending = False
                air_t = None

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else t_loop
                self.frames.append({"t": tp - t0, "ta": ta - t0, "v": v})
                if touch_now:
                    self._calibrate(self.frames)
                    res = analyze_landing(self.frames, "last", self.vs_mult)
                    dbg(f"nagrywanie: dotkniecie, analiza={'OK' if res else 'BRAK'}")
                    if res:
                        self._emit_landing(res, raw=self.frames,
                                           debug={"td_raw": v.get(TD_VAR), "mode": "recording"})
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

    def _monitor_loop(self):
        """Wykrywa KAŻDE dotknięcie ziemi (także odbicia), nawet gdy nic nie nagrywamy
        (kilkanaście odczytów na sekundę), i zgłasza je przez _emit_landing."""
        buf = []
        air_since = None
        airborne = False
        post_t = None
        ground_ref = None       # wysokość, gdy ostatnio staliśmy na ziemi
        rise_max = 0.0          # jak wysoko nad ziemię się wzniosło od ostatniego kontaktu
        g_samples = []
        n = 0
        while not self.closing:
            if self.state != "idle" or not self.sm or time.perf_counter() < self._quiet_until:
                buf, air_since, airborne, post_t = [], None, False, None
                ground_ref, rise_max, g_samples = None, 0.0, []
                time.sleep(0.2)
                continue

            if post_t is not None:
                # tuż po dotknięciu czytamy tylko G (kilkadziesiąt razy na sekundę), żeby złapać szczyt
                g = self.get("G_FORCE")
                if g is not None:
                    g_samples.append(g)
                if time.perf_counter() - post_t >= 0.4:
                    if g_samples:
                        buf[-1]["v"]["G_FORCE"] = max(g_samples)
                    self._calibrate(buf)
                    res = analyze_landing(buf, "last", self.vs_mult)    # bieżące dotknięcie (wcześniejsze drgania pomijamy)
                    dbg(f"monitor: dotkniecie, analiza={'OK' if res else 'BRAK'}, probek={len(buf)}")
                    if res:
                        self._emit_landing(res, raw=buf,
                                           debug={"td_raw": buf[-1]["v"].get(TD_VAR), "mode": "monitor",
                                                  "g_n": len(g_samples)})
                    buf = []                       # następne dotknięcie liczymy od zera
                    airborne, post_t, air_since, g_samples = False, None, None, []
                time.sleep(0.003)
                continue

            vs = self.get(VS_VAR)                 # najpierw wartości z powietrza,
            alt = self.get("PLANE_ALTITUDE")
            n += 1
            pitch = self.get("PLANE_PITCH_DEGREES") if n % 2 == 0 else None
            og = self.get("SIM_ON_GROUND")        # a znacznik "na ziemi" na końcu
            now = time.perf_counter()
            if og is None or alt is None:
                if not getattr(self, "_warned_none", False):
                    self._warned_none = True
                    dbg(f"monitor: brak odczytu (og={og}, alt={alt})")
                time.sleep(0.1)
                continue
            v = {"SIM_ON_GROUND": og, "PLANE_ALTITUDE": alt}
            if pitch is not None:
                v["PLANE_PITCH_DEGREES"] = pitch
            if vs is not None:
                v[VS_VAR] = vs
            buf.append({"t": now, "v": v})
            while buf and now - buf[0]["t"] > 25.0:
                buf.pop(0)
            if not og:
                air_since = air_since or now
                if ground_ref is not None:
                    rise_max = max(rise_max, alt - ground_ref)
                # prawdziwy lot, a nie drgania podwozia: kilka klatek w powietrzu i uniesienie o min. 1,5 ft
                if now - air_since > 0.4 and (ground_ref is None or rise_max >= 1.5):
                    airborne = True
            else:
                if airborne:
                    tdv = self.get(TD_VAR)
                    if tdv is not None:
                        v[TD_VAR] = tdv
                    g = self.get("G_FORCE")
                    g_samples = [g] if g is not None else []
                    post_t = time.perf_counter()
                ground_ref, rise_max, air_since = alt, 0.0, None
            time.sleep(0.005)

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        if not self.landing:
            self.landing = analyze_landing(self.frames, "last", self.vs_mult)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                with self.sim_lock:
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
        self._sent = {}
        snap = {}
        for _ in range(4):                       # powtarzamy, gdyby któryś odczyt się nie udał
            for n in POS_VARS + RESTORE_VARS:
                if snap.get(n) is None:
                    snap[n] = self.get(n)
            if all(snap.get(n) is not None for n in POS_VARS):
                break
        self.snapshot = snap                      # gdzie stoi samolot teraz - tu wróci po powtórce
        dbg("powtorka: pozycja startowa zapamietana " + ("OK" if all(snap.get(n) is not None for n in POS_VARS) else "NIEKOMPLETNA"))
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

    def _put(self, name, val, eps):
        """Wyślij wartość tylko jeśli zmieniła się o więcej niż eps (mniej wywołań SimConnect)."""
        last = self._sent.get(name)
        if last is not None and abs(val - last) <= eps:
            return
        self._sent[name] = val
        self._set(name, val)

    def _set(self, name, val):
        try:
            with self.sim_lock:
                self.aq.set(name, val)
        except Exception:
            pass

    def _prepare(self):
        """Przygotuj dane do powtórki: kwaterniony i lekkie wygładzenie szumu odczytu.
        Zmienne są czytane jedna po drugiej (co kilkanaście ms), więc każda próbka ma
        drobny szum czasowy: ok. 0,3 m w pozycji i ok. 1 stopnia w orientacji. Przy ~10
        próbkach na sekundę to widać jako lekkie szarpanie."""
        fr = [f for f in self.frames if all(f["v"].get(k) is not None for k in POS_VARS)]
        ts = [f["t"] for f in fr]
        tsa = [f.get("ta", f["t"]) for f in fr]   # starsze nagrania nie mają osobnego czasu orientacji
        lat = [f["v"]["PLANE_LATITUDE"] for f in fr]
        lon = [f["v"]["PLANE_LONGITUDE"] for f in fr]
        alt = [f["v"]["PLANE_ALTITUDE"] for f in fr]
        qs = [euler_to_quat(f["v"]["PLANE_HEADING_DEGREES_TRUE"], f["v"]["PLANE_PITCH_DEGREES"],
                            f["v"]["PLANE_BANK_DEGREES"]) for f in fr]
        for i in range(1, len(qs)):
            qs[i] = _same_side(qs[i - 1], qs[i])
        for _ in range(DENOISE_PASSES if len(fr) >= 3 else 0):
            lat2, lon2, q2 = lat[:], lon[:], qs[:]
            for i in range(1, len(fr) - 1):
                lat2[i] = (lat[i - 1] + 2 * lat[i] + lat[i + 1]) / 4
                lon2[i] = (lon[i - 1] + 2 * lon[i] + lon[i + 1]) / 4
                q2[i] = slerp(slerp(qs[i - 1], qs[i + 1], 0.5), qs[i], 0.5)
            lat, lon, qs = lat2, lon2, q2   # wysokość zostaje bez zmian (ochrona przed ziemią)
        self._pre = (ts, tsa, lat, lon, alt, qs)
        self._pre_src = (id(self.frames), len(self.frames))

    @staticmethod
    def _bracket(ts, t):
        n = len(ts)
        lo = min(max(bisect.bisect_right(ts, t) - 1, 0), n - 2)
        hi = lo + 1
        k = min(max((t - ts[lo]) / ((ts[hi] - ts[lo]) or 1e-6), 0.0), 1.0)
        return (max(lo - 1, 0), lo, hi, min(hi + 1, n - 1)), k

    def _apply(self, t):
        if self._pre_src != (id(self.frames), len(self.frames)):
            self._prepare()
        ts, tsa, lat, lon, alt, qs = self._pre
        if len(ts) < 2:
            return

        # pozycja: gładka krzywa; wysokość z ograniczeniem przestrzelenia (nie schodzi pod ziemię)
        idx, _ = self._bracket(ts, t)
        t4 = [ts[j] for j in idx]
        self._set("PLANE_LATITUDE", hermite(t4, [lat[j] for j in idx], t))
        self._set("PLANE_LONGITUDE", hermite(t4, [lon[j] for j in idx], t))
        alt_now = hermite(t4, [alt[j] for j in idx], t, clamp=0.15)
        self._set("PLANE_ALTITUDE", alt_now)

        # orientacja: kwaterniony + squad (najkrótszy obrót i płynna prędkość obrotu)
        idx, k = self._bracket(tsa, t)
        psi, theta, phi = quat_to_euler(squad(qs[idx[0]], qs[idx[1]], qs[idx[2]], qs[idx[3]], k))
        self._set("PLANE_HEADING_DEGREES_TRUE", psi)
        self._set("PLANE_PITCH_DEGREES", theta)
        self._set("PLANE_BANK_DEGREES", phi)

        # stery i podwozie zmieniają się rzadko: wysyłamy tylko gdy się zmienią
        for name in SMOOTH_EXTRA:
            val = self.sample(name, t)
            if val is not None:
                self._put(name, val, 0.01)
        for name in STEP_EXTRA:
            val = self.sample(name, t, step=True)
            if val is not None:
                self._put(name, val, 0.5)
        self.tel = (alt_now, self.sample("AIRSPEED_INDICATED", t, step=True))

    def _play_loop(self):
        self._freeze(True)
        period = 1.0 / PLAY_HZ
        last = time.perf_counter()
        next_t = last
        cnt, hz_t0 = 0, last
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break

            # pomiar: ile razy na sekundę naprawdę ustawiamy samolot
            cnt += 1
            if now - hz_t0 >= 1.0:
                self.play_hz = cnt / (now - hz_t0)
                cnt, hz_t0 = 0, now

            # równe tempo: śpimy prawie do końca, resztę (<1,5 ms) czekamy aktywnie
            next_t += period
            delay = next_t - time.perf_counter()
            if delay < -0.1:          # zostaliśmy w tyle: nie nadrabiaj lawiną klatek
                next_t = time.perf_counter()
            elif delay > 0.0015:
                time.sleep(delay - 0.0015)
            while time.perf_counter() < next_t:
                pass
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot dokładnie tam, gdzie stał przed jej startem, i odmroź fizykę."""
        snap = self.snapshot
        if snap:
            # jedno ustawienie bywa gubione, więc powtarzamy je przez chwilę, gdy fizyka jest jeszcze zamrożona
            for _ in range(15):
                for n in POS_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
        self._freeze(False)
        if snap:
            for _ in range(8):                    # i oddajemy prędkości, żeby samolot nie ruszył z miejsca
                for n in RESTORE_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
            dbg("powtorka: samolot przywrocony na pozycje startowa")
        self._quiet_until = time.perf_counter() + 4.0
        self.state = "idle"

    def stop(self):
        self.state = "idle"
        th = self.thread
        if th and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "landing": self.landing, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        self.frames = data["frames"]
        self.landing = data.get("landing") or analyze_landing(self.frames)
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
GRADE_COLORS = {"good": "#34d399", "fine": "#38bdf8", "warn": "#fbbf24", "bad": "#f87171"}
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


class LandingOverlay(tk.Toplevel):
    """Okienko po KAŻDYM dotknięciu ziemi, na środku ekranu, w dwóch stylach:
    "xp12" (jak w X-Plane 12: szaro-niebieskie, lekko przezroczyste tło i wyraźny tekst) oraz
    "modern" (ciemna karta z kolorowym akcentem). Znika samo.
    Styl XP12 to dwa okna jedno nad drugim: dolne daje półprzezroczyste tło, górne ma tylko tekst
    (jego tło jest "przezroczystym kolorem"), dzięki czemu tekst nie blaknie razem z tłem.
    Działa nad grą w trybie okno / okno bez ramki; w prawdziwym pełnym ekranie Windows
    może je zasłonić."""
    SHOW_MS = 8000
    SLATE = "#7a8794"
    SHADE_ALPHA = 0.88      # przezroczystość całego okna w stylu XP12 (1.0 = pełne)

    def __init__(self, parent):
        super().__init__(parent)
        self.withdraw()
        self.overrideredirect(True)
        self.shade = self          # (jedno okno: tło i tekst razem, bez migania)
        sc = OVERLAY_SCALE
        f = lambda size, *extra: (FONT, max(8, round(size * sc)), *extra)

        # --- styl XP12 ---
        self.xp = tk.Frame(self, bg=self.SLATE)
        self.body = tk.Label(self.xp, bg=self.SLATE, fg="#ffffff", justify="center",
                             font=("Arial", max(8, round(11 * sc))))
        self.body.pack(padx=int(26 * sc), pady=(int(12 * sc), 0))
        self.verdict = tk.Label(self.xp, bg=self.SLATE, fg="#ffff00",
                                font=("Arial", max(8, round(12 * sc)), "bold"))
        self.verdict.pack(padx=int(26 * sc), pady=(int(14 * sc), int(12 * sc)))

        # --- styl nowoczesny ---
        self.mod = tk.Frame(self, bg=BG)
        self.m_bar = tk.Frame(self.mod, bg=ACCENT, height=6)
        self.m_bar.pack(fill="x")
        inner = tk.Frame(self.mod, bg=BG)
        inner.pack(padx=int(36 * sc), pady=(int(14 * sc), int(16 * sc)))
        self.m_title = tk.Label(inner, bg=BG, fg=MUTED, font=f(9, "bold"))
        self.m_title.pack()
        row = tk.Frame(inner, bg=BG)
        row.pack()
        self.m_num = tk.Label(row, bg=BG, fg=TEXT, font=(MONO, max(12, round(54 * sc)), "bold"))
        self.m_num.pack(side="left")
        tk.Label(row, text=" fpm", bg=BG, fg=MUTED, font=f(16)).pack(side="left", pady=(int(24 * sc), 0))
        self.m_grade = tk.Label(inner, bg=BG, fg=TEXT, font=f(20, "bold"))
        self.m_grade.pack()
        self.m_flare = tk.Label(inner, bg=BG, fg=SOFT, font=f(10))
        self.m_flare.pack(pady=(2, 0))
        tk.Frame(inner, bg=BORDER, height=1).pack(fill="x", pady=int(12 * sc))
        stats = tk.Frame(inner, bg=BG)
        stats.pack()
        self.m_vals, self.m_caps = [], []
        for c in range(3):
            col = tk.Frame(stats, bg=BG)
            col.grid(row=0, column=c, padx=int(16 * sc))
            v = tk.Label(col, bg=BG, fg=TEXT, font=(MONO, max(9, round(15 * sc))))
            v.pack()
            cap = tk.Label(col, bg=BG, fg=MUTED, font=f(8, "bold"))
            cap.pack()
            self.m_vals.append(v)
            self.m_caps.append(cap)
        self.m_note = tk.Label(inner, bg=BG, fg=MUTED, font=f(8))
        self.m_note.pack(pady=(int(10 * sc), 0))

        self._timers = []
        self._keep_timer = None
        self._blink_timer = None
        self._blinking = False
        self._v_color = "#ffff00"
        self._styled = False
        self._visible = False
        self._shade_on = False
        self._top = self.SHADE_ALPHA
        self._shade_top = self.SHADE_ALPHA

    # ---------- okna Windows ----------
    def _wins(self):
        return (self,)

    def _no_focus(self):
        """Okna nie zabierają fokusu grze i nie reagują na kliknięcia (Windows)."""
        if self._styled:
            return
        self._styled = True
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in (self,):
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                style = u.GetWindowLongW(hwnd, -20)
                u.SetWindowLongW(hwnd, -20, style | 0x08000000 | 0x00000080 | 0x00000020)
        except Exception:
            pass

    def _topmost(self):
        """Gra potrafi przykryć okno; przywracamy je na wierzch bez zabierania fokusu (bez migania)."""
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in self._wins():
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                u.SetWindowPos(hwnd, -1, 0, 0, 0, 0, 0x0013)   # TOPMOST | NOMOVE | NOSIZE | NOACTIVATE
        except Exception:
            try:
                for win in self._wins():
                    win.lift()
            except Exception:
                pass

    def _keep(self):
        if not self._visible:
            return
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self._keep_timer = self.after(1000, self._keep)

    def _set_alpha(self, k):
        try:
            self.attributes("-alpha", min(1.0, max(0.0, self._top * k)))
        except tk.TclError:
            pass

    # ---------- treść ----------
    def _fill_xp(self, ld):
        lines, verdict, color = overlay_lines(ld, OVERLAY_LANG, mark=False)
        self.body.config(text="\n".join(lines))
        self.verdict.config(text=verdict, fg=color)
        self._v_color = color

    def _blink(self, on=True):
        """Napis oceny (np. BUTTER!) miga jak w X-Plane 12: na zmianę kolor oceny i kolor tła."""
        if not self._visible or not self._blinking:
            return
        try:
            self.verdict.config(fg=self._v_color if on else self.SLATE)
        except tk.TclError:
            return
        self._blink_timer = self.after(BLINK_MS, lambda: self._blink(not on))

    def _fill_modern(self, ld):
        T = OVERLAY_TEXT[MODERN_LANG]
        fpm = ld["fpm"]
        src = ld.get("source")
        _, ckey = landing_grade(fpm)
        col = GRADE_COLORS[ckey]
        shown = f"{ld.get('fpm_f', fpm):.2f}" if src in ("sim", "test") else f"{fpm}"
        self.m_num.config(text=f"{'≈' if src == 'est' else ''}{'−' if fpm else ''}{shown}", fg=col)
        _, verdict, _ = overlay_lines(ld, MODERN_LANG)
        self.m_grade.config(text=verdict, fg=col)
        self.m_bar.config(bg=col)
        self.m_title.config(text=T["title"])
        self.m_flare.config(text=T["flares"][ld["flare"]] if ld.get("flare") is not None else " ")
        g, nose, fl = ld.get("g"), ld.get("nose"), ld.get("float")
        vals = [f"{g:.2f}" if g is not None else "—",
                f"{nose:+.1f}°/s" if nose is not None else "—",
                f"{fl:.1f} s" if fl is not None else "—"]
        for v, cap, text, name in zip(self.m_vals, self.m_caps, vals, T["stats"]):
            v.config(text=text)
            cap.config(text=name)
        self.m_note.config(text=T["src"].get(src, " ") or " ")

    # ---------- pokazywanie ----------
    def show(self, ld, style="xp12"):
        for t in self._timers:
            try:
                self.after_cancel(t)
            except Exception:
                pass
        self._timers = []
        self.xp.pack_forget()
        self.mod.pack_forget()
        if style == "xp12":
            self.configure(bg=self.SLATE)
            self._fill_xp(ld)
            self.xp.pack()
            self._top = self.SHADE_ALPHA
        else:
            self.configure(bg=BG)
            self._fill_modern(ld)
            self.mod.pack()
            self._top = 0.96
        self.update_idletasks()
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        x = (self.winfo_screenwidth() - w) // 2
        y = (self.winfo_screenheight() - h) // 2
        self.geometry(f"{w}x{h}+{x}+{y}")
        self._set_alpha(1.0)                   # od razu widoczne, bez wygaszania i zapalania (to powodowało miganie)
        self.deiconify()
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self.lift()
        self._no_focus()
        self._topmost()
        self._visible = True
        if self._blink_timer:
            try:
                self.after_cancel(self._blink_timer)
            except Exception:
                pass
        self._blink_timer = None
        self._blinking = (style == "xp12" and BLINK_ENABLED)
        if self._blinking:
            self._blink(True)
        if self._keep_timer:
            try:
                self.after_cancel(self._keep_timer)
            except Exception:
                pass
        self._keep_timer = self.after(1000, self._keep)
        self._timers.append(self.after(self.SHOW_MS - 700, lambda: self._fade(1.0)))

    def _fade(self, k):
        k -= 0.14
        self._blinking = False
        try:
            self.verdict.config(fg=self._v_color)
        except tk.TclError:
            pass
        if k <= 0.0:
            self._visible = False
            self.withdraw()
            return
        self._set_alpha(k)
        self._timers.append(self.after(50, lambda: self._fade(k)))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        _hires_timer()
        self.title(f"MSFS Replay  v{VERSION}")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.overlay = LandingOverlay(self)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.files = []
        self.speed_labels = {}
        self.overlay_style = "xp12"
        self._last_td_id = None
        self.style_labels = {}
        self.list_mode = "flights"
        self.tab_labels = {}
        self._connecting = False
        self._last_try = 0.0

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
        for c in range(3):
            tiles.columnconfigure(c, weight=1, uniform="t")
        self.alt_val, _ = self._tile(tiles, 0, "WYSOKOŚĆ", "ft")
        self.spd_val, _ = self._tile(tiles, 1, "PRĘDKOŚĆ", "kt")
        self.ldg_val, self.ldg_sub = self._tile(tiles, 2, "LĄDOWANIE", "fpm")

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

        # ----- opcje -----
        self.auto = tk.BooleanVar(value=True)
        self.show_overlay = tk.BooleanVar(value=True)
        for text, var, pady in (("Auto: nagrywaj od startu do lądowania", self.auto, (0, 0)),
                                ("Pokaż lądowanie na środku ekranu", self.show_overlay, (0, 10))):
            tk.Checkbutton(box, text=text, variable=var, bg=BG, fg=SOFT, activebackground=BG,
                           activeforeground=TEXT, selectcolor=CARD, font=(FONT, 9), bd=0,
                           highlightthickness=0).pack(pady=pady)
        srow = tk.Frame(box, bg=BG)
        srow.pack(pady=(0, 10))
        tk.Label(srow, text="Styl napisu:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(0, 6))
        for key, label in (("xp12", "X-Plane 12"), ("modern", "Nowoczesny")):
            lb = tk.Label(srow, text=label, font=(FONT, 9), padx=10, pady=3, cursor="hand2",
                          highlightthickness=1, bd=0)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, k=key: self.set_style(k))
            self.style_labels[key] = lb
        self.set_style("xp12")

        # ----- lista lotów -----
        tabs = tk.Frame(box, bg=BG)
        tabs.pack(fill="x", pady=(0, 4))
        for key, label in (("flights", "ZAPISANE LOTY"), ("landings", "HISTORIA LĄDOWAŃ")):
            lb = tk.Label(tabs, text=label, font=(FONT, 8, "bold"), cursor="hand2", padx=2)
            lb.pack(side="left", padx=(0, 14))
            lb.bind("<Button-1>", lambda e, k=key: self.set_tab(k))
            self.tab_labels[key] = lb
        self.diag = tk.Label(tabs, text="", bg=BG, fg=MUTED, font=(FONT, 8))
        self.diag.pack(side="right")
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
        for ckey, color in GRADE_COLORS.items():
            self.tree.tag_configure(ckey, foreground=color)
        self.set_tab("flights", refresh=False)

        bot = tk.Frame(box, bg=BG)
        bot.pack()
        for text, cmd in (("Zapisz jako…", self.on_save), ("Wczytaj…", self.on_load),
                           ("Test ekranu", self.on_test_overlay)):
            tk.Button(bot, text=text, command=cmd, relief="flat", bd=0, bg=BTN, fg=TEXT,
                      activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                      font=(FONT, 9), padx=12, pady=6).pack(side="left", padx=3)

        self.refresh_list()
        self.tick()
        self._poll_overlay()
        self.update_idletasks()
        h = min(self.winfo_reqheight(), self.winfo_screenheight() - 90)
        self.geometry(f"420x{h}")

    def _tile(self, parent, col, title, unit):
        f = card(parent)
        pad = {0: (0, 4), 1: (4, 4), 2: (4, 0)}[col]
        f.grid(row=0, column=col, sticky="nsew", padx=pad)
        tk.Label(f, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=12, pady=(10, 0))
        line = tk.Frame(f, bg=CARD)
        line.pack(anchor="w", padx=12)
        val = tk.Label(line, text="—", bg=CARD, fg=TEXT, font=(MONO, 18))
        val.pack(side="left")
        tk.Label(line, text=" " + unit, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", pady=(6, 0))
        sub = tk.Label(f, text=" ", bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        sub.pack(anchor="w", padx=12, pady=(0, 8))
        return val, sub

    # ---------- lista lotów / historia lądowań ----------
    def set_style(self, key):
        self.overlay_style = key
        for k, lb in self.style_labels.items():
            if k == key:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT_BORDER,
                          highlightcolor=ACCENT_BORDER)
            else:
                lb.config(bg=BG, fg=SOFT, highlightbackground=BTN_BORDER, highlightcolor=BTN_BORDER)

    def set_tab(self, mode, refresh=True):
        self.list_mode = mode
        for k, lb in self.tab_labels.items():
            lb.config(bg=BG, fg=ACCENT if k == mode else MUTED)
        if refresh:
            self.refresh_list()

    def refresh_list(self):
        self.tree.delete(*self.tree.get_children())
        self.files = []
        if self.list_mode == "landings":
            for i, e in enumerate(reversed(self.r.landing_log)):
                when = e.get("when", "")
                try:
                    d = datetime.strptime(when, "%Y-%m-%d %H:%M:%S")
                    stamp = d.strftime("%d.%m  %H:%M")
                except ValueError:
                    stamp = when
                _, ckey = landing_grade(e.get("fpm", 0))
                verdict = overlay_lines(e, MODERN_LANG)[1]
                approx = "\u2248" if e.get("source") == "est" else ""
                self.tree.insert("", "end", iid=str(i), tags=(ckey,),
                                 values=(f"{stamp}   {verdict}", f"{approx}{e.get('fpm', 0)} fpm"))
            return
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json") or n == os.path.basename(LOG_PATH):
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
        if self.list_mode != "flights":
            return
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

    def _bg_connect(self):
        try:
            self.r.connect()
        except Exception:
            pass
        finally:
            self._connecting = False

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

    def on_test_overlay(self):
        self.overlay.show({"fpm": 81, "fpm_f": 81.37, "source": "test", "g": 0.97,
                           "nose": -2.07, "float": 11.53, "flare": 3}, self.overlay_style)

    def on_close(self):
        self.r.closing = True
        try:
            self.r.stop()
        finally:
            self.destroy()

    # ---------- odświeżanie ----------
    def _poll_overlay(self):
        """Osobna pętla tylko dla nakładki - działa niezależnie od reszty okna, więc błąd gdzie indziej jej nie zatrzyma."""
        try:
            r = self.r
            ev = r.td_event
            if ev:
                r.td_event = None
                if ev.get("id") != self._last_td_id:          # to samo dotknięcie pokazujemy tylko raz
                    self._last_td_id = ev.get("id")
                    dbg(f"nakladka: pokazuje id={ev.get('id')} fpm={ev.get('fpm')}")
                    if self.show_overlay.get():
                        self.overlay.show(ev, self.overlay_style)
                if self.list_mode == "landings":
                    self.refresh_list()
        except Exception as e:
            import traceback
            dbg("BLAD nakladki: " + traceback.format_exc())
        finally:
            try:
                self.after(80, self._poll_overlay)
            except Exception:
                pass

    def tick(self):
        try:
            self._tick_body()
        except Exception:
            import traceback
            dbg("BLAD tick: " + traceback.format_exc())
        finally:
            try:
                self.after(100, self.tick)
            except Exception:
                pass

    def _tick_body(self):
        r = self.r
        if not r.sm and not self._connecting and time.time() - self._last_try > 3.0:
            self._last_try = time.time()          # sam próbuj połączyć się z MSFS co 3 s
            self._connecting = True
            threading.Thread(target=self._bg_connect, daemon=True).start()
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            msg = f"Lot zapisany ({fmt(r.duration())})."
            if r.landing:
                gname, _ = landing_grade(r.landing["fpm"])
                approx = "≈" if r.landing["source"] == "est" else ""
                msg += f"\nLądowanie: {approx}{r.landing['fpm']} fpm, {gname}."
            if messagebox.askyesno("Lądowanie", msg + "\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm and r.avail:
            ok = lambda n: "\u2713" if r.avail.get(n) else "\u2717"
            self.diag.config(text=f"v{VERSION}  odczyty: dotknięcie {ok(TD_VAR)}  pion {ok(VS_VAR)}  G {ok('G_FORCE')}")
        else:
            self.diag.config(text=f"v{VERSION}")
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
            label, color, big, sub = "\u25B6  POWTÓRKA", ACCENT, fmt(r.pos), f"z {fmt(dur)}   \u00B7   {r.play_hz:.0f} aktualizacji / s"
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

        ld = r.landing
        if ld and r.state not in ("armed", "recording"):
            gname, ckey = landing_grade(ld["fpm"])
            col = GRADE_COLORS[ckey]
            approx = "\u2248" if ld["source"] == "est" else ""
            self.ldg_val.config(text=f"{approx}{ld['fpm']}", fg=col)
            self.ldg_sub.config(text=gname, fg=col)
        else:
            self.ldg_val.config(text="—", fg=TEXT)
            self.ldg_sub.config(text=" ")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))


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

RATE_HZ = 30      # tempo pętli czekania na start
DENOISE_PASSES = 1  # ile razy wygładzić szum odczytu (pozycja pozioma i orientacja); 0 = wyłączone
PLAY_HZ = 60      # ile razy na sekundę ustawiamy samolot podczas powtórki
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")
LOG_PATH = os.path.join(SAVE_DIR, "landings.json")   # historia lądowań (ostatnie 100)

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
RESTORE_VARS = ["VELOCITY_BODY_X", "VELOCITY_BODY_Y", "VELOCITY_BODY_Z"]
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
POS_READ_ORDER = ["PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE",
                  "PLANE_HEADING_DEGREES_TRUE", "PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES"]
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT", "AIRSPEED_INDICATED"]
EXTRA_PAIRS = [["AILERON_POSITION", "ELEVATOR_POSITION"], ["RUDDER_POSITION", "VERTICAL_SPEED"]]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def hermite(ts, ys, t, clamp=None):
    """Gładka krzywa (ciągła prędkość) przez cztery kolejne próbki; t leży między 2. a 3.
    clamp: np. 0.15 = wynik może wyjść poza wartości dwóch środkowych próbek najwyżej
    o 15% ich różnicy. Dla wysokości chroni przed zejściem pod ziemię."""
    h = (ts[2] - ts[1]) or 1e-6
    m1 = (ys[2] - ys[0]) / (ts[2] - ts[0]) if ts[2] > ts[0] else (ys[2] - ys[1]) / h
    m2 = (ys[3] - ys[1]) / (ts[3] - ts[1]) if ts[3] > ts[1] else (ys[2] - ys[1]) / h
    u = min(max((t - ts[1]) / h, 0.0), 1.0)
    val = ((2 * u**3 - 3 * u**2 + 1) * ys[1] + (u**3 - 2 * u**2 + u) * h * m1
           + (-2 * u**3 + 3 * u**2) * ys[2] + (u**3 - u**2) * h * m2)
    if clamp is not None:
        slack = clamp * abs(ys[2] - ys[1])
        val = min(max(val, min(ys[1], ys[2]) - slack), max(ys[1], ys[2]) + slack)
    return val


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


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q_conj(a):
    return (a[0], -a[1], -a[2], -a[3])


def q_log(q):
    w, x, y, z = q
    v = math.sqrt(x * x + y * y + z * z)
    if v < 1e-9:
        return (0.0, 0.0, 0.0)
    k = math.atan2(v, w) / v
    return (x * k, y * k, z * k)


def q_exp(v):
    x, y, z = v
    th = math.sqrt(x * x + y * y + z * z)
    if th < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    k = math.sin(th) / th
    return (math.cos(th), x * k, y * k, z * k)


def _same_side(ref, q):
    return q if sum(a * b for a, b in zip(ref, q)) >= 0 else tuple(-c for c in q)


def _squad_inner(qp, q, qn):
    qi = q_conj(q)
    a, b = q_log(q_mul(qi, qn)), q_log(q_mul(qi, qp))
    return q_mul(q, q_exp(tuple(-(x + y) / 4 for x, y in zip(a, b))))


def squad(q0, q1, q2, q3, t):
    """Gładka (ciągła prędkość obrotu) interpolacja orientacji między q1 a q2."""
    q0, q2 = _same_side(q1, q0), _same_side(q1, q2)
    q3 = _same_side(q2, q3)
    s1, s2 = _squad_inner(q0, q1, q2), _squad_inner(q1, q2, q3)
    return slerp(slerp(q1, q2, t), slerp(s1, s2, t), 2 * t * (1 - t))


TD_VAR = "PLANE_TOUCHDOWN_NORMAL_VELOCITY"   # zmienna MSFS: prędkość pionowa przy dotknięciu (ft/s)
VS_VAR = "VERTICAL_SPEED"                    # prędkość pionowa z symulatora (jednostkę rozpoznajemy sami)

# (górna granica fpm, nazwa, klucz koloru)
LANDING_GRADES = [
    (100, "Idealnie", "good"),
    (200, "Gładko", "good"),
    (300, "Dobrze", "fine"),
    (450, "Twardo", "warn"),
    (650, "Bardzo twardo", "bad"),
    (10**9, "Uderzenie", "bad"),
]


def landing_grade(fpm):
    for limit, name, color in LANDING_GRADES:
        if fpm <= limit:
            return name, color
    return LANDING_GRADES[-1][1], LANDING_GRADES[-1][2]


FLOAT_FT = 10.0   # "unoszenie": czas spędzony niżej niż tyle stóp nad miejscem dotknięcia
OVERLAY_LANG = "en"   # język okienka w stylu X-Plane 12: "en" (jak w grze) albo "pl"
MODERN_LANG = "pl"    # język okienka w stylu nowoczesnym
VERSION = "11"
BLINK_ENABLED = True  # napis oceny (BUTTER! itd.) miga jak w X-Plane 12
BLINK_MS = 450        # co ile ms napis oceny gaśnie / zapala się
OVERLAY_SCALE = 1.0   # wielkość napisu na ekranie (np. 1.4 = większy)

OVERLAY_TEXT = {
    "en": {"vs": "Vertical Speed", "nose": "Nose", "float": "Float", "deg": "deg/sec", "secs": "secs",
           "g": "G",
           "flares": ["No flare", "Weak flare", "Good flare", "Very good flare", "Perfect flare"],
           "verdicts": ["BUTTER!", "VERY GOOD LANDING!", "GREAT LANDING!", "GOOD LANDING", "ACCEPTABLE",
                 "HARD LANDING!", "VERY HARD LANDING!", "WASTED!"],
           "title": "LANDING", "stats": ["G-FORCE", "NOSE", "FLOAT"],
           "src": {"sim": "exact reading from the simulator", "vs": "vertical speed from the simulator",
                   "est": "estimated from altitude (error about 50 fpm)", "test": "preview"}},
    "pl": {"vs": "Prędkość pionowa", "nose": "Nos", "float": "Unoszenie", "deg": "°/s", "secs": "s",
           "g": " G",
           "flares": ["Brak wyrównania", "Słabe wyrównanie", "Dobre wyrównanie",
                      "Bardzo dobre wyrównanie", "Idealne wyrównanie"],
           "verdicts": ["MASŁO!", "BARDZO DOBRE LĄDOWANIE!", "ŚWIETNE LĄDOWANIE!", "DOBRE LĄDOWANIE",
                 "AKCEPTOWALNE", "TWARDE LĄDOWANIE!", "BARDZO TWARDE LĄDOWANIE!", "ROZBITY!"],
           "title": "LĄDOWANIE", "stats": ["PRZECIĄŻENIE", "NOS", "UNOSZENIE"],
           "src": {"sim": "dokładny odczyt z symulatora", "vs": "prędkość pionowa z symulatora",
                   "est": "szacunek z wysokości (błąd ok. 50 fpm)", "test": "podgląd"}},
}
VERDICT_LIMITS = [100, 150, 200, 250, 300, 450, 650]  # fpm: do 100 = pierwszy napis itd.
VERDICT_COLORS = ["#ffff00", "#3ddc5a", "#ffff00", "#ffffff", "#ffffff", "#ffa500", "#ff7a30", "#ff4040"]
FLARE_LIMITS = [0.15, 0.40, 0.65, 0.85]               # o ile zmniejszyło się opadanie przed dotknięciem


def _landing_details(frames, T, ground, fpm):
    """Unoszenie, zmiana nosa i jakość wyrównania, liczone z nagrania/bufora."""
    out = {}
    alts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and T - 25.0 <= f["t"] <= T]
    if len(alts) >= 2:
        t_f = next((t for t, a in reversed(alts) if a - ground > FLOAT_FT), None)
        out["float"] = round(T - (t_f if t_f is not None else alts[0][0]), 2)
    pitch = [(f["t"], -math.degrees(f["v"]["PLANE_PITCH_DEGREES"])) for f in frames
             if f["v"].get("PLANE_PITCH_DEGREES") is not None and T - 0.5 <= f["t"] <= T]
    if len(pitch) >= 2:                                   # stopnie/s, dodatnie = nos w górę
        (t1, p1), (t2, p2) = pitch[0], pitch[-1]
        out["nose"] = round((p2 - p1) / ((t2 - t1) or 1e-6), 2)
    # wyrównanie: opadanie tuż przed wyrównaniem (15-55 ft nad miejscem dotknięcia) kontra opadanie przy dotknięciu
    band = []
    for t, a in reversed(alts):
        h = a - ground
        if h > 55.0:
            break
        if h >= 15.0:
            band.append((t, a))
    band.reverse()
    if len(band) >= 2 and band[-1][0] - band[0][0] >= 0.3:
        ref = (band[0][1] - band[-1][1]) / (band[-1][0] - band[0][0]) * 60.0
        if ref >= 150.0:
            out["flare"] = sum(1.0 - fpm / ref >= lim for lim in FLARE_LIMITS)
    if "flare" not in out:     # brak danych z podejścia: oceń wyrównanie po samej prędkości dotknięcia
        out["flare"] = 4 if fpm <= 60 else 3 if fpm <= 120 else 2 if fpm <= 200 else 1 if fpm <= 350 else 0
    return out


def _quad_rate(pts, ground, min_h=0.3):
    """Opadanie (fpm) w ostatniej próbce w powietrzu: parabola dopasowana do ostatnich 1,5 s wysokości.
    Na modelu lądowania daje błąd rzędu 5 fpm (prosta różnica dwóch próbek ok. 10 fpm)."""
    air = [(t, a - ground) for t, a in pts if a - ground > min_h]
    if not air:
        return None
    t_last = air[-1][0]
    air = [(t - t_last, h) for t, h in air if t_last - t <= 1.5]
    if len(air) < 4:
        return None
    n = len(air)
    sx = sum(x for x, _ in air)
    sx2 = sum(x * x for x, _ in air)
    sx3 = sum(x ** 3 for x, _ in air)
    sx4 = sum(x ** 4 for x, _ in air)
    sy = sum(y for _, y in air)
    sxy = sum(x * y for x, y in air)
    sx2y = sum(x * x * y for x, y in air)
    # równania normalne dla y = c0 + c1*x + c2*x^2, rozwiązane regułą Cramera
    A = [[n, sx, sx2], [sx, sx2, sx3], [sx2, sx3, sx4]]
    b = [sy, sxy, sx2y]

    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    c1_mat = [[A[0][0], b[0], A[0][2]], [A[1][0], b[1], A[1][2]], [A[2][0], b[2], A[2][2]]]
    c1 = det(c1_mat) / d                         # ft/s w ostatniej próbce (ujemne = opadanie)
    return max(0.0, -c1 * 60.0)


def _vs_scale(frames):
    """Biblioteka nie mówi pewnie, w jakich jednostkach jest VERTICAL_SPEED, więc porównujemy ją
    z pochodną wysokości i dobieramy mnożnik do fpm (1 = fpm, 60 = ft/s, 196,85 = m/s)."""
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"], f["v"][VS_VAR]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get(VS_VAR) is not None]
    ratios = []
    for i in range(1, len(pts) - 1):
        dt = pts[i + 1][0] - pts[i - 1][0]
        if dt <= 0:
            continue
        rate = (pts[i + 1][1] - pts[i - 1][1]) / dt * 60.0          # fpm z wysokości
        if abs(rate) >= 120.0 and abs(pts[i][2]) > 1e-6:
            ratios.append(pts[i][2] / rate)
    if len(ratios) < 5:
        return None
    ratios.sort()
    k = ratios[len(ratios) // 2]
    for target in (1.0, 1.0 / 60.0, 0.00508):
        if 0.75 * target <= k <= 1.33 * target:
            return 1.0 / target
    return None


def analyze_landing(frames, which="first", vs_mult=None):
    """Wyznacz parametry lądowania (which: "first" = pierwsze dotknięcie, "last" = ostatnie) z nagrania
    lub bufora. Prędkość opadania, od najdokładniejszej: (1) odczyt dotknięcia z symulatora, (2) ostatnia
    prędkość pionowa z symulatora tuż przed dotknięciem, (3) szacunek z wysokości.
    Zwraca słownik: fpm, fpm_f, source ("sim" | "vs" | "est"), t, oraz g, nose, float, flare
    (gdy da się policzyć), albo None, gdy nie było lądowania."""
    trans, air, t_air = [], False, None                 # przejścia powietrze -> ziemia: (t_air, t_on)
    for f in frames:
        og = f["v"].get("SIM_ON_GROUND")
        if og is None:
            continue
        if not og:
            air, t_air = True, f["t"]
        elif air:
            trans.append((t_air, f["t"]))
            air = False
    if not trans:
        return None
    k_sel = 0 if which == "first" else len(trans) - 1
    t_air, t_on = trans[k_sel]
    t_end = trans[k_sel + 1][0] if k_sel + 1 < len(trans) else float("inf")   # początek następnego odbicia

    sim_fpm = None
    for f in frames:
        if t_on <= f["t"] < t_end:
            val = f["v"].get(TD_VAR)
            if val is not None:
                fpm = abs(val) * 60.0                      # ft/s -> ft/min
                if 1.0 <= fpm <= 4000.0:                   # odrzuć wartości śmieciowe / puste
                    sim_fpm = fpm
                    break

    lo = min(t_air if t_air is not None else t_on, t_on) - 1.0
    hi = min(t_on + 1.0, t_end)
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and lo <= f["t"] <= hi]
    wide = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and lo - 1.5 <= f["t"] <= hi]
    ground, touch, est_fpm, lin_fpm = None, t_on, None, None
    if len(pts) >= 3:
        ground = min(a for _, a in pts)
        touch = next((t for t, a in pts if t >= t_air - 0.3 and a <= ground + 0.6), t_on)   # nie wcześniej niż ostatni odczyt "w powietrzu"
        seg = []
        for width in (0.2, 0.5):          # gęste dane: krótkie okno; rzadkie: dłuższe
            seg = [(t, a) for t, a in pts if touch - width <= t < touch]
            if len(seg) >= 3 or width == 0.5:
                break
        if len(seg) < 2:
            seg = [(t, a) for t, a in pts if touch - 0.5 <= t <= touch]
        if len(seg) >= 2:
            (t1, a1), (t2, a2) = seg[0], seg[-1]
            lin_fpm = max(0.0, -(a2 - a1) / ((t2 - t1) or 1e-6) * 60.0)
            est_fpm = lin_fpm
        pre = [(t, a) for t, a in wide if t <= touch]
        quad = _quad_rate(pre, ground)
        # parabola jest dokładniejsza, ale tylko gdy zgadza się z prostą różnicą (inaczej okno zawiera np. odbicie)
        if quad is not None and (lin_fpm is None or abs(quad - lin_fpm) <= max(40.0, 0.35 * lin_fpm)):
            est_fpm = quad

    # ostatnia prędkość pionowa z symulatora tuż przed dotknięciem (jak robi to FSUIPC)
    vs_fpm = None
    mult = vs_mult or _vs_scale([f for f in frames if lo - 25.0 <= f["t"] <= hi])
    if mult:
        cand = [(f["t"], f["v"][VS_VAR] * mult) for f in frames
                if f["v"].get(VS_VAR) is not None and touch - 0.3 <= f["t"] <= touch + 0.02]
        cand = [c for c in cand if c[1] < -10.0]           # tylko próbki, w których jeszcze opadamy
        if cand:
            vs_fpm = -cand[-1][1]
            if lin_fpm is not None and lin_fpm > 0 and not (0.4 * lin_fpm <= vs_fpm <= 2.5 * lin_fpm):
                vs_fpm = None                              # sprzeczne z wysokością: odrzuć

    # Odczyt "VERTICAL_SPEED" to wskaźnik pionowej prędkości (opóźniony, wygładzony), więc przy zmianie opadania
    # (wyrównanie, odbicie) potrafi mylić się nawet dwukrotnie. Prawdziwą prędkość daje zmiana wysokości tuż przed
    # dotknięciem: bierzemy średnią z (A) nachylenia ostatnich ~0,5 s w powietrzu i (B) zejścia z ostatniej
    # próbki w powietrzu do pierwszej próbki na ziemi.
    air_pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
               if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get("SIM_ON_GROUND") is not None
               and not f["v"]["SIM_ON_GROUND"] and f["t"] < t_on]
    air_pts = [(t, a) for t, a in air_pts if t >= t_on - 0.55]
    gnd = next((f["v"]["PLANE_ALTITUDE"] for f in frames
                if f["t"] >= t_on and f["v"].get("PLANE_ALTITUDE") is not None), None)
    rate_a = rate_b = None
    if len(air_pts) >= 2 and air_pts[-1][0] - air_pts[0][0] >= 0.15:
        (ta1, aa1), (ta2, aa2) = air_pts[0], air_pts[-1]
        rate_a = -(aa2 - aa1) / (ta2 - ta1) * 60.0
    if air_pts and gnd is not None and t_on - air_pts[-1][0] > 0.01:
        rate_b = (air_pts[-1][1] - gnd) / (t_on - air_pts[-1][0]) * 60.0
    if air_pts and gnd is not None and abs(air_pts[-1][1] - gnd) > 250.0 and sim_fpm is None:
        return None                      # skok wysokości (np. przestawienie samolotu po powtórce), to nie lądowanie
    alt_rates = [r for r in (rate_a, rate_b) if r is not None and r > 0.0]
    alt_fpm = sum(alt_rates) / len(alt_rates) if alt_rates else None
    cand_info = {"vs": vs_fpm, "lin": rate_a, "last_step": rate_b, "quad": est_fpm}
    cand_info = {k: (round(x, 1) if x is not None else None) for k, x in cand_info.items()}

    if sim_fpm is not None:
        value, source = sim_fpm, "sim"
    elif alt_fpm is not None:
        value, source = alt_fpm, "est"
    elif vs_fpm is not None:
        value, source = vs_fpm, "vs"
    elif est_fpm is not None:
        value, source = est_fpm, "est"
    else:
        return None
    if source != "sim" and value < 5.0:
        return None                      # praktycznie zerowe opadanie to drgania podwozia, nie lądowanie
    res = {"fpm": round(value), "fpm_f": round(value, 2), "source": source, "t": touch, "cand": cand_info}
    gs = [f["v"]["G_FORCE"] for f in frames
          if f["v"].get("G_FORCE") is not None and t_on - 0.1 <= f["t"] <= hi]
    if gs:
        res["g"] = round(max(gs), 2)
    if ground is not None:
        res.update(_landing_details([f for f in frames if f["t"] < t_end], touch, ground, value))
    return res


def overlay_lines(ld, lang=None, mark=True):
    """Teksty okienka po lądowaniu (układ jak w X-Plane 12): (linie, napis oceny, kolor oceny)."""
    T = OVERLAY_TEXT[lang or OVERLAY_LANG]
    src = ld.get("source")
    fpm_i = ld["fpm"]
    shown = f"{ld.get('fpm_f', fpm_i):.2f}" if src in ("sim", "test") else f"{fpm_i}"   # "vs" i "est": całkowite
    line1 = f"{T['vs']}: {'≈' if (src == 'est' and mark) else ''}{'-' if fpm_i else ''}{shown}FPM"
    if ld.get("g") is not None:
        line1 += f" / {ld['g']:.2f}{T['g']}"
    lines = [line1]
    if ld.get("flare") is not None:
        lines.append(T["flares"][ld["flare"]])
    parts = []
    if ld.get("nose") is not None:
        parts.append(f"{T['nose']}: {ld['nose']:.2f} {T['deg']}")
    if ld.get("float") is not None:
        parts.append(f"{T['float']}: {ld['float']:.2f} {T['secs']}")
    if parts:
        lines.append(" | ".join(parts))
    k = sum(fpm_i > lim for lim in VERDICT_LIMITS)
    return lines, T["verdicts"][k], VERDICT_COLORS[k]


def _hires_timer():
    """Windows domyślnie 'tyka' co ~15,6 ms; to ustawia 1 ms, żeby powtórka była równa."""
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


def dbg(msg):
    """Krótki dziennik diagnostyczny (Dokumenty\\MSFS Replay\\debug.txt) - pomaga znaleźć przyczynę, gdy coś nie działa."""
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = os.path.join(SAVE_DIR, "debug.txt")
        if os.path.exists(p) and os.path.getsize(p) > 200000:
            os.remove(p)
        with open(p, "a", encoding="utf-8") as f:
            f.write(datetime.now().strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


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
        self._sent = {}
        self.play_hz = 0.0
        self._pre = None
        self._pre_src = None
        self.landing = None   # wynik analyze_landing
        self.td_event = None  # ustawiane przy dotknięciu, odbiera je okno (nakładka)
        self.sim_lock = threading.RLock()   # tylko jeden wątek naraz rozmawia z SimConnect
        self._mon = None
        self.closing = False
        self.vs_mult = None            # mnożnik jednostek VERTICAL_SPEED -> fpm (rozpoznawany z danych)
        self.avail = {}                # które zmienne lądowania udostępnia biblioteka
        self._td_seq = 0
        self._rec_gen = 0
        self._quiet_until = 0.0        # tuż po powtórce (przestawienie samolotu) nie wykrywamy lądowań
        self._emit_lock = threading.Lock()
        self._last_emit_t = 0.0
        self.landing_log = self._read_log()

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)
        self.avail = {}
        for n in (TD_VAR, VS_VAR, "G_FORCE"):
            try:
                self.avail[n] = self.aq.find(n) is not None
            except Exception:
                self.avail[n] = False
        if self._mon is None:
            self._mon = threading.Thread(target=self._monitor_loop, daemon=True)
            self._mon.start()

    @staticmethod
    def _read_log():
        try:
            with open(LOG_PATH, encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, list) else []
        except Exception:
            return []

    def _calibrate(self, frames):
        m = _vs_scale(frames)
        if m:
            self.vs_mult = m

    def _emit_landing(self, res, raw=None, debug=None):
        """Zapisz dotknięcie do historii i zgłoś je oknu (nakładka na ekranie).
        raw = próbki z ostatnich sekund, zapisywane do pliku, żeby dało się sprawdzić dokładność."""
        with self._emit_lock:
            if time.perf_counter() - self._last_emit_t < 1.0:
                dbg("emit pominiety (duplikat w ciagu 1 s)")
                return
            self._last_emit_t = time.perf_counter()
            self._td_seq += 1
            res["id"] = self._td_seq
        dbg(f"emit id={self._td_seq} fpm={res.get('fpm')} zrodlo={res.get('source')}")
        self.landing = res
        self.td_event = dict(res)
        stamp = datetime.now()
        entry = dict(res)
        entry["when"] = stamp.strftime("%Y-%m-%d %H:%M:%S")
        entry["debug"] = dict(debug or {}, vs_mult=self.vs_mult, avail=self.avail)
        self.landing_log = (self.landing_log + [entry])[-100:]
        try:
            os.makedirs(SAVE_DIR, exist_ok=True)
            with open(LOG_PATH, "w", encoding="utf-8") as f:
                json.dump(self.landing_log, f)
            if raw:
                path = os.path.join(SAVE_DIR, stamp.strftime("landing_raw_%Y-%m-%d_%H-%M-%S.json"))
                t_end = raw[-1]["t"]
                with open(path, "w", encoding="utf-8") as f:
                    json.dump({"result": res, "debug": entry["debug"],
                               "frames": [x for x in raw if x["t"] >= t_end - 12.0]}, f)
                old = sorted(n for n in os.listdir(SAVE_DIR) if n.startswith("landing_raw_"))
                for n in old[:-5]:                  # zostaw 5 ostatnich
                    os.remove(os.path.join(SAVE_DIR, n))
        except Exception:
            pass

    def get(self, name):
        try:
            with self.sim_lock:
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
        self.landing = None
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self._rec_gen += 1
        self.thread = threading.Thread(target=self._record_loop, args=(self._rec_gen,), daemon=True)
        self.thread.start()

    def _record_loop(self, gen=0):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        td_pending = False
        air_t = None
        last_emit = 0.0
        last_t = None
        while self.state in ("armed", "recording") and gen == self._rec_gen:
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

            # Odczyt jednej zmiennej trwa kilkanaście ms (biblioteka nie znosi czytania równolegle - próba
            # zepsuła połączenie), więc czytamy po kolei i oszczędnie: pozycja (6) + znacznik "na ziemi" w każdej
            # próbce, a prędkość pionową i jedną "wolną" zmienną na zmianę (pionową zawsze, gdy samolot opada).
            cycle += 1
            t_loop = time.perf_counter()
            v = {}
            tp = ta = t_loop
            for n in POS_READ_ORDER:
                v[n] = self.get(n)
                if n == "PLANE_LONGITUDE":
                    tp = time.perf_counter()
                elif n == "PLANE_PITCH_DEGREES":
                    ta = time.perf_counter()
            og_val = self.get("SIM_ON_GROUND")
            if og_val is not None:
                v["SIM_ON_GROUND"] = og_val
            # dwie "dodatkowe" zmienne na próbkę: stery (lotki, wysokość, ster kierunku) i prędkość pionowa po kolei,
            # co 9. próbka zamiast nich - jedna z rzadkich (podwozie, klapy, prędkość)
            if cycle % 9 == 0:
                extra = [SLOW_CYCLE[(cycle // 9) % len(SLOW_CYCLE)]]
            else:
                extra = EXTRA_PAIRS[cycle % len(EXTRA_PAIRS)]
            for name in extra:
                val = self.get(name)
                if val is not None:
                    v[name] = val
                    slow[name] = val
            og_now = v.get("SIM_ON_GROUND")
            if og_now is not None:
                slow["SIM_ON_GROUND"] = og_now
            touch_now = False
            tn = time.perf_counter()
            if og_now is not None and not og_now:
                air_t = air_t or tn
                td_pending = True
            elif og_now:
                if td_pending and air_t is not None and tn - air_t > 0.4 and tn - last_emit > 1.0:
                    td_val = self.get(TD_VAR)
                    if td_val is not None:
                        v[TD_VAR] = td_val
                    g_val = self.get("G_FORCE")
                    if g_val is not None:
                        v["G_FORCE"] = g_val
                    touch_now = True
                    last_emit = tn
                if td_pending or air_t is not None:
                    td_pending = False
                air_t = None

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else t_loop
                self.frames.append({"t": tp - t0, "ta": ta - t0, "v": v})
                if touch_now:
                    self._calibrate(self.frames)
                    res = analyze_landing(self.frames, "last", self.vs_mult)
                    dbg(f"nagrywanie: dotkniecie, analiza={'OK' if res else 'BRAK'}")
                    if res:
                        self._emit_landing(res, raw=self.frames,
                                           debug={"td_raw": v.get(TD_VAR), "mode": "recording"})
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

    def _monitor_loop(self):
        """Wykrywa KAŻDE dotknięcie ziemi (także odbicia), nawet gdy nic nie nagrywamy
        (kilkanaście odczytów na sekundę), i zgłasza je przez _emit_landing."""
        buf = []
        air_since = None
        airborne = False
        post_t = None
        ground_ref = None       # wysokość, gdy ostatnio staliśmy na ziemi
        rise_max = 0.0          # jak wysoko nad ziemię się wzniosło od ostatniego kontaktu
        g_samples = []
        n = 0
        while not self.closing:
            if self.state != "idle" or not self.sm or time.perf_counter() < self._quiet_until:
                buf, air_since, airborne, post_t = [], None, False, None
                ground_ref, rise_max, g_samples = None, 0.0, []
                time.sleep(0.2)
                continue

            if post_t is not None:
                # tuż po dotknięciu czytamy tylko G (kilkadziesiąt razy na sekundę), żeby złapać szczyt
                g = self.get("G_FORCE")
                if g is not None:
                    g_samples.append(g)
                if time.perf_counter() - post_t >= 0.4:
                    if g_samples:
                        buf[-1]["v"]["G_FORCE"] = max(g_samples)
                    self._calibrate(buf)
                    res = analyze_landing(buf, "last", self.vs_mult)    # bieżące dotknięcie (wcześniejsze drgania pomijamy)
                    dbg(f"monitor: dotkniecie, analiza={'OK' if res else 'BRAK'}, probek={len(buf)}")
                    if res:
                        self._emit_landing(res, raw=buf,
                                           debug={"td_raw": buf[-1]["v"].get(TD_VAR), "mode": "monitor",
                                                  "g_n": len(g_samples)})
                    buf = []                       # następne dotknięcie liczymy od zera
                    airborne, post_t, air_since, g_samples = False, None, None, []
                time.sleep(0.003)
                continue

            vs = self.get(VS_VAR)                 # najpierw wartości z powietrza,
            alt = self.get("PLANE_ALTITUDE")
            n += 1
            pitch = self.get("PLANE_PITCH_DEGREES") if n % 2 == 0 else None
            og = self.get("SIM_ON_GROUND")        # a znacznik "na ziemi" na końcu
            now = time.perf_counter()
            if og is None or alt is None:
                if not getattr(self, "_warned_none", False):
                    self._warned_none = True
                    dbg(f"monitor: brak odczytu (og={og}, alt={alt})")
                time.sleep(0.1)
                continue
            v = {"SIM_ON_GROUND": og, "PLANE_ALTITUDE": alt}
            if pitch is not None:
                v["PLANE_PITCH_DEGREES"] = pitch
            if vs is not None:
                v[VS_VAR] = vs
            buf.append({"t": now, "v": v})
            while buf and now - buf[0]["t"] > 25.0:
                buf.pop(0)
            if not og:
                air_since = air_since or now
                if ground_ref is not None:
                    rise_max = max(rise_max, alt - ground_ref)
                # prawdziwy lot, a nie drgania podwozia: kilka klatek w powietrzu i uniesienie o min. 1,5 ft
                if now - air_since > 0.4 and (ground_ref is None or rise_max >= 1.5):
                    airborne = True
            else:
                if airborne:
                    tdv = self.get(TD_VAR)
                    if tdv is not None:
                        v[TD_VAR] = tdv
                    g = self.get("G_FORCE")
                    g_samples = [g] if g is not None else []
                    post_t = time.perf_counter()
                ground_ref, rise_max, air_since = alt, 0.0, None
            time.sleep(0.005)

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        if not self.landing:
            self.landing = analyze_landing(self.frames, "last", self.vs_mult)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                with self.sim_lock:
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
        self._sent = {}
        snap = {}
        for _ in range(4):                       # powtarzamy, gdyby któryś odczyt się nie udał
            for n in POS_VARS + RESTORE_VARS:
                if snap.get(n) is None:
                    snap[n] = self.get(n)
            if all(snap.get(n) is not None for n in POS_VARS):
                break
        self.snapshot = snap                      # gdzie stoi samolot teraz - tu wróci po powtórce
        dbg("powtorka: pozycja startowa zapamietana " + ("OK" if all(snap.get(n) is not None for n in POS_VARS) else "NIEKOMPLETNA"))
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

    def _put(self, name, val, eps):
        """Wyślij wartość tylko jeśli zmieniła się o więcej niż eps (mniej wywołań SimConnect)."""
        last = self._sent.get(name)
        if last is not None and abs(val - last) <= eps:
            return
        self._sent[name] = val
        self._set(name, val)

    def _set(self, name, val):
        try:
            with self.sim_lock:
                self.aq.set(name, val)
        except Exception:
            pass

    def _prepare(self):
        """Przygotuj dane do powtórki: kwaterniony i lekkie wygładzenie szumu odczytu.
        Zmienne są czytane jedna po drugiej (co kilkanaście ms), więc każda próbka ma
        drobny szum czasowy: ok. 0,3 m w pozycji i ok. 1 stopnia w orientacji. Przy ~10
        próbkach na sekundę to widać jako lekkie szarpanie."""
        fr = [f for f in self.frames if all(f["v"].get(k) is not None for k in POS_VARS)]
        ts = [f["t"] for f in fr]
        tsa = [f.get("ta", f["t"]) for f in fr]   # starsze nagrania nie mają osobnego czasu orientacji
        lat = [f["v"]["PLANE_LATITUDE"] for f in fr]
        lon = [f["v"]["PLANE_LONGITUDE"] for f in fr]
        alt = [f["v"]["PLANE_ALTITUDE"] for f in fr]
        qs = [euler_to_quat(f["v"]["PLANE_HEADING_DEGREES_TRUE"], f["v"]["PLANE_PITCH_DEGREES"],
                            f["v"]["PLANE_BANK_DEGREES"]) for f in fr]
        for i in range(1, len(qs)):
            qs[i] = _same_side(qs[i - 1], qs[i])
        for _ in range(DENOISE_PASSES if len(fr) >= 3 else 0):
            lat2, lon2, q2 = lat[:], lon[:], qs[:]
            for i in range(1, len(fr) - 1):
                lat2[i] = (lat[i - 1] + 2 * lat[i] + lat[i + 1]) / 4
                lon2[i] = (lon[i - 1] + 2 * lon[i] + lon[i + 1]) / 4
                q2[i] = slerp(slerp(qs[i - 1], qs[i + 1], 0.5), qs[i], 0.5)
            lat, lon, qs = lat2, lon2, q2   # wysokość zostaje bez zmian (ochrona przed ziemią)
        self._pre = (ts, tsa, lat, lon, alt, qs)
        self._pre_src = (id(self.frames), len(self.frames))

    @staticmethod
    def _bracket(ts, t):
        n = len(ts)
        lo = min(max(bisect.bisect_right(ts, t) - 1, 0), n - 2)
        hi = lo + 1
        k = min(max((t - ts[lo]) / ((ts[hi] - ts[lo]) or 1e-6), 0.0), 1.0)
        return (max(lo - 1, 0), lo, hi, min(hi + 1, n - 1)), k

    def _apply(self, t):
        if self._pre_src != (id(self.frames), len(self.frames)):
            self._prepare()
        ts, tsa, lat, lon, alt, qs = self._pre
        if len(ts) < 2:
            return

        # pozycja: gładka krzywa; wysokość z ograniczeniem przestrzelenia (nie schodzi pod ziemię)
        idx, _ = self._bracket(ts, t)
        t4 = [ts[j] for j in idx]
        self._set("PLANE_LATITUDE", hermite(t4, [lat[j] for j in idx], t))
        self._set("PLANE_LONGITUDE", hermite(t4, [lon[j] for j in idx], t))
        alt_now = hermite(t4, [alt[j] for j in idx], t, clamp=0.15)
        self._set("PLANE_ALTITUDE", alt_now)

        # orientacja: kwaterniony + squad (najkrótszy obrót i płynna prędkość obrotu)
        idx, k = self._bracket(tsa, t)
        psi, theta, phi = quat_to_euler(squad(qs[idx[0]], qs[idx[1]], qs[idx[2]], qs[idx[3]], k))
        self._set("PLANE_HEADING_DEGREES_TRUE", psi)
        self._set("PLANE_PITCH_DEGREES", theta)
        self._set("PLANE_BANK_DEGREES", phi)

        # stery i podwozie zmieniają się rzadko: wysyłamy tylko gdy się zmienią
        for name in SMOOTH_EXTRA:
            val = self.sample(name, t)
            if val is not None:
                self._put(name, val, 0.01)
        for name in STEP_EXTRA:
            val = self.sample(name, t, step=True)
            if val is not None:
                self._put(name, val, 0.5)
        self.tel = (alt_now, self.sample("AIRSPEED_INDICATED", t, step=True))

    def _play_loop(self):
        self._freeze(True)
        period = 1.0 / PLAY_HZ
        last = time.perf_counter()
        next_t = last
        cnt, hz_t0 = 0, last
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break

            # pomiar: ile razy na sekundę naprawdę ustawiamy samolot
            cnt += 1
            if now - hz_t0 >= 1.0:
                self.play_hz = cnt / (now - hz_t0)
                cnt, hz_t0 = 0, now

            # równe tempo: śpimy prawie do końca, resztę (<1,5 ms) czekamy aktywnie
            next_t += period
            delay = next_t - time.perf_counter()
            if delay < -0.1:          # zostaliśmy w tyle: nie nadrabiaj lawiną klatek
                next_t = time.perf_counter()
            elif delay > 0.0015:
                time.sleep(delay - 0.0015)
            while time.perf_counter() < next_t:
                pass
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot dokładnie tam, gdzie stał przed jej startem, i odmroź fizykę."""
        snap = self.snapshot
        if snap:
            # jedno ustawienie bywa gubione, więc powtarzamy je przez chwilę, gdy fizyka jest jeszcze zamrożona
            for _ in range(15):
                for n in POS_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
        self._freeze(False)
        if snap:
            for _ in range(8):                    # i oddajemy prędkości, żeby samolot nie ruszył z miejsca
                for n in RESTORE_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
            dbg("powtorka: samolot przywrocony na pozycje startowa")
        self._quiet_until = time.perf_counter() + 4.0
        self.state = "idle"

    def stop(self):
        self.state = "idle"
        th = self.thread
        if th and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "landing": self.landing, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        self.frames = data["frames"]
        self.landing = data.get("landing") or analyze_landing(self.frames)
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
GRADE_COLORS = {"good": "#34d399", "fine": "#38bdf8", "warn": "#fbbf24", "bad": "#f87171"}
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


class LandingOverlay(tk.Toplevel):
    """Okienko po KAŻDYM dotknięciu ziemi, na środku ekranu, w dwóch stylach:
    "xp12" (jak w X-Plane 12: szaro-niebieskie, lekko przezroczyste tło i wyraźny tekst) oraz
    "modern" (ciemna karta z kolorowym akcentem). Znika samo.
    Styl XP12 to dwa okna jedno nad drugim: dolne daje półprzezroczyste tło, górne ma tylko tekst
    (jego tło jest "przezroczystym kolorem"), dzięki czemu tekst nie blaknie razem z tłem.
    Działa nad grą w trybie okno / okno bez ramki; w prawdziwym pełnym ekranie Windows
    może je zasłonić."""
    SHOW_MS = 8000
    SLATE = "#7a8794"
    SHADE_ALPHA = 0.88      # przezroczystość całego okna w stylu XP12 (1.0 = pełne)

    def __init__(self, parent):
        super().__init__(parent)
        self.withdraw()
        self.overrideredirect(True)
        self.shade = self          # (jedno okno: tło i tekst razem, bez migania)
        sc = OVERLAY_SCALE
        f = lambda size, *extra: (FONT, max(8, round(size * sc)), *extra)

        # --- styl XP12 ---
        self.xp = tk.Frame(self, bg=self.SLATE)
        self.body = tk.Label(self.xp, bg=self.SLATE, fg="#ffffff", justify="center",
                             font=("Arial", max(8, round(11 * sc))))
        self.body.pack(padx=int(26 * sc), pady=(int(12 * sc), 0))
        self.verdict = tk.Label(self.xp, bg=self.SLATE, fg="#ffff00",
                                font=("Arial", max(8, round(12 * sc)), "bold"))
        self.verdict.pack(padx=int(26 * sc), pady=(int(14 * sc), int(12 * sc)))

        # --- styl nowoczesny ---
        self.mod = tk.Frame(self, bg=BG)
        self.m_bar = tk.Frame(self.mod, bg=ACCENT, height=6)
        self.m_bar.pack(fill="x")
        inner = tk.Frame(self.mod, bg=BG)
        inner.pack(padx=int(36 * sc), pady=(int(14 * sc), int(16 * sc)))
        self.m_title = tk.Label(inner, bg=BG, fg=MUTED, font=f(9, "bold"))
        self.m_title.pack()
        row = tk.Frame(inner, bg=BG)
        row.pack()
        self.m_num = tk.Label(row, bg=BG, fg=TEXT, font=(MONO, max(12, round(54 * sc)), "bold"))
        self.m_num.pack(side="left")
        tk.Label(row, text=" fpm", bg=BG, fg=MUTED, font=f(16)).pack(side="left", pady=(int(24 * sc), 0))
        self.m_grade = tk.Label(inner, bg=BG, fg=TEXT, font=f(20, "bold"))
        self.m_grade.pack()
        self.m_flare = tk.Label(inner, bg=BG, fg=SOFT, font=f(10))
        self.m_flare.pack(pady=(2, 0))
        tk.Frame(inner, bg=BORDER, height=1).pack(fill="x", pady=int(12 * sc))
        stats = tk.Frame(inner, bg=BG)
        stats.pack()
        self.m_vals, self.m_caps = [], []
        for c in range(3):
            col = tk.Frame(stats, bg=BG)
            col.grid(row=0, column=c, padx=int(16 * sc))
            v = tk.Label(col, bg=BG, fg=TEXT, font=(MONO, max(9, round(15 * sc))))
            v.pack()
            cap = tk.Label(col, bg=BG, fg=MUTED, font=f(8, "bold"))
            cap.pack()
            self.m_vals.append(v)
            self.m_caps.append(cap)
        self.m_note = tk.Label(inner, bg=BG, fg=MUTED, font=f(8))
        self.m_note.pack(pady=(int(10 * sc), 0))

        self._timers = []
        self._keep_timer = None
        self._blink_timer = None
        self._blinking = False
        self._v_color = "#ffff00"
        self._styled = False
        self._visible = False
        self._shade_on = False
        self._top = self.SHADE_ALPHA
        self._shade_top = self.SHADE_ALPHA

    # ---------- okna Windows ----------
    def _wins(self):
        return (self,)

    def _no_focus(self):
        """Okna nie zabierają fokusu grze i nie reagują na kliknięcia (Windows)."""
        if self._styled:
            return
        self._styled = True
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in (self,):
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                style = u.GetWindowLongW(hwnd, -20)
                u.SetWindowLongW(hwnd, -20, style | 0x08000000 | 0x00000080 | 0x00000020)
        except Exception:
            pass

    def _topmost(self):
        """Gra potrafi przykryć okno; przywracamy je na wierzch bez zabierania fokusu (bez migania)."""
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in self._wins():
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                u.SetWindowPos(hwnd, -1, 0, 0, 0, 0, 0x0013)   # TOPMOST | NOMOVE | NOSIZE | NOACTIVATE
        except Exception:
            try:
                for win in self._wins():
                    win.lift()
            except Exception:
                pass

    def _keep(self):
        if not self._visible:
            return
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self._keep_timer = self.after(1000, self._keep)

    def _set_alpha(self, k):
        try:
            self.attributes("-alpha", min(1.0, max(0.0, self._top * k)))
        except tk.TclError:
            pass

    # ---------- treść ----------
    def _fill_xp(self, ld):
        lines, verdict, color = overlay_lines(ld, OVERLAY_LANG, mark=False)
        self.body.config(text="\n".join(lines))
        self.verdict.config(text=verdict, fg=color)
        self._v_color = color

    def _blink(self, on=True):
        """Napis oceny (np. BUTTER!) miga jak w X-Plane 12: na zmianę kolor oceny i kolor tła."""
        if not self._visible or not self._blinking:
            return
        try:
            self.verdict.config(fg=self._v_color if on else self.SLATE)
        except tk.TclError:
            return
        self._blink_timer = self.after(BLINK_MS, lambda: self._blink(not on))

    def _fill_modern(self, ld):
        T = OVERLAY_TEXT[MODERN_LANG]
        fpm = ld["fpm"]
        src = ld.get("source")
        _, ckey = landing_grade(fpm)
        col = GRADE_COLORS[ckey]
        shown = f"{ld.get('fpm_f', fpm):.2f}" if src in ("sim", "test") else f"{fpm}"
        self.m_num.config(text=f"{'≈' if src == 'est' else ''}{'−' if fpm else ''}{shown}", fg=col)
        _, verdict, _ = overlay_lines(ld, MODERN_LANG)
        self.m_grade.config(text=verdict, fg=col)
        self.m_bar.config(bg=col)
        self.m_title.config(text=T["title"])
        self.m_flare.config(text=T["flares"][ld["flare"]] if ld.get("flare") is not None else " ")
        g, nose, fl = ld.get("g"), ld.get("nose"), ld.get("float")
        vals = [f"{g:.2f}" if g is not None else "—",
                f"{nose:+.1f}°/s" if nose is not None else "—",
                f"{fl:.1f} s" if fl is not None else "—"]
        for v, cap, text, name in zip(self.m_vals, self.m_caps, vals, T["stats"]):
            v.config(text=text)
            cap.config(text=name)
        self.m_note.config(text=T["src"].get(src, " ") or " ")

    # ---------- pokazywanie ----------
    def show(self, ld, style="xp12"):
        for t in self._timers:
            try:
                self.after_cancel(t)
            except Exception:
                pass
        self._timers = []
        self.xp.pack_forget()
        self.mod.pack_forget()
        if style == "xp12":
            self.configure(bg=self.SLATE)
            self._fill_xp(ld)
            self.xp.pack()
            self._top = self.SHADE_ALPHA
        else:
            self.configure(bg=BG)
            self._fill_modern(ld)
            self.mod.pack()
            self._top = 0.96
        self.update_idletasks()
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        x = (self.winfo_screenwidth() - w) // 2
        y = (self.winfo_screenheight() - h) // 2
        self.geometry(f"{w}x{h}+{x}+{y}")
        self._set_alpha(1.0)                   # od razu widoczne, bez wygaszania i zapalania (to powodowało miganie)
        self.deiconify()
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self.lift()
        self._no_focus()
        self._topmost()
        self._visible = True
        if self._blink_timer:
            try:
                self.after_cancel(self._blink_timer)
            except Exception:
                pass
        self._blink_timer = None
        self._blinking = (style == "xp12" and BLINK_ENABLED)
        if self._blinking:
            self._blink(True)
        if self._keep_timer:
            try:
                self.after_cancel(self._keep_timer)
            except Exception:
                pass
        self._keep_timer = self.after(1000, self._keep)
        self._timers.append(self.after(self.SHOW_MS - 700, lambda: self._fade(1.0)))

    def _fade(self, k):
        k -= 0.14
        self._blinking = False
        try:
            self.verdict.config(fg=self._v_color)
        except tk.TclError:
            pass
        if k <= 0.0:
            self._visible = False
            self.withdraw()
            return
        self._set_alpha(k)
        self._timers.append(self.after(50, lambda: self._fade(k)))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        _hires_timer()
        self.title(f"MSFS Replay  v{VERSION}")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.overlay = LandingOverlay(self)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.files = []
        self.speed_labels = {}
        self.overlay_style = "xp12"
        self._last_td_id = None
        self.style_labels = {}
        self.list_mode = "flights"
        self.tab_labels = {}
        self._connecting = False
        self._last_try = 0.0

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
        for c in range(3):
            tiles.columnconfigure(c, weight=1, uniform="t")
        self.alt_val, _ = self._tile(tiles, 0, "WYSOKOŚĆ", "ft")
        self.spd_val, _ = self._tile(tiles, 1, "PRĘDKOŚĆ", "kt")
        self.ldg_val, self.ldg_sub = self._tile(tiles, 2, "LĄDOWANIE", "fpm")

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

        # ----- opcje -----
        self.auto = tk.BooleanVar(value=True)
        self.show_overlay = tk.BooleanVar(value=True)
        for text, var, pady in (("Auto: nagrywaj od startu do lądowania", self.auto, (0, 0)),
                                ("Pokaż lądowanie na środku ekranu", self.show_overlay, (0, 10))):
            tk.Checkbutton(box, text=text, variable=var, bg=BG, fg=SOFT, activebackground=BG,
                           activeforeground=TEXT, selectcolor=CARD, font=(FONT, 9), bd=0,
                           highlightthickness=0).pack(pady=pady)
        srow = tk.Frame(box, bg=BG)
        srow.pack(pady=(0, 10))
        tk.Label(srow, text="Styl napisu:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(0, 6))
        for key, label in (("xp12", "X-Plane 12"), ("modern", "Nowoczesny")):
            lb = tk.Label(srow, text=label, font=(FONT, 9), padx=10, pady=3, cursor="hand2",
                          highlightthickness=1, bd=0)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, k=key: self.set_style(k))
            self.style_labels[key] = lb
        self.set_style("xp12")

        # ----- lista lotów -----
        tabs = tk.Frame(box, bg=BG)
        tabs.pack(fill="x", pady=(0, 4))
        for key, label in (("flights", "ZAPISANE LOTY"), ("landings", "HISTORIA LĄDOWAŃ")):
            lb = tk.Label(tabs, text=label, font=(FONT, 8, "bold"), cursor="hand2", padx=2)
            lb.pack(side="left", padx=(0, 14))
            lb.bind("<Button-1>", lambda e, k=key: self.set_tab(k))
            self.tab_labels[key] = lb
        self.diag = tk.Label(tabs, text="", bg=BG, fg=MUTED, font=(FONT, 8))
        self.diag.pack(side="right")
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
        for ckey, color in GRADE_COLORS.items():
            self.tree.tag_configure(ckey, foreground=color)
        self.set_tab("flights", refresh=False)

        bot = tk.Frame(box, bg=BG)
        bot.pack()
        for text, cmd in (("Zapisz jako…", self.on_save), ("Wczytaj…", self.on_load),
                           ("Test ekranu", self.on_test_overlay)):
            tk.Button(bot, text=text, command=cmd, relief="flat", bd=0, bg=BTN, fg=TEXT,
                      activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                      font=(FONT, 9), padx=12, pady=6).pack(side="left", padx=3)

        self.refresh_list()
        self.tick()
        self._poll_overlay()
        self.update_idletasks()
        h = min(self.winfo_reqheight(), self.winfo_screenheight() - 90)
        self.geometry(f"420x{h}")

    def _tile(self, parent, col, title, unit):
        f = card(parent)
        pad = {0: (0, 4), 1: (4, 4), 2: (4, 0)}[col]
        f.grid(row=0, column=col, sticky="nsew", padx=pad)
        tk.Label(f, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=12, pady=(10, 0))
        line = tk.Frame(f, bg=CARD)
        line.pack(anchor="w", padx=12)
        val = tk.Label(line, text="—", bg=CARD, fg=TEXT, font=(MONO, 18))
        val.pack(side="left")
        tk.Label(line, text=" " + unit, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", pady=(6, 0))
        sub = tk.Label(f, text=" ", bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        sub.pack(anchor="w", padx=12, pady=(0, 8))
        return val, sub

    # ---------- lista lotów / historia lądowań ----------
    def set_style(self, key):
        self.overlay_style = key
        for k, lb in self.style_labels.items():
            if k == key:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT_BORDER,
                          highlightcolor=ACCENT_BORDER)
            else:
                lb.config(bg=BG, fg=SOFT, highlightbackground=BTN_BORDER, highlightcolor=BTN_BORDER)

    def set_tab(self, mode, refresh=True):
        self.list_mode = mode
        for k, lb in self.tab_labels.items():
            lb.config(bg=BG, fg=ACCENT if k == mode else MUTED)
        if refresh:
            self.refresh_list()

    def refresh_list(self):
        self.tree.delete(*self.tree.get_children())
        self.files = []
        if self.list_mode == "landings":
            for i, e in enumerate(reversed(self.r.landing_log)):
                when = e.get("when", "")
                try:
                    d = datetime.strptime(when, "%Y-%m-%d %H:%M:%S")
                    stamp = d.strftime("%d.%m  %H:%M")
                except ValueError:
                    stamp = when
                _, ckey = landing_grade(e.get("fpm", 0))
                verdict = overlay_lines(e, MODERN_LANG)[1]
                approx = "\u2248" if e.get("source") == "est" else ""
                self.tree.insert("", "end", iid=str(i), tags=(ckey,),
                                 values=(f"{stamp}   {verdict}", f"{approx}{e.get('fpm', 0)} fpm"))
            return
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json") or n == os.path.basename(LOG_PATH):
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
        if self.list_mode != "flights":
            return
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

    def _bg_connect(self):
        try:
            self.r.connect()
        except Exception:
            pass
        finally:
            self._connecting = False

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

    def on_test_overlay(self):
        self.overlay.show({"fpm": 81, "fpm_f": 81.37, "source": "test", "g": 0.97,
                           "nose": -2.07, "float": 11.53, "flare": 3}, self.overlay_style)

    def on_close(self):
        self.r.closing = True
        try:
            self.r.stop()
        finally:
            self.destroy()

    # ---------- odświeżanie ----------
    def _poll_overlay(self):
        """Osobna pętla tylko dla nakładki - działa niezależnie od reszty okna, więc błąd gdzie indziej jej nie zatrzyma."""
        try:
            r = self.r
            ev = r.td_event
            if ev:
                r.td_event = None
                if ev.get("id") != self._last_td_id:          # to samo dotknięcie pokazujemy tylko raz
                    self._last_td_id = ev.get("id")
                    dbg(f"nakladka: pokazuje id={ev.get('id')} fpm={ev.get('fpm')}")
                    if self.show_overlay.get():
                        self.overlay.show(ev, self.overlay_style)
                if self.list_mode == "landings":
                    self.refresh_list()
        except Exception as e:
            import traceback
            dbg("BLAD nakladki: " + traceback.format_exc())
        finally:
            try:
                self.after(80, self._poll_overlay)
            except Exception:
                pass

    def tick(self):
        try:
            self._tick_body()
        except Exception:
            import traceback
            dbg("BLAD tick: " + traceback.format_exc())
        finally:
            try:
                self.after(100, self.tick)
            except Exception:
                pass

    def _tick_body(self):
        r = self.r
        if not r.sm and not self._connecting and time.time() - self._last_try > 3.0:
            self._last_try = time.time()          # sam próbuj połączyć się z MSFS co 3 s
            self._connecting = True
            threading.Thread(target=self._bg_connect, daemon=True).start()
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            msg = f"Lot zapisany ({fmt(r.duration())})."
            if r.landing:
                gname, _ = landing_grade(r.landing["fpm"])
                approx = "≈" if r.landing["source"] == "est" else ""
                msg += f"\nLądowanie: {approx}{r.landing['fpm']} fpm, {gname}."
            if messagebox.askyesno("Lądowanie", msg + "\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm and r.avail:
            ok = lambda n: "\u2713" if r.avail.get(n) else "\u2717"
            self.diag.config(text=f"v{VERSION}  odczyty: dotknięcie {ok(TD_VAR)}  pion {ok(VS_VAR)}  G {ok('G_FORCE')}")
        else:
            self.diag.config(text=f"v{VERSION}")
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
            label, color, big, sub = "\u25B6  POWTÓRKA", ACCENT, fmt(r.pos), f"z {fmt(dur)}   \u00B7   {r.play_hz:.0f} aktualizacji / s"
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

        ld = r.landing
        if ld and r.state not in ("armed", "recording"):
            gname, ckey = landing_grade(ld["fpm"])
            col = GRADE_COLORS[ckey]
            approx = "\u2248" if ld["source"] == "est" else ""
            self.ldg_val.config(text=f"{approx}{ld['fpm']}", fg=col)
            self.ldg_sub.config(text=gname, fg=col)
        else:
            self.ldg_val.config(text="—", fg=TEXT)
            self.ldg_sub.config(text=" ")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))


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

RATE_HZ = 30      # tempo pętli czekania na start
DENOISE_PASSES = 1  # ile razy wygładzić szum odczytu (pozycja pozioma i orientacja); 0 = wyłączone
PLAY_HZ = 60      # ile razy na sekundę ustawiamy samolot podczas powtórki
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")
LOG_PATH = os.path.join(SAVE_DIR, "landings.json")   # historia lądowań (ostatnie 100)

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
RESTORE_VARS = ["VELOCITY_BODY_X", "VELOCITY_BODY_Y", "VELOCITY_BODY_Z"]
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
POS_READ_ORDER = ["PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE",
                  "PLANE_HEADING_DEGREES_TRUE", "PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES"]
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT", "AIRSPEED_INDICATED"]
EXTRA_PAIRS = [["AILERON_POSITION", "ELEVATOR_POSITION"], ["RUDDER_POSITION", "VERTICAL_SPEED"]]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def hermite(ts, ys, t, clamp=None):
    """Gładka krzywa (ciągła prędkość) przez cztery kolejne próbki; t leży między 2. a 3.
    clamp: np. 0.15 = wynik może wyjść poza wartości dwóch środkowych próbek najwyżej
    o 15% ich różnicy. Dla wysokości chroni przed zejściem pod ziemię."""
    h = (ts[2] - ts[1]) or 1e-6
    m1 = (ys[2] - ys[0]) / (ts[2] - ts[0]) if ts[2] > ts[0] else (ys[2] - ys[1]) / h
    m2 = (ys[3] - ys[1]) / (ts[3] - ts[1]) if ts[3] > ts[1] else (ys[2] - ys[1]) / h
    u = min(max((t - ts[1]) / h, 0.0), 1.0)
    val = ((2 * u**3 - 3 * u**2 + 1) * ys[1] + (u**3 - 2 * u**2 + u) * h * m1
           + (-2 * u**3 + 3 * u**2) * ys[2] + (u**3 - u**2) * h * m2)
    if clamp is not None:
        slack = clamp * abs(ys[2] - ys[1])
        val = min(max(val, min(ys[1], ys[2]) - slack), max(ys[1], ys[2]) + slack)
    return val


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


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q_conj(a):
    return (a[0], -a[1], -a[2], -a[3])


def q_log(q):
    w, x, y, z = q
    v = math.sqrt(x * x + y * y + z * z)
    if v < 1e-9:
        return (0.0, 0.0, 0.0)
    k = math.atan2(v, w) / v
    return (x * k, y * k, z * k)


def q_exp(v):
    x, y, z = v
    th = math.sqrt(x * x + y * y + z * z)
    if th < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    k = math.sin(th) / th
    return (math.cos(th), x * k, y * k, z * k)


def _same_side(ref, q):
    return q if sum(a * b for a, b in zip(ref, q)) >= 0 else tuple(-c for c in q)


def _squad_inner(qp, q, qn):
    qi = q_conj(q)
    a, b = q_log(q_mul(qi, qn)), q_log(q_mul(qi, qp))
    return q_mul(q, q_exp(tuple(-(x + y) / 4 for x, y in zip(a, b))))


def squad(q0, q1, q2, q3, t):
    """Gładka (ciągła prędkość obrotu) interpolacja orientacji między q1 a q2."""
    q0, q2 = _same_side(q1, q0), _same_side(q1, q2)
    q3 = _same_side(q2, q3)
    s1, s2 = _squad_inner(q0, q1, q2), _squad_inner(q1, q2, q3)
    return slerp(slerp(q1, q2, t), slerp(s1, s2, t), 2 * t * (1 - t))


TD_VAR = "PLANE_TOUCHDOWN_NORMAL_VELOCITY"   # zmienna MSFS: prędkość pionowa przy dotknięciu (ft/s)
VS_VAR = "VERTICAL_SPEED"                    # prędkość pionowa z symulatora (jednostkę rozpoznajemy sami)

# (górna granica fpm, nazwa, klucz koloru)
LANDING_GRADES = [
    (100, "Idealnie", "good"),
    (200, "Gładko", "good"),
    (300, "Dobrze", "fine"),
    (450, "Twardo", "warn"),
    (650, "Bardzo twardo", "bad"),
    (10**9, "Uderzenie", "bad"),
]


def landing_grade(fpm):
    for limit, name, color in LANDING_GRADES:
        if fpm <= limit:
            return name, color
    return LANDING_GRADES[-1][1], LANDING_GRADES[-1][2]


FLOAT_FT = 10.0   # "unoszenie": czas spędzony niżej niż tyle stóp nad miejscem dotknięcia
OVERLAY_LANG = "en"   # język okienka w stylu X-Plane 12: "en" (jak w grze) albo "pl"
MODERN_LANG = "pl"    # język okienka w stylu nowoczesnym
VERSION = "11"
BLINK_ENABLED = True  # napis oceny (BUTTER! itd.) miga jak w X-Plane 12
BLINK_MS = 450        # co ile ms napis oceny gaśnie / zapala się
OVERLAY_SCALE = 1.0   # wielkość napisu na ekranie (np. 1.4 = większy)

OVERLAY_TEXT = {
    "en": {"vs": "Vertical Speed", "nose": "Nose", "float": "Float", "deg": "deg/sec", "secs": "secs",
           "g": "G",
           "flares": ["No flare", "Weak flare", "Good flare", "Very good flare", "Perfect flare"],
           "verdicts": ["BUTTER!", "VERY GOOD LANDING!", "GREAT LANDING!", "GOOD LANDING", "ACCEPTABLE",
                 "HARD LANDING!", "VERY HARD LANDING!", "WASTED!"],
           "title": "LANDING", "stats": ["G-FORCE", "NOSE", "FLOAT"],
           "src": {"sim": "exact reading from the simulator", "vs": "vertical speed from the simulator",
                   "est": "estimated from altitude (error about 50 fpm)", "test": "preview"}},
    "pl": {"vs": "Prędkość pionowa", "nose": "Nos", "float": "Unoszenie", "deg": "°/s", "secs": "s",
           "g": " G",
           "flares": ["Brak wyrównania", "Słabe wyrównanie", "Dobre wyrównanie",
                      "Bardzo dobre wyrównanie", "Idealne wyrównanie"],
           "verdicts": ["MASŁO!", "BARDZO DOBRE LĄDOWANIE!", "ŚWIETNE LĄDOWANIE!", "DOBRE LĄDOWANIE",
                 "AKCEPTOWALNE", "TWARDE LĄDOWANIE!", "BARDZO TWARDE LĄDOWANIE!", "ROZBITY!"],
           "title": "LĄDOWANIE", "stats": ["PRZECIĄŻENIE", "NOS", "UNOSZENIE"],
           "src": {"sim": "dokładny odczyt z symulatora", "vs": "prędkość pionowa z symulatora",
                   "est": "szacunek z wysokości (błąd ok. 50 fpm)", "test": "podgląd"}},
}
VERDICT_LIMITS = [100, 150, 200, 250, 300, 450, 650]  # fpm: do 100 = pierwszy napis itd.
VERDICT_COLORS = ["#ffff00", "#3ddc5a", "#ffff00", "#ffffff", "#ffffff", "#ffa500", "#ff7a30", "#ff4040"]
FLARE_LIMITS = [0.15, 0.40, 0.65, 0.85]               # o ile zmniejszyło się opadanie przed dotknięciem


def _landing_details(frames, T, ground, fpm):
    """Unoszenie, zmiana nosa i jakość wyrównania, liczone z nagrania/bufora."""
    out = {}
    alts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and T - 25.0 <= f["t"] <= T]
    if len(alts) >= 2:
        t_f = next((t for t, a in reversed(alts) if a - ground > FLOAT_FT), None)
        out["float"] = round(T - (t_f if t_f is not None else alts[0][0]), 2)
    pitch = [(f["t"], -math.degrees(f["v"]["PLANE_PITCH_DEGREES"])) for f in frames
             if f["v"].get("PLANE_PITCH_DEGREES") is not None and T - 0.5 <= f["t"] <= T]
    if len(pitch) >= 2:                                   # stopnie/s, dodatnie = nos w górę
        (t1, p1), (t2, p2) = pitch[0], pitch[-1]
        out["nose"] = round((p2 - p1) / ((t2 - t1) or 1e-6), 2)
    # wyrównanie: opadanie tuż przed wyrównaniem (15-55 ft nad miejscem dotknięcia) kontra opadanie przy dotknięciu
    band = []
    for t, a in reversed(alts):
        h = a - ground
        if h > 55.0:
            break
        if h >= 15.0:
            band.append((t, a))
    band.reverse()
    if len(band) >= 2 and band[-1][0] - band[0][0] >= 0.3:
        ref = (band[0][1] - band[-1][1]) / (band[-1][0] - band[0][0]) * 60.0
        if ref >= 150.0:
            out["flare"] = sum(1.0 - fpm / ref >= lim for lim in FLARE_LIMITS)
    if "flare" not in out:     # brak danych z podejścia: oceń wyrównanie po samej prędkości dotknięcia
        out["flare"] = 4 if fpm <= 60 else 3 if fpm <= 120 else 2 if fpm <= 200 else 1 if fpm <= 350 else 0
    return out


def _quad_rate(pts, ground, min_h=0.3):
    """Opadanie (fpm) w ostatniej próbce w powietrzu: parabola dopasowana do ostatnich 1,5 s wysokości.
    Na modelu lądowania daje błąd rzędu 5 fpm (prosta różnica dwóch próbek ok. 10 fpm)."""
    air = [(t, a - ground) for t, a in pts if a - ground > min_h]
    if not air:
        return None
    t_last = air[-1][0]
    air = [(t - t_last, h) for t, h in air if t_last - t <= 1.5]
    if len(air) < 4:
        return None
    n = len(air)
    sx = sum(x for x, _ in air)
    sx2 = sum(x * x for x, _ in air)
    sx3 = sum(x ** 3 for x, _ in air)
    sx4 = sum(x ** 4 for x, _ in air)
    sy = sum(y for _, y in air)
    sxy = sum(x * y for x, y in air)
    sx2y = sum(x * x * y for x, y in air)
    # równania normalne dla y = c0 + c1*x + c2*x^2, rozwiązane regułą Cramera
    A = [[n, sx, sx2], [sx, sx2, sx3], [sx2, sx3, sx4]]
    b = [sy, sxy, sx2y]

    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    c1_mat = [[A[0][0], b[0], A[0][2]], [A[1][0], b[1], A[1][2]], [A[2][0], b[2], A[2][2]]]
    c1 = det(c1_mat) / d                         # ft/s w ostatniej próbce (ujemne = opadanie)
    return max(0.0, -c1 * 60.0)


def _vs_scale(frames):
    """Biblioteka nie mówi pewnie, w jakich jednostkach jest VERTICAL_SPEED, więc porównujemy ją
    z pochodną wysokości i dobieramy mnożnik do fpm (1 = fpm, 60 = ft/s, 196,85 = m/s)."""
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"], f["v"][VS_VAR]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get(VS_VAR) is not None]
    ratios = []
    for i in range(1, len(pts) - 1):
        dt = pts[i + 1][0] - pts[i - 1][0]
        if dt <= 0:
            continue
        rate = (pts[i + 1][1] - pts[i - 1][1]) / dt * 60.0          # fpm z wysokości
        if abs(rate) >= 120.0 and abs(pts[i][2]) > 1e-6:
            ratios.append(pts[i][2] / rate)
    if len(ratios) < 5:
        return None
    ratios.sort()
    k = ratios[len(ratios) // 2]
    for target in (1.0, 1.0 / 60.0, 0.00508):
        if 0.75 * target <= k <= 1.33 * target:
            return 1.0 / target
    return None


def analyze_landing(frames, which="first", vs_mult=None):
    """Wyznacz parametry lądowania (which: "first" = pierwsze dotknięcie, "last" = ostatnie) z nagrania
    lub bufora. Prędkość opadania, od najdokładniejszej: (1) odczyt dotknięcia z symulatora, (2) ostatnia
    prędkość pionowa z symulatora tuż przed dotknięciem, (3) szacunek z wysokości.
    Zwraca słownik: fpm, fpm_f, source ("sim" | "vs" | "est"), t, oraz g, nose, float, flare
    (gdy da się policzyć), albo None, gdy nie było lądowania."""
    trans, air, t_air = [], False, None                 # przejścia powietrze -> ziemia: (t_air, t_on)
    for f in frames:
        og = f["v"].get("SIM_ON_GROUND")
        if og is None:
            continue
        if not og:
            air, t_air = True, f["t"]
        elif air:
            trans.append((t_air, f["t"]))
            air = False
    if not trans:
        return None
    k_sel = 0 if which == "first" else len(trans) - 1
    t_air, t_on = trans[k_sel]
    t_end = trans[k_sel + 1][0] if k_sel + 1 < len(trans) else float("inf")   # początek następnego odbicia

    sim_fpm = None
    for f in frames:
        if t_on <= f["t"] < t_end:
            val = f["v"].get(TD_VAR)
            if val is not None:
                fpm = abs(val) * 60.0                      # ft/s -> ft/min
                if 1.0 <= fpm <= 4000.0:                   # odrzuć wartości śmieciowe / puste
                    sim_fpm = fpm
                    break

    lo = min(t_air if t_air is not None else t_on, t_on) - 1.0
    hi = min(t_on + 1.0, t_end)
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and lo <= f["t"] <= hi]
    wide = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and lo - 1.5 <= f["t"] <= hi]
    ground, touch, est_fpm, lin_fpm = None, t_on, None, None
    if len(pts) >= 3:
        ground = min(a for _, a in pts)
        touch = next((t for t, a in pts if t >= t_air - 0.3 and a <= ground + 0.6), t_on)   # nie wcześniej niż ostatni odczyt "w powietrzu"
        seg = []
        for width in (0.2, 0.5):          # gęste dane: krótkie okno; rzadkie: dłuższe
            seg = [(t, a) for t, a in pts if touch - width <= t < touch]
            if len(seg) >= 3 or width == 0.5:
                break
        if len(seg) < 2:
            seg = [(t, a) for t, a in pts if touch - 0.5 <= t <= touch]
        if len(seg) >= 2:
            (t1, a1), (t2, a2) = seg[0], seg[-1]
            lin_fpm = max(0.0, -(a2 - a1) / ((t2 - t1) or 1e-6) * 60.0)
            est_fpm = lin_fpm
        pre = [(t, a) for t, a in wide if t <= touch]
        quad = _quad_rate(pre, ground)
        # parabola jest dokładniejsza, ale tylko gdy zgadza się z prostą różnicą (inaczej okno zawiera np. odbicie)
        if quad is not None and (lin_fpm is None or abs(quad - lin_fpm) <= max(40.0, 0.35 * lin_fpm)):
            est_fpm = quad

    # ostatnia prędkość pionowa z symulatora tuż przed dotknięciem (jak robi to FSUIPC)
    vs_fpm = None
    mult = vs_mult or _vs_scale([f for f in frames if lo - 25.0 <= f["t"] <= hi])
    if mult:
        cand = [(f["t"], f["v"][VS_VAR] * mult) for f in frames
                if f["v"].get(VS_VAR) is not None and touch - 0.3 <= f["t"] <= touch + 0.02]
        cand = [c for c in cand if c[1] < -10.0]           # tylko próbki, w których jeszcze opadamy
        if cand:
            vs_fpm = -cand[-1][1]
            if lin_fpm is not None and lin_fpm > 0 and not (0.4 * lin_fpm <= vs_fpm <= 2.5 * lin_fpm):
                vs_fpm = None                              # sprzeczne z wysokością: odrzuć

    # Odczyt "VERTICAL_SPEED" to wskaźnik pionowej prędkości (opóźniony, wygładzony), więc przy zmianie opadania
    # (wyrównanie, odbicie) potrafi mylić się nawet dwukrotnie. Prawdziwą prędkość daje zmiana wysokości tuż przed
    # dotknięciem: bierzemy średnią z (A) nachylenia ostatnich ~0,5 s w powietrzu i (B) zejścia z ostatniej
    # próbki w powietrzu do pierwszej próbki na ziemi.
    air_pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
               if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get("SIM_ON_GROUND") is not None
               and not f["v"]["SIM_ON_GROUND"] and f["t"] < t_on]
    air_pts = [(t, a) for t, a in air_pts if t >= t_on - 0.55]
    gnd = next((f["v"]["PLANE_ALTITUDE"] for f in frames
                if f["t"] >= t_on and f["v"].get("PLANE_ALTITUDE") is not None), None)
    rate_a = rate_b = None
    if len(air_pts) >= 2 and air_pts[-1][0] - air_pts[0][0] >= 0.15:
        (ta1, aa1), (ta2, aa2) = air_pts[0], air_pts[-1]
        rate_a = -(aa2 - aa1) / (ta2 - ta1) * 60.0
    if air_pts and gnd is not None and t_on - air_pts[-1][0] > 0.01:
        rate_b = (air_pts[-1][1] - gnd) / (t_on - air_pts[-1][0]) * 60.0
    if air_pts and gnd is not None and abs(air_pts[-1][1] - gnd) > 250.0 and sim_fpm is None:
        return None                      # skok wysokości (np. przestawienie samolotu po powtórce), to nie lądowanie
    alt_rates = [r for r in (rate_a, rate_b) if r is not None and r > 0.0]
    alt_fpm = sum(alt_rates) / len(alt_rates) if alt_rates else None
    cand_info = {"vs": vs_fpm, "lin": rate_a, "last_step": rate_b, "quad": est_fpm}
    cand_info = {k: (round(x, 1) if x is not None else None) for k, x in cand_info.items()}

    if sim_fpm is not None:
        value, source = sim_fpm, "sim"
    elif alt_fpm is not None:
        value, source = alt_fpm, "est"
    elif vs_fpm is not None:
        value, source = vs_fpm, "vs"
    elif est_fpm is not None:
        value, source = est_fpm, "est"
    else:
        return None
    if source != "sim" and value < 5.0:
        return None                      # praktycznie zerowe opadanie to drgania podwozia, nie lądowanie
    res = {"fpm": round(value), "fpm_f": round(value, 2), "source": source, "t": touch, "cand": cand_info}
    gs = [f["v"]["G_FORCE"] for f in frames
          if f["v"].get("G_FORCE") is not None and t_on - 0.1 <= f["t"] <= hi]
    if gs:
        res["g"] = round(max(gs), 2)
    if ground is not None:
        res.update(_landing_details([f for f in frames if f["t"] < t_end], touch, ground, value))
    return res


def overlay_lines(ld, lang=None, mark=True):
    """Teksty okienka po lądowaniu (układ jak w X-Plane 12): (linie, napis oceny, kolor oceny)."""
    T = OVERLAY_TEXT[lang or OVERLAY_LANG]
    src = ld.get("source")
    fpm_i = ld["fpm"]
    shown = f"{ld.get('fpm_f', fpm_i):.2f}" if src in ("sim", "test") else f"{fpm_i}"   # "vs" i "est": całkowite
    line1 = f"{T['vs']}: {'≈' if (src == 'est' and mark) else ''}{'-' if fpm_i else ''}{shown}FPM"
    if ld.get("g") is not None:
        line1 += f" / {ld['g']:.2f}{T['g']}"
    lines = [line1]
    if ld.get("flare") is not None:
        lines.append(T["flares"][ld["flare"]])
    parts = []
    if ld.get("nose") is not None:
        parts.append(f"{T['nose']}: {ld['nose']:.2f} {T['deg']}")
    if ld.get("float") is not None:
        parts.append(f"{T['float']}: {ld['float']:.2f} {T['secs']}")
    if parts:
        lines.append(" | ".join(parts))
    k = sum(fpm_i > lim for lim in VERDICT_LIMITS)
    return lines, T["verdicts"][k], VERDICT_COLORS[k]


def _hires_timer():
    """Windows domyślnie 'tyka' co ~15,6 ms; to ustawia 1 ms, żeby powtórka była równa."""
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


def dbg(msg):
    """Krótki dziennik diagnostyczny (Dokumenty\\MSFS Replay\\debug.txt) - pomaga znaleźć przyczynę, gdy coś nie działa."""
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = os.path.join(SAVE_DIR, "debug.txt")
        if os.path.exists(p) and os.path.getsize(p) > 200000:
            os.remove(p)
        with open(p, "a", encoding="utf-8") as f:
            f.write(datetime.now().strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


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
        self._sent = {}
        self.play_hz = 0.0
        self._pre = None
        self._pre_src = None
        self.landing = None   # wynik analyze_landing
        self.td_event = None  # ustawiane przy dotknięciu, odbiera je okno (nakładka)
        self.sim_lock = threading.RLock()   # tylko jeden wątek naraz rozmawia z SimConnect
        self._mon = None
        self.closing = False
        self.vs_mult = None            # mnożnik jednostek VERTICAL_SPEED -> fpm (rozpoznawany z danych)
        self.avail = {}                # które zmienne lądowania udostępnia biblioteka
        self._td_seq = 0
        self._rec_gen = 0
        self._quiet_until = 0.0        # tuż po powtórce (przestawienie samolotu) nie wykrywamy lądowań
        self._emit_lock = threading.Lock()
        self._last_emit_t = 0.0
        self.landing_log = self._read_log()

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)
        self.avail = {}
        for n in (TD_VAR, VS_VAR, "G_FORCE"):
            try:
                self.avail[n] = self.aq.find(n) is not None
            except Exception:
                self.avail[n] = False
        if self._mon is None:
            self._mon = threading.Thread(target=self._monitor_loop, daemon=True)
            self._mon.start()

    @staticmethod
    def _read_log():
        try:
            with open(LOG_PATH, encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, list) else []
        except Exception:
            return []

    def _calibrate(self, frames):
        m = _vs_scale(frames)
        if m:
            self.vs_mult = m

    def _emit_landing(self, res, raw=None, debug=None):
        """Zapisz dotknięcie do historii i zgłoś je oknu (nakładka na ekranie).
        raw = próbki z ostatnich sekund, zapisywane do pliku, żeby dało się sprawdzić dokładność."""
        with self._emit_lock:
            if time.perf_counter() - self._last_emit_t < 1.0:
                dbg("emit pominiety (duplikat w ciagu 1 s)")
                return
            self._last_emit_t = time.perf_counter()
            self._td_seq += 1
            res["id"] = self._td_seq
        dbg(f"emit id={self._td_seq} fpm={res.get('fpm')} zrodlo={res.get('source')}")
        self.landing = res
        self.td_event = dict(res)
        stamp = datetime.now()
        entry = dict(res)
        entry["when"] = stamp.strftime("%Y-%m-%d %H:%M:%S")
        entry["debug"] = dict(debug or {}, vs_mult=self.vs_mult, avail=self.avail)
        self.landing_log = (self.landing_log + [entry])[-100:]
        try:
            os.makedirs(SAVE_DIR, exist_ok=True)
            with open(LOG_PATH, "w", encoding="utf-8") as f:
                json.dump(self.landing_log, f)
            if raw:
                path = os.path.join(SAVE_DIR, stamp.strftime("landing_raw_%Y-%m-%d_%H-%M-%S.json"))
                t_end = raw[-1]["t"]
                with open(path, "w", encoding="utf-8") as f:
                    json.dump({"result": res, "debug": entry["debug"],
                               "frames": [x for x in raw if x["t"] >= t_end - 12.0]}, f)
                old = sorted(n for n in os.listdir(SAVE_DIR) if n.startswith("landing_raw_"))
                for n in old[:-5]:                  # zostaw 5 ostatnich
                    os.remove(os.path.join(SAVE_DIR, n))
        except Exception:
            pass

    def get(self, name):
        try:
            with self.sim_lock:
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
        self.landing = None
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self._rec_gen += 1
        self.thread = threading.Thread(target=self._record_loop, args=(self._rec_gen,), daemon=True)
        self.thread.start()

    def _record_loop(self, gen=0):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        td_pending = False
        air_t = None
        last_emit = 0.0
        last_t = None
        while self.state in ("armed", "recording") and gen == self._rec_gen:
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

            # Odczyt jednej zmiennej trwa kilkanaście ms (biblioteka nie znosi czytania równolegle - próba
            # zepsuła połączenie), więc czytamy po kolei i oszczędnie: pozycja (6) + znacznik "na ziemi" w każdej
            # próbce, a prędkość pionową i jedną "wolną" zmienną na zmianę (pionową zawsze, gdy samolot opada).
            cycle += 1
            t_loop = time.perf_counter()
            v = {}
            tp = ta = t_loop
            for n in POS_READ_ORDER:
                v[n] = self.get(n)
                if n == "PLANE_LONGITUDE":
                    tp = time.perf_counter()
                elif n == "PLANE_PITCH_DEGREES":
                    ta = time.perf_counter()
            og_val = self.get("SIM_ON_GROUND")
            if og_val is not None:
                v["SIM_ON_GROUND"] = og_val
            # dwie "dodatkowe" zmienne na próbkę: stery (lotki, wysokość, ster kierunku) i prędkość pionowa po kolei,
            # co 9. próbka zamiast nich - jedna z rzadkich (podwozie, klapy, prędkość)
            if cycle % 9 == 0:
                extra = [SLOW_CYCLE[(cycle // 9) % len(SLOW_CYCLE)]]
            else:
                extra = EXTRA_PAIRS[cycle % len(EXTRA_PAIRS)]
            for name in extra:
                val = self.get(name)
                if val is not None:
                    v[name] = val
                    slow[name] = val
            og_now = v.get("SIM_ON_GROUND")
            if og_now is not None:
                slow["SIM_ON_GROUND"] = og_now
            touch_now = False
            tn = time.perf_counter()
            if og_now is not None and not og_now:
                air_t = air_t or tn
                td_pending = True
            elif og_now:
                if td_pending and air_t is not None and tn - air_t > 0.4 and tn - last_emit > 1.0:
                    td_val = self.get(TD_VAR)
                    if td_val is not None:
                        v[TD_VAR] = td_val
                    g_val = self.get("G_FORCE")
                    if g_val is not None:
                        v["G_FORCE"] = g_val
                    touch_now = True
                    last_emit = tn
                if td_pending or air_t is not None:
                    td_pending = False
                air_t = None

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else t_loop
                self.frames.append({"t": tp - t0, "ta": ta - t0, "v": v})
                if touch_now:
                    self._calibrate(self.frames)
                    res = analyze_landing(self.frames, "last", self.vs_mult)
                    dbg(f"nagrywanie: dotkniecie, analiza={'OK' if res else 'BRAK'}")
                    if res:
                        self._emit_landing(res, raw=self.frames,
                                           debug={"td_raw": v.get(TD_VAR), "mode": "recording"})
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

    def _monitor_loop(self):
        """Wykrywa KAŻDE dotknięcie ziemi (także odbicia), nawet gdy nic nie nagrywamy
        (kilkanaście odczytów na sekundę), i zgłasza je przez _emit_landing."""
        buf = []
        air_since = None
        airborne = False
        post_t = None
        ground_ref = None       # wysokość, gdy ostatnio staliśmy na ziemi
        rise_max = 0.0          # jak wysoko nad ziemię się wzniosło od ostatniego kontaktu
        g_samples = []
        n = 0
        while not self.closing:
            if self.state != "idle" or not self.sm or time.perf_counter() < self._quiet_until:
                buf, air_since, airborne, post_t = [], None, False, None
                ground_ref, rise_max, g_samples = None, 0.0, []
                time.sleep(0.2)
                continue

            if post_t is not None:
                # tuż po dotknięciu czytamy tylko G (kilkadziesiąt razy na sekundę), żeby złapać szczyt
                g = self.get("G_FORCE")
                if g is not None:
                    g_samples.append(g)
                if time.perf_counter() - post_t >= 0.4:
                    if g_samples:
                        buf[-1]["v"]["G_FORCE"] = max(g_samples)
                    self._calibrate(buf)
                    res = analyze_landing(buf, "last", self.vs_mult)    # bieżące dotknięcie (wcześniejsze drgania pomijamy)
                    dbg(f"monitor: dotkniecie, analiza={'OK' if res else 'BRAK'}, probek={len(buf)}")
                    if res:
                        self._emit_landing(res, raw=buf,
                                           debug={"td_raw": buf[-1]["v"].get(TD_VAR), "mode": "monitor",
                                                  "g_n": len(g_samples)})
                    buf = []                       # następne dotknięcie liczymy od zera
                    airborne, post_t, air_since, g_samples = False, None, None, []
                time.sleep(0.003)
                continue

            vs = self.get(VS_VAR)                 # najpierw wartości z powietrza,
            alt = self.get("PLANE_ALTITUDE")
            n += 1
            pitch = self.get("PLANE_PITCH_DEGREES") if n % 2 == 0 else None
            og = self.get("SIM_ON_GROUND")        # a znacznik "na ziemi" na końcu
            now = time.perf_counter()
            if og is None or alt is None:
                if not getattr(self, "_warned_none", False):
                    self._warned_none = True
                    dbg(f"monitor: brak odczytu (og={og}, alt={alt})")
                time.sleep(0.1)
                continue
            v = {"SIM_ON_GROUND": og, "PLANE_ALTITUDE": alt}
            if pitch is not None:
                v["PLANE_PITCH_DEGREES"] = pitch
            if vs is not None:
                v[VS_VAR] = vs
            buf.append({"t": now, "v": v})
            while buf and now - buf[0]["t"] > 25.0:
                buf.pop(0)
            if not og:
                air_since = air_since or now
                if ground_ref is not None:
                    rise_max = max(rise_max, alt - ground_ref)
                # prawdziwy lot, a nie drgania podwozia: kilka klatek w powietrzu i uniesienie o min. 1,5 ft
                if now - air_since > 0.4 and (ground_ref is None or rise_max >= 1.5):
                    airborne = True
            else:
                if airborne:
                    tdv = self.get(TD_VAR)
                    if tdv is not None:
                        v[TD_VAR] = tdv
                    g = self.get("G_FORCE")
                    g_samples = [g] if g is not None else []
                    post_t = time.perf_counter()
                ground_ref, rise_max, air_since = alt, 0.0, None
            time.sleep(0.005)

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        if not self.landing:
            self.landing = analyze_landing(self.frames, "last", self.vs_mult)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                with self.sim_lock:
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
        self._sent = {}
        snap = {}
        for _ in range(4):                       # powtarzamy, gdyby któryś odczyt się nie udał
            for n in POS_VARS + RESTORE_VARS:
                if snap.get(n) is None:
                    snap[n] = self.get(n)
            if all(snap.get(n) is not None for n in POS_VARS):
                break
        self.snapshot = snap                      # gdzie stoi samolot teraz - tu wróci po powtórce
        dbg("powtorka: pozycja startowa zapamietana " + ("OK" if all(snap.get(n) is not None for n in POS_VARS) else "NIEKOMPLETNA"))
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

    def _put(self, name, val, eps):
        """Wyślij wartość tylko jeśli zmieniła się o więcej niż eps (mniej wywołań SimConnect)."""
        last = self._sent.get(name)
        if last is not None and abs(val - last) <= eps:
            return
        self._sent[name] = val
        self._set(name, val)

    def _set(self, name, val):
        try:
            with self.sim_lock:
                self.aq.set(name, val)
        except Exception:
            pass

    def _prepare(self):
        """Przygotuj dane do powtórki: kwaterniony i lekkie wygładzenie szumu odczytu.
        Zmienne są czytane jedna po drugiej (co kilkanaście ms), więc każda próbka ma
        drobny szum czasowy: ok. 0,3 m w pozycji i ok. 1 stopnia w orientacji. Przy ~10
        próbkach na sekundę to widać jako lekkie szarpanie."""
        fr = [f for f in self.frames if all(f["v"].get(k) is not None for k in POS_VARS)]
        ts = [f["t"] for f in fr]
        tsa = [f.get("ta", f["t"]) for f in fr]   # starsze nagrania nie mają osobnego czasu orientacji
        lat = [f["v"]["PLANE_LATITUDE"] for f in fr]
        lon = [f["v"]["PLANE_LONGITUDE"] for f in fr]
        alt = [f["v"]["PLANE_ALTITUDE"] for f in fr]
        qs = [euler_to_quat(f["v"]["PLANE_HEADING_DEGREES_TRUE"], f["v"]["PLANE_PITCH_DEGREES"],
                            f["v"]["PLANE_BANK_DEGREES"]) for f in fr]
        for i in range(1, len(qs)):
            qs[i] = _same_side(qs[i - 1], qs[i])
        for _ in range(DENOISE_PASSES if len(fr) >= 3 else 0):
            lat2, lon2, q2 = lat[:], lon[:], qs[:]
            for i in range(1, len(fr) - 1):
                lat2[i] = (lat[i - 1] + 2 * lat[i] + lat[i + 1]) / 4
                lon2[i] = (lon[i - 1] + 2 * lon[i] + lon[i + 1]) / 4
                q2[i] = slerp(slerp(qs[i - 1], qs[i + 1], 0.5), qs[i], 0.5)
            lat, lon, qs = lat2, lon2, q2   # wysokość zostaje bez zmian (ochrona przed ziemią)
        self._pre = (ts, tsa, lat, lon, alt, qs)
        self._pre_src = (id(self.frames), len(self.frames))

    @staticmethod
    def _bracket(ts, t):
        n = len(ts)
        lo = min(max(bisect.bisect_right(ts, t) - 1, 0), n - 2)
        hi = lo + 1
        k = min(max((t - ts[lo]) / ((ts[hi] - ts[lo]) or 1e-6), 0.0), 1.0)
        return (max(lo - 1, 0), lo, hi, min(hi + 1, n - 1)), k

    def _apply(self, t):
        if self._pre_src != (id(self.frames), len(self.frames)):
            self._prepare()
        ts, tsa, lat, lon, alt, qs = self._pre
        if len(ts) < 2:
            return

        # pozycja: gładka krzywa; wysokość z ograniczeniem przestrzelenia (nie schodzi pod ziemię)
        idx, _ = self._bracket(ts, t)
        t4 = [ts[j] for j in idx]
        self._set("PLANE_LATITUDE", hermite(t4, [lat[j] for j in idx], t))
        self._set("PLANE_LONGITUDE", hermite(t4, [lon[j] for j in idx], t))
        alt_now = hermite(t4, [alt[j] for j in idx], t, clamp=0.15)
        self._set("PLANE_ALTITUDE", alt_now)

        # orientacja: kwaterniony + squad (najkrótszy obrót i płynna prędkość obrotu)
        idx, k = self._bracket(tsa, t)
        psi, theta, phi = quat_to_euler(squad(qs[idx[0]], qs[idx[1]], qs[idx[2]], qs[idx[3]], k))
        self._set("PLANE_HEADING_DEGREES_TRUE", psi)
        self._set("PLANE_PITCH_DEGREES", theta)
        self._set("PLANE_BANK_DEGREES", phi)

        # stery i podwozie zmieniają się rzadko: wysyłamy tylko gdy się zmienią
        for name in SMOOTH_EXTRA:
            val = self.sample(name, t)
            if val is not None:
                self._put(name, val, 0.01)
        for name in STEP_EXTRA:
            val = self.sample(name, t, step=True)
            if val is not None:
                self._put(name, val, 0.5)
        self.tel = (alt_now, self.sample("AIRSPEED_INDICATED", t, step=True))

    def _play_loop(self):
        self._freeze(True)
        period = 1.0 / PLAY_HZ
        last = time.perf_counter()
        next_t = last
        cnt, hz_t0 = 0, last
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break

            # pomiar: ile razy na sekundę naprawdę ustawiamy samolot
            cnt += 1
            if now - hz_t0 >= 1.0:
                self.play_hz = cnt / (now - hz_t0)
                cnt, hz_t0 = 0, now

            # równe tempo: śpimy prawie do końca, resztę (<1,5 ms) czekamy aktywnie
            next_t += period
            delay = next_t - time.perf_counter()
            if delay < -0.1:          # zostaliśmy w tyle: nie nadrabiaj lawiną klatek
                next_t = time.perf_counter()
            elif delay > 0.0015:
                time.sleep(delay - 0.0015)
            while time.perf_counter() < next_t:
                pass
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot dokładnie tam, gdzie stał przed jej startem, i odmroź fizykę."""
        snap = self.snapshot
        if snap:
            # jedno ustawienie bywa gubione, więc powtarzamy je przez chwilę, gdy fizyka jest jeszcze zamrożona
            for _ in range(15):
                for n in POS_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
        self._freeze(False)
        if snap:
            for _ in range(8):                    # i oddajemy prędkości, żeby samolot nie ruszył z miejsca
                for n in RESTORE_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
            dbg("powtorka: samolot przywrocony na pozycje startowa")
        self._quiet_until = time.perf_counter() + 4.0
        self.state = "idle"

    def stop(self):
        self.state = "idle"
        th = self.thread
        if th and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "landing": self.landing, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        self.frames = data["frames"]
        self.landing = data.get("landing") or analyze_landing(self.frames)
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
GRADE_COLORS = {"good": "#34d399", "fine": "#38bdf8", "warn": "#fbbf24", "bad": "#f87171"}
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


class LandingOverlay(tk.Toplevel):
    """Okienko po KAŻDYM dotknięciu ziemi, na środku ekranu, w dwóch stylach:
    "xp12" (jak w X-Plane 12: szaro-niebieskie, lekko przezroczyste tło i wyraźny tekst) oraz
    "modern" (ciemna karta z kolorowym akcentem). Znika samo.
    Styl XP12 to dwa okna jedno nad drugim: dolne daje półprzezroczyste tło, górne ma tylko tekst
    (jego tło jest "przezroczystym kolorem"), dzięki czemu tekst nie blaknie razem z tłem.
    Działa nad grą w trybie okno / okno bez ramki; w prawdziwym pełnym ekranie Windows
    może je zasłonić."""
    SHOW_MS = 8000
    SLATE = "#7a8794"
    SHADE_ALPHA = 0.88      # przezroczystość całego okna w stylu XP12 (1.0 = pełne)

    def __init__(self, parent):
        super().__init__(parent)
        self.withdraw()
        self.overrideredirect(True)
        self.shade = self          # (jedno okno: tło i tekst razem, bez migania)
        sc = OVERLAY_SCALE
        f = lambda size, *extra: (FONT, max(8, round(size * sc)), *extra)

        # --- styl XP12 ---
        self.xp = tk.Frame(self, bg=self.SLATE)
        self.body = tk.Label(self.xp, bg=self.SLATE, fg="#ffffff", justify="center",
                             font=("Arial", max(8, round(11 * sc))))
        self.body.pack(padx=int(26 * sc), pady=(int(12 * sc), 0))
        self.verdict = tk.Label(self.xp, bg=self.SLATE, fg="#ffff00",
                                font=("Arial", max(8, round(12 * sc)), "bold"))
        self.verdict.pack(padx=int(26 * sc), pady=(int(14 * sc), int(12 * sc)))

        # --- styl nowoczesny ---
        self.mod = tk.Frame(self, bg=BG)
        self.m_bar = tk.Frame(self.mod, bg=ACCENT, height=6)
        self.m_bar.pack(fill="x")
        inner = tk.Frame(self.mod, bg=BG)
        inner.pack(padx=int(36 * sc), pady=(int(14 * sc), int(16 * sc)))
        self.m_title = tk.Label(inner, bg=BG, fg=MUTED, font=f(9, "bold"))
        self.m_title.pack()
        row = tk.Frame(inner, bg=BG)
        row.pack()
        self.m_num = tk.Label(row, bg=BG, fg=TEXT, font=(MONO, max(12, round(54 * sc)), "bold"))
        self.m_num.pack(side="left")
        tk.Label(row, text=" fpm", bg=BG, fg=MUTED, font=f(16)).pack(side="left", pady=(int(24 * sc), 0))
        self.m_grade = tk.Label(inner, bg=BG, fg=TEXT, font=f(20, "bold"))
        self.m_grade.pack()
        self.m_flare = tk.Label(inner, bg=BG, fg=SOFT, font=f(10))
        self.m_flare.pack(pady=(2, 0))
        tk.Frame(inner, bg=BORDER, height=1).pack(fill="x", pady=int(12 * sc))
        stats = tk.Frame(inner, bg=BG)
        stats.pack()
        self.m_vals, self.m_caps = [], []
        for c in range(3):
            col = tk.Frame(stats, bg=BG)
            col.grid(row=0, column=c, padx=int(16 * sc))
            v = tk.Label(col, bg=BG, fg=TEXT, font=(MONO, max(9, round(15 * sc))))
            v.pack()
            cap = tk.Label(col, bg=BG, fg=MUTED, font=f(8, "bold"))
            cap.pack()
            self.m_vals.append(v)
            self.m_caps.append(cap)
        self.m_note = tk.Label(inner, bg=BG, fg=MUTED, font=f(8))
        self.m_note.pack(pady=(int(10 * sc), 0))

        self._timers = []
        self._keep_timer = None
        self._blink_timer = None
        self._blinking = False
        self._v_color = "#ffff00"
        self._styled = False
        self._visible = False
        self._shade_on = False
        self._top = self.SHADE_ALPHA
        self._shade_top = self.SHADE_ALPHA

    # ---------- okna Windows ----------
    def _wins(self):
        return (self,)

    def _no_focus(self):
        """Okna nie zabierają fokusu grze i nie reagują na kliknięcia (Windows)."""
        if self._styled:
            return
        self._styled = True
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in (self,):
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                style = u.GetWindowLongW(hwnd, -20)
                u.SetWindowLongW(hwnd, -20, style | 0x08000000 | 0x00000080 | 0x00000020)
        except Exception:
            pass

    def _topmost(self):
        """Gra potrafi przykryć okno; przywracamy je na wierzch bez zabierania fokusu (bez migania)."""
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in self._wins():
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                u.SetWindowPos(hwnd, -1, 0, 0, 0, 0, 0x0013)   # TOPMOST | NOMOVE | NOSIZE | NOACTIVATE
        except Exception:
            try:
                for win in self._wins():
                    win.lift()
            except Exception:
                pass

    def _keep(self):
        if not self._visible:
            return
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self._keep_timer = self.after(1000, self._keep)

    def _set_alpha(self, k):
        try:
            self.attributes("-alpha", min(1.0, max(0.0, self._top * k)))
        except tk.TclError:
            pass

    # ---------- treść ----------
    def _fill_xp(self, ld):
        lines, verdict, color = overlay_lines(ld, OVERLAY_LANG, mark=False)
        self.body.config(text="\n".join(lines))
        self.verdict.config(text=verdict, fg=color)
        self._v_color = color

    def _blink(self, on=True):
        """Napis oceny (np. BUTTER!) miga jak w X-Plane 12: na zmianę kolor oceny i kolor tła."""
        if not self._visible or not self._blinking:
            return
        try:
            self.verdict.config(fg=self._v_color if on else self.SLATE)
        except tk.TclError:
            return
        self._blink_timer = self.after(BLINK_MS, lambda: self._blink(not on))

    def _fill_modern(self, ld):
        T = OVERLAY_TEXT[MODERN_LANG]
        fpm = ld["fpm"]
        src = ld.get("source")
        _, ckey = landing_grade(fpm)
        col = GRADE_COLORS[ckey]
        shown = f"{ld.get('fpm_f', fpm):.2f}" if src in ("sim", "test") else f"{fpm}"
        self.m_num.config(text=f"{'≈' if src == 'est' else ''}{'−' if fpm else ''}{shown}", fg=col)
        _, verdict, _ = overlay_lines(ld, MODERN_LANG)
        self.m_grade.config(text=verdict, fg=col)
        self.m_bar.config(bg=col)
        self.m_title.config(text=T["title"])
        self.m_flare.config(text=T["flares"][ld["flare"]] if ld.get("flare") is not None else " ")
        g, nose, fl = ld.get("g"), ld.get("nose"), ld.get("float")
        vals = [f"{g:.2f}" if g is not None else "—",
                f"{nose:+.1f}°/s" if nose is not None else "—",
                f"{fl:.1f} s" if fl is not None else "—"]
        for v, cap, text, name in zip(self.m_vals, self.m_caps, vals, T["stats"]):
            v.config(text=text)
            cap.config(text=name)
        self.m_note.config(text=T["src"].get(src, " ") or " ")

    # ---------- pokazywanie ----------
    def show(self, ld, style="xp12"):
        for t in self._timers:
            try:
                self.after_cancel(t)
            except Exception:
                pass
        self._timers = []
        self.xp.pack_forget()
        self.mod.pack_forget()
        if style == "xp12":
            self.configure(bg=self.SLATE)
            self._fill_xp(ld)
            self.xp.pack()
            self._top = self.SHADE_ALPHA
        else:
            self.configure(bg=BG)
            self._fill_modern(ld)
            self.mod.pack()
            self._top = 0.96
        self.update_idletasks()
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        x = (self.winfo_screenwidth() - w) // 2
        y = (self.winfo_screenheight() - h) // 2
        self.geometry(f"{w}x{h}+{x}+{y}")
        self._set_alpha(1.0)                   # od razu widoczne, bez wygaszania i zapalania (to powodowało miganie)
        self.deiconify()
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self.lift()
        self._no_focus()
        self._topmost()
        self._visible = True
        if self._blink_timer:
            try:
                self.after_cancel(self._blink_timer)
            except Exception:
                pass
        self._blink_timer = None
        self._blinking = (style == "xp12" and BLINK_ENABLED)
        if self._blinking:
            self._blink(True)
        if self._keep_timer:
            try:
                self.after_cancel(self._keep_timer)
            except Exception:
                pass
        self._keep_timer = self.after(1000, self._keep)
        self._timers.append(self.after(self.SHOW_MS - 700, lambda: self._fade(1.0)))

    def _fade(self, k):
        k -= 0.14
        self._blinking = False
        try:
            self.verdict.config(fg=self._v_color)
        except tk.TclError:
            pass
        if k <= 0.0:
            self._visible = False
            self.withdraw()
            return
        self._set_alpha(k)
        self._timers.append(self.after(50, lambda: self._fade(k)))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        _hires_timer()
        self.title(f"MSFS Replay  v{VERSION}")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.overlay = LandingOverlay(self)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.files = []
        self.speed_labels = {}
        self.overlay_style = "xp12"
        self._last_td_id = None
        self.style_labels = {}
        self.list_mode = "flights"
        self.tab_labels = {}
        self._connecting = False
        self._last_try = 0.0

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
        for c in range(3):
            tiles.columnconfigure(c, weight=1, uniform="t")
        self.alt_val, _ = self._tile(tiles, 0, "WYSOKOŚĆ", "ft")
        self.spd_val, _ = self._tile(tiles, 1, "PRĘDKOŚĆ", "kt")
        self.ldg_val, self.ldg_sub = self._tile(tiles, 2, "LĄDOWANIE", "fpm")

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

        # ----- opcje -----
        self.auto = tk.BooleanVar(value=True)
        self.show_overlay = tk.BooleanVar(value=True)
        for text, var, pady in (("Auto: nagrywaj od startu do lądowania", self.auto, (0, 0)),
                                ("Pokaż lądowanie na środku ekranu", self.show_overlay, (0, 10))):
            tk.Checkbutton(box, text=text, variable=var, bg=BG, fg=SOFT, activebackground=BG,
                           activeforeground=TEXT, selectcolor=CARD, font=(FONT, 9), bd=0,
                           highlightthickness=0).pack(pady=pady)
        srow = tk.Frame(box, bg=BG)
        srow.pack(pady=(0, 10))
        tk.Label(srow, text="Styl napisu:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(0, 6))
        for key, label in (("xp12", "X-Plane 12"), ("modern", "Nowoczesny")):
            lb = tk.Label(srow, text=label, font=(FONT, 9), padx=10, pady=3, cursor="hand2",
                          highlightthickness=1, bd=0)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, k=key: self.set_style(k))
            self.style_labels[key] = lb
        self.set_style("xp12")

        # ----- lista lotów -----
        tabs = tk.Frame(box, bg=BG)
        tabs.pack(fill="x", pady=(0, 4))
        for key, label in (("flights", "ZAPISANE LOTY"), ("landings", "HISTORIA LĄDOWAŃ")):
            lb = tk.Label(tabs, text=label, font=(FONT, 8, "bold"), cursor="hand2", padx=2)
            lb.pack(side="left", padx=(0, 14))
            lb.bind("<Button-1>", lambda e, k=key: self.set_tab(k))
            self.tab_labels[key] = lb
        self.diag = tk.Label(tabs, text="", bg=BG, fg=MUTED, font=(FONT, 8))
        self.diag.pack(side="right")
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
        for ckey, color in GRADE_COLORS.items():
            self.tree.tag_configure(ckey, foreground=color)
        self.set_tab("flights", refresh=False)

        bot = tk.Frame(box, bg=BG)
        bot.pack()
        for text, cmd in (("Zapisz jako…", self.on_save), ("Wczytaj…", self.on_load),
                           ("Test ekranu", self.on_test_overlay)):
            tk.Button(bot, text=text, command=cmd, relief="flat", bd=0, bg=BTN, fg=TEXT,
                      activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                      font=(FONT, 9), padx=12, pady=6).pack(side="left", padx=3)

        self.refresh_list()
        self.tick()
        self._poll_overlay()
        self.update_idletasks()
        h = min(self.winfo_reqheight(), self.winfo_screenheight() - 90)
        self.geometry(f"420x{h}")

    def _tile(self, parent, col, title, unit):
        f = card(parent)
        pad = {0: (0, 4), 1: (4, 4), 2: (4, 0)}[col]
        f.grid(row=0, column=col, sticky="nsew", padx=pad)
        tk.Label(f, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=12, pady=(10, 0))
        line = tk.Frame(f, bg=CARD)
        line.pack(anchor="w", padx=12)
        val = tk.Label(line, text="—", bg=CARD, fg=TEXT, font=(MONO, 18))
        val.pack(side="left")
        tk.Label(line, text=" " + unit, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", pady=(6, 0))
        sub = tk.Label(f, text=" ", bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        sub.pack(anchor="w", padx=12, pady=(0, 8))
        return val, sub

    # ---------- lista lotów / historia lądowań ----------
    def set_style(self, key):
        self.overlay_style = key
        for k, lb in self.style_labels.items():
            if k == key:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT_BORDER,
                          highlightcolor=ACCENT_BORDER)
            else:
                lb.config(bg=BG, fg=SOFT, highlightbackground=BTN_BORDER, highlightcolor=BTN_BORDER)

    def set_tab(self, mode, refresh=True):
        self.list_mode = mode
        for k, lb in self.tab_labels.items():
            lb.config(bg=BG, fg=ACCENT if k == mode else MUTED)
        if refresh:
            self.refresh_list()

    def refresh_list(self):
        self.tree.delete(*self.tree.get_children())
        self.files = []
        if self.list_mode == "landings":
            for i, e in enumerate(reversed(self.r.landing_log)):
                when = e.get("when", "")
                try:
                    d = datetime.strptime(when, "%Y-%m-%d %H:%M:%S")
                    stamp = d.strftime("%d.%m  %H:%M")
                except ValueError:
                    stamp = when
                _, ckey = landing_grade(e.get("fpm", 0))
                verdict = overlay_lines(e, MODERN_LANG)[1]
                approx = "\u2248" if e.get("source") == "est" else ""
                self.tree.insert("", "end", iid=str(i), tags=(ckey,),
                                 values=(f"{stamp}   {verdict}", f"{approx}{e.get('fpm', 0)} fpm"))
            return
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json") or n == os.path.basename(LOG_PATH):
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
        if self.list_mode != "flights":
            return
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

    def _bg_connect(self):
        try:
            self.r.connect()
        except Exception:
            pass
        finally:
            self._connecting = False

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

    def on_test_overlay(self):
        self.overlay.show({"fpm": 81, "fpm_f": 81.37, "source": "test", "g": 0.97,
                           "nose": -2.07, "float": 11.53, "flare": 3}, self.overlay_style)

    def on_close(self):
        self.r.closing = True
        try:
            self.r.stop()
        finally:
            self.destroy()

    # ---------- odświeżanie ----------
    def _poll_overlay(self):
        """Osobna pętla tylko dla nakładki - działa niezależnie od reszty okna, więc błąd gdzie indziej jej nie zatrzyma."""
        try:
            r = self.r
            ev = r.td_event
            if ev:
                r.td_event = None
                if ev.get("id") != self._last_td_id:          # to samo dotknięcie pokazujemy tylko raz
                    self._last_td_id = ev.get("id")
                    dbg(f"nakladka: pokazuje id={ev.get('id')} fpm={ev.get('fpm')}")
                    if self.show_overlay.get():
                        self.overlay.show(ev, self.overlay_style)
                if self.list_mode == "landings":
                    self.refresh_list()
        except Exception as e:
            import traceback
            dbg("BLAD nakladki: " + traceback.format_exc())
        finally:
            try:
                self.after(80, self._poll_overlay)
            except Exception:
                pass

    def tick(self):
        try:
            self._tick_body()
        except Exception:
            import traceback
            dbg("BLAD tick: " + traceback.format_exc())
        finally:
            try:
                self.after(100, self.tick)
            except Exception:
                pass

    def _tick_body(self):
        r = self.r
        if not r.sm and not self._connecting and time.time() - self._last_try > 3.0:
            self._last_try = time.time()          # sam próbuj połączyć się z MSFS co 3 s
            self._connecting = True
            threading.Thread(target=self._bg_connect, daemon=True).start()
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            msg = f"Lot zapisany ({fmt(r.duration())})."
            if r.landing:
                gname, _ = landing_grade(r.landing["fpm"])
                approx = "≈" if r.landing["source"] == "est" else ""
                msg += f"\nLądowanie: {approx}{r.landing['fpm']} fpm, {gname}."
            if messagebox.askyesno("Lądowanie", msg + "\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm and r.avail:
            ok = lambda n: "\u2713" if r.avail.get(n) else "\u2717"
            self.diag.config(text=f"v{VERSION}  odczyty: dotknięcie {ok(TD_VAR)}  pion {ok(VS_VAR)}  G {ok('G_FORCE')}")
        else:
            self.diag.config(text=f"v{VERSION}")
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
            label, color, big, sub = "\u25B6  POWTÓRKA", ACCENT, fmt(r.pos), f"z {fmt(dur)}   \u00B7   {r.play_hz:.0f} aktualizacji / s"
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

        ld = r.landing
        if ld and r.state not in ("armed", "recording"):
            gname, ckey = landing_grade(ld["fpm"])
            col = GRADE_COLORS[ckey]
            approx = "\u2248" if ld["source"] == "est" else ""
            self.ldg_val.config(text=f"{approx}{ld['fpm']}", fg=col)
            self.ldg_sub.config(text=gname, fg=col)
        else:
            self.ldg_val.config(text="—", fg=TEXT)
            self.ldg_sub.config(text=" ")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))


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

RATE_HZ = 30      # tempo pętli czekania na start
DENOISE_PASSES = 1  # ile razy wygładzić szum odczytu (pozycja pozioma i orientacja); 0 = wyłączone
PLAY_HZ = 60      # ile razy na sekundę ustawiamy samolot podczas powtórki
SAVE_DIR = os.path.join(os.path.expanduser("~"), "Documents", "MSFS Replay")
LOG_PATH = os.path.join(SAVE_DIR, "landings.json")   # historia lądowań (ostatnie 100)

POS_VARS = [
    "PLANE_LATITUDE",
    "PLANE_LONGITUDE",
    "PLANE_ALTITUDE",
    "PLANE_PITCH_DEGREES",
    "PLANE_BANK_DEGREES",
    "PLANE_HEADING_DEGREES_TRUE",
]
RESTORE_VARS = ["VELOCITY_BODY_X", "VELOCITY_BODY_Y", "VELOCITY_BODY_Z"]
SMOOTH_EXTRA = ["AILERON_POSITION", "ELEVATOR_POSITION", "RUDDER_POSITION"]
STEP_EXTRA = ["GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT"]
TEL_VARS = ["AIRSPEED_INDICATED"]  # tylko do wyświetlania
ALL_VARS = POS_VARS + SMOOTH_EXTRA + STEP_EXTRA + TEL_VARS
POS_READ_ORDER = ["PLANE_LATITUDE", "PLANE_LONGITUDE", "PLANE_ALTITUDE",
                  "PLANE_HEADING_DEGREES_TRUE", "PLANE_PITCH_DEGREES", "PLANE_BANK_DEGREES"]
# Odczyt jednej zmiennej z biblioteki SimConnect trwa ok. 15-20 ms, więc w każdej
# próbce czytamy tylko pozę (6 zmiennych), a resztę po jednej na próbkę, na zmianę.
SLOW_CYCLE = ["GROUND_VELOCITY", "GEAR_HANDLE_POSITION", "FLAPS_HANDLE_PERCENT", "AIRSPEED_INDICATED"]
EXTRA_PAIRS = [["AILERON_POSITION", "ELEVATOR_POSITION"], ["RUDDER_POSITION", "VERTICAL_SPEED"]]
FREEZE_EVENTS = [
    "FREEZE_LATITUDE_LONGITUDE_SET",
    "FREEZE_ALTITUDE_SET",
    "FREEZE_ATTITUDE_SET",
]


# ---------- interpolacja ----------
def hermite(ts, ys, t, clamp=None):
    """Gładka krzywa (ciągła prędkość) przez cztery kolejne próbki; t leży między 2. a 3.
    clamp: np. 0.15 = wynik może wyjść poza wartości dwóch środkowych próbek najwyżej
    o 15% ich różnicy. Dla wysokości chroni przed zejściem pod ziemię."""
    h = (ts[2] - ts[1]) or 1e-6
    m1 = (ys[2] - ys[0]) / (ts[2] - ts[0]) if ts[2] > ts[0] else (ys[2] - ys[1]) / h
    m2 = (ys[3] - ys[1]) / (ts[3] - ts[1]) if ts[3] > ts[1] else (ys[2] - ys[1]) / h
    u = min(max((t - ts[1]) / h, 0.0), 1.0)
    val = ((2 * u**3 - 3 * u**2 + 1) * ys[1] + (u**3 - 2 * u**2 + u) * h * m1
           + (-2 * u**3 + 3 * u**2) * ys[2] + (u**3 - u**2) * h * m2)
    if clamp is not None:
        slack = clamp * abs(ys[2] - ys[1])
        val = min(max(val, min(ys[1], ys[2]) - slack), max(ys[1], ys[2]) + slack)
    return val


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


def q_mul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def q_conj(a):
    return (a[0], -a[1], -a[2], -a[3])


def q_log(q):
    w, x, y, z = q
    v = math.sqrt(x * x + y * y + z * z)
    if v < 1e-9:
        return (0.0, 0.0, 0.0)
    k = math.atan2(v, w) / v
    return (x * k, y * k, z * k)


def q_exp(v):
    x, y, z = v
    th = math.sqrt(x * x + y * y + z * z)
    if th < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    k = math.sin(th) / th
    return (math.cos(th), x * k, y * k, z * k)


def _same_side(ref, q):
    return q if sum(a * b for a, b in zip(ref, q)) >= 0 else tuple(-c for c in q)


def _squad_inner(qp, q, qn):
    qi = q_conj(q)
    a, b = q_log(q_mul(qi, qn)), q_log(q_mul(qi, qp))
    return q_mul(q, q_exp(tuple(-(x + y) / 4 for x, y in zip(a, b))))


def squad(q0, q1, q2, q3, t):
    """Gładka (ciągła prędkość obrotu) interpolacja orientacji między q1 a q2."""
    q0, q2 = _same_side(q1, q0), _same_side(q1, q2)
    q3 = _same_side(q2, q3)
    s1, s2 = _squad_inner(q0, q1, q2), _squad_inner(q1, q2, q3)
    return slerp(slerp(q1, q2, t), slerp(s1, s2, t), 2 * t * (1 - t))


TD_VAR = "PLANE_TOUCHDOWN_NORMAL_VELOCITY"   # zmienna MSFS: prędkość pionowa przy dotknięciu (ft/s)
VS_VAR = "VERTICAL_SPEED"                    # prędkość pionowa z symulatora (jednostkę rozpoznajemy sami)

# (górna granica fpm, nazwa, klucz koloru)
LANDING_GRADES = [
    (100, "Idealnie", "good"),
    (200, "Gładko", "good"),
    (300, "Dobrze", "fine"),
    (450, "Twardo", "warn"),
    (650, "Bardzo twardo", "bad"),
    (10**9, "Uderzenie", "bad"),
]


def landing_grade(fpm):
    for limit, name, color in LANDING_GRADES:
        if fpm <= limit:
            return name, color
    return LANDING_GRADES[-1][1], LANDING_GRADES[-1][2]


FLOAT_FT = 10.0   # "unoszenie": czas spędzony niżej niż tyle stóp nad miejscem dotknięcia
OVERLAY_LANG = "en"   # język okienka w stylu X-Plane 12: "en" (jak w grze) albo "pl"
MODERN_LANG = "pl"    # język okienka w stylu nowoczesnym
VERSION = "11"
BLINK_ENABLED = True  # napis oceny (BUTTER! itd.) miga jak w X-Plane 12
BLINK_MS = 450        # co ile ms napis oceny gaśnie / zapala się
OVERLAY_SCALE = 1.0   # wielkość napisu na ekranie (np. 1.4 = większy)

OVERLAY_TEXT = {
    "en": {"vs": "Vertical Speed", "nose": "Nose", "float": "Float", "deg": "deg/sec", "secs": "secs",
           "g": "G",
           "flares": ["No flare", "Weak flare", "Good flare", "Very good flare", "Perfect flare"],
           "verdicts": ["BUTTER!", "VERY GOOD LANDING!", "GREAT LANDING!", "GOOD LANDING", "ACCEPTABLE",
                 "HARD LANDING!", "VERY HARD LANDING!", "WASTED!"],
           "title": "LANDING", "stats": ["G-FORCE", "NOSE", "FLOAT"],
           "src": {"sim": "exact reading from the simulator", "vs": "vertical speed from the simulator",
                   "est": "estimated from altitude (error about 50 fpm)", "test": "preview"}},
    "pl": {"vs": "Prędkość pionowa", "nose": "Nos", "float": "Unoszenie", "deg": "°/s", "secs": "s",
           "g": " G",
           "flares": ["Brak wyrównania", "Słabe wyrównanie", "Dobre wyrównanie",
                      "Bardzo dobre wyrównanie", "Idealne wyrównanie"],
           "verdicts": ["MASŁO!", "BARDZO DOBRE LĄDOWANIE!", "ŚWIETNE LĄDOWANIE!", "DOBRE LĄDOWANIE",
                 "AKCEPTOWALNE", "TWARDE LĄDOWANIE!", "BARDZO TWARDE LĄDOWANIE!", "ROZBITY!"],
           "title": "LĄDOWANIE", "stats": ["PRZECIĄŻENIE", "NOS", "UNOSZENIE"],
           "src": {"sim": "dokładny odczyt z symulatora", "vs": "prędkość pionowa z symulatora",
                   "est": "szacunek z wysokości (błąd ok. 50 fpm)", "test": "podgląd"}},
}
VERDICT_LIMITS = [100, 150, 200, 250, 300, 450, 650]  # fpm: do 100 = pierwszy napis itd.
VERDICT_COLORS = ["#ffff00", "#3ddc5a", "#ffff00", "#ffffff", "#ffffff", "#ffa500", "#ff7a30", "#ff4040"]
FLARE_LIMITS = [0.15, 0.40, 0.65, 0.85]               # o ile zmniejszyło się opadanie przed dotknięciem


def _landing_details(frames, T, ground, fpm):
    """Unoszenie, zmiana nosa i jakość wyrównania, liczone z nagrania/bufora."""
    out = {}
    alts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and T - 25.0 <= f["t"] <= T]
    if len(alts) >= 2:
        t_f = next((t for t, a in reversed(alts) if a - ground > FLOAT_FT), None)
        out["float"] = round(T - (t_f if t_f is not None else alts[0][0]), 2)
    pitch = [(f["t"], -math.degrees(f["v"]["PLANE_PITCH_DEGREES"])) for f in frames
             if f["v"].get("PLANE_PITCH_DEGREES") is not None and T - 0.5 <= f["t"] <= T]
    if len(pitch) >= 2:                                   # stopnie/s, dodatnie = nos w górę
        (t1, p1), (t2, p2) = pitch[0], pitch[-1]
        out["nose"] = round((p2 - p1) / ((t2 - t1) or 1e-6), 2)
    # wyrównanie: opadanie tuż przed wyrównaniem (15-55 ft nad miejscem dotknięcia) kontra opadanie przy dotknięciu
    band = []
    for t, a in reversed(alts):
        h = a - ground
        if h > 55.0:
            break
        if h >= 15.0:
            band.append((t, a))
    band.reverse()
    if len(band) >= 2 and band[-1][0] - band[0][0] >= 0.3:
        ref = (band[0][1] - band[-1][1]) / (band[-1][0] - band[0][0]) * 60.0
        if ref >= 150.0:
            out["flare"] = sum(1.0 - fpm / ref >= lim for lim in FLARE_LIMITS)
    if "flare" not in out:     # brak danych z podejścia: oceń wyrównanie po samej prędkości dotknięcia
        out["flare"] = 4 if fpm <= 60 else 3 if fpm <= 120 else 2 if fpm <= 200 else 1 if fpm <= 350 else 0
    return out


def _quad_rate(pts, ground, min_h=0.3):
    """Opadanie (fpm) w ostatniej próbce w powietrzu: parabola dopasowana do ostatnich 1,5 s wysokości.
    Na modelu lądowania daje błąd rzędu 5 fpm (prosta różnica dwóch próbek ok. 10 fpm)."""
    air = [(t, a - ground) for t, a in pts if a - ground > min_h]
    if not air:
        return None
    t_last = air[-1][0]
    air = [(t - t_last, h) for t, h in air if t_last - t <= 1.5]
    if len(air) < 4:
        return None
    n = len(air)
    sx = sum(x for x, _ in air)
    sx2 = sum(x * x for x, _ in air)
    sx3 = sum(x ** 3 for x, _ in air)
    sx4 = sum(x ** 4 for x, _ in air)
    sy = sum(y for _, y in air)
    sxy = sum(x * y for x, y in air)
    sx2y = sum(x * x * y for x, y in air)
    # równania normalne dla y = c0 + c1*x + c2*x^2, rozwiązane regułą Cramera
    A = [[n, sx, sx2], [sx, sx2, sx3], [sx2, sx3, sx4]]
    b = [sy, sxy, sx2y]

    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    d = det(A)
    if abs(d) < 1e-12:
        return None
    c1_mat = [[A[0][0], b[0], A[0][2]], [A[1][0], b[1], A[1][2]], [A[2][0], b[2], A[2][2]]]
    c1 = det(c1_mat) / d                         # ft/s w ostatniej próbce (ujemne = opadanie)
    return max(0.0, -c1 * 60.0)


def _vs_scale(frames):
    """Biblioteka nie mówi pewnie, w jakich jednostkach jest VERTICAL_SPEED, więc porównujemy ją
    z pochodną wysokości i dobieramy mnożnik do fpm (1 = fpm, 60 = ft/s, 196,85 = m/s)."""
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"], f["v"][VS_VAR]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get(VS_VAR) is not None]
    ratios = []
    for i in range(1, len(pts) - 1):
        dt = pts[i + 1][0] - pts[i - 1][0]
        if dt <= 0:
            continue
        rate = (pts[i + 1][1] - pts[i - 1][1]) / dt * 60.0          # fpm z wysokości
        if abs(rate) >= 120.0 and abs(pts[i][2]) > 1e-6:
            ratios.append(pts[i][2] / rate)
    if len(ratios) < 5:
        return None
    ratios.sort()
    k = ratios[len(ratios) // 2]
    for target in (1.0, 1.0 / 60.0, 0.00508):
        if 0.75 * target <= k <= 1.33 * target:
            return 1.0 / target
    return None


def analyze_landing(frames, which="first", vs_mult=None):
    """Wyznacz parametry lądowania (which: "first" = pierwsze dotknięcie, "last" = ostatnie) z nagrania
    lub bufora. Prędkość opadania, od najdokładniejszej: (1) odczyt dotknięcia z symulatora, (2) ostatnia
    prędkość pionowa z symulatora tuż przed dotknięciem, (3) szacunek z wysokości.
    Zwraca słownik: fpm, fpm_f, source ("sim" | "vs" | "est"), t, oraz g, nose, float, flare
    (gdy da się policzyć), albo None, gdy nie było lądowania."""
    trans, air, t_air = [], False, None                 # przejścia powietrze -> ziemia: (t_air, t_on)
    for f in frames:
        og = f["v"].get("SIM_ON_GROUND")
        if og is None:
            continue
        if not og:
            air, t_air = True, f["t"]
        elif air:
            trans.append((t_air, f["t"]))
            air = False
    if not trans:
        return None
    k_sel = 0 if which == "first" else len(trans) - 1
    t_air, t_on = trans[k_sel]
    t_end = trans[k_sel + 1][0] if k_sel + 1 < len(trans) else float("inf")   # początek następnego odbicia

    sim_fpm = None
    for f in frames:
        if t_on <= f["t"] < t_end:
            val = f["v"].get(TD_VAR)
            if val is not None:
                fpm = abs(val) * 60.0                      # ft/s -> ft/min
                if 1.0 <= fpm <= 4000.0:                   # odrzuć wartości śmieciowe / puste
                    sim_fpm = fpm
                    break

    lo = min(t_air if t_air is not None else t_on, t_on) - 1.0
    hi = min(t_on + 1.0, t_end)
    pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
           if f["v"].get("PLANE_ALTITUDE") is not None and lo <= f["t"] <= hi]
    wide = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
            if f["v"].get("PLANE_ALTITUDE") is not None and lo - 1.5 <= f["t"] <= hi]
    ground, touch, est_fpm, lin_fpm = None, t_on, None, None
    if len(pts) >= 3:
        ground = min(a for _, a in pts)
        touch = next((t for t, a in pts if t >= t_air - 0.3 and a <= ground + 0.6), t_on)   # nie wcześniej niż ostatni odczyt "w powietrzu"
        seg = []
        for width in (0.2, 0.5):          # gęste dane: krótkie okno; rzadkie: dłuższe
            seg = [(t, a) for t, a in pts if touch - width <= t < touch]
            if len(seg) >= 3 or width == 0.5:
                break
        if len(seg) < 2:
            seg = [(t, a) for t, a in pts if touch - 0.5 <= t <= touch]
        if len(seg) >= 2:
            (t1, a1), (t2, a2) = seg[0], seg[-1]
            lin_fpm = max(0.0, -(a2 - a1) / ((t2 - t1) or 1e-6) * 60.0)
            est_fpm = lin_fpm
        pre = [(t, a) for t, a in wide if t <= touch]
        quad = _quad_rate(pre, ground)
        # parabola jest dokładniejsza, ale tylko gdy zgadza się z prostą różnicą (inaczej okno zawiera np. odbicie)
        if quad is not None and (lin_fpm is None or abs(quad - lin_fpm) <= max(40.0, 0.35 * lin_fpm)):
            est_fpm = quad

    # ostatnia prędkość pionowa z symulatora tuż przed dotknięciem (jak robi to FSUIPC)
    vs_fpm = None
    mult = vs_mult or _vs_scale([f for f in frames if lo - 25.0 <= f["t"] <= hi])
    if mult:
        cand = [(f["t"], f["v"][VS_VAR] * mult) for f in frames
                if f["v"].get(VS_VAR) is not None and touch - 0.3 <= f["t"] <= touch + 0.02]
        cand = [c for c in cand if c[1] < -10.0]           # tylko próbki, w których jeszcze opadamy
        if cand:
            vs_fpm = -cand[-1][1]
            if lin_fpm is not None and lin_fpm > 0 and not (0.4 * lin_fpm <= vs_fpm <= 2.5 * lin_fpm):
                vs_fpm = None                              # sprzeczne z wysokością: odrzuć

    # Odczyt "VERTICAL_SPEED" to wskaźnik pionowej prędkości (opóźniony, wygładzony), więc przy zmianie opadania
    # (wyrównanie, odbicie) potrafi mylić się nawet dwukrotnie. Prawdziwą prędkość daje zmiana wysokości tuż przed
    # dotknięciem: bierzemy średnią z (A) nachylenia ostatnich ~0,5 s w powietrzu i (B) zejścia z ostatniej
    # próbki w powietrzu do pierwszej próbki na ziemi.
    air_pts = [(f["t"], f["v"]["PLANE_ALTITUDE"]) for f in frames
               if f["v"].get("PLANE_ALTITUDE") is not None and f["v"].get("SIM_ON_GROUND") is not None
               and not f["v"]["SIM_ON_GROUND"] and f["t"] < t_on]
    air_pts = [(t, a) for t, a in air_pts if t >= t_on - 0.55]
    gnd = next((f["v"]["PLANE_ALTITUDE"] for f in frames
                if f["t"] >= t_on and f["v"].get("PLANE_ALTITUDE") is not None), None)
    rate_a = rate_b = None
    if len(air_pts) >= 2 and air_pts[-1][0] - air_pts[0][0] >= 0.15:
        (ta1, aa1), (ta2, aa2) = air_pts[0], air_pts[-1]
        rate_a = -(aa2 - aa1) / (ta2 - ta1) * 60.0
    if air_pts and gnd is not None and t_on - air_pts[-1][0] > 0.01:
        rate_b = (air_pts[-1][1] - gnd) / (t_on - air_pts[-1][0]) * 60.0
    if air_pts and gnd is not None and abs(air_pts[-1][1] - gnd) > 250.0 and sim_fpm is None:
        return None                      # skok wysokości (np. przestawienie samolotu po powtórce), to nie lądowanie
    alt_rates = [r for r in (rate_a, rate_b) if r is not None and r > 0.0]
    alt_fpm = sum(alt_rates) / len(alt_rates) if alt_rates else None
    cand_info = {"vs": vs_fpm, "lin": rate_a, "last_step": rate_b, "quad": est_fpm}
    cand_info = {k: (round(x, 1) if x is not None else None) for k, x in cand_info.items()}

    if sim_fpm is not None:
        value, source = sim_fpm, "sim"
    elif alt_fpm is not None:
        value, source = alt_fpm, "est"
    elif vs_fpm is not None:
        value, source = vs_fpm, "vs"
    elif est_fpm is not None:
        value, source = est_fpm, "est"
    else:
        return None
    if source != "sim" and value < 5.0:
        return None                      # praktycznie zerowe opadanie to drgania podwozia, nie lądowanie
    res = {"fpm": round(value), "fpm_f": round(value, 2), "source": source, "t": touch, "cand": cand_info}
    gs = [f["v"]["G_FORCE"] for f in frames
          if f["v"].get("G_FORCE") is not None and t_on - 0.1 <= f["t"] <= hi]
    if gs:
        res["g"] = round(max(gs), 2)
    if ground is not None:
        res.update(_landing_details([f for f in frames if f["t"] < t_end], touch, ground, value))
    return res


def overlay_lines(ld, lang=None, mark=True):
    """Teksty okienka po lądowaniu (układ jak w X-Plane 12): (linie, napis oceny, kolor oceny)."""
    T = OVERLAY_TEXT[lang or OVERLAY_LANG]
    src = ld.get("source")
    fpm_i = ld["fpm"]
    shown = f"{ld.get('fpm_f', fpm_i):.2f}" if src in ("sim", "test") else f"{fpm_i}"   # "vs" i "est": całkowite
    line1 = f"{T['vs']}: {'≈' if (src == 'est' and mark) else ''}{'-' if fpm_i else ''}{shown}FPM"
    if ld.get("g") is not None:
        line1 += f" / {ld['g']:.2f}{T['g']}"
    lines = [line1]
    if ld.get("flare") is not None:
        lines.append(T["flares"][ld["flare"]])
    parts = []
    if ld.get("nose") is not None:
        parts.append(f"{T['nose']}: {ld['nose']:.2f} {T['deg']}")
    if ld.get("float") is not None:
        parts.append(f"{T['float']}: {ld['float']:.2f} {T['secs']}")
    if parts:
        lines.append(" | ".join(parts))
    k = sum(fpm_i > lim for lim in VERDICT_LIMITS)
    return lines, T["verdicts"][k], VERDICT_COLORS[k]


def _hires_timer():
    """Windows domyślnie 'tyka' co ~15,6 ms; to ustawia 1 ms, żeby powtórka była równa."""
    try:
        import ctypes
        ctypes.windll.winmm.timeBeginPeriod(1)
    except Exception:
        pass


def dbg(msg):
    """Krótki dziennik diagnostyczny (Dokumenty\\MSFS Replay\\debug.txt) - pomaga znaleźć przyczynę, gdy coś nie działa."""
    try:
        os.makedirs(SAVE_DIR, exist_ok=True)
        p = os.path.join(SAVE_DIR, "debug.txt")
        if os.path.exists(p) and os.path.getsize(p) > 200000:
            os.remove(p)
        with open(p, "a", encoding="utf-8") as f:
            f.write(datetime.now().strftime("%H:%M:%S ") + str(msg) + "\n")
    except Exception:
        pass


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
        self._sent = {}
        self.play_hz = 0.0
        self._pre = None
        self._pre_src = None
        self.landing = None   # wynik analyze_landing
        self.td_event = None  # ustawiane przy dotknięciu, odbiera je okno (nakładka)
        self.sim_lock = threading.RLock()   # tylko jeden wątek naraz rozmawia z SimConnect
        self._mon = None
        self.closing = False
        self.vs_mult = None            # mnożnik jednostek VERTICAL_SPEED -> fpm (rozpoznawany z danych)
        self.avail = {}                # które zmienne lądowania udostępnia biblioteka
        self._td_seq = 0
        self._rec_gen = 0
        self._quiet_until = 0.0        # tuż po powtórce (przestawienie samolotu) nie wykrywamy lądowań
        self._emit_lock = threading.Lock()
        self._last_emit_t = 0.0
        self.landing_log = self._read_log()

    # ---------- połączenie ----------
    def connect(self):
        self.sm = SimConnect()
        self.aq = AircraftRequests(self.sm, _time=int(1000 / RATE_HZ))
        self.ae = AircraftEvents(self.sm)
        self.avail = {}
        for n in (TD_VAR, VS_VAR, "G_FORCE"):
            try:
                self.avail[n] = self.aq.find(n) is not None
            except Exception:
                self.avail[n] = False
        if self._mon is None:
            self._mon = threading.Thread(target=self._monitor_loop, daemon=True)
            self._mon.start()

    @staticmethod
    def _read_log():
        try:
            with open(LOG_PATH, encoding="utf-8") as f:
                data = json.load(f)
            return data if isinstance(data, list) else []
        except Exception:
            return []

    def _calibrate(self, frames):
        m = _vs_scale(frames)
        if m:
            self.vs_mult = m

    def _emit_landing(self, res, raw=None, debug=None):
        """Zapisz dotknięcie do historii i zgłoś je oknu (nakładka na ekranie).
        raw = próbki z ostatnich sekund, zapisywane do pliku, żeby dało się sprawdzić dokładność."""
        with self._emit_lock:
            if time.perf_counter() - self._last_emit_t < 1.0:
                dbg("emit pominiety (duplikat w ciagu 1 s)")
                return
            self._last_emit_t = time.perf_counter()
            self._td_seq += 1
            res["id"] = self._td_seq
        dbg(f"emit id={self._td_seq} fpm={res.get('fpm')} zrodlo={res.get('source')}")
        self.landing = res
        self.td_event = dict(res)
        stamp = datetime.now()
        entry = dict(res)
        entry["when"] = stamp.strftime("%Y-%m-%d %H:%M:%S")
        entry["debug"] = dict(debug or {}, vs_mult=self.vs_mult, avail=self.avail)
        self.landing_log = (self.landing_log + [entry])[-100:]
        try:
            os.makedirs(SAVE_DIR, exist_ok=True)
            with open(LOG_PATH, "w", encoding="utf-8") as f:
                json.dump(self.landing_log, f)
            if raw:
                path = os.path.join(SAVE_DIR, stamp.strftime("landing_raw_%Y-%m-%d_%H-%M-%S.json"))
                t_end = raw[-1]["t"]
                with open(path, "w", encoding="utf-8") as f:
                    json.dump({"result": res, "debug": entry["debug"],
                               "frames": [x for x in raw if x["t"] >= t_end - 12.0]}, f)
                old = sorted(n for n in os.listdir(SAVE_DIR) if n.startswith("landing_raw_"))
                for n in old[:-5]:                  # zostaw 5 ostatnich
                    os.remove(os.path.join(SAVE_DIR, n))
        except Exception:
            pass

    def get(self, name):
        try:
            with self.sim_lock:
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
        self.landing = None
        self.auto = auto
        self.state = "armed" if auto else "recording"
        self.landed_event = False
        self._rec_gen += 1
        self.thread = threading.Thread(target=self._record_loop, args=(self._rec_gen,), daemon=True)
        self.thread.start()

    def _record_loop(self, gen=0):
        t0 = None
        airborne_since = None
        slow_since = None
        was_airborne = False
        slow = {n: None for n in SLOW_CYCLE}
        cycle = 0
        td_pending = False
        air_t = None
        last_emit = 0.0
        last_t = None
        while self.state in ("armed", "recording") and gen == self._rec_gen:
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

            # Odczyt jednej zmiennej trwa kilkanaście ms (biblioteka nie znosi czytania równolegle - próba
            # zepsuła połączenie), więc czytamy po kolei i oszczędnie: pozycja (6) + znacznik "na ziemi" w każdej
            # próbce, a prędkość pionową i jedną "wolną" zmienną na zmianę (pionową zawsze, gdy samolot opada).
            cycle += 1
            t_loop = time.perf_counter()
            v = {}
            tp = ta = t_loop
            for n in POS_READ_ORDER:
                v[n] = self.get(n)
                if n == "PLANE_LONGITUDE":
                    tp = time.perf_counter()
                elif n == "PLANE_PITCH_DEGREES":
                    ta = time.perf_counter()
            og_val = self.get("SIM_ON_GROUND")
            if og_val is not None:
                v["SIM_ON_GROUND"] = og_val
            # dwie "dodatkowe" zmienne na próbkę: stery (lotki, wysokość, ster kierunku) i prędkość pionowa po kolei,
            # co 9. próbka zamiast nich - jedna z rzadkich (podwozie, klapy, prędkość)
            if cycle % 9 == 0:
                extra = [SLOW_CYCLE[(cycle // 9) % len(SLOW_CYCLE)]]
            else:
                extra = EXTRA_PAIRS[cycle % len(EXTRA_PAIRS)]
            for name in extra:
                val = self.get(name)
                if val is not None:
                    v[name] = val
                    slow[name] = val
            og_now = v.get("SIM_ON_GROUND")
            if og_now is not None:
                slow["SIM_ON_GROUND"] = og_now
            touch_now = False
            tn = time.perf_counter()
            if og_now is not None and not og_now:
                air_t = air_t or tn
                td_pending = True
            elif og_now:
                if td_pending and air_t is not None and tn - air_t > 0.4 and tn - last_emit > 1.0:
                    td_val = self.get(TD_VAR)
                    if td_val is not None:
                        v[TD_VAR] = td_val
                    g_val = self.get("G_FORCE")
                    if g_val is not None:
                        v["G_FORCE"] = g_val
                    touch_now = True
                    last_emit = tn
                if td_pending or air_t is not None:
                    td_pending = False
                air_t = None

            now = time.perf_counter()
            if v.get("PLANE_LATITUDE") is not None:
                t0 = t0 if t0 is not None else t_loop
                self.frames.append({"t": tp - t0, "ta": ta - t0, "v": v})
                if touch_now:
                    self._calibrate(self.frames)
                    res = analyze_landing(self.frames, "last", self.vs_mult)
                    dbg(f"nagrywanie: dotkniecie, analiza={'OK' if res else 'BRAK'}")
                    if res:
                        self._emit_landing(res, raw=self.frames,
                                           debug={"td_raw": v.get(TD_VAR), "mode": "recording"})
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

    def _monitor_loop(self):
        """Wykrywa KAŻDE dotknięcie ziemi (także odbicia), nawet gdy nic nie nagrywamy
        (kilkanaście odczytów na sekundę), i zgłasza je przez _emit_landing."""
        buf = []
        air_since = None
        airborne = False
        post_t = None
        ground_ref = None       # wysokość, gdy ostatnio staliśmy na ziemi
        rise_max = 0.0          # jak wysoko nad ziemię się wzniosło od ostatniego kontaktu
        g_samples = []
        n = 0
        while not self.closing:
            if self.state != "idle" or not self.sm or time.perf_counter() < self._quiet_until:
                buf, air_since, airborne, post_t = [], None, False, None
                ground_ref, rise_max, g_samples = None, 0.0, []
                time.sleep(0.2)
                continue

            if post_t is not None:
                # tuż po dotknięciu czytamy tylko G (kilkadziesiąt razy na sekundę), żeby złapać szczyt
                g = self.get("G_FORCE")
                if g is not None:
                    g_samples.append(g)
                if time.perf_counter() - post_t >= 0.4:
                    if g_samples:
                        buf[-1]["v"]["G_FORCE"] = max(g_samples)
                    self._calibrate(buf)
                    res = analyze_landing(buf, "last", self.vs_mult)    # bieżące dotknięcie (wcześniejsze drgania pomijamy)
                    dbg(f"monitor: dotkniecie, analiza={'OK' if res else 'BRAK'}, probek={len(buf)}")
                    if res:
                        self._emit_landing(res, raw=buf,
                                           debug={"td_raw": buf[-1]["v"].get(TD_VAR), "mode": "monitor",
                                                  "g_n": len(g_samples)})
                    buf = []                       # następne dotknięcie liczymy od zera
                    airborne, post_t, air_since, g_samples = False, None, None, []
                time.sleep(0.003)
                continue

            vs = self.get(VS_VAR)                 # najpierw wartości z powietrza,
            alt = self.get("PLANE_ALTITUDE")
            n += 1
            pitch = self.get("PLANE_PITCH_DEGREES") if n % 2 == 0 else None
            og = self.get("SIM_ON_GROUND")        # a znacznik "na ziemi" na końcu
            now = time.perf_counter()
            if og is None or alt is None:
                if not getattr(self, "_warned_none", False):
                    self._warned_none = True
                    dbg(f"monitor: brak odczytu (og={og}, alt={alt})")
                time.sleep(0.1)
                continue
            v = {"SIM_ON_GROUND": og, "PLANE_ALTITUDE": alt}
            if pitch is not None:
                v["PLANE_PITCH_DEGREES"] = pitch
            if vs is not None:
                v[VS_VAR] = vs
            buf.append({"t": now, "v": v})
            while buf and now - buf[0]["t"] > 25.0:
                buf.pop(0)
            if not og:
                air_since = air_since or now
                if ground_ref is not None:
                    rise_max = max(rise_max, alt - ground_ref)
                # prawdziwy lot, a nie drgania podwozia: kilka klatek w powietrzu i uniesienie o min. 1,5 ft
                if now - air_since > 0.4 and (ground_ref is None or rise_max >= 1.5):
                    airborne = True
            else:
                if airborne:
                    tdv = self.get(TD_VAR)
                    if tdv is not None:
                        v[TD_VAR] = tdv
                    g = self.get("G_FORCE")
                    g_samples = [g] if g is not None else []
                    post_t = time.perf_counter()
                ground_ref, rise_max, air_since = alt, 0.0, None
            time.sleep(0.005)

    def autosave(self):
        if len(self.frames) < 2:
            return None
        os.makedirs(SAVE_DIR, exist_ok=True)
        if not self.landing:
            self.landing = analyze_landing(self.frames, "last", self.vs_mult)
        name = datetime.now().strftime("lot_%Y-%m-%d_%H-%M-%S") + f"_{int(self.duration())}s.json"
        path = os.path.join(SAVE_DIR, name)
        self.save(path)
        return path

    # ---------- odtwarzanie ----------
    def _freeze(self, on):
        for ev in FREEZE_EVENTS:
            try:
                with self.sim_lock:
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
        self._sent = {}
        snap = {}
        for _ in range(4):                       # powtarzamy, gdyby któryś odczyt się nie udał
            for n in POS_VARS + RESTORE_VARS:
                if snap.get(n) is None:
                    snap[n] = self.get(n)
            if all(snap.get(n) is not None for n in POS_VARS):
                break
        self.snapshot = snap                      # gdzie stoi samolot teraz - tu wróci po powtórce
        dbg("powtorka: pozycja startowa zapamietana " + ("OK" if all(snap.get(n) is not None for n in POS_VARS) else "NIEKOMPLETNA"))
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

    def _put(self, name, val, eps):
        """Wyślij wartość tylko jeśli zmieniła się o więcej niż eps (mniej wywołań SimConnect)."""
        last = self._sent.get(name)
        if last is not None and abs(val - last) <= eps:
            return
        self._sent[name] = val
        self._set(name, val)

    def _set(self, name, val):
        try:
            with self.sim_lock:
                self.aq.set(name, val)
        except Exception:
            pass

    def _prepare(self):
        """Przygotuj dane do powtórki: kwaterniony i lekkie wygładzenie szumu odczytu.
        Zmienne są czytane jedna po drugiej (co kilkanaście ms), więc każda próbka ma
        drobny szum czasowy: ok. 0,3 m w pozycji i ok. 1 stopnia w orientacji. Przy ~10
        próbkach na sekundę to widać jako lekkie szarpanie."""
        fr = [f for f in self.frames if all(f["v"].get(k) is not None for k in POS_VARS)]
        ts = [f["t"] for f in fr]
        tsa = [f.get("ta", f["t"]) for f in fr]   # starsze nagrania nie mają osobnego czasu orientacji
        lat = [f["v"]["PLANE_LATITUDE"] for f in fr]
        lon = [f["v"]["PLANE_LONGITUDE"] for f in fr]
        alt = [f["v"]["PLANE_ALTITUDE"] for f in fr]
        qs = [euler_to_quat(f["v"]["PLANE_HEADING_DEGREES_TRUE"], f["v"]["PLANE_PITCH_DEGREES"],
                            f["v"]["PLANE_BANK_DEGREES"]) for f in fr]
        for i in range(1, len(qs)):
            qs[i] = _same_side(qs[i - 1], qs[i])
        for _ in range(DENOISE_PASSES if len(fr) >= 3 else 0):
            lat2, lon2, q2 = lat[:], lon[:], qs[:]
            for i in range(1, len(fr) - 1):
                lat2[i] = (lat[i - 1] + 2 * lat[i] + lat[i + 1]) / 4
                lon2[i] = (lon[i - 1] + 2 * lon[i] + lon[i + 1]) / 4
                q2[i] = slerp(slerp(qs[i - 1], qs[i + 1], 0.5), qs[i], 0.5)
            lat, lon, qs = lat2, lon2, q2   # wysokość zostaje bez zmian (ochrona przed ziemią)
        self._pre = (ts, tsa, lat, lon, alt, qs)
        self._pre_src = (id(self.frames), len(self.frames))

    @staticmethod
    def _bracket(ts, t):
        n = len(ts)
        lo = min(max(bisect.bisect_right(ts, t) - 1, 0), n - 2)
        hi = lo + 1
        k = min(max((t - ts[lo]) / ((ts[hi] - ts[lo]) or 1e-6), 0.0), 1.0)
        return (max(lo - 1, 0), lo, hi, min(hi + 1, n - 1)), k

    def _apply(self, t):
        if self._pre_src != (id(self.frames), len(self.frames)):
            self._prepare()
        ts, tsa, lat, lon, alt, qs = self._pre
        if len(ts) < 2:
            return

        # pozycja: gładka krzywa; wysokość z ograniczeniem przestrzelenia (nie schodzi pod ziemię)
        idx, _ = self._bracket(ts, t)
        t4 = [ts[j] for j in idx]
        self._set("PLANE_LATITUDE", hermite(t4, [lat[j] for j in idx], t))
        self._set("PLANE_LONGITUDE", hermite(t4, [lon[j] for j in idx], t))
        alt_now = hermite(t4, [alt[j] for j in idx], t, clamp=0.15)
        self._set("PLANE_ALTITUDE", alt_now)

        # orientacja: kwaterniony + squad (najkrótszy obrót i płynna prędkość obrotu)
        idx, k = self._bracket(tsa, t)
        psi, theta, phi = quat_to_euler(squad(qs[idx[0]], qs[idx[1]], qs[idx[2]], qs[idx[3]], k))
        self._set("PLANE_HEADING_DEGREES_TRUE", psi)
        self._set("PLANE_PITCH_DEGREES", theta)
        self._set("PLANE_BANK_DEGREES", phi)

        # stery i podwozie zmieniają się rzadko: wysyłamy tylko gdy się zmienią
        for name in SMOOTH_EXTRA:
            val = self.sample(name, t)
            if val is not None:
                self._put(name, val, 0.01)
        for name in STEP_EXTRA:
            val = self.sample(name, t, step=True)
            if val is not None:
                self._put(name, val, 0.5)
        self.tel = (alt_now, self.sample("AIRSPEED_INDICATED", t, step=True))

    def _play_loop(self):
        self._freeze(True)
        period = 1.0 / PLAY_HZ
        last = time.perf_counter()
        next_t = last
        cnt, hz_t0 = 0, last
        while self.state in ("playing", "paused"):
            now = time.perf_counter()
            dt, last = now - last, now
            if self.state == "playing":
                self.pos = max(0.0, min(self.pos + dt * self.speed, self.duration()))
            self._apply(self.pos)
            if self.state == "playing" and self.pos >= self.duration():
                break

            # pomiar: ile razy na sekundę naprawdę ustawiamy samolot
            cnt += 1
            if now - hz_t0 >= 1.0:
                self.play_hz = cnt / (now - hz_t0)
                cnt, hz_t0 = 0, now

            # równe tempo: śpimy prawie do końca, resztę (<1,5 ms) czekamy aktywnie
            next_t += period
            delay = next_t - time.perf_counter()
            if delay < -0.1:          # zostaliśmy w tyle: nie nadrabiaj lawiną klatek
                next_t = time.perf_counter()
            elif delay > 0.0015:
                time.sleep(delay - 0.0015)
            while time.perf_counter() < next_t:
                pass
        self._finish()

    def _finish(self):
        """Po powtórce: przywróć samolot dokładnie tam, gdzie stał przed jej startem, i odmroź fizykę."""
        snap = self.snapshot
        if snap:
            # jedno ustawienie bywa gubione, więc powtarzamy je przez chwilę, gdy fizyka jest jeszcze zamrożona
            for _ in range(15):
                for n in POS_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
        self._freeze(False)
        if snap:
            for _ in range(8):                    # i oddajemy prędkości, żeby samolot nie ruszył z miejsca
                for n in RESTORE_VARS:
                    if snap.get(n) is not None:
                        self._set(n, snap[n])
                time.sleep(0.04)
            dbg("powtorka: samolot przywrocony na pozycje startowa")
        self._quiet_until = time.perf_counter() + 4.0
        self.state = "idle"

    def stop(self):
        self.state = "idle"
        th = self.thread
        if th and th.is_alive() and th is not threading.current_thread():
            th.join(timeout=2)

    # ---------- pliki ----------
    def save(self, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump({"rate": RATE_HZ, "landing": self.landing, "frames": self.frames}, f)

    def load(self, path):
        with open(path, encoding="utf-8") as f:
            data = json.load(f)
        self.frames = data["frames"]
        self.landing = data.get("landing") or analyze_landing(self.frames)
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
GRADE_COLORS = {"good": "#34d399", "fine": "#38bdf8", "warn": "#fbbf24", "bad": "#f87171"}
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


class LandingOverlay(tk.Toplevel):
    """Okienko po KAŻDYM dotknięciu ziemi, na środku ekranu, w dwóch stylach:
    "xp12" (jak w X-Plane 12: szaro-niebieskie, lekko przezroczyste tło i wyraźny tekst) oraz
    "modern" (ciemna karta z kolorowym akcentem). Znika samo.
    Styl XP12 to dwa okna jedno nad drugim: dolne daje półprzezroczyste tło, górne ma tylko tekst
    (jego tło jest "przezroczystym kolorem"), dzięki czemu tekst nie blaknie razem z tłem.
    Działa nad grą w trybie okno / okno bez ramki; w prawdziwym pełnym ekranie Windows
    może je zasłonić."""
    SHOW_MS = 8000
    SLATE = "#7a8794"
    SHADE_ALPHA = 0.88      # przezroczystość całego okna w stylu XP12 (1.0 = pełne)

    def __init__(self, parent):
        super().__init__(parent)
        self.withdraw()
        self.overrideredirect(True)
        self.shade = self          # (jedno okno: tło i tekst razem, bez migania)
        sc = OVERLAY_SCALE
        f = lambda size, *extra: (FONT, max(8, round(size * sc)), *extra)

        # --- styl XP12 ---
        self.xp = tk.Frame(self, bg=self.SLATE)
        self.body = tk.Label(self.xp, bg=self.SLATE, fg="#ffffff", justify="center",
                             font=("Arial", max(8, round(11 * sc))))
        self.body.pack(padx=int(26 * sc), pady=(int(12 * sc), 0))
        self.verdict = tk.Label(self.xp, bg=self.SLATE, fg="#ffff00",
                                font=("Arial", max(8, round(12 * sc)), "bold"))
        self.verdict.pack(padx=int(26 * sc), pady=(int(14 * sc), int(12 * sc)))

        # --- styl nowoczesny ---
        self.mod = tk.Frame(self, bg=BG)
        self.m_bar = tk.Frame(self.mod, bg=ACCENT, height=6)
        self.m_bar.pack(fill="x")
        inner = tk.Frame(self.mod, bg=BG)
        inner.pack(padx=int(36 * sc), pady=(int(14 * sc), int(16 * sc)))
        self.m_title = tk.Label(inner, bg=BG, fg=MUTED, font=f(9, "bold"))
        self.m_title.pack()
        row = tk.Frame(inner, bg=BG)
        row.pack()
        self.m_num = tk.Label(row, bg=BG, fg=TEXT, font=(MONO, max(12, round(54 * sc)), "bold"))
        self.m_num.pack(side="left")
        tk.Label(row, text=" fpm", bg=BG, fg=MUTED, font=f(16)).pack(side="left", pady=(int(24 * sc), 0))
        self.m_grade = tk.Label(inner, bg=BG, fg=TEXT, font=f(20, "bold"))
        self.m_grade.pack()
        self.m_flare = tk.Label(inner, bg=BG, fg=SOFT, font=f(10))
        self.m_flare.pack(pady=(2, 0))
        tk.Frame(inner, bg=BORDER, height=1).pack(fill="x", pady=int(12 * sc))
        stats = tk.Frame(inner, bg=BG)
        stats.pack()
        self.m_vals, self.m_caps = [], []
        for c in range(3):
            col = tk.Frame(stats, bg=BG)
            col.grid(row=0, column=c, padx=int(16 * sc))
            v = tk.Label(col, bg=BG, fg=TEXT, font=(MONO, max(9, round(15 * sc))))
            v.pack()
            cap = tk.Label(col, bg=BG, fg=MUTED, font=f(8, "bold"))
            cap.pack()
            self.m_vals.append(v)
            self.m_caps.append(cap)
        self.m_note = tk.Label(inner, bg=BG, fg=MUTED, font=f(8))
        self.m_note.pack(pady=(int(10 * sc), 0))

        self._timers = []
        self._keep_timer = None
        self._blink_timer = None
        self._blinking = False
        self._v_color = "#ffff00"
        self._styled = False
        self._visible = False
        self._shade_on = False
        self._top = self.SHADE_ALPHA
        self._shade_top = self.SHADE_ALPHA

    # ---------- okna Windows ----------
    def _wins(self):
        return (self,)

    def _no_focus(self):
        """Okna nie zabierają fokusu grze i nie reagują na kliknięcia (Windows)."""
        if self._styled:
            return
        self._styled = True
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in (self,):
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                style = u.GetWindowLongW(hwnd, -20)
                u.SetWindowLongW(hwnd, -20, style | 0x08000000 | 0x00000080 | 0x00000020)
        except Exception:
            pass

    def _topmost(self):
        """Gra potrafi przykryć okno; przywracamy je na wierzch bez zabierania fokusu (bez migania)."""
        try:
            import ctypes
            u = ctypes.windll.user32
            for win in self._wins():
                hwnd = u.GetParent(win.winfo_id()) or win.winfo_id()
                u.SetWindowPos(hwnd, -1, 0, 0, 0, 0, 0x0013)   # TOPMOST | NOMOVE | NOSIZE | NOACTIVATE
        except Exception:
            try:
                for win in self._wins():
                    win.lift()
            except Exception:
                pass

    def _keep(self):
        if not self._visible:
            return
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self._keep_timer = self.after(1000, self._keep)

    def _set_alpha(self, k):
        try:
            self.attributes("-alpha", min(1.0, max(0.0, self._top * k)))
        except tk.TclError:
            pass

    # ---------- treść ----------
    def _fill_xp(self, ld):
        lines, verdict, color = overlay_lines(ld, OVERLAY_LANG, mark=False)
        self.body.config(text="\n".join(lines))
        self.verdict.config(text=verdict, fg=color)
        self._v_color = color

    def _blink(self, on=True):
        """Napis oceny (np. BUTTER!) miga jak w X-Plane 12: na zmianę kolor oceny i kolor tła."""
        if not self._visible or not self._blinking:
            return
        try:
            self.verdict.config(fg=self._v_color if on else self.SLATE)
        except tk.TclError:
            return
        self._blink_timer = self.after(BLINK_MS, lambda: self._blink(not on))

    def _fill_modern(self, ld):
        T = OVERLAY_TEXT[MODERN_LANG]
        fpm = ld["fpm"]
        src = ld.get("source")
        _, ckey = landing_grade(fpm)
        col = GRADE_COLORS[ckey]
        shown = f"{ld.get('fpm_f', fpm):.2f}" if src in ("sim", "test") else f"{fpm}"
        self.m_num.config(text=f"{'≈' if src == 'est' else ''}{'−' if fpm else ''}{shown}", fg=col)
        _, verdict, _ = overlay_lines(ld, MODERN_LANG)
        self.m_grade.config(text=verdict, fg=col)
        self.m_bar.config(bg=col)
        self.m_title.config(text=T["title"])
        self.m_flare.config(text=T["flares"][ld["flare"]] if ld.get("flare") is not None else " ")
        g, nose, fl = ld.get("g"), ld.get("nose"), ld.get("float")
        vals = [f"{g:.2f}" if g is not None else "—",
                f"{nose:+.1f}°/s" if nose is not None else "—",
                f"{fl:.1f} s" if fl is not None else "—"]
        for v, cap, text, name in zip(self.m_vals, self.m_caps, vals, T["stats"]):
            v.config(text=text)
            cap.config(text=name)
        self.m_note.config(text=T["src"].get(src, " ") or " ")

    # ---------- pokazywanie ----------
    def show(self, ld, style="xp12"):
        for t in self._timers:
            try:
                self.after_cancel(t)
            except Exception:
                pass
        self._timers = []
        self.xp.pack_forget()
        self.mod.pack_forget()
        if style == "xp12":
            self.configure(bg=self.SLATE)
            self._fill_xp(ld)
            self.xp.pack()
            self._top = self.SHADE_ALPHA
        else:
            self.configure(bg=BG)
            self._fill_modern(ld)
            self.mod.pack()
            self._top = 0.96
        self.update_idletasks()
        w, h = self.winfo_reqwidth(), self.winfo_reqheight()
        x = (self.winfo_screenwidth() - w) // 2
        y = (self.winfo_screenheight() - h) // 2
        self.geometry(f"{w}x{h}+{x}+{y}")
        self._set_alpha(1.0)                   # od razu widoczne, bez wygaszania i zapalania (to powodowało miganie)
        self.deiconify()
        try:
            self.attributes("-topmost", True)
        except tk.TclError:
            pass
        self.lift()
        self._no_focus()
        self._topmost()
        self._visible = True
        if self._blink_timer:
            try:
                self.after_cancel(self._blink_timer)
            except Exception:
                pass
        self._blink_timer = None
        self._blinking = (style == "xp12" and BLINK_ENABLED)
        if self._blinking:
            self._blink(True)
        if self._keep_timer:
            try:
                self.after_cancel(self._keep_timer)
            except Exception:
                pass
        self._keep_timer = self.after(1000, self._keep)
        self._timers.append(self.after(self.SHOW_MS - 700, lambda: self._fade(1.0)))

    def _fade(self, k):
        k -= 0.14
        self._blinking = False
        try:
            self.verdict.config(fg=self._v_color)
        except tk.TclError:
            pass
        if k <= 0.0:
            self._visible = False
            self.withdraw()
            return
        self._set_alpha(k)
        self._timers.append(self.after(50, lambda: self._fade(k)))


class App(tk.Tk):
    def __init__(self):
        super().__init__()
        _hires_timer()
        self.title(f"MSFS Replay  v{VERSION}")
        self.resizable(False, False)
        self.configure(bg=BG)
        self.r = Replay()
        self.overlay = LandingOverlay(self)
        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.files = []
        self.speed_labels = {}
        self.overlay_style = "xp12"
        self._last_td_id = None
        self.style_labels = {}
        self.list_mode = "flights"
        self.tab_labels = {}
        self._connecting = False
        self._last_try = 0.0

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
        for c in range(3):
            tiles.columnconfigure(c, weight=1, uniform="t")
        self.alt_val, _ = self._tile(tiles, 0, "WYSOKOŚĆ", "ft")
        self.spd_val, _ = self._tile(tiles, 1, "PRĘDKOŚĆ", "kt")
        self.ldg_val, self.ldg_sub = self._tile(tiles, 2, "LĄDOWANIE", "fpm")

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

        # ----- opcje -----
        self.auto = tk.BooleanVar(value=True)
        self.show_overlay = tk.BooleanVar(value=True)
        for text, var, pady in (("Auto: nagrywaj od startu do lądowania", self.auto, (0, 0)),
                                ("Pokaż lądowanie na środku ekranu", self.show_overlay, (0, 10))):
            tk.Checkbutton(box, text=text, variable=var, bg=BG, fg=SOFT, activebackground=BG,
                           activeforeground=TEXT, selectcolor=CARD, font=(FONT, 9), bd=0,
                           highlightthickness=0).pack(pady=pady)
        srow = tk.Frame(box, bg=BG)
        srow.pack(pady=(0, 10))
        tk.Label(srow, text="Styl napisu:", bg=BG, fg=MUTED, font=(FONT, 9)).pack(side="left", padx=(0, 6))
        for key, label in (("xp12", "X-Plane 12"), ("modern", "Nowoczesny")):
            lb = tk.Label(srow, text=label, font=(FONT, 9), padx=10, pady=3, cursor="hand2",
                          highlightthickness=1, bd=0)
            lb.pack(side="left", padx=3)
            lb.bind("<Button-1>", lambda e, k=key: self.set_style(k))
            self.style_labels[key] = lb
        self.set_style("xp12")

        # ----- lista lotów -----
        tabs = tk.Frame(box, bg=BG)
        tabs.pack(fill="x", pady=(0, 4))
        for key, label in (("flights", "ZAPISANE LOTY"), ("landings", "HISTORIA LĄDOWAŃ")):
            lb = tk.Label(tabs, text=label, font=(FONT, 8, "bold"), cursor="hand2", padx=2)
            lb.pack(side="left", padx=(0, 14))
            lb.bind("<Button-1>", lambda e, k=key: self.set_tab(k))
            self.tab_labels[key] = lb
        self.diag = tk.Label(tabs, text="", bg=BG, fg=MUTED, font=(FONT, 8))
        self.diag.pack(side="right")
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
        for ckey, color in GRADE_COLORS.items():
            self.tree.tag_configure(ckey, foreground=color)
        self.set_tab("flights", refresh=False)

        bot = tk.Frame(box, bg=BG)
        bot.pack()
        for text, cmd in (("Zapisz jako…", self.on_save), ("Wczytaj…", self.on_load),
                           ("Test ekranu", self.on_test_overlay)):
            tk.Button(bot, text=text, command=cmd, relief="flat", bd=0, bg=BTN, fg=TEXT,
                      activebackground=BTN_BORDER, activeforeground=TEXT, cursor="hand2",
                      font=(FONT, 9), padx=12, pady=6).pack(side="left", padx=3)

        self.refresh_list()
        self.tick()
        self._poll_overlay()
        self.update_idletasks()
        h = min(self.winfo_reqheight(), self.winfo_screenheight() - 90)
        self.geometry(f"420x{h}")

    def _tile(self, parent, col, title, unit):
        f = card(parent)
        pad = {0: (0, 4), 1: (4, 4), 2: (4, 0)}[col]
        f.grid(row=0, column=col, sticky="nsew", padx=pad)
        tk.Label(f, text=title, bg=CARD, fg=MUTED, font=(FONT, 8, "bold")).pack(anchor="w", padx=12, pady=(10, 0))
        line = tk.Frame(f, bg=CARD)
        line.pack(anchor="w", padx=12)
        val = tk.Label(line, text="—", bg=CARD, fg=TEXT, font=(MONO, 18))
        val.pack(side="left")
        tk.Label(line, text=" " + unit, bg=CARD, fg=MUTED, font=(FONT, 9)).pack(side="left", pady=(6, 0))
        sub = tk.Label(f, text=" ", bg=CARD, fg=MUTED, font=(FONT, 9, "bold"))
        sub.pack(anchor="w", padx=12, pady=(0, 8))
        return val, sub

    # ---------- lista lotów / historia lądowań ----------
    def set_style(self, key):
        self.overlay_style = key
        for k, lb in self.style_labels.items():
            if k == key:
                lb.config(bg=ACCENT_BG, fg=ACCENT, highlightbackground=ACCENT_BORDER,
                          highlightcolor=ACCENT_BORDER)
            else:
                lb.config(bg=BG, fg=SOFT, highlightbackground=BTN_BORDER, highlightcolor=BTN_BORDER)

    def set_tab(self, mode, refresh=True):
        self.list_mode = mode
        for k, lb in self.tab_labels.items():
            lb.config(bg=BG, fg=ACCENT if k == mode else MUTED)
        if refresh:
            self.refresh_list()

    def refresh_list(self):
        self.tree.delete(*self.tree.get_children())
        self.files = []
        if self.list_mode == "landings":
            for i, e in enumerate(reversed(self.r.landing_log)):
                when = e.get("when", "")
                try:
                    d = datetime.strptime(when, "%Y-%m-%d %H:%M:%S")
                    stamp = d.strftime("%d.%m  %H:%M")
                except ValueError:
                    stamp = when
                _, ckey = landing_grade(e.get("fpm", 0))
                verdict = overlay_lines(e, MODERN_LANG)[1]
                approx = "\u2248" if e.get("source") == "est" else ""
                self.tree.insert("", "end", iid=str(i), tags=(ckey,),
                                 values=(f"{stamp}   {verdict}", f"{approx}{e.get('fpm', 0)} fpm"))
            return
        if not os.path.isdir(SAVE_DIR):
            return
        for n in sorted(os.listdir(SAVE_DIR), reverse=True):
            if not n.endswith(".json") or n == os.path.basename(LOG_PATH):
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
        if self.list_mode != "flights":
            return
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

    def _bg_connect(self):
        try:
            self.r.connect()
        except Exception:
            pass
        finally:
            self._connecting = False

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

    def on_test_overlay(self):
        self.overlay.show({"fpm": 81, "fpm_f": 81.37, "source": "test", "g": 0.97,
                           "nose": -2.07, "float": 11.53, "flare": 3}, self.overlay_style)

    def on_close(self):
        self.r.closing = True
        try:
            self.r.stop()
        finally:
            self.destroy()

    # ---------- odświeżanie ----------
    def _poll_overlay(self):
        """Osobna pętla tylko dla nakładki - działa niezależnie od reszty okna, więc błąd gdzie indziej jej nie zatrzyma."""
        try:
            r = self.r
            ev = r.td_event
            if ev:
                r.td_event = None
                if ev.get("id") != self._last_td_id:          # to samo dotknięcie pokazujemy tylko raz
                    self._last_td_id = ev.get("id")
                    dbg(f"nakladka: pokazuje id={ev.get('id')} fpm={ev.get('fpm')}")
                    if self.show_overlay.get():
                        self.overlay.show(ev, self.overlay_style)
                if self.list_mode == "landings":
                    self.refresh_list()
        except Exception as e:
            import traceback
            dbg("BLAD nakladki: " + traceback.format_exc())
        finally:
            try:
                self.after(80, self._poll_overlay)
            except Exception:
                pass

    def tick(self):
        try:
            self._tick_body()
        except Exception:
            import traceback
            dbg("BLAD tick: " + traceback.format_exc())
        finally:
            try:
                self.after(100, self.tick)
            except Exception:
                pass

    def _tick_body(self):
        r = self.r
        if not r.sm and not self._connecting and time.time() - self._last_try > 3.0:
            self._last_try = time.time()          # sam próbuj połączyć się z MSFS co 3 s
            self._connecting = True
            threading.Thread(target=self._bg_connect, daemon=True).start()
        if r.landed_event:
            r.landed_event = False
            self.refresh_list()
            msg = f"Lot zapisany ({fmt(r.duration())})."
            if r.landing:
                gname, _ = landing_grade(r.landing["fpm"])
                approx = "≈" if r.landing["source"] == "est" else ""
                msg += f"\nLądowanie: {approx}{r.landing['fpm']} fpm, {gname}."
            if messagebox.askyesno("Lądowanie", msg + "\nOdtworzyć powtórkę?"):
                r.start_play()

        if r.sm and r.avail:
            ok = lambda n: "\u2713" if r.avail.get(n) else "\u2717"
            self.diag.config(text=f"v{VERSION}  odczyty: dotknięcie {ok(TD_VAR)}  pion {ok(VS_VAR)}  G {ok('G_FORCE')}")
        else:
            self.diag.config(text=f"v{VERSION}")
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
            label, color, big, sub = "\u25B6  POWTÓRKA", ACCENT, fmt(r.pos), f"z {fmt(dur)}   \u00B7   {r.play_hz:.0f} aktualizacji / s"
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

        ld = r.landing
        if ld and r.state not in ("armed", "recording"):
            gname, ckey = landing_grade(ld["fpm"])
            col = GRADE_COLORS[ckey]
            approx = "\u2248" if ld["source"] == "est" else ""
            self.ldg_val.config(text=f"{approx}{ld['fpm']}", fg=col)
            self.ldg_sub.config(text=gname, fg=col)
        else:
            self.ldg_val.config(text="—", fg=TEXT)
            self.ldg_sub.config(text=" ")

        self.b_play.set_text("\u275A\u275A" if r.state == "playing" else "\u25B6")
        self.b_rec.set_text("\u25A0" if r.state in ("armed", "recording") else "\u25CF")

        if r.state in ("playing", "paused"):
            self.bar.set(r.pos / dur if dur else 0)
            self.t_left.config(text=fmt(r.pos))
        else:
            self.bar.set(0)
            self.t_left.config(text="00:00")
        self.t_right.config(text=fmt(dur))


if __name__ == "__main__":
    App().mainloop()
