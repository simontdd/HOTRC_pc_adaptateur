#!/usr/bin/env python3
"""
HotRC LCD Input Visualizer & Assistant d'Étalonnage / Filtrage adaptatif par canal
(style écran TFT HotRC CT-8A / CT-10B).

Utilise uniquement la bibliothèque standard Python + pyserial (aucune dépendance Tk/Qt)
et ouvre automatiquement le tableau de bord dans votre navigateur (Safari, Chrome, Firefox).

Lit le flux CSV envoyé par le firmware RC USB Dongle (Arduino Nano, ESP32, ESP32-C3) :
    ch1,ch2,ch3,ch4,failsafe[,raw1,raw2,raw3,raw4]

Fonctionnalités :
  - Volant animé CH1 (ST), jauge verticale Gaz/Frein CH2 (TH), Servo Monitor 4 canaux
  - Lecture directe des impulsions brutes (raw µs) avant filtre et deadzone
  - Filtres adaptatifs INDÉPENDANTS pour CH1 (Volant) et CH2 (Gaz) :
    Médian-3 + EMA adaptatif (alphaSlow / alphaFast) + Hystérésis anti-tremblement
  - Préservation de la plage globale 1000–2000 µs (compatible changement de D/R / Range radio)
  - Bouton « Recaler Trim / Neutre » instantané + séquence d'étalonnage guidée
  - Application directe en 1 clic dans include/config.h et include/types.h

Lancement :
    python3 tools/hotrc_visualizer.py
"""

import json
import math
import os
import re
import signal
import statistics
import sys
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None


BAUDRATE = 115200
AXIS_MAX = 32767.0
AUX_THRESHOLD = 8000
DEFAULT_PORT = 8765

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_H_PATH = os.path.join(PROJECT_ROOT, "include", "config.h")
TYPES_H_PATH = os.path.join(PROJECT_ROOT, "include", "types.h")
REPORT_JSON_PATH = os.path.join(PROJECT_ROOT, "tools", "calibration_report.json")


CAL_STEPS = [
    {
        "id": "neutral",
        "title": "Étape 1/5 — Neutre, Trim & Mesure du bruit haute fréquence",
        "instruction": "Lâchez complètement le volant (CH1) et la gâchette (CH2). Ne touchez à rien !",
        "duration": 3.5,
    },
    {
        "id": "ch1_left",
        "title": "Étape 2/5 — Direction GAUCHE à fond (CH1)",
        "instruction": "Tournez le volant (CH1) à GAUCHE à fond et maintenez la position.",
        "duration": 2.5,
    },
    {
        "id": "ch1_right",
        "title": "Étape 3/5 — Direction DROITE à fond (CH1)",
        "instruction": "Tournez le volant (CH1) à DROITE à fond et maintenez la position.",
        "duration": 2.5,
    },
    {
        "id": "ch2_gas",
        "title": "Étape 4/5 — PLEIN GAZ (CH2)",
        "instruction": "Tirez la gâchette (CH2) à fond (accélération max) et maintenez.",
        "duration": 2.5,
    },
    {
        "id": "ch2_brake",
        "title": "Étape 5/5 — FREIN / MARCHE ARRIÈRE (CH2)",
        "instruction": "Poussez la gâchette (CH2) à fond (frein / marche arrière) et maintenez.",
        "duration": 2.5,
    },
]


def axis_to_us(val: int) -> float:
    return 1500.0 + (val / AXIS_MAX) * 500.0


def median3(a: float, b: float, c: float) -> float:
    return sorted((a, b, c))[1]


def simulate_adaptive_filter_p2p(
    samples_us, alpha_slow: float, alpha_fast: float, fast_delta: float, hyst: float, use_median: bool
) -> float:
    """Reproduit exactement la chaîne Médian-3 + EMA adaptatif + Hystérésis du firmware C++."""
    if len(samples_us) < 4:
        return 0.0
    seed = statistics.median(samples_us[:min(10, len(samples_us))])
    buf = [seed, seed, seed]
    idx = 0
    ema = seed
    stable = seed
    out = []
    for s in samples_us:
        inp = s
        if use_median:
            buf[idx] = s
            idx = (idx + 1) % 3
            inp = median3(buf[0], buf[1], buf[2])
        diff = abs(inp - ema)
        blend = max(0.0, min(1.0, (diff - 10.0) / max(1.0, fast_delta)))
        blend = blend * blend
        alpha = alpha_slow + (alpha_fast - alpha_slow) * blend
        ema = alpha * inp + (1.0 - alpha) * ema
        if hyst <= 0.0 or abs(ema - stable) >= hyst:
            stable = ema
        out.append(stable)
    skip = min(20, len(out) // 4)
    steady = out[skip:] if len(out) > skip else out
    return max(steady) - min(steady)


def compute_noise_metrics(samples_us):
    if not samples_us:
        return {"centerUs": 1500, "stdUs": 0.0, "p2pUs": 0.0, "hfJumpUs": 0.0, "deadzoneUs": 15}
    center = statistics.median(samples_us)
    p2p = max(samples_us) - min(samples_us)
    std = statistics.pstdev(samples_us) if len(samples_us) > 1 else 0.0
    diffs = [abs(samples_us[i] - samples_us[i - 1]) for i in range(1, len(samples_us))]
    hf_jump = sorted(diffs)[int(len(diffs) * 0.95)] if diffs else 0.0
    dz = max(10, min(60, int(math.ceil(p2p / 2.0)) + 5))
    return {
        "centerUs": int(round(center)),
        "stdUs": round(std, 2),
        "p2pUs": round(p2p, 1),
        "hfJumpUs": round(hf_jump, 1),
        "deadzoneUs": dz,
    }


def hold_endpoint_us(samples_us, fallback: float) -> int:
    if not samples_us:
        return int(round(fallback))
    tail = samples_us[len(samples_us) // 2:] or samples_us
    return int(round(statistics.median(tail)))


def recommend_channel_filter(samples_us, is_steering: bool):
    """Calcule un filtre adaptatif indépendant optimal pour le canal (volant ou gaz)."""
    raw_p2p = (max(samples_us) - min(samples_us)) if samples_us else 0.0
    alpha_fast = 0.65 if is_steering else 0.75
    fast_delta = 30.0 if is_steering else 25.0

    # Candidats (alphaSlow, hysteresisUs) du plus réactif au plus filtré
    if is_steering:
        candidates = [(0.12, 3.0), (0.08, 4.0), (0.06, 5.0), (0.05, 6.0), (0.04, 8.0)]
    else:
        candidates = [(0.18, 2.0), (0.14, 3.0), (0.10, 4.0), (0.07, 5.0), (0.05, 6.0)]

    chosen = candidates[1]
    chosen_p2p = raw_p2p
    for a_slow, hyst in candidates:
        fp2p = simulate_adaptive_filter_p2p(samples_us, a_slow, alpha_fast, fast_delta, hyst, True)
        chosen = (a_slow, hyst)
        chosen_p2p = fp2p
        if fp2p <= 4.0:
            break

    reduction = 0.0
    if raw_p2p > 0.5:
        reduction = max(0.0, min(99.0, (1.0 - (chosen_p2p / raw_p2p)) * 100.0))

    return {
        "alphaSlow": chosen[0],
        "alphaFast": alpha_fast,
        "fastDeltaUs": fast_delta,
        "hysteresisUs": chosen[1],
        "rawP2pUs": round(raw_p2p, 1),
        "filteredP2pUs": round(chosen_p2p, 1),
        "reductionPct": round(reduction, 0),
    }


class HotRCBackend:
    """Gestion thread-safe du port Série, du Mode Démo et de l'étalonnage guidé."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.channels = [0, 0, 0, 0]
        self.raw_us = [1500, 1500, 1500, 1500]
        self.has_raw_stream = False
        self.min_ch = [0, 0, 0, 0]
        self.max_ch = [0, 0, 0, 0]
        self.has_peaks = False
        self.failsafe = True
        self.frame_timestamps = []
        self.last_rx_time = 0.0

        self.serial_conn = None
        self.serial_thread = None
        self.stop_event = threading.Event()
        self.connected = False
        self.current_port = ""
        self.last_error = ""

        self.demo_mode = False
        self.demo_t0 = time.monotonic()

        # État de l'assistant d'étalonnage en direct
        self.cal_active = False
        self.cal_step_idx = 0
        self.cal_step_start = 0.0
        self.cal_buckets = {}
        self.cal_result = None

    def list_ports(self):
        if serial is None:
            return []
        raw_ports = list(serial.tools.list_ports.comports())
        ports = [
            p
            for p in raw_ports
            if not any(
                skip in p.device.lower() or skip in (p.description or "").lower()
                for skip in ("bluetooth", "debug-console", "wlan-debug")
            )
        ]
        ports.sort(
            key=lambda p: (
                0
                if any(
                    k in p.device.lower()
                    for k in ("usbserial", "usbmodem", "wchusb", "slab_usb", "ttyusb", "ttyacm", "com")
                )
                else 1,
                p.device,
            )
        )
        return [{"device": p.device, "description": p.description} for p in ports]

    def reset_peaks(self) -> None:
        with self.lock:
            self.min_ch = [0, 0, 0, 0]
            self.max_ch = [0, 0, 0, 0]
            self.has_peaks = False

    def set_demo(self, enabled: bool) -> None:
        if enabled and self.connected:
            self.disconnect()
        with self.lock:
            self.demo_mode = bool(enabled)
            self.demo_t0 = time.monotonic()
            self.last_error = ""
            if not self.demo_mode:
                self.channels = [0, 0, 0, 0]
                self.raw_us = [1500, 1500, 1500, 1500]
                self.has_raw_stream = False
                self.failsafe = True
        self.reset_peaks()

    # ------------------------------------------------------------------
    # Capture rapide du Trim / Neutre & Séquence guidée
    # ------------------------------------------------------------------

    def capture_quick_trim(self):
        """Capture instantanément le neutre (Trim) actuel CH1/CH2 sans toucher à la plage globale."""
        with self.lock:
            if not self.connected and not self.demo_mode:
                return False, "Connectez d'abord votre carte (ou activez le Mode Démo).", None
            if self.failsafe:
                return False, "Failsafe actif : allumez votre radio HotRC avant de recaler le Trim.", None
            c1 = int(round(self.raw_us[0] if self.has_raw_stream else axis_to_us(self.channels[0])))
            c2 = int(round(self.raw_us[1] if self.has_raw_stream else axis_to_us(self.channels[1])))
            c1 = max(1100, min(1900, c1))
            c2 = max(1100, min(1900, c2))
        return True, f"Trim capturé : CH1={c1} µs, CH2={c2} µs", {"ch1CenterUs": c1, "ch2CenterUs": c2}

    def start_calibration(self):
        with self.lock:
            if not self.connected and not self.demo_mode:
                return False, "Connectez d'abord votre Arduino/ESP32 (ou activez le Mode Démo)."
            self.cal_active = True
            self.cal_step_idx = 0
            self.cal_step_start = time.monotonic()
            self.cal_buckets = {s["id"]: ([], []) for s in CAL_STEPS}
            self.cal_result = None
        return True, "Étalonnage démarré"

    def cancel_calibration(self) -> None:
        with self.lock:
            self.cal_active = False

    def _record_cal_sample_locked(self, us1: float, us2: float, fs: bool) -> None:
        if not self.cal_active or fs:
            return
        now = time.monotonic()
        step = CAL_STEPS[self.cal_step_idx]
        if (now - self.cal_step_start) >= step["duration"]:
            self.cal_step_idx += 1
            if self.cal_step_idx >= len(CAL_STEPS):
                self._finalize_calibration_locked()
                return
            self.cal_step_start = now
            step = CAL_STEPS[self.cal_step_idx]

        b1, b2 = self.cal_buckets[step["id"]]
        b1.append(us1)
        b2.append(us2)

    def _advance_cal_clock_locked(self) -> None:
        if not self.cal_active:
            return
        now = time.monotonic()
        step = CAL_STEPS[self.cal_step_idx]
        if (now - self.cal_step_start) >= step["duration"]:
            self.cal_step_idx += 1
            if self.cal_step_idx >= len(CAL_STEPS):
                self._finalize_calibration_locked()
            else:
                self.cal_step_start = now

    def _finalize_calibration_locked(self) -> None:
        self.cal_active = False
        n1, n2 = self.cal_buckets["neutral"]
        m1 = compute_noise_metrics(n1)
        m2 = compute_noise_metrics(n2)

        ch1_left = hold_endpoint_us(self.cal_buckets["ch1_left"][0], 1000)
        ch1_right = hold_endpoint_us(self.cal_buckets["ch1_right"][0], 2000)
        ch1_reverse = ch1_right < ch1_left
        ch1_min_meas = min(ch1_left, ch1_right)
        ch1_max_meas = max(ch1_left, ch1_right)
        if (ch1_max_meas - ch1_min_meas) < 120:
            ch1_min_meas, ch1_max_meas, ch1_reverse = 1000, 2000, False

        ch2_gas = hold_endpoint_us(self.cal_buckets["ch2_gas"][1], 2000)
        ch2_brake = hold_endpoint_us(self.cal_buckets["ch2_brake"][1], 1000)
        ch2_reverse = ch2_gas < ch2_brake
        ch2_min_meas = min(ch2_gas, ch2_brake)
        ch2_max_meas = max(ch2_gas, ch2_brake)
        if (ch2_max_meas - ch2_min_meas) < 120:
            ch2_min_meas, ch2_max_meas, ch2_reverse = 1000, 2000, False

        f1 = recommend_channel_filter(n1, is_steering=True)
        f2 = recommend_channel_filter(n2, is_steering=False)

        self.cal_result = {
            "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
            "sampleCountNeutral": len(n1),
            "usedRawStream": self.has_raw_stream,
            "enableMedian": True,
            "ch1": {
                "minUs": 1000,
                "measuredMinUs": max(800, min(ch1_min_meas, m1["centerUs"] - 50)),
                "centerUs": m1["centerUs"],
                "maxUs": 2000,
                "measuredMaxUs": min(2200, max(ch1_max_meas, m1["centerUs"] + 50)),
                "deadzoneUs": m1["deadzoneUs"],
                "reverse": ch1_reverse,
                "alphaSlow": f1["alphaSlow"],
                "alphaFast": f1["alphaFast"],
                "fastDeltaUs": f1["fastDeltaUs"],
                "hysteresisUs": f1["hysteresisUs"],
                "noise": m1,
                "filterStats": f1,
            },
            "ch2": {
                "minUs": 1000,
                "measuredMinUs": max(800, min(ch2_min_meas, m2["centerUs"] - 50)),
                "centerUs": m2["centerUs"],
                "maxUs": 2000,
                "measuredMaxUs": min(2200, max(ch2_max_meas, m2["centerUs"] + 50)),
                "deadzoneUs": m2["deadzoneUs"],
                "reverse": ch2_reverse,
                "alphaSlow": f2["alphaSlow"],
                "alphaFast": f2["alphaFast"],
                "fastDeltaUs": f2["fastDeltaUs"],
                "hysteresisUs": f2["hysteresisUs"],
                "noise": m2,
                "filterStats": f2,
            },
        }

    def apply_calibration_to_firmware(self, payload: dict):
        """Met à jour include/config.h et include/types.h (filtres CH1 & CH2 indépendants)."""
        try:
            enable_median = bool(payload.get("enableMedian", True))
            keep_global_range = bool(payload.get("keepGlobalRange", True))
            ch1 = payload["ch1"]
            ch2 = payload["ch2"]

            def fmt_ch_line(ch):
                c_min = 1000 if keep_global_range else int(ch["minUs"])
                c_max = 2000 if keep_global_range else int(ch["maxUs"])
                c_ctr = int(ch["centerUs"])
                # S'assure que centerUs reste bien entre min et max avec marge
                c_min = min(c_min, c_ctr - 100)
                c_max = max(c_max, c_ctr + 100)
                a_slow = max(0.02, min(1.0, float(ch["alphaSlow"])))
                a_fast = max(a_slow, min(1.0, float(ch["alphaFast"])))
                f_delta = max(5.0, min(200.0, float(ch.get("fastDeltaUs", 30.0))))
                hyst = max(0.0, min(30.0, float(ch["hysteresisUs"])))
                dz = max(0, min(100, int(ch["deadzoneUs"])))
                rev = "true" if ch.get("reverse", False) else "false"
                return (
                    f"    {{{c_min}, {c_ctr}, {c_max}, {dz}, {rev}, DEFAULT_AUX_THRESHOLD, "
                    f"{a_slow:.2f}f, {a_fast:.2f}f, {f_delta:.1f}f, {hyst:.1f}f}},"
                )

            # 1. Mise à jour include/config.h
            with open(CONFIG_H_PATH, "r", encoding="utf-8") as f:
                cfg_txt = f.read()

            cfg_txt, _ = re.subn(
                r"(static constexpr bool ENABLE_MEDIAN_FILTER\s*=\s*)(true|false)(;)",
                rf"\g<1>{'true' if enable_median else 'false'}\g<3>",
                cfg_txt,
                count=1,
            )
            with open(CONFIG_H_PATH, "w", encoding="utf-8") as f:
                f.write(cfg_txt)

            # 2. Mise à jour include/types.h (CH1 et CH2 séparés)
            with open(TYPES_H_PATH, "r", encoding="utf-8") as f:
                typ_txt = f.read()

            typ_txt, n1 = re.subn(
                r"(// CH1 :[^\n]*\n)\s*\{[^}]+\},",
                rf"\g<1>{fmt_ch_line(ch1)}",
                typ_txt,
                count=1,
            )
            typ_txt, n2 = re.subn(
                r"(// CH2 :[^\n]*\n)\s*\{[^}]+\},",
                rf"\g<1>{fmt_ch_line(ch2)}",
                typ_txt,
                count=1,
            )
            if n1 == 0 or n2 == 0:
                return False, "Impossible de localiser CH1/CH2 dans include/types.h"

            with open(TYPES_H_PATH, "w", encoding="utf-8") as f:
                f.write(typ_txt)

            # 3. Sauvegarde du rapport JSON
            with open(REPORT_JSON_PATH, "w", encoding="utf-8") as f:
                json.dump(
                    {
                        "appliedAt": time.strftime("%Y-%m-%d %H:%M:%S"),
                        "enableMedian": enable_median,
                        "keepGlobalRange": keep_global_range,
                        "ch1": ch1,
                        "ch2": ch2,
                        "calibrationAnalysis": self.cal_result,
                    },
                    f,
                    indent=2,
                    ensure_ascii=False,
                )

            return (
                True,
                "Réglages CH1 & CH2 enregistrés dans include/types.h et include/config.h ! "
                "Re-téléversez maintenant la carte (pio run -e nano -t upload ou esp32c3) pour les activer.",
            )
        except Exception as exc:
            return False, f"Erreur lors de l'écriture : {exc}"

    # ------------------------------------------------------------------
    # Connexion Série
    # ------------------------------------------------------------------

    def connect(self, device: str):
        if serial is None:
            return False, "pyserial n'est pas installé"
        if not device:
            return False, "Aucun port sélectionné"

        self.disconnect()
        with self.lock:
            self.demo_mode = False
            self.last_error = ""

        try:
            conn = serial.Serial(device, BAUDRATE, timeout=0.2, exclusive=True)
        except (TypeError, ValueError):
            try:
                conn = serial.Serial(device, BAUDRATE, timeout=0.2)
            except Exception as exc:
                with self.lock:
                    self.last_error = str(exc)
                return False, str(exc)
        except Exception as exc:
            msg = str(exc)
            if "Resource busy" in msg or "exclusively lock" in msg:
                msg = (
                    f"{device} est déjà utilisé par un autre programme "
                    "(fermez le Serial Monitor de PlatformIO ou Arduino IDE)."
                )
            with self.lock:
                self.last_error = msg
            return False, msg

        try:
            time.sleep(0.15)
            conn.reset_input_buffer()
        except Exception:
            pass

        self.reset_peaks()
        conn_stop = threading.Event()
        with self.lock:
            self.stop_event = conn_stop
            self.serial_conn = conn
            self.connected = True
            self.current_port = device
            self.has_raw_stream = False
            self.last_rx_time = 0.0
            self.frame_timestamps.clear()

        self.serial_thread = threading.Thread(
            target=self._serial_loop, args=(conn, conn_stop), daemon=True
        )
        self.serial_thread.start()
        return True, "Connecté"

    def disconnect(self) -> None:
        with self.lock:
            stop_evt = self.stop_event
            conn = self.serial_conn
            prev_thread = self.serial_thread
            self.serial_conn = None
            self.serial_thread = None
            self.connected = False
            self.current_port = ""
            self.channels = [0, 0, 0, 0]
            self.raw_us = [1500, 1500, 1500, 1500]
            self.has_raw_stream = False
            self.failsafe = True
            self.frame_timestamps.clear()
            self.cal_active = False
        stop_evt.set()
        if conn is not None:
            try:
                conn.close()
            except Exception:
                pass
        if prev_thread is not None and prev_thread is not threading.current_thread():
            prev_thread.join(timeout=0.5)

    def _serial_loop(self, conn, conn_stop: threading.Event) -> None:
        consecutive_errors = 0
        while not conn_stop.is_set():
            try:
                raw_line = conn.readline()
                consecutive_errors = 0
                if not raw_line:
                    continue
                line = raw_line.decode("ascii", errors="ignore").strip()
                if not line:
                    continue
                parts = line.split(",")
                if len(parts) < 5:
                    continue
                vals = [int(parts[i]) for i in range(4)]
                fs = int(parts[4]) != 0
                has_raw = len(parts) >= 9
                if has_raw:
                    raw_vals = [int(parts[5 + i]) for i in range(4)]
                    # Utilise le µs brut si valide, sinon repli sur la valeur normalisée
                    us_vals = [
                        float(raw_vals[i]) if 800 <= raw_vals[i] <= 2200 else axis_to_us(vals[i])
                        for i in range(4)
                    ]
                else:
                    us_vals = [axis_to_us(vals[i]) for i in range(4)]

                now = time.monotonic()

                with self.lock:
                    if self.serial_conn is not conn:
                        break
                    self.channels = vals
                    self.raw_us = us_vals
                    self.has_raw_stream = has_raw
                    self.failsafe = fs
                    self.last_rx_time = now
                    self.frame_timestamps.append(now)
                    cutoff = now - 1.0
                    while self.frame_timestamps and self.frame_timestamps[0] < cutoff:
                        self.frame_timestamps.pop(0)
                    if not fs:
                        if not self.has_peaks:
                            self.min_ch = list(vals)
                            self.max_ch = list(vals)
                            self.has_peaks = True
                        else:
                            for i in range(4):
                                if vals[i] < self.min_ch[i]:
                                    self.min_ch[i] = vals[i]
                                if vals[i] > self.max_ch[i]:
                                    self.max_ch[i] = vals[i]
                    self._record_cal_sample_locked(us_vals[0], us_vals[1], fs)
            except ValueError:
                continue
            except Exception as exc:
                if conn_stop.is_set():
                    break
                consecutive_errors += 1
                if consecutive_errors < 5:
                    time.sleep(0.15)
                    continue
                with self.lock:
                    if self.serial_conn is not conn:
                        break
                    self.last_error = (
                        "Port occupé, invalide ou débranché — fermez tout Serial Monitor "
                        "(PlatformIO / Arduino IDE), vérifiez le port USB (/dev/cu.usbserial-* "
                        f"ou /dev/cu.usbmodem-*), puis reconnectez. [{exc}]"
                    )
                self.disconnect()
                break

    def _calibration_payload_locked(self):
        if self.cal_active:
            step = CAL_STEPS[self.cal_step_idx]
            elapsed = max(0.0, time.monotonic() - self.cal_step_start)
            remaining = max(0.0, step["duration"] - elapsed)
            return {
                "active": True,
                "stepIndex": self.cal_step_idx,
                "stepCount": len(CAL_STEPS),
                "stepId": step["id"],
                "title": step["title"],
                "instruction": step["instruction"],
                "progress": min(1.0, elapsed / step["duration"]),
                "remainingSec": round(remaining, 1),
                "result": None,
            }
        return {"active": False, "result": self.cal_result}

    def get_state(self):
        with self.lock:
            if self.demo_mode:
                t = time.monotonic() - self.demo_t0
                # Simule un bruit HF + décalage de trim réaliste (+18 µs sur CH1, -12 µs sur CH2)
                j1 = math.sin(t * 71.0) * 14 + (38 if int(t * 17) % 13 == 0 else 0)
                j2 = math.cos(t * 63.0) * 10 - (28 if int(t * 19) % 11 == 0 else 0)
                if self.cal_active:
                    sid = CAL_STEPS[self.cal_step_idx]["id"]
                    b1 = 1040 if sid == "ch1_left" else (1960 if sid == "ch1_right" else 1518)
                    b2 = 1970 if sid == "ch2_gas" else (1030 if sid == "ch2_brake" else 1488)
                    raw_us = [b1 + j1, b2 + j2, 2000.0, 1500.0]
                else:
                    raw_us = [
                        1518 + math.sin(t * 1.35) * 420 + j1,
                        1488 + math.sin(t * 0.9 - 0.5) * 420 + j2,
                        2000.0 if int(t / 2.2) % 2 == 0 else 1000.0,
                        1500 + math.cos(t * 0.55) * 500,
                    ]
                vals = [
                    int(max(-AXIS_MAX, min(AXIS_MAX, ((u - 1500.0) / 500.0) * AXIS_MAX)))
                    for u in raw_us
                ]
                self.channels = vals
                self.raw_us = raw_us
                self.has_raw_stream = True
                self.failsafe = False
                self._record_cal_sample_locked(raw_us[0], raw_us[1], False)
                if not self.has_peaks:
                    self.min_ch = list(vals)
                    self.max_ch = list(vals)
                    self.has_peaks = True
                else:
                    for i in range(4):
                        self.min_ch[i] = min(self.min_ch[i], vals[i])
                        self.max_ch[i] = max(self.max_ch[i], vals[i])
                return {
                    "channels": list(vals),
                    "rawUs": [round(u, 1) for u in raw_us],
                    "hasRawStream": True,
                    "min": list(self.min_ch),
                    "max": list(self.max_ch),
                    "hasPeaks": True,
                    "failsafe": False,
                    "status": "DEMO",
                    "hz": 60,
                    "connected": False,
                    "demo": True,
                    "port": "",
                    "error": "",
                    "calibration": self._calibration_payload_locked(),
                }

            self._advance_cal_clock_locked()
            now = time.monotonic()
            cutoff = now - 1.0
            while self.frame_timestamps and self.frame_timestamps[0] < cutoff:
                self.frame_timestamps.pop(0)
            hz = len(self.frame_timestamps)
            rx_age = (now - self.last_rx_time) if self.last_rx_time else 999.0

            if not self.connected:
                status = "DISCONNECTED"
            elif rx_age > 0.5:
                status = "WAITING"
            elif self.failsafe:
                status = "FAILSAFE"
            else:
                status = "OK"

            return {
                "channels": list(self.channels),
                "rawUs": [round(u, 1) for u in self.raw_us],
                "hasRawStream": self.has_raw_stream,
                "min": list(self.min_ch),
                "max": list(self.max_ch),
                "hasPeaks": self.has_peaks,
                "failsafe": self.failsafe,
                "status": status,
                "hz": hz,
                "connected": self.connected,
                "demo": False,
                "port": self.current_port,
                "error": self.last_error,
                "calibration": self._calibration_payload_locked(),
            }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>HotRC LCD Monitor — Visualisateur & Filtres Indépendants</title>
<style>
  :root {
    --bg-main: #090e18;
    --bg-panel: #111929;
    --bg-lcd: #0b1322;
    --border: #22314d;
    --text: #f1f5f9;
    --muted: #8da2bf;
    --orange: #ff7a1a;
    --cyan: #22d3ee;
    --green: #22c55e;
    --yellow: #facc15;
    --red: #ef4444;
    --blue: #3b82f6;
    --purple: #a855f7;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "SF Pro Display", "Segoe UI", Roboto, sans-serif;
    background: radial-gradient(circle at top, #131f38 0%, var(--bg-main) 65%);
    color: var(--text);
    min-height: 100vh;
    padding: 16px;
    display: flex; flex-direction: column; gap: 14px;
  }
  .mono { font-family: "SF Mono", Menlo, Consolas, monospace; }

  .topbar {
    background: var(--bg-panel); border: 1px solid var(--border); border-radius: 12px;
    padding: 12px 16px; display: flex; flex-wrap: wrap; align-items: center;
    justify-content: space-between; gap: 12px; box-shadow: 0 8px 24px rgba(0,0,0,0.35);
  }
  .brand { display: flex; align-items: baseline; gap: 10px; }
  .brand-logo { font-size: 22px; font-weight: 900; letter-spacing: 1px; color: var(--orange); text-shadow: 0 0 14px rgba(255,122,26,0.45); }
  .brand-sub { font-size: 13px; font-weight: 700; color: var(--muted); letter-spacing: 1.5px; }
  .raw-pill { font-size: 10px; font-weight: 800; padding: 3px 8px; border-radius: 99px; background: #16233a; color: var(--muted); border: 1px solid var(--border); }
  .raw-pill.live { background: rgba(34,211,238,0.16); color: var(--cyan); border-color: var(--cyan); }

  .controls { display: flex; flex-wrap: wrap; align-items: center; gap: 8px; }
  select, button {
    border-radius: 8px; border: 1px solid var(--border); font-size: 13px; font-weight: 600;
    padding: 7px 12px; color: var(--text); background: var(--bg-lcd); cursor: pointer;
    transition: all 0.15s ease;
  }
  select { min-width: 220px; }
  button:hover { filter: brightness(1.18); }
  .btn-primary { background: var(--blue); border-color: var(--blue); }
  .btn-danger { background: var(--red); border-color: var(--red); }
  .btn-cal { background: #3b220d; border-color: var(--orange); color: #ffd7b5; }
  .btn-cal.active { background: var(--orange); color: #090e18; }
  .btn-success { background: var(--green); border-color: var(--green); color: #090e18; font-weight: 800; }
  .btn-demo { background: #2d1b4e; border-color: #5b319c; }
  .btn-demo.active { background: var(--purple); border-color: var(--purple); }
  .hz { min-width: 66px; text-align: center; font-size: 13px; color: var(--cyan); font-weight: 700; }
  .badge { padding: 6px 12px; border-radius: 999px; font-size: 12px; font-weight: 800; letter-spacing: 0.8px; color: #090e18; background: var(--yellow); }
  .badge.ok { background: var(--green); box-shadow: 0 0 12px rgba(34,197,94,0.45); }
  .badge.fs { background: var(--red); color: #fff; box-shadow: 0 0 14px rgba(239,68,68,0.6); }
  .badge.demo { background: var(--purple); color: #fff; }

  .banner { display: none; padding: 10px 14px; border-radius: 10px; font-size: 13px; font-weight: 600; }
  .banner.err { background: rgba(239,68,68,0.16); border: 1px solid var(--red); color: #fecaca; }
  .banner.ok  { background: rgba(34,197,94,0.16); border: 1px solid var(--green); color: #bbf7d0; }

  /* Panneau Étalonnage & Filtres séparés CH1 / CH2 */
  .cal-panel {
    display: none; background: linear-gradient(180deg, #162238 0%, var(--bg-panel) 100%);
    border: 1.5px solid var(--orange); border-radius: 14px; padding: 16px 18px;
    flex-direction: column; gap: 14px; box-shadow: 0 10px 28px rgba(0,0,0,0.45);
  }
  .cal-panel.open { display: flex; }
  .cal-step-box {
    background: var(--bg-lcd); border: 1px solid var(--orange); border-radius: 10px;
    padding: 16px; display: flex; flex-direction: column; gap: 10px;
  }
  .cal-step-title { font-size: 14px; font-weight: 800; color: var(--orange); }
  .cal-instruction { font-size: 20px; font-weight: 800; color: #fff; }
  .cal-progress-bg { width: 100%; height: 12px; background: #192438; border-radius: 99px; overflow: hidden; }
  .cal-progress-bar { height: 100%; background: linear-gradient(90deg, var(--orange), var(--yellow)); width: 0%; transition: width 0.08s linear; }

  .filter-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  @media (max-width: 860px) { .filter-grid { grid-template-columns: 1fr; } }
  .cal-card {
    background: var(--bg-lcd); border: 1px solid var(--border); border-radius: 10px;
    padding: 12px 14px; display: flex; flex-direction: column; gap: 8px; font-size: 12px;
  }
  .cal-card h4 { font-size: 13px; display: flex; justify-content: space-between; align-items: center; }
  .slider-row { display: flex; align-items: center; gap: 8px; font-size: 12px; }
  .slider-row .lbl { width: 132px; color: var(--muted); }
  .slider-row input[type="range"] { flex: 1; accent-color: var(--cyan); }
  .slider-row .val { width: 58px; text-align: right; font-weight: 700; }

  .options-bar {
    display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
    gap: 12px; background: var(--bg-lcd); border: 1px solid var(--border);
    border-radius: 10px; padding: 10px 14px; font-size: 12px;
  }
  .opt-checks { display: flex; flex-wrap: wrap; gap: 16px; align-items: center; }
  .opt-checks label { display: flex; align-items: center; gap: 6px; cursor: pointer; font-weight: 600; }

  .scope-box { background: #070c15; border: 1px solid var(--border); border-radius: 10px; padding: 8px 10px; }
  .scope-title { display: flex; justify-content: space-between; font-size: 11px; font-weight: 700; color: var(--muted); margin-bottom: 4px; }
  canvas.scope { width: 100%; height: 96px; display: block; }

  .grid { display: grid; grid-template-columns: 1.35fr 1fr; gap: 14px; flex: 1; }
  @media (max-width: 820px) { .grid { grid-template-columns: 1fr; } }

  .panel {
    background: var(--bg-panel); border: 1px solid var(--border); border-radius: 14px;
    padding: 14px 18px; display: flex; flex-direction: column; gap: 12px;
    box-shadow: 0 8px 24px rgba(0,0,0,0.3);
  }
  .panel-header { display: flex; align-items: center; justify-content: space-between; gap: 10px; flex-wrap: wrap; }
  .panel-title { font-size: 13px; font-weight: 800; letter-spacing: 1px; }
  .panel-state { font-size: 14px; font-weight: 800; }

  .lcd-box {
    background: var(--bg-lcd); border: 1px solid #1b2840; border-radius: 12px;
    padding: 14px; flex: 1; display: flex; flex-direction: column;
    align-items: center; justify-content: center; gap: 14px;
  }
  .readout {
    text-align: center; font-size: 13px; font-weight: 700; color: var(--text);
    background: #0d1526; border: 1px solid #1e2d48; border-radius: 8px; padding: 7px 12px;
  }

  .hbar-wrap { width: 100%; position: relative; height: 22px; background: #152136; border: 1px solid var(--border); border-radius: 6px; }
  .hbar-fill { position: absolute; top: 2px; bottom: 2px; border-radius: 4px; }
  .hbar-center { position: absolute; left: 50%; top: -4px; bottom: -4px; width: 2px; background: #fff; transform: translateX(-50%); }
  .hbar-peak { position: absolute; top: -3px; bottom: -3px; width: 2px; background: var(--orange); }

  .throttle-wrap { display: flex; align-items: stretch; justify-content: center; gap: 14px; width: 100%; height: 250px; }
  .th-scale { display: flex; flex-direction: column; justify-content: space-between; font-size: 11px; font-weight: 700; color: var(--muted); }
  .th-scale.left { text-align: right; }
  .th-scale.right { text-align: left; }
  .th-track { width: 78px; background: #152136; border: 2px solid var(--border); border-radius: 10px; position: relative; }
  .th-fill { position: absolute; left: 4px; right: 4px; border-radius: 5px; }
  .th-midline { position: absolute; top: 50%; left: -6px; right: -6px; height: 2px; background: #fff; transform: translateY(-50%); }
  .th-peak { position: absolute; left: -5px; right: -5px; height: 2px; background: var(--orange); }
  .th-pointer {
    position: absolute; left: -12px; width: 0; height: 0;
    border-top: 6px solid transparent; border-bottom: 6px solid transparent;
    border-left: 10px solid var(--cyan); transform: translateY(-50%);
  }

  .monitor-rows { display: flex; flex-direction: column; gap: 10px; }
  .mon-row { display: grid; grid-template-columns: 155px 1fr 220px; align-items: center; gap: 14px; }
  @media (max-width: 720px) { .mon-row { grid-template-columns: 110px 1fr 150px; } }
  .mon-label { display: flex; align-items: center; gap: 8px; font-size: 13px; font-weight: 700; }
  .ch-tag { color: var(--orange); font-weight: 800; }
  .mon-right { display: flex; align-items: center; justify-content: space-between; gap: 8px; font-size: 13px; font-weight: 700; }
  .aux-pill {
    padding: 3px 10px; border-radius: 6px; font-size: 11px; font-weight: 800;
    border: 1px solid var(--border); background: #192438; color: var(--muted); min-width: 48px; text-align: center;
  }
  .aux-pill.on { background: var(--green); border-color: var(--green); color: #090e18; box-shadow: 0 0 10px rgba(34,197,94,0.45); }
  .peak-txt { font-size: 11px; color: var(--orange); }
</style>
</head>
<body>

  <div class="topbar">
    <div class="brand">
      <span class="brand-logo">HOTRC</span>
      <span class="brand-sub">LCD INPUT MONITOR</span>
      <span id="rawPill" class="raw-pill mono">SIGNAL NORMALISÉ</span>
    </div>
    <div class="controls">
      <select id="portSelect"></select>
      <button onclick="refreshPorts()" title="Actualiser les ports USB">↻</button>
      <button id="connectBtn" class="btn-primary" onclick="toggleConnect()">Connecter</button>
      <button id="calToggleBtn" class="btn-cal" onclick="toggleCalPanel()">⚙ Filtres & Trim</button>
      <button id="demoBtn" class="btn-demo" onclick="toggleDemo()">Démo</button>
      <span id="hzLabel" class="hz mono">0 Hz</span>
      <span id="statusBadge" class="badge mono">DÉCONNECTÉ</span>
    </div>
  </div>

  <div id="errorBanner" class="banner err"></div>
  <div id="okBanner" class="banner ok"></div>

  <!-- Panneau Filtres Adaptatifs Séparés CH1/CH2, Trim & Étalonnage -->
  <div id="calPanel" class="cal-panel">
    <div class="panel-header">
      <span class="panel-title" style="color: var(--orange);">FILTRES ADAPTATIFS INDÉPENDANTS (CH1 VOLANT / CH2 GAZ) & TRIM</span>
      <div style="display:flex; gap:8px; flex-wrap:wrap;">
        <button class="btn-primary" onclick="captureQuickTrim()" title="Recale uniquement le neutre/trim actuel sans toucher à la plage globale">🎯 Recaler Trim / Neutre</button>
        <button id="startCalBtn" class="btn-cal active" onclick="startCalibration()">▶ Séquence auto (13 s)</button>
        <button id="cancelCalBtn" style="display:none;" class="btn-danger" onclick="cancelCalibration()">Annuler</button>
        <button onclick="toggleCalPanel()">Fermer</button>
      </div>
    </div>

    <div id="calStepBox" class="cal-step-box" style="display:none;">
      <div style="display:flex; justify-content:space-between; align-items:center;">
        <span id="calStepTitle" class="cal-step-title"></span>
        <span id="calCountdown" class="mono" style="font-size:18px; font-weight:900; color:var(--yellow);"></span>
      </div>
      <div id="calInstruction" class="cal-instruction"></div>
      <div class="cal-progress-bg"><div id="calProgressBar" class="cal-progress-bar"></div></div>
    </div>

    <!-- Réglages séparés CH1 (Volant) et CH2 (Gaz) + Oscilloscopes en direct -->
    <div class="filter-grid">
      <!-- CH1 Volant -->
      <div class="cal-card">
        <h4 style="color:var(--cyan);">
          <span>CH1 — VOLANT (Direction / ST)</span>
          <span id="ch1NoiseTag" class="mono" style="font-size:11px; color:var(--orange);"></span>
        </h4>
        <div class="slider-row">
          <span class="lbl">Alpha lent (anti-jitter)</span>
          <input id="c1Slow" type="range" min="0.02" max="0.40" step="0.01" value="0.08" oninput="syncSliders()" />
          <span id="c1SlowV" class="val mono">0.08</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Alpha rapide (réactivité)</span>
          <input id="c1Fast" type="range" min="0.25" max="1.00" step="0.05" value="0.65" oninput="syncSliders()" />
          <span id="c1FastV" class="val mono">0.65</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Hystérésis (anti-trembl.)</span>
          <input id="c1Hyst" type="range" min="0" max="15" step="0.5" value="4.0" oninput="syncSliders()" />
          <span id="c1HystV" class="val mono">4.0 µs</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Zone morte (Deadzone)</span>
          <input id="c1Dz" type="range" min="0" max="50" step="1" value="15" oninput="syncSliders()" />
          <span id="c1DzV" class="val mono">±15 µs</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Neutre / Trim (centre)</span>
          <input id="c1Ctr" type="range" min="1350" max="1650" step="1" value="1500" oninput="syncSliders()" />
          <span id="c1CtrV" class="val mono">1500 µs</span>
        </div>
        <div style="display:flex; justify-content:space-between; align-items:center; padding-top:2px;">
          <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
            <input id="c1Rev" type="checkbox" /> <span>Inverser direction (Reverse)</span>
          </label>
          <span id="c1RangeLbl" class="mono" style="color:var(--muted);">Plage : 1000..2000 µs</span>
        </div>
        <div class="scope-box">
          <div class="scope-title mono">
            <span>CH1 Brut (orange) vs Filtré (cyan)</span>
            <span id="scopeStat1" style="color:var(--cyan);">Δ brut: 0 → filtré: 0 µs</span>
          </div>
          <canvas id="scope1" class="scope" width="460" height="96"></canvas>
        </div>
      </div>

      <!-- CH2 Gaz / Frein -->
      <div class="cal-card">
        <h4 style="color:var(--green);">
          <span>CH2 — GAZ / FREIN (Throttle / TH)</span>
          <span id="ch2NoiseTag" class="mono" style="font-size:11px; color:var(--orange);"></span>
        </h4>
        <div class="slider-row">
          <span class="lbl">Alpha lent (anti-jitter)</span>
          <input id="c2Slow" type="range" min="0.02" max="0.40" step="0.01" value="0.14" oninput="syncSliders()" />
          <span id="c2SlowV" class="val mono">0.14</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Alpha rapide (réactivité)</span>
          <input id="c2Fast" type="range" min="0.25" max="1.00" step="0.05" value="0.75" oninput="syncSliders()" />
          <span id="c2FastV" class="val mono">0.75</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Hystérésis (anti-trembl.)</span>
          <input id="c2Hyst" type="range" min="0" max="15" step="0.5" value="3.0" oninput="syncSliders()" />
          <span id="c2HystV" class="val mono">3.0 µs</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Zone morte (Deadzone)</span>
          <input id="c2Dz" type="range" min="0" max="50" step="1" value="20" oninput="syncSliders()" />
          <span id="c2DzV" class="val mono">±20 µs</span>
        </div>
        <div class="slider-row">
          <span class="lbl">Neutre / Trim (centre)</span>
          <input id="c2Ctr" type="range" min="1350" max="1650" step="1" value="1500" oninput="syncSliders()" />
          <span id="c2CtrV" class="val mono">1500 µs</span>
        </div>
        <div style="display:flex; justify-content:space-between; align-items:center; padding-top:2px;">
          <label style="display:flex; align-items:center; gap:6px; cursor:pointer;">
            <input id="c2Rev" type="checkbox" /> <span>Inverser gaz/frein (Reverse)</span>
          </label>
          <span id="c2RangeLbl" class="mono" style="color:var(--muted);">Plage : 1000..2000 µs</span>
        </div>
        <div class="scope-box">
          <div class="scope-title mono">
            <span>CH2 Brut (orange) vs Filtré (vert)</span>
            <span id="scopeStat2" style="color:var(--green);">Δ brut: 0 → filtré: 0 µs</span>
          </div>
          <canvas id="scope2" class="scope" width="460" height="96"></canvas>
        </div>
      </div>
    </div>

    <div class="options-bar">
      <div class="opt-checks">
        <label><input id="medianCheck" type="checkbox" checked /> Pré-filtre Médian-3 (anti-pics HF)</label>
        <label title="Garde [1000..2000 µs] pour que le bouton D/R (Range) de votre télécommande HotRC reste proportionnel">
          <input id="keepGlobalRange" type="checkbox" checked onchange="syncSliders()" />
          Conserver la plage globale 1000–2000 µs (compatible D/R / Range radio)
        </label>
        <label title="Applique l'aperçu de vos curseurs directement sur le volant et la jauge ci-dessous">
          <input id="previewOnGauges" type="checkbox" checked />
          Prévisualiser le filtre sur le volant & les gaz
        </label>
      </div>
      <button class="btn-success" onclick="applyCalibration()">💾 Appliquer dans le firmware (types.h & config.h)</button>
    </div>
  </div>

  <!-- Cockpit principal -->
  <div class="grid">
    <div class="panel">
      <div class="panel-header">
        <span class="panel-title" style="color: var(--cyan);">CH1 • ST — DIRECTION (VOLANT)</span>
        <span id="stState" class="panel-state mono">NEUTRE</span>
      </div>
      <div class="lcd-box">
        <svg viewBox="0 0 320 220" width="100%" style="max-width: 340px; height: auto;">
          <path d="M 60 120 A 100 100 0 0 1 260 120" fill="none" stroke="#22314d" stroke-width="6" stroke-linecap="round"/>
          <path id="stArc" d="" fill="none" stroke="#22d3ee" stroke-width="7" stroke-linecap="round"/>
          <text x="48" y="124" fill="#8da2bf" font-size="11" font-family="Menlo,monospace" text-anchor="end">G 1000</text>
          <text x="272" y="124" fill="#8da2bf" font-size="11" font-family="Menlo,monospace" text-anchor="start">2000 D</text>
          <text x="160" y="14" fill="#8da2bf" font-size="11" font-family="Menlo,monospace" text-anchor="middle">1500 µs</text>
          <line x1="160" y1="18" x2="160" y2="26" stroke="#f1f5f9" stroke-width="2"/>
          <g id="wheelGroup" transform="rotate(0 160 120)">
            <line x1="160" y1="120" x2="86" y2="120" stroke="#334155" stroke-width="14" stroke-linecap="round"/>
            <line x1="160" y1="120" x2="234" y2="120" stroke="#334155" stroke-width="14" stroke-linecap="round"/>
            <line x1="160" y1="120" x2="160" y2="194" stroke="#334155" stroke-width="14" stroke-linecap="round"/>
            <circle cx="160" cy="120" r="80" fill="none" stroke="#1e293b" stroke-width="18"/>
            <circle cx="160" cy="120" r="80" fill="none" stroke="#475569" stroke-width="2"/>
            <line x1="160" y1="31" x2="160" y2="49" stroke="#ff7a1a" stroke-width="10"/>
            <circle cx="160" cy="120" r="24" fill="#111929" stroke="#22d3ee" stroke-width="2.5"/>
            <text x="160" y="125" fill="#f1f5f9" font-size="13" font-weight="800" text-anchor="middle">ST</text>
          </g>
        </svg>
        <div class="hbar-wrap">
          <div id="stBarFill" class="hbar-fill" style="background: var(--cyan);"></div>
          <div id="stPeakMin" class="hbar-peak" style="display:none;"></div>
          <div id="stPeakMax" class="hbar-peak" style="display:none;"></div>
          <div class="hbar-center"></div>
        </div>
      </div>
      <div id="stReadout" class="readout mono">1500 µs  |  +0.0 %  |  int16: 0</div>
    </div>

    <div class="panel">
      <div class="panel-header">
        <span class="panel-title" style="color: var(--green);">CH2 • TH — GAZ / FREIN</span>
        <span id="thState" class="panel-state mono">NEUTRE</span>
      </div>
      <div class="lcd-box">
        <div class="throttle-wrap">
          <div class="th-scale left mono">
            <span>2000 µs</span><span>1750 µs</span><span style="color:#fff;">1500 µs</span><span>1250 µs</span><span>1000 µs</span>
          </div>
          <div class="th-track">
            <div id="thFill" class="th-fill"></div>
            <div id="thPeakMin" class="th-peak" style="display:none;"></div>
            <div id="thPeakMax" class="th-peak" style="display:none;"></div>
            <div class="th-midline"></div>
            <div id="thPointer" class="th-pointer" style="top: 50%;"></div>
          </div>
          <div class="th-scale right mono">
            <span style="color: var(--green);">+100% GAZ ▲</span><span style="color: var(--green);">+50%</span>
            <span style="color:#fff;">NEUTRE</span>
            <span style="color: var(--red);">-50%</span><span style="color: var(--red);">-100% FREIN ▼</span>
          </div>
        </div>
      </div>
      <div id="thReadout" class="readout mono">1500 µs  |  +0.0 %  |  int16: 0</div>
    </div>
  </div>

  <!-- Servo Monitor 4 canaux -->
  <div class="panel">
    <div class="panel-header">
      <span class="panel-title" style="color: var(--muted);">SERVO MONITOR  —  1000 µs (-100%)  •  1500 µs (Neutre)  •  2000 µs (+100%)</span>
      <button onclick="resetPeaks()">Reset Min/Max</button>
    </div>
    <div class="lcd-box" style="align-items: stretch; padding: 14px 16px;">
      <div class="monitor-rows" id="monitorRows"></div>
    </div>
  </div>

<script>
const AXIS_MAX = 32767;
const AUX_THRESHOLD = 8000;
let isConnected = false;
let isDemo = false;
let lastCalTimestamp = null;
let measuredBounds = { c1Min: 1000, c1Max: 2000, c2Min: 1000, c2Max: 2000 };

// État temps réel des 2 chaînes de filtrage (réplique exacte de SignalProcessor C++)
const SCOPE_LEN = 120;
const chFilterState = [
  { raw: [], filt: [], med: [1500, 1500, 1500], medIdx: 0, ema: 1500, stable: 1500 },
  { raw: [], filt: [], med: [1500, 1500, 1500], medIdx: 0, ema: 1500, stable: 1500 },
];

const CH_META = [
  { code: "CH1", name: "ST Direction", color: "#22d3ee", aux: false },
  { code: "CH2", name: "TH Gaz / Frein", color: "#22c55e", aux: false },
  { code: "CH3", name: "AUX 1", color: "#3b82f6", aux: true },
  { code: "CH4", name: "AUX 2", color: "#a855f7", aux: true },
];

const monContainer = document.getElementById("monitorRows");
CH_META.forEach((m, i) => {
  const row = document.createElement("div");
  row.className = "mon-row";
  row.innerHTML = `
    <div class="mon-label"><span class="ch-tag mono">${m.code}</span><span>${m.name}</span></div>
    <div class="hbar-wrap">
      <div id="mFill${i}" class="hbar-fill" style="background:${m.color};"></div>
      <div id="mPMin${i}" class="hbar-peak" style="display:none;"></div>
      <div id="mPMax${i}" class="hbar-peak" style="display:none;"></div>
      <div class="hbar-center"></div>
    </div>
    <div class="mon-right mono">
      <span id="mVal${i}">1500 µs  +0.0%</span>
      ${m.aux ? `<span id="mAux${i}" class="aux-pill">OFF</span>` : `<span id="mPeak${i}" class="peak-txt"></span>`}
    </div>
  `;
  monContainer.appendChild(row);
});

function toUs(v) { return 1500 + (v / AXIS_MAX) * 500; }
function toPct(v) { return (v / AXIS_MAX) * 100; }
function fmtSigned(n, d=1) { return (n >= 0 ? "+" : "") + n.toFixed(d); }
function med3(a, b, c) { return [a, b, c].sort((x, y) => x - y)[1]; }
function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

function readChannelParams(idx) {
  const p = idx === 0 ? "c1" : "c2";
  const keepGlobal = document.getElementById("keepGlobalRange").checked;
  const minUs = keepGlobal ? 1000 : (idx === 0 ? measuredBounds.c1Min : measuredBounds.c2Min);
  const maxUs = keepGlobal ? 2000 : (idx === 0 ? measuredBounds.c1Max : measuredBounds.c2Max);
  return {
    minUs,
    maxUs,
    centerUs: parseInt(document.getElementById(p + "Ctr").value, 10),
    deadzoneUs: parseInt(document.getElementById(p + "Dz").value, 10),
    reverse: document.getElementById(p + "Rev").checked,
    alphaSlow: parseFloat(document.getElementById(p + "Slow").value),
    alphaFast: parseFloat(document.getElementById(p + "Fast").value),
    fastDeltaUs: idx === 0 ? 30.0 : 25.0,
    hysteresisUs: parseFloat(document.getElementById(p + "Hyst").value),
  };
}

function syncSliders() {
  for (let i = 0; i < 2; i++) {
    const p = i === 0 ? "c1" : "c2";
    const prm = readChannelParams(i);
    document.getElementById(p + "SlowV").textContent = prm.alphaSlow.toFixed(2);
    document.getElementById(p + "FastV").textContent = prm.alphaFast.toFixed(2);
    document.getElementById(p + "HystV").textContent = prm.hysteresisUs.toFixed(1) + " µs";
    document.getElementById(p + "DzV").textContent = "±" + prm.deadzoneUs + " µs";
    document.getElementById(p + "CtrV").textContent = prm.centerUs + " µs";
    document.getElementById(p + "RangeLbl").textContent = `Plage : ${prm.minUs}..${prm.maxUs} µs`;
  }
}

function normalizeLikeFirmware(pulseUs, prm) {
  const delta = pulseUs - prm.centerUs;
  let norm = 0;
  if (Math.abs(delta) > prm.deadzoneUs) {
    if (delta > 0) {
      const span = prm.maxUs - prm.centerUs - prm.deadzoneUs;
      norm = span > 1 ? (delta - prm.deadzoneUs) / span : 1;
    } else {
      const span = prm.centerUs - prm.minUs - prm.deadzoneUs;
      norm = span > 1 ? (delta + prm.deadzoneUs) / span : -1;
    }
  }
  norm = clamp(norm, -1, 1);
  if (prm.reverse) norm = -norm;
  return Math.round(norm * AXIS_MAX);
}

function stepAdaptiveFilter(idx, rawUsVal) {
  const sd = chFilterState[idx];
  const prm = readChannelParams(idx);
  const useMed = document.getElementById("medianCheck").checked;

  let inp = rawUsVal;
  if (useMed) {
    sd.med[sd.medIdx] = rawUsVal;
    sd.medIdx = (sd.medIdx + 1) % 3;
    inp = med3(sd.med[0], sd.med[1], sd.med[2]);
  }
  const diff = Math.abs(inp - sd.ema);
  let blend = clamp((diff - 10.0) / prm.fastDeltaUs, 0, 1);
  blend = blend * blend;
  const aSlow = prm.alphaSlow;
  const aFast = Math.max(aSlow, prm.alphaFast);
  const dynAlpha = aSlow + (aFast - aSlow) * blend;
  sd.ema = dynAlpha * inp + (1 - dynAlpha) * sd.ema;

  if (prm.hysteresisUs <= 0 || Math.abs(sd.ema - sd.stable) >= prm.hysteresisUs) {
    sd.stable = sd.ema;
  }

  sd.raw.push(rawUsVal);
  sd.filt.push(sd.stable);
  if (sd.raw.length > SCOPE_LEN) { sd.raw.shift(); sd.filt.shift(); }
  return { stableUs: sd.stable, axis: normalizeLikeFirmware(sd.stable, prm) };
}

function drawScope(idx, canvasId, statId, color) {
  if (!document.getElementById("calPanel").classList.contains("open")) return;
  const sd = chFilterState[idx];
  if (!sd.raw.length) return;

  const canvas = document.getElementById(canvasId);
  const ctx = canvas.getContext("2d");
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);

  const minV = Math.min(...sd.raw), maxV = Math.max(...sd.raw);
  const mid = (minV + maxV) / 2;
  const halfSpan = Math.max(30, (maxV - minV) * 0.65);

  ctx.strokeStyle = "#1e2d48"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(0, H / 2); ctx.lineTo(W, H / 2); ctx.stroke();

  const mapY = (v) => H / 2 - ((v - mid) / halfSpan) * (H * 0.44);
  const stepX = W / (SCOPE_LEN - 1);

  ctx.strokeStyle = "rgba(255, 122, 26, 0.55)"; ctx.lineWidth = 1.5;
  ctx.beginPath();
  sd.raw.forEach((v, i) => {
    const x = i * stepX, y = mapY(v);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();

  ctx.strokeStyle = color; ctx.lineWidth = 2.4;
  ctx.beginPath();
  sd.filt.forEach((v, i) => {
    const x = i * stepX, y = mapY(v);
    if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
  });
  ctx.stroke();

  const rawP2p = maxV - minV;
  const filtP2p = Math.max(...sd.filt) - Math.min(...sd.filt);
  document.getElementById(statId).textContent = `Δ brut: ${rawP2p.toFixed(0)} → filtré: ${filtP2p.toFixed(0)} µs`;
}

function setHBar(fillEl, norm, color) {
  const pct = clamp(norm, -1, 1) * 50;
  fillEl.style.background = color;
  if (pct >= 0) { fillEl.style.left = "50%"; fillEl.style.width = pct + "%"; }
  else { fillEl.style.left = (50 + pct) + "%"; fillEl.style.width = (-pct) + "%"; }
}

function setArc(norm, color) {
  const arc = document.getElementById("stArc");
  arc.setAttribute("stroke", color);
  if (Math.abs(norm) < 0.01) { arc.setAttribute("d", ""); return; }
  const angleRad = norm * (Math.PI / 2);
  const cx = 160, cy = 120, r = 100;
  const x2 = cx + r * Math.sin(angleRad);
  const y2 = cy - r * Math.cos(angleRad);
  const sweep = norm > 0 ? 1 : 0;
  arc.setAttribute("d", `M ${cx} ${cy - r} A ${r} ${r} 0 0 ${sweep} ${x2.toFixed(1)} ${y2.toFixed(1)}`);
}

function renderCalibration(cal) {
  const stepBox = document.getElementById("calStepBox");
  const startBtn = document.getElementById("startCalBtn");
  const cancelBtn = document.getElementById("cancelCalBtn");

  if (cal && cal.active) {
    document.getElementById("calPanel").classList.add("open");
    stepBox.style.display = "flex";
    startBtn.style.display = "none";
    cancelBtn.style.display = "inline-block";
    document.getElementById("calStepTitle").textContent = cal.title;
    document.getElementById("calInstruction").textContent = cal.instruction;
    document.getElementById("calCountdown").textContent = cal.remainingSec.toFixed(1) + " s";
    document.getElementById("calProgressBar").style.width = (cal.progress * 100).toFixed(1) + "%";
  } else {
    stepBox.style.display = "none";
    startBtn.style.display = "inline-block";
    cancelBtn.style.display = "none";
  }

  if (cal && cal.result && cal.result.timestamp !== lastCalTimestamp) {
    lastCalTimestamp = cal.result.timestamp;
    const c1 = cal.result.ch1, c2 = cal.result.ch2;
    measuredBounds = {
      c1Min: c1.measuredMinUs, c1Max: c1.measuredMaxUs,
      c2Min: c2.measuredMinUs, c2Max: c2.measuredMaxUs,
    };

    document.getElementById("c1Slow").value = c1.alphaSlow;
    document.getElementById("c1Fast").value = c1.alphaFast;
    document.getElementById("c1Hyst").value = c1.hysteresisUs;
    document.getElementById("c1Dz").value = c1.deadzoneUs;
    document.getElementById("c1Ctr").value = clamp(c1.centerUs, 1350, 1650);
    document.getElementById("c1Rev").checked = c1.reverse;
    document.getElementById("ch1NoiseTag").textContent =
      `Bruit: ${c1.filterStats.rawP2pUs} → ${c1.filterStats.filteredP2pUs} µs (-${c1.filterStats.reductionPct}%)`;

    document.getElementById("c2Slow").value = c2.alphaSlow;
    document.getElementById("c2Fast").value = c2.alphaFast;
    document.getElementById("c2Hyst").value = c2.hysteresisUs;
    document.getElementById("c2Dz").value = c2.deadzoneUs;
    document.getElementById("c2Ctr").value = clamp(c2.centerUs, 1350, 1650);
    document.getElementById("c2Rev").checked = c2.reverse;
    document.getElementById("ch2NoiseTag").textContent =
      `Bruit: ${c2.filterStats.rawP2pUs} → ${c2.filterStats.filteredP2pUs} µs (-${c2.filterStats.reductionPct}%)`;

    syncSliders();
    const ok = document.getElementById("okBanner");
    ok.textContent = "Analyse terminée ! Ajustez les curseurs CH1/CH2 en direct si besoin, puis cliquez sur « Appliquer dans le firmware ».";
    ok.style.display = "block";
  }
}

function render(s) {
  isConnected = s.connected;
  isDemo = s.demo;

  const connBtn = document.getElementById("connectBtn");
  connBtn.textContent = isConnected ? "Déconnecter" : "Connecter";
  connBtn.className = isConnected ? "btn-danger" : "btn-primary";

  const demoBtn = document.getElementById("demoBtn");
  demoBtn.textContent = isDemo ? "Stop Démo" : "Démo";
  demoBtn.className = isDemo ? "btn-demo active" : "btn-demo";

  const rawPill = document.getElementById("rawPill");
  if (s.hasRawStream) { rawPill.textContent = "RAW µs ACTIF"; rawPill.className = "raw-pill mono live"; }
  else { rawPill.textContent = "CSV 5 COL. (REFLASHER POUR RAW µs)"; rawPill.className = "raw-pill mono"; }

  const errEl = document.getElementById("errorBanner");
  if (s.error) { errEl.textContent = "Erreur Série : " + s.error; errEl.style.display = "block"; }
  else { errEl.style.display = "none"; }

  const badge = document.getElementById("statusBadge");
  const hzEl = document.getElementById("hzLabel");
  if (s.status === "DEMO") { badge.textContent = "MODE DÉMO"; badge.className = "badge mono demo"; hzEl.textContent = "SIM 60Hz"; }
  else if (s.status === "OK") { badge.textContent = "RF LINK OK"; badge.className = "badge mono ok"; hzEl.textContent = s.hz + " Hz"; }
  else if (s.status === "FAILSAFE") { badge.textContent = "FAILSAFE"; badge.className = "badge mono fs"; hzEl.textContent = s.hz + " Hz"; }
  else if (s.status === "WAITING") { badge.textContent = "EN ATTENTE"; badge.className = "badge mono"; hzEl.textContent = "0 Hz"; }
  else { badge.textContent = "DÉCONNECTÉ"; badge.className = "badge mono"; hzEl.textContent = "0 Hz"; }

  renderCalibration(s.calibration);

  const fs = s.failsafe;
  const rawArr = s.rawUs || s.channels.map(toUs);

  // Applique le filtre adaptatif indépendant en temps réel sur l'oscilloscope (et en aperçu si activé)
  const sim1 = stepAdaptiveFilter(0, rawArr[0]);
  const sim2 = stepAdaptiveFilter(1, rawArr[1]);
  drawScope(0, "scope1", "scopeStat1", "#22d3ee");
  drawScope(1, "scope2", "scopeStat2", "#22c55e");

  const usePreview = document.getElementById("calPanel").classList.contains("open")
                     && document.getElementById("previewOnGauges").checked
                     && !fs;

  const ch1 = usePreview ? sim1.axis : s.channels[0];
  const ch2 = usePreview ? sim2.axis : s.channels[1];
  const us1 = usePreview ? sim1.stableUs : rawArr[0];
  const us2 = usePreview ? sim2.stableUs : rawArr[1];

  // CH1 Steering
  const n1 = clamp(ch1 / AXIS_MAX, -1, 1);
  const pct1 = toPct(ch1);
  document.getElementById("wheelGroup").setAttribute("transform", `rotate(${(n1 * 90).toFixed(1)} 160 120)`);
  setArc(n1, fs ? "#ef4444" : "#22d3ee");
  setHBar(document.getElementById("stBarFill"), n1, fs ? "#ef4444" : "#22d3ee");

  const stState = document.getElementById("stState");
  if (fs) { stState.textContent = "FAILSAFE"; stState.style.color = "#ef4444"; }
  else if (Math.abs(pct1) < 1.5) { stState.textContent = "NEUTRE (DROIT)"; stState.style.color = "#f1f5f9"; }
  else if (pct1 < 0) { stState.textContent = `◀ GAUCHE ${Math.abs(pct1).toFixed(0)}%`; stState.style.color = "#22d3ee"; }
  else { stState.textContent = `DROITE ${pct1.toFixed(0)}% ▶`; stState.style.color = "#22d3ee"; }
  document.getElementById("stReadout").textContent =
    `brut: ${rawArr[0].toFixed(0)} µs  |  filtré: ${us1.toFixed(0)} µs  |  ${fmtSigned(pct1)} %`;

  const stPMin = document.getElementById("stPeakMin"), stPMax = document.getElementById("stPeakMax");
  if (s.hasPeaks) {
    stPMin.style.display = stPMax.style.display = "block";
    stPMin.style.left = (50 + (s.min[0] / AXIS_MAX) * 50) + "%";
    stPMax.style.left = (50 + (s.max[0] / AXIS_MAX) * 50) + "%";
  } else { stPMin.style.display = stPMax.style.display = "none"; }

  // CH2 Throttle / Brake
  const n2 = clamp(ch2 / AXIS_MAX, -1, 1);
  const pct2 = toPct(ch2);
  const thFill = document.getElementById("thFill");
  if (n2 >= 0) {
    thFill.style.top = (50 - n2 * 50) + "%";
    thFill.style.height = (n2 * 50) + "%";
    thFill.style.background = n2 > 0.85 ? "linear-gradient(#facc15,#22c55e)" : "#22c55e";
  } else {
    thFill.style.top = "50%";
    thFill.style.height = (-n2 * 50) + "%";
    thFill.style.background = n2 < -0.75 ? "#ef4444" : "#ff7a1a";
  }
  document.getElementById("thPointer").style.top = (50 - n2 * 50) + "%";

  const thState = document.getElementById("thState");
  if (fs) { thState.textContent = "FAILSAFE"; thState.style.color = "#ef4444"; }
  else if (Math.abs(pct2) < 1.5) { thState.textContent = "NEUTRE (ARRÊT)"; thState.style.color = "#f1f5f9"; }
  else if (pct2 > 0) { thState.textContent = `▲ GAZ +${pct2.toFixed(0)}%`; thState.style.color = "#22c55e"; }
  else { thState.textContent = `▼ FREIN ${pct2.toFixed(0)}%`; thState.style.color = "#ef4444"; }
  document.getElementById("thReadout").textContent =
    `brut: ${rawArr[1].toFixed(0)} µs  |  filtré: ${us2.toFixed(0)} µs  |  ${fmtSigned(pct2)} %`;

  const thPMin = document.getElementById("thPeakMin"), thPMax = document.getElementById("thPeakMax");
  if (s.hasPeaks) {
    thPMin.style.display = thPMax.style.display = "block";
    thPMin.style.top = (50 - (s.min[1] / AXIS_MAX) * 50) + "%";
    thPMax.style.top = (50 - (s.max[1] / AXIS_MAX) * 50) + "%";
  } else { thPMin.style.display = thPMax.style.display = "none"; }

  // Servo Monitor 4 canaux
  const dispAxes = [ch1, ch2, s.channels[2], s.channels[3]];
  const dispUs = [us1, us2, rawArr[2], rawArr[3]];
  CH_META.forEach((m, i) => {
    const v = dispAxes[i];
    const n = clamp(v / AXIS_MAX, -1, 1);
    let col = m.color;
    if (fs) col = "#ef4444";
    else if (i === 1 && n < 0) col = "#ef4444";
    setHBar(document.getElementById(`mFill${i}`), n, col);
    document.getElementById(`mVal${i}`).textContent = `${dispUs[i].toFixed(0)} µs  ${fmtSigned(toPct(v))}%`;

    const pmin = document.getElementById(`mPMin${i}`), pmax = document.getElementById(`mPMax${i}`);
    if (s.hasPeaks) {
      pmin.style.display = pmax.style.display = "block";
      pmin.style.left = (50 + (s.min[i] / AXIS_MAX) * 50) + "%";
      pmax.style.left = (50 + (s.max[i] / AXIS_MAX) * 50) + "%";
    } else { pmin.style.display = pmax.style.display = "none"; }

    if (m.aux) {
      const pill = document.getElementById(`mAux${i}`);
      const on = !fs && v >= AUX_THRESHOLD;
      pill.textContent = on ? "ON" : "OFF";
      pill.className = on ? "aux-pill on" : "aux-pill";
    } else {
      const pt = document.getElementById(`mPeak${i}`);
      pt.textContent = s.hasPeaks ? `[${toUs(s.min[i]).toFixed(0)}..${toUs(s.max[i]).toFixed(0)}]` : "";
    }
  });
}

function toggleCalPanel() {
  const p = document.getElementById("calPanel");
  p.classList.toggle("open");
  document.getElementById("calToggleBtn").classList.toggle("active", p.classList.contains("open"));
}

async function captureQuickTrim() {
  document.getElementById("okBanner").style.display = "none";
  const res = await fetch("/api/cal/trim", { method: "POST" });
  const data = await res.json();
  if (data.ok && data.trim) {
    document.getElementById("c1Ctr").value = clamp(data.trim.ch1CenterUs, 1350, 1650);
    document.getElementById("c2Ctr").value = clamp(data.trim.ch2CenterUs, 1350, 1650);
    syncSliders();
    const ok = document.getElementById("okBanner");
    ok.textContent = data.message + " — Cliquez sur « Appliquer dans le firmware » pour sauvegarder.";
    ok.style.display = "block";
  } else {
    const err = document.getElementById("errorBanner");
    err.textContent = data.message || "Erreur capture trim";
    err.style.display = "block";
  }
}

async function startCalibration() {
  document.getElementById("okBanner").style.display = "none";
  const res = await fetch("/api/cal/start", { method: "POST" });
  const data = await res.json();
  if (!data.ok) {
    const err = document.getElementById("errorBanner");
    err.textContent = data.message;
    err.style.display = "block";
  }
}

async function cancelCalibration() {
  await fetch("/api/cal/cancel", { method: "POST" });
}

async function applyCalibration() {
  const payload = {
    enableMedian: document.getElementById("medianCheck").checked,
    keepGlobalRange: document.getElementById("keepGlobalRange").checked,
    ch1: readChannelParams(0),
    ch2: readChannelParams(1),
  };
  const res = await fetch("/api/cal/apply", {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(payload),
  });
  const data = await res.json();
  if (data.ok) {
    const ok = document.getElementById("okBanner");
    ok.textContent = data.message;
    ok.style.display = "block";
  } else {
    const err = document.getElementById("errorBanner");
    err.textContent = data.message;
    err.style.display = "block";
  }
}

async function refreshPorts() {
  const res = await fetch("/api/ports");
  const ports = await res.json();
  const sel = document.getElementById("portSelect");
  const prev = sel.value;
  sel.innerHTML = "";
  if (!ports.length) {
    sel.innerHTML = '<option value="">Aucun port Série détecté</option>';
    return;
  }
  ports.forEach(p => {
    const opt = document.createElement("option");
    opt.value = p.device;
    opt.textContent = `${p.device} (${p.description})`;
    sel.appendChild(opt);
  });
  if (ports.some(p => p.device === prev)) sel.value = prev;
}

async function toggleConnect() {
  try {
    if (isConnected) {
      const res = await fetch("/api/disconnect", { method: "POST" });
      const data = await res.json();
      if (data.state) render(data.state);
    } else {
      const device = document.getElementById("portSelect").value;
      const res = await fetch("/api/connect", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ device })
      });
      const data = await res.json();
      if (data.state) render(data.state);
      if (!data.ok && data.message) {
        const err = document.getElementById("errorBanner");
        err.textContent = "Erreur Série : " + data.message;
        err.style.display = "block";
      }
    }
  } catch (e) { console.error("toggleConnect error:", e); }
}

async function toggleDemo() {
  try {
    const res = await fetch("/api/demo", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ enabled: !isDemo })
    });
    const data = await res.json();
    if (data.state) render(data.state);
  } catch (e) { console.error("toggleDemo error:", e); }
}

async function resetPeaks() {
  try {
    const res = await fetch("/api/reset-peaks", { method: "POST" });
    const data = await res.json();
    if (data.state) render(data.state);
  } catch (e) { console.error("resetPeaks error:", e); }
}

let pollBusy = false;
async function pollState() {
  if (pollBusy) return;
  pollBusy = true;
  try {
    const res = await fetch("/api/state", { cache: "no-store" });
    if (res.ok) render(await res.json());
  } catch (e) {
  } finally {
    pollBusy = false;
  }
}

syncSliders();
refreshPorts();
pollState();
setInterval(pollState, 25);
</script>
</body>
</html>
"""


def make_handler(backend: HotRCBackend):
    class Handler(BaseHTTPRequestHandler):
        def handle_one_request(self):
            try:
                super().handle_one_request()
            except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
                self.close_connection = True

        def log_message(self, format, *args):
            pass

        def _send_json(self, payload, status=200):
            body = json.dumps(payload).encode("utf-8")
            self.send_response(status)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Connection", "close")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            if path == "/" or path == "/index.html":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Connection", "close")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif path == "/api/ports":
                self._send_json(backend.list_ports())
            elif path == "/api/state":
                self._send_json(backend.get_state())
            else:
                self.send_error(404)

        def do_POST(self):
            origin = self.headers.get("Origin", "")
            if origin and not re.match(r"^http://(127\.0\.0\.1|localhost)(:\d+)?$", origin, re.I):
                self.send_error(403, "Origin not allowed")
                return
            path = urlparse(self.path).path
            length = min(int(self.headers.get("Content-Length", 0) or 0), 65536)
            body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                data = json.loads(body.decode("utf-8"))
            except ValueError:
                data = {}

            if path == "/api/connect":
                ok, msg = backend.connect(data.get("device", ""))
                self._send_json({"ok": ok, "message": msg, "state": backend.get_state()}, 200 if ok else 400)
            elif path == "/api/disconnect":
                backend.disconnect()
                self._send_json({"ok": True, "state": backend.get_state()})
            elif path == "/api/demo":
                backend.set_demo(bool(data.get("enabled", False)))
                self._send_json({"ok": True, "state": backend.get_state()})
            elif path == "/api/reset-peaks":
                backend.reset_peaks()
                self._send_json({"ok": True, "state": backend.get_state()})
            elif path == "/api/cal/trim":
                ok, msg, trim = backend.capture_quick_trim()
                self._send_json({"ok": ok, "message": msg, "trim": trim, "state": backend.get_state()}, 200 if ok else 400)
            elif path == "/api/cal/start":
                ok, msg = backend.start_calibration()
                self._send_json({"ok": ok, "message": msg, "state": backend.get_state()}, 200 if ok else 400)
            elif path == "/api/cal/cancel":
                backend.cancel_calibration()
                self._send_json({"ok": True, "state": backend.get_state()})
            elif path == "/api/cal/apply":
                ok, msg = backend.apply_calibration_to_firmware(data)
                self._send_json({"ok": ok, "message": msg, "state": backend.get_state()}, 200 if ok else 400)
            else:
                self.send_error(404)

    return Handler


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def handle_error(self, request, client_address):
        exc = sys.exc_info()[1]
        if isinstance(exc, (ConnectionResetError, BrokenPipeError, ConnectionAbortedError)):
            return
        super().handle_error(request, client_address)


def main() -> None:
    backend = HotRCBackend()
    server = None
    port = DEFAULT_PORT

    for candidate in range(DEFAULT_PORT, DEFAULT_PORT + 10):
        try:
            server = ReusableThreadingHTTPServer(("127.0.0.1", candidate), make_handler(backend))
            port = candidate
            break
        except OSError:
            continue

    if server is None:
        print("Impossible de trouver un port local libre (8765..8774).")
        sys.exit(1)

    url = f"http://127.0.0.1:{port}"
    print(f"HotRC LCD Monitor démarré sur : {url}")
    print("Appuyez sur Ctrl+C pour arrêter.")

    def _shutdown(signum, frame):
        backend.disconnect()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _shutdown)
    signal.signal(signal.SIGTERM, _shutdown)

    threading.Timer(0.3, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    finally:
        backend.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
