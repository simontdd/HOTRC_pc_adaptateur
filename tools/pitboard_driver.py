#!/usr/bin/env python3
"""
HotRC -> PitboardRC Podium Driver & Émulateur RC (Bridge Série -> WebSocket)

Transforme le flux Série CSV de l'adaptateur HotRC (Arduino Nano, ESP32, ESP32-C3)
en flux temps réel 100 Hz consommé par l'extension Chrome « HotRC Virtual Gamepad »
pour piloter PitboardRC Podium (https://pitboardrc.com) en ANALOGIQUE PROPORTIONNEL
via l'API Web Gamepad (navigator.getGamepads()).

Aucune dépendance externe supplémentaire : bibliothèque standard Python + pyserial.

Usage :
    python3 tools/pitboard_driver.py                  # Auto-détection Série + Dashboard Web
    python3 tools/pitboard_driver.py --emu            # Démarre en mode Émulateur RC (sans carte)
    python3 tools/pitboard_driver.py --serial /dev/cu.usbserial-110
    python3 tools/pitboard_driver.py --no-browser     # Sans ouvrir le navigateur
"""

import argparse
import base64
import hashlib
import json
import math
import os
import re
import select
import shutil
import signal
import socket
import struct
import subprocess
import sys
import threading
import time
import urllib.request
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
DEFAULT_HOST = "127.0.0.1"
DEFAULT_PORT = 8766
BROADCAST_HZ = 100
SERIAL_STALE_TIMEOUT_S = 0.25
WS_GUID = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11"

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CONFIG_FILE = os.path.join(PROJECT_ROOT, "tools", "pitboard_driver_config.json")


def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else (hi if v > hi else v)


def axis_int16_to_norm(val: int) -> float:
    return clamp(val / AXIS_MAX, -1.0, 1.0)


def axis_norm_to_us(val: float) -> int:
    return int(round(1500.0 + clamp(val, -1.0, 1.0) * 500.0))


def shape_axis(
    raw_norm: float,
    invert: bool = False,
    deadzone: float = 0.0,
    expo: float = 0.0,
    dual_rate: float = 1.0,
    trim: float = 0.0,
) -> float:
    """Applique inversion, trim, deadzone, courbe expo RC et Dual-Rate."""
    v = -raw_norm if invert else raw_norm
    v = clamp(v + trim, -1.0, 1.0)
    dz = clamp(deadzone, 0.0, 0.45)
    if abs(v) <= dz:
        return 0.0
    sign = 1.0 if v >= 0.0 else -1.0
    mag = (abs(v) - dz) / (1.0 - dz)
    # Courbe expo RC standard : y = (1 - expo) * x + expo * x^3
    e = clamp(expo, -0.5, 0.85)
    mag = (1.0 - e) * mag + e * (mag ** 3)
    dr = clamp(dual_rate, 0.1, 1.0)
    out = sign * clamp(mag * dr, 0.0, 1.0)
    return 0.0 if abs(out) < 1e-5 else round(out, 4)


def default_config() -> dict:
    return {
        "mode": "rc",  # "rc" (recommandé Pitboard calibration), "standard" (Xbox/PS), "keyboard"
        "steering": {
            "invert": False,
            "deadzone": 0.02,
            "expo": 0.15,
            "dualRate": 1.0,
            "trim": 0.0,
        },
        "throttle": {
            "invert": False,
            "deadzone": 0.03,
            "expo": 0.10,
            "dualRate": 1.0,
            "trim": 0.0,
        },
        "keyboardThreshold": 0.20,
        "autoReconnect": True,
    }


def load_saved_config(config_path: str = CONFIG_FILE) -> dict:
    cfg = default_config()
    if config_path and os.path.exists(config_path):
        try:
            with open(config_path, "r", encoding="utf-8") as f:
                saved = json.load(f)
            if isinstance(saved, dict):
                if saved.get("mode") in ("rc", "standard", "keyboard"):
                    cfg["mode"] = saved["mode"]
                for key in ("steering", "throttle"):
                    if isinstance(saved.get(key), dict):
                        cfg[key].update(saved[key])
                if "keyboardThreshold" in saved:
                    cfg["keyboardThreshold"] = clamp(float(saved["keyboardThreshold"]), 0.05, 0.8)
                if "autoReconnect" in saved:
                    cfg["autoReconnect"] = bool(saved["autoReconnect"])
        except Exception:
            pass
    return cfg


def save_config(cfg: dict, config_path: str = CONFIG_FILE) -> None:
    if not config_path:
        return
    try:
        with open(config_path, "w", encoding="utf-8") as f:
            json.dump(cfg, f, indent=2, ensure_ascii=False)
    except Exception:
        pass


# ============================================================================
# WebSocket RFC 6455 minimaliste en bibliothèque standard Python
# ============================================================================

def ws_encode_frame(payload: bytes, opcode: int = 0x1) -> bytes:
    header = bytearray()
    header.append(0x80 | (opcode & 0x0F))
    length = len(payload)
    if length < 126:
        header.append(length)
    elif length < 65536:
        header.append(126)
        header.extend(struct.pack("!H", length))
    else:
        header.append(127)
        header.extend(struct.pack("!Q", length))
    return bytes(header) + payload


def _recv_exact(sock: socket.socket, n: int):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


def ws_read_frame(sock: socket.socket):
    """Lit une trame WebSocket client->serveur. Retourne (opcode, payload), ('timeout', None) ou (None, None)."""
    try:
        head = _recv_exact(sock, 2)
    except socket.timeout:
        return "timeout", None
    if head is None:
        return None, None
    b1, b2 = head[0], head[1]
    opcode = b1 & 0x0F
    masked = (b2 & 0x80) != 0
    length = b2 & 0x7F
    if length == 126:
        ext = _recv_exact(sock, 2)
        if ext is None:
            return None, None
        length = struct.unpack("!H", ext)[0]
    elif length == 127:
        ext = _recv_exact(sock, 8)
        if ext is None:
            return None, None
        length = struct.unpack("!Q", ext)[0]
    if length > 1024 * 1024:
        return None, None
    mask_key = _recv_exact(sock, 4) if masked else None
    if masked and mask_key is None:
        return None, None
    payload = _recv_exact(sock, length) if length > 0 else b""
    if payload is None:
        return None, None
    if masked and mask_key:
        payload = bytes(payload[i] ^ mask_key[i & 3] for i in range(len(payload)))
    return opcode, payload


class WebSocketClient:
    def __init__(self, sock: socket.socket, addr, role: str = "client") -> None:
        self.sock = sock
        self.addr = addr
        self.role = role
        self.send_lock = threading.Lock()
        self.closed = False
        self.stall_count = 0
        try:
            self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except Exception:
            pass

    def send_text(self, text: str) -> bool:
        if self.closed:
            return False
        frame = ws_encode_frame(text.encode("utf-8"), opcode=0x1)
        try:
            # Vérifie que le socket accepte l'écriture rapidement afin qu'un onglet
            # ralenti ne bloque jamais la boucle 100 Hz pour l'onglet PitboardRC
            _, writable, _ = select.select([], [self.sock], [], 0.05)
            if not writable:
                self.stall_count += 1
                if self.stall_count >= 15:
                    self.closed = True
                    return False
                return True
            self.stall_count = 0
            with self.send_lock:
                self.sock.sendall(frame)
            return True
        except Exception:
            self.closed = True
            return False

    def send_pong(self, payload: bytes) -> None:
        if self.closed:
            return
        try:
            with self.send_lock:
                self.sock.sendall(ws_encode_frame(payload, opcode=0xA))
        except Exception:
            self.closed = True

    def close(self) -> None:
        if not self.closed:
            self.closed = True
            try:
                with self.send_lock:
                    self.sock.sendall(ws_encode_frame(b"", opcode=0x8))
            except Exception:
                pass
            try:
                self.sock.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                self.sock.close()
            except Exception:
                pass


# ============================================================================
# Cœur Driver HotRC : Série + Émulateur RC + Shaping + Diffusion 100 Hz
# ============================================================================

class PitboardDriver:
    def __init__(self, config_file: str = CONFIG_FILE) -> None:
        self.lock = threading.Lock()
        self.config_file = config_file
        self.config = load_saved_config(config_file)

        # Source active : "none", "serial", "emulator"
        self.source = "none"
        self.current_port = ""
        self.preferred_port = ""
        self.user_disconnected = False
        self.last_error = ""

        # État brut (provenant de l'Arduino Nano / ESP32 ou de l'émulateur)
        self.raw_axes = [0, 0, 0, 0]
        self.raw_us = [1500, 1500, 1500, 1500]
        self.raw_failsafe = True
        self.last_rx_time = 0.0
        self.frame_timestamps = []

        # État de l'émulateur RC intégré
        self.emu_pattern = "manual"  # manual, slalom, calibration, failsafe_test
        self.emu_manual_axes = [0.0, 0.0, 0.0, 0.0]
        self.emu_manual_buttons = [False, False]
        self.emu_manual_failsafe = False
        self.emu_t0 = time.monotonic()

        # Gestion du port Série
        self.serial_conn = None
        self.serial_stop = threading.Event()
        self.serial_thread = None

        # Clients WebSocket connectés (extension Chrome sur pitboardrc.com + dashboard + lab)
        self.ws_lock = threading.Lock()
        self.ws_clients = set()

        # Boucle de diffusion 100 Hz
        self.stop_event = threading.Event()
        self.broadcast_thread = threading.Thread(target=self._broadcast_loop, daemon=True)
        self.reconnect_thread = threading.Thread(target=self._auto_reconnect_loop, daemon=True)

    def start(self) -> None:
        self.broadcast_thread.start()
        self.reconnect_thread.start()

    def stop(self) -> None:
        self.stop_event.set()
        self.disconnect_serial()
        with self.ws_lock:
            clients = list(self.ws_clients)
            self.ws_clients.clear()
        for c in clients:
            c.close()

    # ------------------------------------------------------------------
    # Gestion WebSocket
    # ------------------------------------------------------------------

    def register_ws(self, client: WebSocketClient) -> None:
        with self.ws_lock:
            self.ws_clients.add(client)

    def unregister_ws(self, client: WebSocketClient) -> None:
        with self.ws_lock:
            self.ws_clients.discard(client)
        client.close()

    def client_counts(self) -> dict:
        with self.ws_lock:
            total = len(self.ws_clients)
            ext = sum(1 for c in self.ws_clients if c.role == "extension")
            lab = sum(1 for c in self.ws_clients if c.role == "lab")
        return {"total": total, "extension": ext, "lab": lab}

    # ------------------------------------------------------------------
    # Ports Série
    # ------------------------------------------------------------------

    def _port_priority(self, port_obj) -> int:
        dev = (port_obj.device or "").lower()
        desc = (port_obj.description or "").lower()
        hwid = (getattr(port_obj, "hwid", "") or "").lower()
        usb_hints = (
            "arduino",
            "ch340",
            "ch341",
            "cp210",
            "ftdi",
            "wchusb",
            "slab_usb",
            "usbserial",
            "usbmodem",
            "usb-serial",
            "usb serial",
            "silicon labs",
            "ttyusb",
            "ttyacm",
        )
        if any(k in dev or k in desc for k in usb_hints) or "usb" in hwid:
            return 0
        # Sur Windows, COM1 est souvent un port carte mère vide -> priorité basse
        if dev == "com1":
            return 2
        if dev.startswith("com"):
            return 1
        return 2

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
        ports.sort(key=lambda p: (self._port_priority(p), p.device))
        return [
            {
                "device": p.device,
                "description": p.description or p.device,
                "usb": self._port_priority(p) == 0,
            }
            for p in ports
        ]

    def connect_serial(self, device: str):
        if serial is None:
            return False, "pyserial n'est pas installé (pip install pyserial)"
        if not device:
            return False, "Aucun port Série sélectionné"

        self.disconnect_serial(user_initiated=False)
        with self.lock:
            self.last_error = ""
            self.preferred_port = device
            self.user_disconnected = False

        try:
            conn = serial.Serial(device, BAUDRATE, timeout=0.1, exclusive=True)
        except (TypeError, ValueError):
            try:
                conn = serial.Serial(device, BAUDRATE, timeout=0.1)
            except Exception as exc:
                with self.lock:
                    self.last_error = str(exc)
                return False, str(exc)
        except Exception as exc:
            msg = str(exc)
            if "Resource busy" in msg or "exclusively lock" in msg:
                msg = (
                    f"{device} est déjà ouvert par un autre programme "
                    "(fermez hotrc_visualizer.py ou le Serial Monitor PlatformIO)."
                )
            with self.lock:
                self.last_error = msg
            return False, msg

        try:
            time.sleep(0.05)
            conn.reset_input_buffer()
        except Exception:
            pass

        conn_stop = threading.Event()
        with self.lock:
            self.serial_stop = conn_stop
            self.serial_conn = conn
            self.source = "serial"
            self.current_port = device
            self.raw_failsafe = True
            self.last_rx_time = 0.0
            self.frame_timestamps.clear()

        self.serial_thread = threading.Thread(
            target=self._serial_loop, args=(conn, conn_stop), daemon=True
        )
        self.serial_thread.start()
        return True, f"Connecté sur {device}"

    def disconnect_serial(self, user_initiated: bool = False) -> None:
        with self.lock:
            stop_evt = self.serial_stop
            conn = self.serial_conn
            prev_thread = self.serial_thread
            self.serial_conn = None
            self.serial_thread = None
            if user_initiated:
                self.user_disconnected = True
            if self.source == "serial":
                self.source = "none"
            self.current_port = ""
            self.raw_axes = [0, 0, 0, 0]
            self.raw_us = [1500, 1500, 1500, 1500]
            self.raw_failsafe = True
            self.frame_timestamps.clear()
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
        while not conn_stop.is_set() and not self.stop_event.is_set():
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
                if len(parts) >= 9:
                    raw_us = [int(parts[5 + i]) for i in range(4)]
                else:
                    raw_us = [axis_norm_to_us(axis_int16_to_norm(vals[i])) for i in range(4)]
                now = time.monotonic()
                with self.lock:
                    if self.serial_conn is not conn:
                        break
                    self.raw_axes = vals
                    self.raw_us = raw_us
                    self.raw_failsafe = fs
                    self.last_rx_time = now
                    self.frame_timestamps.append(now)
                    cutoff = now - 1.0
                    while self.frame_timestamps and self.frame_timestamps[0] < cutoff:
                        self.frame_timestamps.pop(0)
            except ValueError:
                continue
            except Exception as exc:
                if conn_stop.is_set() or self.stop_event.is_set():
                    break
                consecutive_errors += 1
                if consecutive_errors < 5:
                    time.sleep(0.1)
                    continue
                with self.lock:
                    if self.serial_conn is not conn:
                        break
                    self.last_error = f"Port Série perdu ({exc})"
                self.disconnect_serial(user_initiated=False)
                break

    def _auto_reconnect_loop(self) -> None:
        while not self.stop_event.is_set():
            time.sleep(1.5)
            with self.lock:
                should_try = (
                    self.source == "none"
                    and not self.user_disconnected
                    and self.config.get("autoReconnect", True)
                    and serial is not None
                )
                preferred = self.preferred_port
            if not should_try:
                continue
            ports = self.list_ports()
            if not ports:
                continue
            target_info = next((p for p in ports if p["device"] == preferred), ports[0])
            target = target_info["device"]
            if target_info.get("usb") or (
                target.lower().startswith("com") and target.lower() != "com1"
            ):
                self.connect_serial(target)

    # ------------------------------------------------------------------
    # Émulateur RC intégré
    # ------------------------------------------------------------------

    def set_emulator(
        self,
        enabled: bool,
        pattern: str = None,
        axes=None,
        buttons=None,
        failsafe=None,
    ) -> None:
        if enabled:
            self.disconnect_serial()
        with self.lock:
            if enabled:
                if self.source != "emulator":
                    self.emu_t0 = time.monotonic()
                self.source = "emulator"
                self.last_error = ""
            elif self.source == "emulator":
                self.source = "none"
                self.emu_manual_axes = [0.0, 0.0, 0.0, 0.0]
                self.emu_manual_buttons = [False, False]
                self.emu_manual_failsafe = False

            if pattern in ("manual", "slalom", "calibration", "failsafe_test"):
                self.emu_pattern = pattern
                self.emu_t0 = time.monotonic()
            if isinstance(axes, list) and len(axes) >= 2:
                for i in range(min(4, len(axes))):
                    self.emu_manual_axes[i] = clamp(float(axes[i]), -1.0, 1.0)
            if isinstance(buttons, list):
                for i in range(min(2, len(buttons))):
                    self.emu_manual_buttons[i] = bool(buttons[i])
            if failsafe is not None:
                self.emu_manual_failsafe = bool(failsafe)

    def _sample_emulator_locked(self):
        t = time.monotonic() - self.emu_t0
        fs = False
        if self.emu_pattern == "manual":
            ax = list(self.emu_manual_axes)
            btns = list(self.emu_manual_buttons)
            fs = self.emu_manual_failsafe
        elif self.emu_pattern == "slalom":
            # Conduite RC réaliste : virages fluides + accélération/freinage rythmés
            st = clamp(math.sin(t * 1.45) * 0.92, -1.0, 1.0)
            cycle = t % 4.0
            if cycle < 2.3:
                th = 0.72 + 0.25 * math.sin(cycle * 2.2)
            elif cycle < 3.0:
                th = -0.65  # Freinage avant épingle
            else:
                th = 0.35   # Reprise en sortie de virage
            ax = [st, clamp(th, -1.0, 1.0), 1.0 if int(t / 3.0) % 2 == 0 else -1.0, 0.0]
            btns = [ax[2] > 0.25, False]
        elif self.emu_pattern == "calibration":
            # Séquence complète de calibration Pitboard (cycle de 10 s) :
            # 0-1.5s Neutre | 1.5-3.5s Gauche | 3.5-5.5s Droite | 5.5-7.5s Gaz | 7.5-9.5s Frein | 9.5-10s Neutre
            c = t % 10.0
            if c < 1.5:
                ax = [0.0, 0.0, -1.0, -1.0]
            elif c < 3.5:
                ax = [-1.0, 0.0, -1.0, -1.0]
            elif c < 5.5:
                ax = [1.0, 0.0, -1.0, -1.0]
            elif c < 7.5:
                ax = [0.0, 1.0, 1.0, -1.0]
            elif c < 9.5:
                ax = [0.0, -1.0, -1.0, 1.0]
            else:
                ax = [0.0, 0.0, -1.0, -1.0]
            btns = [ax[2] > 0.25, ax[3] > 0.25]
        else:  # failsafe_test
            fs = (int(t / 2.5) % 2) == 1
            ax = [math.sin(t * 2.0) * 0.8, 0.65, -1.0, -1.0]
            btns = [False, False]

        if fs:
            raw_int = [0, 0, 0, 0]
            raw_us = [0, 0, 0, 0]
            return raw_int, raw_us, [0.0, 0.0, 0.0, 0.0], [False, False], True

        raw_int = [int(round(a * AXIS_MAX)) for a in ax]
        raw_us = [axis_norm_to_us(a) for a in ax]
        return raw_int, raw_us, ax, btns, False

    # ------------------------------------------------------------------
    # Configuration & État temps réel
    # ------------------------------------------------------------------

    def update_config(self, patch: dict) -> dict:
        with self.lock:
            if "mode" in patch and patch["mode"] in ("rc", "standard", "keyboard"):
                self.config["mode"] = patch["mode"]
            for key in ("steering", "throttle"):
                if isinstance(patch.get(key), dict):
                    sub = patch[key]
                    dst = self.config[key]
                    if "invert" in sub:
                        dst["invert"] = bool(sub["invert"])
                    if "deadzone" in sub:
                        dst["deadzone"] = round(clamp(float(sub["deadzone"]), 0.0, 0.45), 3)
                    if "expo" in sub:
                        dst["expo"] = round(clamp(float(sub["expo"]), -0.5, 0.85), 3)
                    if "dualRate" in sub:
                        dst["dualRate"] = round(clamp(float(sub["dualRate"]), 0.1, 1.0), 3)
                    if "trim" in sub:
                        dst["trim"] = round(clamp(float(sub["trim"]), -0.3, 0.3), 3)
            if "keyboardThreshold" in patch:
                self.config["keyboardThreshold"] = round(
                    clamp(float(patch["keyboardThreshold"]), 0.05, 0.8), 3
                )
            if "autoReconnect" in patch:
                self.config["autoReconnect"] = bool(patch["autoReconnect"])
            cfg_copy = json.loads(json.dumps(self.config))
        save_config(cfg_copy, self.config_file)
        return cfg_copy

    def build_snapshot(self) -> dict:
        now = time.monotonic()
        with self.lock:
            src = self.source
            cfg = self.config
            st_cfg = cfg["steering"]
            th_cfg = cfg["throttle"]

            if src == "emulator":
                raw_int, raw_us, raw_norm, btns, fs = self._sample_emulator_locked()
                hz = BROADCAST_HZ
                active = True
                status = "EMU_FAILSAFE" if fs else "EMULATOR"
            elif src == "serial":
                cutoff = now - 1.0
                while self.frame_timestamps and self.frame_timestamps[0] < cutoff:
                    self.frame_timestamps.pop(0)
                hz = len(self.frame_timestamps)
                age = (now - self.last_rx_time) if self.last_rx_time else 999.0
                stale = age > SERIAL_STALE_TIMEOUT_S
                fs = self.raw_failsafe or stale
                raw_int = list(self.raw_axes)
                raw_us = list(self.raw_us)
                if fs:
                    raw_norm = [0.0, 0.0, 0.0, 0.0]
                    btns = [False, False]
                else:
                    raw_norm = [axis_int16_to_norm(v) for v in raw_int]
                    btns = [
                        raw_int[2] >= AUX_THRESHOLD,
                        raw_int[3] >= AUX_THRESHOLD,
                    ]
                active = True
                status = "WAITING" if self.last_rx_time == 0.0 else ("FAILSAFE" if fs else "OK")
            else:
                raw_int = [0, 0, 0, 0]
                raw_us = [1500, 1500, 1500, 1500]
                raw_norm = [0.0, 0.0, 0.0, 0.0]
                btns = [False, False]
                fs = True
                hz = 0
                active = False
                status = "DISCONNECTED"

            if fs:
                shaped = [0.0, 0.0, 0.0, 0.0]
                btns = [False, False]
            else:
                ch1 = shape_axis(
                    raw_norm[0],
                    invert=st_cfg["invert"],
                    deadzone=st_cfg["deadzone"],
                    expo=st_cfg["expo"],
                    dual_rate=st_cfg["dualRate"],
                    trim=st_cfg["trim"],
                )
                ch2 = shape_axis(
                    raw_norm[1],
                    invert=th_cfg["invert"],
                    deadzone=th_cfg["deadzone"],
                    expo=th_cfg["expo"],
                    dual_rate=th_cfg["dualRate"],
                    trim=th_cfg["trim"],
                )
                ch3 = round(clamp(raw_norm[2], -1.0, 1.0), 4)
                ch4 = round(clamp(raw_norm[3], -1.0, 1.0), 4)
                shaped = [ch1, ch2, ch3, ch4]

            cfg_snap = {
                "mode": cfg["mode"],
                "steering": dict(st_cfg),
                "throttle": dict(th_cfg),
                "keyboardThreshold": cfg["keyboardThreshold"],
                "autoReconnect": cfg["autoReconnect"],
            }
            payload = {
                "type": "state",
                "ts": round(time.time(), 4),
                "active": active,
                "status": status,
                "source": src,
                "port": self.current_port,
                "emuPattern": self.emu_pattern,
                "mode": cfg_snap["mode"],
                "failsafe": fs,
                "hz": hz,
                "axes": shaped,
                "rawAxes": raw_int,
                "rawUs": raw_us,
                "buttons": btns,
                "error": self.last_error,
                "clients": self.client_counts(),
                "config": cfg_snap,
            }
        return payload

    def handle_ws_command(self, client: WebSocketClient, msg: dict) -> None:
        mtype = msg.get("type", "")
        if mtype == "hello":
            role = str(msg.get("role", "client"))
            if role in ("extension", "dashboard", "lab", "client"):
                client.role = role
        elif mtype == "set_config":
            self.update_config(msg.get("config", msg))
        elif mtype == "set_mode":
            self.update_config({"mode": msg.get("mode")})
        elif mtype == "set_emu":
            self.set_emulator(
                enabled=bool(msg.get("enabled", True)),
                pattern=msg.get("pattern"),
                axes=msg.get("axes"),
                buttons=msg.get("buttons"),
                failsafe=msg.get("failsafe"),
            )

    def _broadcast_loop(self) -> None:
        interval = 1.0 / BROADCAST_HZ
        while not self.stop_event.is_set():
            t0 = time.monotonic()
            with self.ws_lock:
                clients = list(self.ws_clients)
            if clients:
                snap = self.build_snapshot()
                text = json.dumps(snap, separators=(",", ":"))
                dead = []
                for c in clients:
                    if not c.send_text(text):
                        dead.append(c)
                if dead:
                    with self.ws_lock:
                        for c in dead:
                            self.ws_clients.discard(c)
                    for c in dead:
                        c.close()
            dt = time.monotonic() - t0
            sleep_s = interval - dt
            if sleep_s > 0:
                time.sleep(sleep_s)


# ============================================================================
# Interface Web : Dashboard Driver/Émulateur (/) & Banc de Test Gamepad (/test)
# ============================================================================

DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>HotRC → PitboardRC Driver & Émulateur</title>
<style>
  :root {
    --bg: #0b0e14;
    --panel: #131924;
    --card: #0e141f;
    --border: #243047;
    --text: #f1f5f9;
    --muted: #8b9bb4;
    --accent: #ff6b1a;
    --cyan: #22d3ee;
    --green: #22c55e;
    --yellow: #facc15;
    --red: #ef4444;
    --purple: #a855f7;
    --blue: #3b82f6;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "SF Pro Display", "Segoe UI", sans-serif;
    background: radial-gradient(circle at top, #182235 0%, var(--bg) 65%);
    color: var(--text); min-height: 100vh; padding: 18px;
    display: flex; flex-direction: column; gap: 16px; max-width: 1200px; margin: 0 auto;
  }
  .mono { font-family: "SF Mono", Menlo, Consolas, monospace; }
  .topbar {
    background: var(--panel); border: 1px solid var(--border); border-radius: 14px;
    padding: 14px 18px; display: flex; flex-wrap: wrap; align-items: center;
    justify-content: space-between; gap: 12px;
  }
  .brand { display: flex; align-items: center; gap: 12px; }
  .logo { font-size: 20px; font-weight: 900; color: var(--accent); letter-spacing: 0.5px; }
  .sub { font-size: 12px; color: var(--muted); font-weight: 600; }
  .pills { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  .pill {
    padding: 5px 11px; border-radius: 999px; font-size: 12px; font-weight: 700;
    background: var(--card); border: 1px solid var(--border); color: var(--muted);
  }
  .pill.ok { background: rgba(34,197,94,0.18); border-color: var(--green); color: #86efac; }
  .pill.emu { background: rgba(168,85,247,0.2); border-color: var(--purple); color: #e9d5ff; }
  .pill.fs { background: rgba(239,68,68,0.2); border-color: var(--red); color: #fecaca; }
  .pill.cyan { background: rgba(34,211,238,0.16); border-color: var(--cyan); color: #a5f3fc; }

  .grid { display: grid; grid-template-columns: 1.15fr 1fr; gap: 16px; }
  @media (max-width: 900px) { .grid { grid-template-columns: 1fr; } }
  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 14px;
    padding: 16px 18px; display: flex; flex-direction: column; gap: 14px;
  }
  .card h2 { font-size: 14px; text-transform: uppercase; letter-spacing: 1px; color: var(--muted); display: flex; justify-content: space-between; align-items: center; }
  .row { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
  select, button, input[type="range"] { font-family: inherit; }
  select, button {
    border-radius: 9px; border: 1px solid var(--border); padding: 8px 12px;
    background: var(--card); color: var(--text); font-size: 13px; font-weight: 600; cursor: pointer;
  }
  button:hover { filter: brightness(1.16); }
  .btn-accent { background: var(--accent); border-color: var(--accent); color: #0b0e14; font-weight: 800; }
  .btn-blue { background: var(--blue); border-color: var(--blue); color: #fff; }
  .btn-purple { background: #2e1a4a; border-color: var(--purple); color: #e9d5ff; }
  .btn-purple.active { background: var(--purple); color: #fff; }
  .btn-red { background: rgba(239,68,68,0.2); border-color: var(--red); color: #fecaca; }
  .btn-mode { flex: 1; min-width: 120px; text-align: left; padding: 10px 12px; }
  .btn-mode.active { border-color: var(--accent); background: rgba(255,107,26,0.16); }
  .btn-mode small { display: block; font-size: 11px; color: var(--muted); font-weight: 500; margin-top: 2px; }

  /* Visualisation volant + gâchette */
  .viz-wrap { display: grid; grid-template-columns: 1fr 120px; gap: 16px; align-items: center; background: var(--card); border: 1px solid var(--border); border-radius: 12px; padding: 16px; }
  .wheel-box { display: flex; flex-direction: column; align-items: center; gap: 10px; }
  .wheel-svg { width: 156px; height: 156px; }
  .bar-h { width: 100%; height: 12px; background: #162033; border-radius: 99px; position: relative; overflow: hidden; }
  .bar-h-center { position: absolute; left: 50%; top: 0; bottom: 0; width: 2px; background: #475569; }
  .bar-h-fill { position: absolute; top: 0; bottom: 0; background: var(--cyan); border-radius: 99px; transition: none; }
  .throttle-box { display: flex; flex-direction: column; align-items: center; gap: 8px; }
  .bar-v { width: 34px; height: 145px; background: #162033; border-radius: 99px; position: relative; overflow: hidden; border: 1px solid var(--border); }
  .bar-v-mid { position: absolute; left: 0; right: 0; top: 50%; height: 2px; background: #475569; }
  .bar-v-fill { position: absolute; left: 0; right: 0; background: var(--green); }

  /* Sliders & tuning */
  .slider-row { display: grid; grid-template-columns: 110px 1fr 56px; gap: 10px; align-items: center; font-size: 13px; }
  input[type="range"] { width: 100%; accent-color: var(--accent); }
  .tuning-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
  @media (max-width: 640px) { .tuning-grid { grid-template-columns: 1fr; } }
  .subcard { background: var(--card); border: 1px solid var(--border); border-radius: 11px; padding: 12px; display: flex; flex-direction: column; gap: 9px; }
  .subcard h3 { font-size: 13px; color: var(--cyan); display: flex; justify-content: space-between; align-items: center; }
  .chk { display: flex; align-items: center; gap: 6px; font-size: 12px; color: var(--muted); cursor: pointer; }
  .error-box { display: none; padding: 10px 12px; border-radius: 10px; background: rgba(239,68,68,0.15); border: 1px solid var(--red); color: #fecaca; font-size: 13px; }
  a.link-btn { text-decoration: none; display: inline-flex; align-items: center; gap: 6px; padding: 8px 13px; border-radius: 9px; font-size: 13px; font-weight: 700; }
</style>
</head>
<body>
  <div class="topbar">
    <div class="brand">
      <div>
        <div class="logo">HOTRC → PITBOARD RC</div>
        <div class="sub">Driver Virtual Gamepad 100 Hz • Analogique Proportionnel</div>
      </div>
    </div>
    <div class="pills">
      <span id="pill-status" class="pill">DÉCONNECTÉ</span>
      <span id="pill-hz" class="pill mono">0 Hz</span>
      <span id="pill-ext" class="pill">Extension : 0 onglet</span>
      <a class="link-btn btn-blue" href="/test" target="_blank">Banc de Test Gamepad ↗</a>
      <a class="link-btn btn-accent" href="https://pitboardrc.com/podium/" target="_blank">Ouvrir Pitboard Podium ↗</a>
    </div>
  </div>

  <div id="err-box" class="error-box"></div>

  <div class="grid">
    <!-- Colonne gauche : Source + Visualisation en direct -->
    <div class="card">
      <h2>1. Source d'entrée (Radio HotRC ou Émulateur)</h2>
      <div class="row">
        <select id="port-select" style="flex:1; min-width:210px;"></select>
        <button id="btn-refresh">↻</button>
        <button id="btn-connect" class="btn-blue">Connecter Série</button>
        <button id="btn-emu" class="btn-purple">Mode Émulateur RC</button>
      </div>

      <div class="viz-wrap">
        <div class="wheel-box">
          <svg class="wheel-svg" viewBox="0 0 160 160">
            <circle cx="80" cy="80" r="68" fill="none" stroke="#1e293b" stroke-width="14"/>
            <g id="wheel-rotor" transform="rotate(0 80 80)">
              <circle cx="80" cy="80" r="68" fill="none" stroke="#334155" stroke-width="10"/>
              <path d="M 80 12 A 68 68 0 0 1 112 20" fill="none" stroke="#ff6b1a" stroke-width="10" stroke-linecap="round"/>
              <path d="M 80 12 A 68 68 0 0 0 48 20" fill="none" stroke="#ff6b1a" stroke-width="10" stroke-linecap="round"/>
              <line x1="80" y1="80" x2="80" y2="14" stroke="#ff6b1a" stroke-width="4"/>
              <line x1="22" y1="84" x2="138" y2="84" stroke="#64748b" stroke-width="8" stroke-linecap="round"/>
              <line x1="80" y1="80" x2="80" y2="142" stroke="#64748b" stroke-width="8" stroke-linecap="round"/>
              <circle cx="80" cy="80" r="16" fill="#0f172a" stroke="#ff6b1a" stroke-width="3"/>
            </g>
          </svg>
          <div style="width:100%;">
            <div style="display:flex; justify-content:space-between; font-size:12px; margin-bottom:4px;">
              <span>CH1 Direction (Axis 0)</span>
              <span id="val-st" class="mono" style="color:var(--cyan);">0.000 (1500 µs)</span>
            </div>
            <div class="bar-h">
              <div class="bar-h-center"></div>
              <div id="bar-st" class="bar-h-fill" style="left:50%; width:0%;"></div>
            </div>
          </div>
        </div>

        <div class="throttle-box">
          <div style="font-size:12px; color:var(--muted);">CH2 Gaz/Frein</div>
          <div class="bar-v">
            <div class="bar-v-mid"></div>
            <div id="bar-th" class="bar-v-fill" style="top:50%; height:0%;"></div>
          </div>
          <div id="val-th" class="mono" style="font-size:12px; color:var(--green);">0.000</div>
          <div id="val-us2" class="mono" style="font-size:11px; color:var(--muted);">1500 µs</div>
        </div>
      </div>

      <!-- Panneau Émulateur RC -->
      <div id="emu-panel" class="subcard" style="border-color: var(--purple);">
        <h3 style="color: var(--purple);">
          Émulateur Radio HotRC (Test sans matériel)
          <span class="mono" style="font-size:11px; color:var(--muted);">Flèches clavier ici = test rapide</span>
        </h3>
        <div class="row">
          <button class="btn-purple emu-pat" data-pat="manual">Manuel</button>
          <button class="btn-purple emu-pat" data-pat="slalom">Slalom auto</button>
          <button class="btn-purple emu-pat" data-pat="calibration">Sweep Calibration</button>
          <button class="btn-purple emu-pat" data-pat="failsafe_test">Test Failsafe</button>
          <button id="btn-emu-fs" class="btn-red">Simuler Failsafe</button>
        </div>
        <div class="slider-row">
          <span>Volant (CH1)</span>
          <input id="emu-st" type="range" min="-1" max="1" step="0.01" value="0" />
          <span id="emu-st-lbl" class="mono">0.00</span>
        </div>
        <div class="slider-row">
          <span>Gâchette (CH2)</span>
          <input id="emu-th" type="range" min="-1" max="1" step="0.01" value="0" />
          <span id="emu-th-lbl" class="mono">0.00</span>
        </div>
        <div class="row">
          <button id="btn-emu-center">Recentrer (0, 0)</button>
          <button id="btn-emu-aux1">CH3 / Reset (Btn 0)</button>
          <button id="btn-emu-aux2">CH4 (Btn 1)</button>
        </div>
      </div>
    </div>

    <!-- Colonne droite : Mode de sortie + Réglages temps réel -->
    <div class="card">
      <h2>2. Mode d'injection vers PitboardRC</h2>
      <div class="row" style="align-items:stretch;">
        <button class="btn-mode" data-mode="rc">
          <strong>Radio RC (Recommandé)</strong>
          <small>4 axes analogiques purs → Calibration native « Manette & radio » Pitboard</small>
        </button>
        <button class="btn-mode" data-mode="standard">
          <strong>Manette Xbox / PS</strong>
          <small>Stick gauche + Gâchettes LT/RT → Plug & Play sans calibration</small>
        </button>
        <button class="btn-mode" data-mode="keyboard">
          <strong>Clavier (Secours)</strong>
          <small>Flèches ← → ↑ ↓ tout-ou-rien (non proportionnel)</small>
        </button>
      </div>

      <h2>3. Réglages Radio temps réel (sans reflasher l'Arduino)</h2>
      <div class="tuning-grid">
        <div class="subcard">
          <h3>
            Direction (CH1)
            <label class="chk"><input type="checkbox" id="st-inv" /> Inverser</label>
          </h3>
          <div class="slider-row">
            <span>Deadzone</span>
            <input id="st-dz" type="range" min="0" max="0.25" step="0.01" value="0.02" />
            <span id="st-dz-v" class="mono">2%</span>
          </div>
          <div class="slider-row">
            <span>Expo RC</span>
            <input id="st-expo" type="range" min="-0.3" max="0.7" step="0.05" value="0.15" />
            <span id="st-expo-v" class="mono">15%</span>
          </div>
          <div class="slider-row">
            <span>Dual-Rate</span>
            <input id="st-dr" type="range" min="0.3" max="1.0" step="0.02" value="1.0" />
            <span id="st-dr-v" class="mono">100%</span>
          </div>
          <div class="slider-row">
            <span>Trim</span>
            <input id="st-trim" type="range" min="-0.2" max="0.2" step="0.01" value="0.0" />
            <span id="st-trim-v" class="mono">0%</span>
          </div>
        </div>

        <div class="subcard">
          <h3>
            Gaz / Frein (CH2)
            <label class="chk"><input type="checkbox" id="th-inv" /> Inverser</label>
          </h3>
          <div class="slider-row">
            <span>Deadzone</span>
            <input id="th-dz" type="range" min="0" max="0.25" step="0.01" value="0.03" />
            <span id="th-dz-v" class="mono">3%</span>
          </div>
          <div class="slider-row">
            <span>Expo RC</span>
            <input id="th-expo" type="range" min="-0.3" max="0.7" step="0.05" value="0.10" />
            <span id="th-expo-v" class="mono">10%</span>
          </div>
          <div class="slider-row">
            <span>Dual-Rate</span>
            <input id="th-dr" type="range" min="0.3" max="1.0" step="0.02" value="1.0" />
            <span id="th-dr-v" class="mono">100%</span>
          </div>
          <div class="slider-row">
            <span>Trim</span>
            <input id="th-trim" type="range" min="-0.2" max="0.2" step="0.01" value="0.0" />
            <span id="th-trim-v" class="mono">0%</span>
          </div>
        </div>
      </div>

      <div class="subcard" style="font-size:12.5px; color:var(--muted); line-height:1.55;">
        <strong style="color:var(--text);">Comment jouer sur PitboardRC Podium :</strong>
        <span>1. Chargez le dossier <code class="mono" style="color:var(--cyan);">chrome_extension/</code> dans Chrome (<code class="mono">chrome://extensions</code> → Mode développeur → Charger l'extension non empaquetée).</span>
        <span>2. Ouvrez <strong style="color:var(--text);">pitboardrc.com</strong> dans Chrome : le badge <strong style="color:var(--green);">HotRC</strong> apparaît en bas à droite.</span>
        <span>3. Dans Pitboard Podium → Paramètres → <em>Manette & radio</em> → lancez la calibration (ou basculez en mode <em>Manette Xbox/PS</em> pour jouer sans calibration).</span>
      </div>
    </div>
  </div>

<script>
const wsUrl = (location.protocol === "https:" ? "wss://" : "ws://") + location.host + "/ws";
let ws = null;
let lastState = null;
let manualAxes = [0, 0, -1, -1];
let manualBtns = [false, false];
let manualFs = false;
let editingTuning = false;

function sendWs(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

function connectWs() {
  ws = new WebSocket(wsUrl);
  ws.onopen = () => sendWs({ type: "hello", role: "dashboard" });
  ws.onmessage = (ev) => {
    try { renderState(JSON.parse(ev.data)); } catch (_) {}
  };
  ws.onclose = () => setTimeout(connectWs, 800);
}

async function refreshPorts() {
  const res = await fetch("/api/ports");
  const data = await res.json();
  const sel = document.getElementById("port-select");
  const cur = sel.value;
  sel.innerHTML = "";
  if (!data.ports.length) {
    const opt = document.createElement("option");
    opt.value = ""; opt.textContent = "Aucun port Série détecté (branchez l'Arduino ou utilisez l'Émulateur)";
    sel.appendChild(opt);
  } else {
    for (const p of data.ports) {
      const opt = document.createElement("option");
      opt.value = p.device; opt.textContent = `${p.device} — ${p.description}`;
      sel.appendChild(opt);
    }
    if (cur) sel.value = cur;
  }
}

function renderState(s) {
  lastState = s;
  const pill = document.getElementById("pill-status");
  pill.textContent = s.source === "serial" ? `${s.status} (${s.port.split('/').pop()})` : s.status;
  pill.className = "pill " + (s.status === "OK" ? "ok" : s.source === "emulator" ? (s.failsafe ? "fs" : "emu") : s.failsafe ? "fs" : "");
  document.getElementById("pill-hz").textContent = `${s.hz} Hz`;
  const extCount = (s.clients && s.clients.extension) || 0;
  const pillExt = document.getElementById("pill-ext");
  pillExt.textContent = `Extension Pitboard : ${extCount} onglet${extCount > 1 ? 's' : ''}`;
  pillExt.className = "pill " + (extCount > 0 ? "cyan" : "");

  const errBox = document.getElementById("err-box");
  if (s.error) { errBox.style.display = "block"; errBox.textContent = s.error; }
  else { errBox.style.display = "none"; }

  const btnCon = document.getElementById("btn-connect");
  btnCon.textContent = s.source === "serial" ? "Déconnecter Série" : "Connecter Série";
  document.getElementById("btn-emu").classList.toggle("active", s.source === "emulator");

  // Volant & Gaz
  const st = s.axes[0] || 0;
  const th = s.axes[1] || 0;
  document.getElementById("wheel-rotor").setAttribute("transform", `rotate(${(st * 125).toFixed(1)} 80 80)`);
  document.getElementById("val-st").textContent = `${st >= 0 ? "+" : ""}${st.toFixed(3)} (${s.rawUs[0]} µs)`;
  const barSt = document.getElementById("bar-st");
  if (st >= 0) { barSt.style.left = "50%"; barSt.style.width = `${st * 50}%`; }
  else { barSt.style.left = `${50 + st * 50}%`; barSt.style.width = `${-st * 50}%`; }

  document.getElementById("val-th").textContent = `${th >= 0 ? "+" : ""}${th.toFixed(3)}`;
  document.getElementById("val-th").style.color = th >= 0 ? "var(--green)" : "var(--red)";
  document.getElementById("val-us2").textContent = `${s.rawUs[1]} µs`;
  const barTh = document.getElementById("bar-th");
  if (th >= 0) {
    barTh.style.background = "var(--green)";
    barTh.style.top = `${50 - th * 50}%`;
    barTh.style.height = `${th * 50}%`;
  } else {
    barTh.style.background = "var(--red)";
    barTh.style.top = "50%";
    barTh.style.height = `${-th * 50}%`;
  }

  // Modes
  document.querySelectorAll(".btn-mode").forEach((b) => {
    b.classList.toggle("active", b.dataset.mode === s.mode);
  });
  document.querySelectorAll(".emu-pat").forEach((b) => {
    b.classList.toggle("active", s.source === "emulator" && b.dataset.pat === s.emuPattern);
  });

  if (!editingTuning && s.config) {
    const sync = (prefix, c) => {
      document.getElementById(`${prefix}-inv`).checked = !!c.invert;
      document.getElementById(`${prefix}-dz`).value = c.deadzone;
      document.getElementById(`${prefix}-dz-v`).textContent = `${Math.round(c.deadzone * 100)}%`;
      document.getElementById(`${prefix}-expo`).value = c.expo;
      document.getElementById(`${prefix}-expo-v`).textContent = `${Math.round(c.expo * 100)}%`;
      document.getElementById(`${prefix}-dr`).value = c.dualRate;
      document.getElementById(`${prefix}-dr-v`).textContent = `${Math.round(c.dualRate * 100)}%`;
      document.getElementById(`${prefix}-trim`).value = c.trim;
      document.getElementById(`${prefix}-trim-v`).textContent = `${Math.round(c.trim * 100)}%`;
    };
    sync("st", s.config.steering);
    sync("th", s.config.throttle);
  }
}

document.getElementById("btn-refresh").onclick = refreshPorts;
document.getElementById("btn-connect").onclick = async () => {
  if (lastState && lastState.source === "serial") {
    await fetch("/api/disconnect", { method: "POST" });
  } else {
    const dev = document.getElementById("port-select").value;
    await fetch("/api/connect", {
      method: "POST", headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ device: dev })
    });
  }
};
document.getElementById("btn-emu").onclick = () => {
  const enable = !(lastState && lastState.source === "emulator");
  sendWs({ type: "set_emu", enabled: enable, pattern: "manual", axes: manualAxes, buttons: manualBtns, failsafe: manualFs });
};

document.querySelectorAll(".btn-mode").forEach((b) => {
  b.onclick = () => sendWs({ type: "set_mode", mode: b.dataset.mode });
});
document.querySelectorAll(".emu-pat").forEach((b) => {
  b.onclick = () => sendWs({ type: "set_emu", enabled: true, pattern: b.dataset.pat, axes: manualAxes, buttons: manualBtns, failsafe: false });
});

function pushManual() {
  document.getElementById("emu-st-lbl").textContent = manualAxes[0].toFixed(2);
  document.getElementById("emu-th-lbl").textContent = manualAxes[1].toFixed(2);
  sendWs({ type: "set_emu", enabled: true, pattern: "manual", axes: manualAxes, buttons: manualBtns, failsafe: manualFs });
}
document.getElementById("emu-st").oninput = (e) => { manualAxes[0] = parseFloat(e.target.value); pushManual(); };
document.getElementById("emu-th").oninput = (e) => { manualAxes[1] = parseFloat(e.target.value); pushManual(); };
document.getElementById("btn-emu-center").onclick = () => {
  manualAxes[0] = 0; manualAxes[1] = 0; manualFs = false;
  document.getElementById("emu-st").value = 0;
  document.getElementById("emu-th").value = 0;
  pushManual();
};
document.getElementById("btn-emu-fs").onclick = () => { manualFs = !manualFs; pushManual(); };
const bindMomentary = (id, idx) => {
  const el = document.getElementById(id);
  el.onmousedown = () => { manualBtns[idx] = true; manualAxes[2 + idx] = 1.0; pushManual(); };
  el.onmouseup = el.onmouseleave = () => { if (manualBtns[idx]) { manualBtns[idx] = false; manualAxes[2 + idx] = -1.0; pushManual(); } };
};
bindMomentary("btn-emu-aux1", 0);
bindMomentary("btn-emu-aux2", 1);

// Contrôle rapide de l'émulateur au clavier sur la page Dashboard (actif uniquement en mode Émulateur)
const keysDown = new Set();
window.addEventListener("keydown", (e) => {
  if (!lastState || lastState.source !== "emulator") return;
  if (!["ArrowLeft", "ArrowRight", "ArrowUp", "ArrowDown"].includes(e.key)) return;
  const tag = document.activeElement && document.activeElement.tagName;
  if (tag === "INPUT" || tag === "SELECT" || tag === "TEXTAREA" || tag === "BUTTON") return;
  e.preventDefault();
  keysDown.add(e.key);
  updateKeysEmu();
});
window.addEventListener("keyup", (e) => {
  if (!keysDown.has(e.key)) return;
  keysDown.delete(e.key);
  updateKeysEmu();
});
window.addEventListener("blur", () => {
  if (keysDown.size > 0) {
    keysDown.clear();
    updateKeysEmu();
  }
});
function updateKeysEmu() {
  manualAxes[0] = (keysDown.has("ArrowRight") ? 1 : 0) - (keysDown.has("ArrowLeft") ? 1 : 0);
  manualAxes[1] = (keysDown.has("ArrowUp") ? 1 : 0) - (keysDown.has("ArrowDown") ? 1 : 0);
  document.getElementById("emu-st").value = manualAxes[0];
  document.getElementById("emu-th").value = manualAxes[1];
  pushManual();
}

function bindTuning(prefix, key) {
  const send = () => {
    const cfg = {
      [key]: {
        invert: document.getElementById(`${prefix}-inv`).checked,
        deadzone: parseFloat(document.getElementById(`${prefix}-dz`).value),
        expo: parseFloat(document.getElementById(`${prefix}-expo`).value),
        dualRate: parseFloat(document.getElementById(`${prefix}-dr`).value),
        trim: parseFloat(document.getElementById(`${prefix}-trim`).value),
      }
    };
    sendWs({ type: "set_config", config: cfg });
  };
  for (const suf of ["inv", "dz", "expo", "dr", "trim"]) {
    const el = document.getElementById(`${prefix}-${suf}`);
    el.addEventListener("pointerdown", () => { editingTuning = true; });
    el.addEventListener("pointerup", () => { editingTuning = false; });
    el.addEventListener("input", () => {
      if (suf !== "inv") document.getElementById(`${prefix}-${suf}-v`).textContent = `${Math.round(parseFloat(el.value) * 100)}%`;
      send();
    });
    el.addEventListener("change", () => { editingTuning = false; send(); });
  }
}
bindTuning("st", "steering");
bindTuning("th", "throttle");

refreshPorts();
connectWs();
</script>
</body>
</html>
"""

TEST_LAB_HTML = r"""<!DOCTYPE html>
<html lang="fr">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>PitboardRC — Banc de Test Web Gamepad API</title>
<style>
  :root { --bg:#0b0e14; --panel:#131924; --border:#243047; --text:#f1f5f9; --muted:#8b9bb4; --accent:#ff6b1a; --cyan:#22d3ee; --green:#22c55e; --red:#ef4444; }
  * { box-sizing:border-box; margin:0; padding:0; }
  body { font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif; background:var(--bg); color:var(--text); padding:18px; max-width:1100px; margin:0 auto; display:flex; flex-direction:column; gap:14px; }
  .mono { font-family:"SF Mono",Menlo,monospace; }
  .grid { display:grid; grid-template-columns:1fr 1fr; gap:14px; }
  .card { background:var(--panel); border:1px solid var(--border); border-radius:14px; padding:16px; display:flex; flex-direction:column; gap:10px; }
  h1 { font-size:20px; color:var(--accent); }
  h2 { font-size:13px; text-transform:uppercase; letter-spacing:1px; color:var(--muted); }
  canvas { width:100%; height:320px; background:#0d131d; border:1px solid var(--border); border-radius:10px; }
  .axis-row { display:grid; grid-template-columns:70px 1fr 64px; gap:8px; align-items:center; font-size:12px; }
  .track { height:10px; background:#1c2638; border-radius:99px; position:relative; overflow:hidden; }
  .fill { position:absolute; top:0; bottom:0; background:var(--cyan); }
  pre { background:#0a0f18; border:1px solid var(--border); border-radius:10px; padding:10px; font-size:11.5px; color:#cbd5e1; overflow:auto; max-height:220px; }
  .badge { display:inline-block; padding:4px 10px; border-radius:99px; font-size:12px; font-weight:700; background:#1e293b; color:var(--muted); }
  .badge.ok { background:rgba(34,197,94,0.2); color:#86efac; }
</style>
</head>
<body>
  <div style="display:flex; justify-content:space-between; align-items:center; flex-wrap:wrap; gap:10px;">
    <h1>Banc de Test — API Web Gamepad (identique à PitboardRC Podium)</h1>
    <div>
      <span id="gp-badge" class="badge">En attente de manette (navigator.getGamepads)</span>
      <span id="kb-badge" class="badge">Clavier : —</span>
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <h2>Mini-Simulateur Buggy 1/8 (pilote uniquement via navigator.getGamepads / Clavier)</h2>
      <canvas id="track" width="520" height="320"></canvas>
      <div style="font-size:12px; color:var(--muted);">
        Cette page ne se connecte PAS au WebSocket : elle lit exclusivement <code class="mono">navigator.getGamepads()</code> et <code class="mono">keydown/keyup</code>, exactement comme PitboardRC Podium.
      </div>
    </div>

    <div class="card">
      <h2>Inspection brute navigator.getGamepads()</h2>
      <div id="axes-list" style="display:flex; flex-direction:column; gap:7px;"></div>
      <pre id="gp-json" class="mono">Aucune manette détectée par navigator.getGamepads()</pre>
    </div>
  </div>

<script>
const eventsLog = [];
const kbState = { left: false, right: false, up: false, down: false };

window.addEventListener("gamepadconnected", (e) => {
  eventsLog.push({ type: "gamepadconnected", id: e.gamepad && e.gamepad.id, index: e.gamepad && e.gamepad.index, ts: performance.now() });
});
window.addEventListener("gamepaddisconnected", (e) => {
  eventsLog.push({ type: "gamepaddisconnected", id: e.gamepad && e.gamepad.id, ts: performance.now() });
});
window.addEventListener("keydown", (e) => {
  if (e.key === "ArrowLeft") kbState.left = true;
  if (e.key === "ArrowRight") kbState.right = true;
  if (e.key === "ArrowUp") kbState.up = true;
  if (e.key === "ArrowDown") kbState.down = true;
});
window.addEventListener("keyup", (e) => {
  if (e.key === "ArrowLeft") kbState.left = false;
  if (e.key === "ArrowRight") kbState.right = false;
  if (e.key === "ArrowUp") kbState.up = false;
  if (e.key === "ArrowDown") kbState.down = false;
});

// État de la voiture RC simulée
const car = { x: 260, y: 240, angle: 0, speed: 0 };
const canvas = document.getElementById("track");
const ctx = canvas.getContext("2d");

window.__pitboardLab = {
  getSnapshot: () => {
    const gps = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
    const gp = gps[0] || null;
    return {
      gamepadCount: gps.length,
      events: eventsLog.slice(-10),
      kbState: { ...kbState },
      car: { x: +car.x.toFixed(1), y: +car.y.toFixed(1), speed: +car.speed.toFixed(2) },
      gamepad: gp ? {
        id: gp.id,
        index: gp.index,
        connected: gp.connected,
        mapping: gp.mapping,
        timestamp: gp.timestamp,
        instanceofGamepad: (typeof Gamepad !== "undefined") ? (gp instanceof Gamepad) : null,
        axes: Array.from(gp.axes),
        buttons: Array.from(gp.buttons).map((b) => ({ pressed: b.pressed, touched: b.touched, value: b.value })),
      } : null,
    };
  }
};

function frame() {
  const gps = navigator.getGamepads ? Array.from(navigator.getGamepads()).filter(Boolean) : [];
  const gp = gps[0] || null;

  let steer = 0, throttle = 0;
  if (gp) {
    steer = gp.axes[0] || 0;
    if (gp.mapping === "standard" && gp.buttons.length >= 8) {
      throttle = (gp.buttons[7].value || 0) - (gp.buttons[6].value || 0);
    } else {
      throttle = gp.axes[1] || 0;
    }
    const badge = document.getElementById("gp-badge");
    badge.textContent = `Connecté : ${gp.id} [${gp.mapping || "generic RC"}]`;
    badge.className = "badge ok";

    const axesEl = document.getElementById("axes-list");
    axesEl.innerHTML = Array.from(gp.axes).map((v, i) => {
      const left = v >= 0 ? 50 : 50 + v * 50;
      const width = Math.abs(v) * 50;
      return `<div class="axis-row"><span class="mono">Axis ${i}</span><div class="track"><div class="fill" style="left:${left}%;width:${width}%;"></div></div><span class="mono">${v.toFixed(3)}</span></div>`;
    }).join("");

    document.getElementById("gp-json").textContent = JSON.stringify({
      id: gp.id,
      index: gp.index,
      connected: gp.connected,
      mapping: gp.mapping,
      instanceofGamepad: (typeof Gamepad !== "undefined") ? (gp instanceof Gamepad) : null,
      timestamp: Math.round(gp.timestamp),
      axes: Array.from(gp.axes).map((v) => +v.toFixed(4)),
      pressedButtons: Array.from(gp.buttons).map((b, i) => b.value > 0.01 ? `${i}:${b.value.toFixed(2)}` : null).filter(Boolean),
      eventsCount: eventsLog.length,
    }, null, 2);
  } else {
    document.getElementById("gp-badge").textContent = "En attente de manette (navigator.getGamepads)";
    document.getElementById("gp-badge").className = "badge";
    steer = (kbState.right ? 1 : 0) - (kbState.left ? 1 : 0);
    throttle = (kbState.up ? 1 : 0) - (kbState.down ? 1 : 0);
  }

  const activeKeys = Object.entries(kbState).filter(([, v]) => v).map(([k]) => k).join("+");
  const kbBadge = document.getElementById("kb-badge");
  kbBadge.textContent = `Clavier : ${activeKeys || "—"}`;
  kbBadge.className = activeKeys ? "badge ok" : "badge";

  // Physique buggy simple
  car.speed = car.speed * 0.94 + throttle * 0.35;
  car.speed = Math.max(-2.5, Math.min(4.5, car.speed));
  if (Math.abs(car.speed) > 0.05) {
    car.angle += steer * 0.055 * (car.speed >= 0 ? 1 : -1);
  }
  car.x = (car.x + Math.cos(car.angle) * car.speed + canvas.width) % canvas.width;
  car.y = (car.y + Math.sin(car.angle) * car.speed + canvas.height) % canvas.height;

  // Rendu piste ovale
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.strokeStyle = "#1f2b3f"; ctx.lineWidth = 56;
  ctx.beginPath(); ctx.roundRect(75, 65, 370, 190, 85); ctx.stroke();
  ctx.strokeStyle = "#334155"; ctx.lineWidth = 2; ctx.setLineDash([8, 8]);
  ctx.beginPath(); ctx.roundRect(75, 65, 370, 190, 85); ctx.stroke();
  ctx.setLineDash([]);

  // Buggy RC
  ctx.save();
  ctx.translate(car.x, car.y);
  ctx.rotate(car.angle);
  ctx.fillStyle = "#ff6b1a";
  ctx.fillRect(-13, -7, 26, 14);
  ctx.fillStyle = "#22d3ee";
  ctx.fillRect(4, -5, 6, 10);
  ctx.restore();

  requestAnimationFrame(frame);
}
requestAnimationFrame(frame);
</script>
</body>
</html>
"""


# ============================================================================
# Serveur HTTP + WebSocket unifié
# ============================================================================

ALLOWED_ORIGIN_RE = re.compile(
    r"^(https://([a-z0-9-]+\.)?pitboardrc\.com|http://(127\.0\.0\.1|localhost)(:\d+)?|chrome-extension://[a-z]{32})$",
    re.IGNORECASE,
)


def is_allowed_origin(origin: str) -> bool:
    if not origin:
        return True
    return bool(ALLOWED_ORIGIN_RE.match(origin.strip()))


def make_handler(driver: PitboardDriver):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def handle_one_request(self):
            try:
                super().handle_one_request()
            except (ConnectionResetError, BrokenPipeError, ConnectionAbortedError):
                self.close_connection = True

        def log_message(self, fmt, *args):
            return

        def _send_cors(self):
            origin = self.headers.get("Origin", "")
            if origin and is_allowed_origin(origin):
                self.send_header("Access-Control-Allow-Origin", origin)
                self.send_header("Vary", "Origin")
            self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
            self.send_header("Access-Control-Allow-Headers", "Content-Type")

        def do_OPTIONS(self):
            self.send_response(204)
            self._send_cors()
            self.send_header("Content-Length", "0")
            self.end_headers()

        def _send_json(self, obj, code=200):
            data = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self._send_cors()
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _send_html(self, html_str: str):
            data = html_str.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _read_json_body(self) -> dict:
            try:
                length = min(max(0, int(self.headers.get("Content-Length", "0") or "0")), 65536)
            except ValueError:
                return {}
            if length <= 0:
                return {}
            raw = self.rfile.read(length)
            try:
                return json.loads(raw.decode("utf-8"))
            except Exception:
                return {}

        def _handle_websocket(self):
            origin = self.headers.get("Origin", "")
            if not is_allowed_origin(origin):
                self.send_error(403, "Origin not allowed")
                return
            key = self.headers.get("Sec-WebSocket-Key")
            if not key:
                self.send_error(400, "Missing Sec-WebSocket-Key")
                return
            accept = base64.b64encode(
                hashlib.sha1((key.strip() + WS_GUID).encode("ascii")).digest()
            ).decode("ascii")
            resp = (
                "HTTP/1.1 101 Switching Protocols\r\n"
                "Upgrade: websocket\r\n"
                "Connection: Upgrade\r\n"
                f"Sec-WebSocket-Accept: {accept}\r\n\r\n"
            )
            self.connection.sendall(resp.encode("ascii"))
            self.close_connection = True

            self.connection.settimeout(1.0)
            client = WebSocketClient(self.connection, self.client_address)
            driver.register_ws(client)
            try:
                # Envoi immédiat de l'état courant dès la connexion
                client.send_text(json.dumps(driver.build_snapshot(), separators=(",", ":")))
                while not driver.stop_event.is_set() and not client.closed:
                    opcode, payload = ws_read_frame(self.connection)
                    if opcode == "timeout":
                        continue
                    if opcode is None or opcode == 0x8:
                        break
                    if opcode == 0x9:
                        client.send_pong(payload)
                    elif opcode == 0x1 and payload:
                        try:
                            msg = json.loads(payload.decode("utf-8"))
                            if isinstance(msg, dict):
                                driver.handle_ws_command(client, msg)
                        except Exception:
                            pass
            except Exception:
                pass
            finally:
                driver.unregister_ws(client)

        def do_GET(self):
            parsed = urlparse(self.path)
            if (
                parsed.path == "/ws"
                and (self.headers.get("Upgrade", "").lower() == "websocket")
            ):
                self._handle_websocket()
                return

            if parsed.path in ("/", "/index.html"):
                self._send_html(DASHBOARD_HTML)
            elif parsed.path == "/test":
                self._send_html(TEST_LAB_HTML)
            elif parsed.path == "/api/state":
                self._send_json(driver.build_snapshot())
            elif parsed.path == "/api/ports":
                self._send_json({"ports": driver.list_ports()})
            else:
                self.send_error(404)

        def do_POST(self):
            origin = self.headers.get("Origin", "")
            if not is_allowed_origin(origin):
                self.send_error(403, "Origin not allowed")
                return
            parsed = urlparse(self.path)
            body = self._read_json_body()
            if parsed.path == "/api/connect":
                ok, msg = driver.connect_serial(str(body.get("device", "")))
                self._send_json({"ok": ok, "message": msg}, 200 if ok else 400)
            elif parsed.path == "/api/disconnect":
                driver.disconnect_serial(user_initiated=True)
                self._send_json({"ok": True})
            elif parsed.path == "/api/config":
                cfg = driver.update_config(body)
                self._send_json({"ok": True, "config": cfg})
            elif parsed.path == "/api/emu":
                driver.set_emulator(
                    enabled=bool(body.get("enabled", True)),
                    pattern=body.get("pattern"),
                    axes=body.get("axes"),
                    buttons=body.get("buttons"),
                    failsafe=body.get("failsafe"),
                )
                self._send_json({"ok": True})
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


def _open_in_chrome(target_url: str) -> None:
    if sys.platform == "darwin" and os.path.exists("/Applications/Google Chrome.app"):
        try:
            subprocess.Popen(
                ["open", "-a", "Google Chrome", target_url],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            return
        except Exception:
            pass
    elif sys.platform == "win32":
        candidates = [
            os.path.join(os.environ.get("PROGRAMFILES", r"C:\Program Files"), "Google", "Chrome", "Application", "chrome.exe"),
            os.path.join(os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)"), "Google", "Chrome", "Application", "chrome.exe"),
            os.path.join(os.environ.get("LOCALAPPDATA", ""), "Google", "Chrome", "Application", "chrome.exe"),
            os.path.join(os.environ.get("PROGRAMFILES(X86)", r"C:\Program Files (x86)"), "Microsoft", "Edge", "Application", "msedge.exe"),
            os.path.join(os.environ.get("PROGRAMFILES", r"C:\Program Files"), "Microsoft", "Edge", "Application", "msedge.exe"),
        ]
        for exe in candidates:
            if exe and os.path.exists(exe):
                try:
                    subprocess.Popen([exe, target_url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    return
                except Exception:
                    pass
    else:
        for bin_name in ("google-chrome", "chromium", "chromium-browser"):
            exe = shutil.which(bin_name)
            if exe:
                try:
                    subprocess.Popen([exe, target_url], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
                    return
                except Exception:
                    pass
    webbrowser.open(target_url)


def main():
    parser = argparse.ArgumentParser(
        description="Driver HotRC Série -> Virtual Web Gamepad pour PitboardRC Podium"
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="Adresse d'écoute (défaut: 127.0.0.1)")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="Port HTTP/WS (défaut: 8766)")
    parser.add_argument("--serial", default="", help="Port Série à ouvrir immédiatement (ex. /dev/cu.usbserial-110)")
    parser.add_argument("--emu", action="store_true", help="Démarrer directement en mode Émulateur RC")
    parser.add_argument(
        "--emu-pattern",
        default="manual",
        choices=("manual", "slalom", "calibration", "failsafe_test"),
        help="Profil d'émulation si --emu est activé",
    )
    parser.add_argument(
        "--mode",
        default="",
        choices=("", "rc", "standard", "keyboard"),
        help="Forcer le mode de sortie (rc, standard, keyboard)",
    )
    parser.add_argument(
        "--config-file",
        default=CONFIG_FILE,
        help="Chemin du fichier JSON de configuration (défaut: tools/pitboard_driver_config.json)",
    )
    parser.add_argument("--no-browser", action="store_true", help="Ne pas ouvrir le dashboard automatiquement")
    args = parser.parse_args()

    url = f"http://{args.host}:{args.port}/"
    driver = PitboardDriver(config_file=args.config_file)

    try:
        server = ReusableThreadingHTTPServer((args.host, args.port), make_handler(driver))
    except OSError as exc:
        # Vérifie si une instance HotRC tourne déjà sur ce port (ex. double-clic sur le lanceur)
        try:
            with urllib.request.urlopen(f"{url}api/state", timeout=1.5) as resp:
                existing = json.loads(resp.read().decode("utf-8"))
            if isinstance(existing, dict) and existing.get("type") == "state":
                print(f"[HotRC Driver] Déjà en cours d'exécution sur {url}")
                if not args.no_browser:
                    _open_in_chrome(url)
                return
        except Exception:
            pass
        print(f"[HotRC Driver] Erreur : impossible d'écouter sur {args.host}:{args.port} ({exc}).")
        sys.exit(1)

    if args.mode:
        driver.update_config({"mode": args.mode})
    if args.emu:
        driver.set_emulator(True, pattern=args.emu_pattern)
    elif args.serial:
        ok, msg = driver.connect_serial(args.serial)
        print(f"[HotRC Driver] {msg}")
    else:
        ports = driver.list_ports()
        auto_ports = [
            p
            for p in ports
            if p.get("usb") or (p["device"].lower().startswith("com") and p["device"].lower() != "com1")
        ]
        if auto_ports:
            ok, msg = driver.connect_serial(auto_ports[0]["device"])
            print(f"[HotRC Driver] Auto-connexion : {msg}")
        else:
            print("[HotRC Driver] Aucune carte Série branchée — utilisez le Mode Émulateur RC ou branchez votre Arduino.")

    driver.start()

    print(f"[HotRC Driver] Serveur HTTP + WebSocket actif sur {url}")
    print(f"[HotRC Driver] Banc de test Gamepad API : {url}test")

    if not args.no_browser:
        threading.Timer(0.4, lambda: _open_in_chrome(url)).start()

    shutting_down = {"flag": False}

    def handle_sig(signum, frame):
        if shutting_down["flag"]:
            os._exit(1)
        shutting_down["flag"] = True
        print("\n[HotRC Driver] Arrêt...", flush=True)
        driver.stop_event.set()

        def _do_shutdown():
            driver.stop()
            server.shutdown()

        threading.Thread(target=_do_shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        server.serve_forever()
    finally:
        driver.stop()
        server.server_close()
        print("[HotRC Driver] Arrêté proprement.", flush=True)


if __name__ == "__main__":
    main()
