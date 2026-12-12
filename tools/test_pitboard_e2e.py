#!/usr/bin/env python3
"""
Test End-to-End complet de la chaîne HotRC -> PitboardRC :
  Arduino Nano simulé (PTY /dev/ttysXXX, CSV 115200 bauds)
    -> tools/pitboard_driver.py (pyserial + shaping + serveur WebSocket 100 Hz)
    -> Extension Chrome MV3 (chrome_extension/, ISOLATED + MAIN worlds)
    -> Google Chrome réel sur http://127.0.0.1:8766/test
    -> Vérification directe de navigator.getGamepads(), gamepadconnected,
       modes RC / Xbox Standard / Clavier, failsafe et mouvement du buggy.
"""

import base64
import fcntl
import hashlib
import json
import os
import pty
import select
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time
import tty
import urllib.request

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DRIVER_SCRIPT = os.path.join(PROJECT_ROOT, "tools", "pitboard_driver.py")
EXTENSION_DIR = os.path.join(PROJECT_ROOT, "chrome_extension")
CHROME_BIN = "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
DRIVER_PORT = 8766
CDP_PORT = 19222


def http_json(url, method="GET", body=None):
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    with urllib.request.urlopen(req, timeout=5) as resp:
        return json.loads(resp.read().decode("utf-8"))


class SimpleCDPClient:
    """Client WebSocket CDP minimaliste en bibliothèque standard Python."""

    def __init__(self, ws_url: str):
        assert ws_url.startswith("ws://")
        rest = ws_url[5:]
        hostport, path = rest.split("/", 1)
        path = "/" + path
        host, port = hostport.split(":")
        self.sock = socket.create_connection((host, int(port)), timeout=8)
        key = base64.b64encode(os.urandom(16)).decode("ascii")
        req = (
            f"GET {path} HTTP/1.1\r\n"
            f"Host: {hostport}\r\n"
            f"Upgrade: websocket\r\n"
            f"Connection: Upgrade\r\n"
            f"Sec-WebSocket-Key: {key}\r\n"
            f"Sec-WebSocket-Version: 13\r\n\r\n"
        )
        self.sock.sendall(req.encode("ascii"))
        buf = b""
        while b"\r\n\r\n" not in buf:
            buf += self.sock.recv(4096)
        assert b"101" in buf.split(b"\r\n", 1)[0], f"WS handshake failed: {buf[:200]}"
        self.msg_id = 0

    def _send_text(self, text: str):
        payload = text.encode("utf-8")
        mask = os.urandom(4)
        header = bytearray([0x81])
        n = len(payload)
        if n < 126:
            header.append(0x80 | n)
        elif n < 65536:
            header.append(0x80 | 126)
            header.extend(struct.pack("!H", n))
        else:
            header.append(0x80 | 127)
            header.extend(struct.pack("!Q", n))
        header.extend(mask)
        masked = bytes(payload[i] ^ mask[i & 3] for i in range(n))
        self.sock.sendall(bytes(header) + masked)

    def _recv_exact(self, n: int) -> bytes:
        out = bytearray()
        while len(out) < n:
            c = self.sock.recv(n - len(out))
            if not c:
                raise EOFError("CDP socket closed")
            out.extend(c)
        return bytes(out)

    def _recv_frame(self):
        h = self._recv_exact(2)
        fin = (h[0] & 0x80) != 0
        opcode = h[0] & 0x0F
        masked = (h[1] & 0x80) != 0
        length = h[1] & 0x7F
        if length == 126:
            length = struct.unpack("!H", self._recv_exact(2))[0]
        elif length == 127:
            length = struct.unpack("!Q", self._recv_exact(8))[0]
        mask = self._recv_exact(4) if masked else None
        data = self._recv_exact(length) if length else b""
        if mask:
            data = bytes(data[i] ^ mask[i & 3] for i in range(len(data)))
        return fin, opcode, data

    def _recv_message(self):
        chunks = []
        msg_opcode = None
        while True:
            fin, opcode, data = self._recv_frame()
            if opcode == 0x8:
                raise EOFError("CDP WebSocket closed by peer")
            if opcode == 0x9:
                # Ping -> Pong
                continue
            if opcode == 0xA:
                continue
            if msg_opcode is None:
                msg_opcode = opcode
            chunks.append(data)
            if fin:
                return msg_opcode, b"".join(chunks)

    def call(self, method: str, params=None, timeout: float = 8.0):
        self.msg_id += 1
        cid = self.msg_id
        self._send_text(
            json.dumps({"id": cid, "method": method, "params": params or {}})
        )
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            opcode, data = self._recv_message()
            if opcode == 0x1:
                msg = json.loads(data.decode("utf-8"))
                if msg.get("id") == cid:
                    if "error" in msg:
                        raise RuntimeError(f"CDP error on {method}: {msg['error']}")
                    return msg.get("result", {})
        raise TimeoutError(f"Timeout waiting for CDP response to {method}")

    def eval_js(self, expr: str):
        res = self.call(
            "Runtime.evaluate",
            {"expression": expr, "returnByValue": True},
        )
        return res.get("result", {}).get("value")

    def close(self):
        try:
            self.sock.close()
        except Exception:
            pass


class ArduinoNanoPTYSimulator:
    """Émule exactement la sortie Série CSV de src/output/Output_Serial.cpp à 100 Hz."""

    def __init__(self):
        self.master_fd, self.slave_fd = pty.openpty()
        # Mode raw sur le slave pour désactiver ECHO/canonique (évite le blocage macOS au close())
        tty.setraw(self.slave_fd)
        # Mode non-bloquant sur le master pour éviter tout blocage si personne ne lit
        flags = fcntl.fcntl(self.master_fd, fcntl.F_GETFL)
        fcntl.fcntl(self.master_fd, fcntl.F_SETFL, flags | os.O_NONBLOCK)
        self.slave_path = os.ttyname(self.slave_fd)
        self.lock = threading.Lock()
        self.axes = [0, 0, -32767, -32767]
        self.failsafe = 0
        self.stop_evt = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start()

    def set_frame(self, ch1=0, ch2=0, ch3=-32767, ch4=-32767, failsafe=0):
        with self.lock:
            self.axes = [int(ch1), int(ch2), int(ch3), int(ch4)]
            self.failsafe = int(failsafe)

    def _run(self):
        while not self.stop_evt.is_set():
            with self.lock:
                a = list(self.axes)
                fs = self.failsafe
            if fs:
                line = "0,0,0,0,1,0,0,0,0\r\n"
            else:
                raw_us = [int(round(1500 + (v / 32767.0) * 500)) for v in a]
                line = f"{a[0]},{a[1]},{a[2]},{a[3]},0,{raw_us[0]},{raw_us[1]},{raw_us[2]},{raw_us[3]}\r\n"
            try:
                # Drainer d'éventuels octets en retour côté master
                r, _, _ = select.select([self.master_fd], [], [], 0)
                if r:
                    try:
                        os.read(self.master_fd, 4096)
                    except OSError:
                        pass
                os.write(self.master_fd, line.encode("ascii"))
            except BlockingIOError:
                pass
            except OSError:
                break
            self.stop_evt.wait(0.01)

    def stop(self):
        self.stop_evt.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.0)
        try:
            termios.tcflush(self.slave_fd, termios.TCIOFLUSH)
        except Exception:
            pass
        for fd in (self.slave_fd, self.master_fd):
            try:
                os.close(fd)
            except OSError:
                pass


def wait_for(fn, timeout=8.0, desc="condition"):
    t0 = time.monotonic()
    last_val = None
    while time.monotonic() - t0 < timeout:
        try:
            last_val = fn()
            if last_val:
                return last_val
        except Exception:
            pass
        time.sleep(0.08)
    raise AssertionError(f"Timeout waiting for {desc} (last={last_val!r})")


def is_port_in_use(host: str, port: int) -> bool:
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.settimeout(0.4)
        return s.connect_ex((host, port)) == 0


def run_e2e():
    if is_port_in_use("127.0.0.1", DRIVER_PORT):
        print(
            f"[ERREUR] Le port {DRIVER_PORT} est déjà occupé (un driver pitboard_driver.py tourne déjà).\n"
            f"Arrêtez le driver actif avant de lancer le test E2E pour éviter tout conflit."
        )
        sys.exit(2)

    print("=== 1. Démarrage du simulateur Arduino Nano (PTY) ===")
    sim = ArduinoNanoPTYSimulator()
    sim.start()
    print(f"    Port Série virtuel créé : {sim.slave_path}")

    driver_proc = None
    chrome_proc = None
    tmp_profile = tempfile.mkdtemp(prefix="hotrc_chrome_test_")
    tmp_cfg_path = os.path.join(tmp_profile, "test_driver_config.json")
    cdp = None

    try:
        print("=== 2. Lancement de tools/pitboard_driver.py sur le port virtuel ===")
        driver_proc = subprocess.Popen(
            [
                sys.executable,
                DRIVER_SCRIPT,
                "--serial",
                sim.slave_path,
                "--port",
                str(DRIVER_PORT),
                "--mode",
                "rc",
                "--config-file",
                tmp_cfg_path,
                "--no-browser",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )

        # Attendre que le serveur HTTP/WS soit prêt et reçoive les trames Série
        def _wait_driver():
            if driver_proc.poll() is not None:
                err = (driver_proc.stderr.read() or b"").decode("utf-8", errors="replace")
                raise RuntimeError(f"pitboard_driver.py s'est arrêté prématurément: {err}")
            s = http_json(f"http://127.0.0.1:{DRIVER_PORT}/api/state")
            return s if s.get("status") == "OK" and s.get("hz", 0) >= 20 else None

        state = wait_for(
            _wait_driver,
            timeout=6.0,
            desc="driver receiving serial CSV frames",
        )
        print(f"    Driver OK : status={state['status']}, hz={state['hz']}, mode={state['mode']}")

        # Mise à zéro du shaping pour vérification précise des valeurs
        http_json(
            f"http://127.0.0.1:{DRIVER_PORT}/api/config",
            method="POST",
            body={
                "mode": "rc",
                "steering": {"invert": False, "deadzone": 0.0, "expo": 0.0, "dualRate": 1.0, "trim": 0.0},
                "throttle": {"invert": False, "deadzone": 0.0, "expo": 0.0, "dualRate": 1.0, "trim": 0.0},
            },
        )

        # Vérification 2a : transport Série -> API Driver
        sim.set_frame(ch1=-24575, ch2=32767, ch3=32767, ch4=-32767, failsafe=0)
        state = wait_for(
            lambda: (
                s
                if (s := http_json(f"http://127.0.0.1:{DRIVER_PORT}/api/state"))["axes"][0] < -0.7
                and s["axes"][1] > 0.95
                else None
            ),
            timeout=3.0,
            desc="driver reflecting CH1=-0.75, CH2=+1.0",
        )
        assert abs(state["axes"][0] - (-0.75)) < 0.02, f"CH1 mismatch: {state['axes']}"
        assert abs(state["axes"][1] - 1.0) < 0.02, f"CH2 mismatch: {state['axes']}"
        assert state["buttons"] == [True, False], f"Buttons mismatch: {state['buttons']}"
        print(f"    Vérifié Série -> Driver : axes={state['axes']}, buttons={state['buttons']}")

        # Si Google Chrome est disponible, lancer le test réel dans Chrome avec l'extension chargée
        if not os.path.exists(CHROME_BIN):
            print("    [INFO] Google Chrome absent, arrêt après validation Driver.")
            return

        print("=== 3. Lancement de Google Chrome + chargement de chrome_extension/ (CDP Extensions.loadUnpacked) ===")
        chrome_proc = subprocess.Popen(
            [
                CHROME_BIN,
                f"--user-data-dir={tmp_profile}",
                f"--remote-debugging-port={CDP_PORT}",
                "--enable-unsafe-extension-debugging",
                "--no-first-run",
                "--no-default-browser-check",
                "--headless=new",
                "about:blank",
            ],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

        ver = wait_for(
            lambda: http_json(f"http://127.0.0.1:{CDP_PORT}/json/version"),
            timeout=10.0,
            desc="Chrome browser CDP version endpoint",
        )
        browser_cdp = SimpleCDPClient(ver["webSocketDebuggerUrl"])
        ext_res = browser_cdp.call("Extensions.loadUnpacked", {"path": EXTENSION_DIR})
        print(f"    Extension MV3 chargée dans Chrome ! id={ext_res.get('id')}")
        browser_cdp.close()

        target = wait_for(
            lambda: next(
                (
                    t
                    for t in http_json(f"http://127.0.0.1:{CDP_PORT}/json/list")
                    if t.get("type") == "page"
                ),
                None,
            ),
            timeout=10.0,
            desc="Chrome page target",
        )
        cdp = SimpleCDPClient(target["webSocketDebuggerUrl"])
        cdp.call("Page.enable")
        cdp.call("Page.navigate", {"url": f"http://127.0.0.1:{DRIVER_PORT}/test"})
        print("    Connecté à l'onglet Chrome /test via CDP.")
        wait_for(
            lambda: cdp.eval_js("!!(window.__hotrcVirtualGamepadInstalled && window.__pitboardLab)"),
            timeout=8.0,
            desc="extension MAIN world script + /test lab initialized",
        )

        # Test A : Mode Radio RC dans navigator.getGamepads()
        snap = wait_for(
            lambda: (
                v
                if (v := cdp.eval_js("window.__pitboardLab && window.__pitboardLab.getSnapshot()"))
                and v.get("gamepad")
                and v["gamepad"]["axes"][0] < -0.7
                else None
            ),
            timeout=8.0,
            desc="Chrome navigator.getGamepads() receiving live RC axes",
        )
        gp = snap["gamepad"]
        assert gp["connected"] is True
        assert gp["instanceofGamepad"] is True, "gp instanceof Gamepad doit être true"
        assert gp["mapping"] == "", f"Mode RC doit avoir mapping='', obtenu {gp['mapping']!r}"
        assert abs(gp["axes"][0] - (-0.75)) < 0.02
        assert abs(gp["axes"][1] - 1.0) < 0.02
        assert gp["buttons"][0]["pressed"] is True
        assert any(e["type"] == "gamepadconnected" for e in snap["events"]), "Événement gamepadconnected manquant"
        hud_present = cdp.eval_js("!!document.getElementById('hotrc-pitboard-hud-host')")
        assert hud_present is True, "HUD flottant non monté"
        print(
            f"    [OK] Mode Radio RC dans Chrome : id={gp['id']!r}, "
            f"instanceofGamepad={gp['instanceofGamepad']}, axes={[round(x, 2) for x in gp['axes']]}"
        )

        # Vérifier que le mini-buggy a accéléré uniquement via navigator.getGamepads()
        time.sleep(0.25)
        snap_moved = cdp.eval_js("window.__pitboardLab.getSnapshot()")
        assert snap_moved["car"]["speed"] > 0.5, f"Le buggy aurait dû avancer: {snap_moved['car']}"
        print(f"    [OK] Buggy piloté via navigator.getGamepads() : {snap_moved['car']}")

        # Test B : Bascule vers Mode Manette Standard (Xbox / PS)
        http_json(f"http://127.0.0.1:{DRIVER_PORT}/api/config", method="POST", body={"mode": "standard"})
        sim.set_frame(ch1=16384, ch2=-24575, ch3=-32767, ch4=32767, failsafe=0)  # Droite 50%, Frein 75%, CH4 ON
        snap_std = wait_for(
            lambda: (
                v
                if (v := cdp.eval_js("window.__pitboardLab.getSnapshot()"))
                and v.get("gamepad")
                and v["gamepad"]["mapping"] == "standard"
                and v["gamepad"]["axes"][0] > 0.45
                and v["gamepad"]["buttons"][6]["value"] > 0.70
                else None
            ),
            timeout=5.0,
            desc="Standard Gamepad mode (Xbox/PS) with analog LT brake",
        )
        gp_std = snap_std["gamepad"]
        assert len(gp_std["buttons"]) == 17
        assert abs(gp_std["axes"][0] - 0.5) < 0.03
        assert abs(gp_std["buttons"][6]["value"] - 0.75) < 0.03  # LT = Frein analogique
        assert gp_std["buttons"][7]["value"] == 0.0              # RT = Gaz à 0
        assert gp_std["buttons"][1]["pressed"] is True           # B = CH4
        # Vérifie que gamepaddisconnected a bien annoncé l'ANCIEN ID (Radio RC)
        disc_events = [e for e in snap_std["events"] if e["type"] == "gamepaddisconnected"]
        assert disc_events and "RC-to-PC" in (disc_events[-1]["id"] or ""), (
            f"gamepaddisconnected doit porter l'ancien ID RC: {disc_events}"
        )
        print(
            f"    [OK] Mode Manette Standard Xbox/PS : mapping={gp_std['mapping']!r}, "
            f"steer={gp_std['axes'][0]:.2f}, LT(frein)={gp_std['buttons'][6]['value']:.2f}, "
            f"RT(gaz)={gp_std['buttons'][7]['value']:.2f}"
        )

        # Test C : Failsafe -> tous les axes & gâchettes à 0 immédiatement
        sim.set_frame(failsafe=1)
        snap_fs = wait_for(
            lambda: (
                v
                if (v := cdp.eval_js("window.__pitboardLab.getSnapshot()"))
                and v.get("gamepad")
                and v["gamepad"]["axes"][0] == 0.0
                and v["gamepad"]["buttons"][6]["value"] == 0.0
                else None
            ),
            timeout=4.0,
            desc="Failsafe zeroing in Chrome",
        )
        assert all(x == 0.0 for x in snap_fs["gamepad"]["axes"])
        assert all(b["value"] == 0.0 for b in snap_fs["gamepad"]["buttons"])
        print("    [OK] Failsafe vérifié : tous les axes et gâchettes forcés à 0.0")

        # Test D : Mode Clavier Virtuel (Secours)
        http_json(f"http://127.0.0.1:{DRIVER_PORT}/api/config", method="POST", body={"mode": "keyboard"})
        sim.set_frame(ch1=-28000, ch2=28000, failsafe=0)
        snap_kb = wait_for(
            lambda: (
                v
                if (v := cdp.eval_js("window.__pitboardLab.getSnapshot()"))
                and v.get("gamepad") is None
                and v["kbState"]["left"] is True
                and v["kbState"]["up"] is True
                else None
            ),
            timeout=4.0,
            desc="Keyboard fallback mode dispatching ArrowLeft + ArrowUp",
        )
        assert snap_kb["kbState"] == {"left": True, "right": False, "up": True, "down": False}
        print(f"    [OK] Mode Clavier Virtuel vérifié : {snap_kb['kbState']}")
        print("\n=== SUCCÈS TOTAL : toute la chaîne Arduino PTY -> Driver -> WebSocket -> Chrome Extension -> navigator.getGamepads() est validée ! ===")

    finally:
        if cdp:
            cdp.close()
        if chrome_proc:
            chrome_proc.terminate()
            try:
                chrome_proc.wait(timeout=3)
            except Exception:
                chrome_proc.kill()
        if driver_proc:
            driver_proc.terminate()
            try:
                driver_proc.wait(timeout=3)
            except Exception:
                driver_proc.kill()
        sim.stop()
        shutil.rmtree(tmp_profile, ignore_errors=True)


if __name__ == "__main__":
    sys.stdout.reconfigure(line_buffering=True)
    run_e2e()
