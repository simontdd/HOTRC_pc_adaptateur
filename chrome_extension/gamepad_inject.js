(() => {
  "use strict";

  if (window.__hotrcVirtualGamepadInstalled) return;
  window.__hotrcVirtualGamepadInstalled = true;

  const AXIS_MAX = 32767.0;
  const AUX_THRESHOLD = 8000;
  const SERIAL_BAUDRATE = 115200;
  const SERIAL_STALE_TIMEOUT_MS = 250;
  const SERIAL_BUFFER_MAX = 4096;
  const TARGET_ORIGIN =
    window.location.origin && window.location.origin !== "null" ? window.location.origin : "*";

  const origGetGamepads =
    typeof navigator.getGamepads === "function"
      ? navigator.getGamepads.bind(navigator)
      : () => [null, null, null, null];

  const DEFAULT_TUNING = {
    steering: { deadzone: 0.02, expo: 0.15, dualRate: 1.0, trim: 0.0 },
    throttle: { deadzone: 0.03, expo: 0.10, dualRate: 1.0, trim: 0.0 },
  };

  const state = {
    source: "none", // "none" | "bridge" | "webserial"
    active: false,
    connected: false,
    slotIndex: 0,
    mode: "rc", // "rc" | "standard" | "keyboard"
    failsafe: true,
    axes: [0, 0, 0, 0],
    buttons: [false, false],
    timestamp: performance.now(),
    keyboardThreshold: 0.2,
    localInvertSt: false,
    localInvertTh: false,
    localTuning: {
      steering: { ...DEFAULT_TUNING.steering },
      throttle: { ...DEFAULT_TUNING.throttle },
    },
    lastDispatchedId: null,
    lastDispatchedMode: null,
  };

  // ==========================================================================
  // Utilitaires mathématiques & courbe RC (identique à pitboard_driver.py)
  // ==========================================================================

  function clamp(v, lo, hi) {
    return v < lo ? lo : v > hi ? hi : v;
  }

  function cleanZero(v) {
    const n = Number.isFinite(v) ? clamp(v, -1, 1) : 0;
    return Math.abs(n) < 1e-5 ? 0 : n;
  }

  function shapeAxis(rawNorm, invert, tuning) {
    let v = invert ? -rawNorm : rawNorm;
    const trim = clamp(Number(tuning && tuning.trim) || 0, -0.3, 0.3);
    v = clamp(v + trim, -1, 1);
    const dz = clamp(Number(tuning && tuning.deadzone) || 0, 0, 0.45);
    if (Math.abs(v) <= dz) return 0;
    const sign = v >= 0 ? 1 : -1;
    let mag = (Math.abs(v) - dz) / (1 - dz);
    const expo = clamp(Number(tuning && tuning.expo) || 0, -0.5, 0.85);
    mag = (1 - expo) * mag + expo * mag * mag * mag;
    const dr = clamp(Number(tuning && tuning.dualRate) || 1, 0.1, 1.0);
    return cleanZero(sign * clamp(mag * dr, 0, 1));
  }

  function getEffectiveAxes() {
    if (state.failsafe) return [0, 0, 0, 0];
    const r0 = cleanZero(state.axes[0]);
    const r1 = cleanZero(state.axes[1]);
    const r2 = cleanZero(state.axes[2]);
    const r3 = cleanZero(state.axes[3]);
    // En mode Bridge Python, le driver a déjà appliqué inversion/expo/deadzone/D/R/trim.
    // En mode WebSerial direct, on applique le shaping local directement dans l'extension.
    if (state.source === "webserial") {
      return [
        shapeAxis(r0, state.localInvertSt, state.localTuning.steering),
        shapeAxis(r1, state.localInvertTh, state.localTuning.throttle),
        r2,
        r3,
      ];
    }
    return [r0, r1, r2, r3];
  }

  // ==========================================================================
  // Construction d'objets Gamepad / GamepadButton conformes à la spec W3C
  // ==========================================================================

  function makeButton(value, pressedThreshold = 0.05) {
    const v = clamp(Number.isFinite(value) ? value : 0, 0, 1);
    const proto =
      typeof GamepadButton !== "undefined" ? GamepadButton.prototype : Object.prototype;
    const btn = Object.create(proto);
    Object.defineProperties(btn, {
      pressed: { value: v >= pressedThreshold, enumerable: true },
      touched: { value: v > 0.01, enumerable: true },
      value: { value: v, enumerable: true },
    });
    return Object.freeze(btn);
  }

  function getGamepadIdForMode(mode) {
    if (mode === "standard") {
      return "HotRC Xbox-Compatible Gamepad (STANDARD GAMEPAD Vendor: 2341 Product: 8036)";
    }
    return "HotRC RC-to-PC Adapter (Vendor: 2341 Product: 8036)";
  }

  function buildVirtualGamepad(slotIndex, overrideMode = null, overrideConnected = null) {
    const [ch1, ch2, ch3, ch4] = getEffectiveAxes();
    const b0 = !state.failsafe && !!state.buttons[0];
    const b1 = !state.failsafe && !!state.buttons[1];

    const effectiveMode = overrideMode || state.mode;
    const effectiveConnected = overrideConnected !== null ? !!overrideConnected : state.connected;
    const isStd = effectiveMode === "standard";
    const id = getGamepadIdForMode(effectiveMode);
    const mapping = isStd ? "standard" : "";

    let axesArr;
    let buttonsArr;

    if (isStd) {
      // Profil Manette Standard (Xbox / PS) :
      // Axis 0 (Left Stick X) = Direction (CH1)
      // Axis 3 (Right Stick Y) = Gaz/Frein inversé en repli
      // Button 7 (RT / R2) = Gaz analogique [0..1]
      // Button 6 (LT / L2) = Frein / Marche arrière analogique [0..1]
      // Button 0 (A) = CH3, Button 1 (B) = CH4
      axesArr = Object.freeze([ch1, 0, 0, cleanZero(-ch2)]);
      const throttle = ch2 > 0 ? ch2 : 0;
      const brake = ch2 < 0 ? -ch2 : 0;
      buttonsArr = new Array(17);
      for (let i = 0; i < 17; i++) buttonsArr[i] = makeButton(0);
      buttonsArr[0] = makeButton(b0 ? 1 : 0, 0.5);
      buttonsArr[1] = makeButton(b1 ? 1 : 0, 0.5);
      buttonsArr[6] = makeButton(brake, 0.05);
      buttonsArr[7] = makeButton(throttle, 0.05);
      Object.freeze(buttonsArr);
    } else {
      // Profil Radio RC générique (identique Arduino Pro Micro / 9TURBO / Flysky Noble) :
      // 4 axes proportionnels indépendants [-1..+1] pour calibration native PitboardRC
      axesArr = Object.freeze([ch1, ch2, ch3, ch4]);
      buttonsArr = Object.freeze([
        makeButton(b0 ? 1 : 0, 0.5),
        makeButton(b1 ? 1 : 0, 0.5),
        makeButton(0),
        makeButton(0),
        makeButton(0),
        makeButton(0),
        makeButton(0),
        makeButton(0),
      ]);
    }

    const proto = typeof Gamepad !== "undefined" ? Gamepad.prototype : Object.prototype;
    const gp = Object.create(proto);
    Object.defineProperties(gp, {
      id: { value: id, enumerable: true },
      index: { value: slotIndex, enumerable: true },
      connected: { value: effectiveConnected, enumerable: true },
      timestamp: { value: state.timestamp, enumerable: true },
      mapping: { value: mapping, enumerable: true },
      axes: { value: axesArr, enumerable: true },
      buttons: { value: buttonsArr, enumerable: true },
      vibrationActuator: { value: null, enumerable: true },
      hapticActuators: { value: Object.freeze([]), enumerable: true },
    });
    return Object.freeze(gp);
  }

  function dispatchGamepadEvent(eventType, gp) {
    try {
      const ev = new Event(eventType, { bubbles: false, cancelable: false });
      Object.defineProperty(ev, "gamepad", { value: gp, enumerable: true });
      // window.dispatchEvent invoque automatiquement les listeners ET window.ongamepad*
      window.dispatchEvent(ev);
    } catch (_) {}
  }

  // ==========================================================================
  // Patch navigator.getGamepads() avec slot stable
  // ==========================================================================

  function patchedGetGamepads() {
    let realPads;
    try {
      realPads = Array.from(origGetGamepads());
    } catch (_) {
      realPads = [];
    }
    while (realPads.length < 4) realPads.push(null);

    if (state.connected && state.mode !== "keyboard") {
      // Préserve le même slot tant qu'il est libre ; sinon migre proprement
      let slot = state.slotIndex;
      if (slot < 0 || slot >= realPads.length || realPads[slot] !== null) {
        const oldSlot = state.slotIndex;
        slot = realPads.findIndex((p) => p === null);
        if (slot === -1) {
          slot = realPads.length;
          realPads.push(null);
        }
        if (slot !== oldSlot) {
          const oldGp = buildVirtualGamepad(oldSlot, state.lastDispatchedMode || state.mode, false);
          state.slotIndex = slot;
          dispatchGamepadEvent("gamepaddisconnected", oldGp);
          dispatchGamepadEvent("gamepadconnected", buildVirtualGamepad(slot, state.mode, true));
        }
      }
      realPads[slot] = buildVirtualGamepad(slot);
    }
    return realPads;
  }

  try {
    Object.defineProperty(Navigator.prototype, "getGamepads", {
      value: patchedGetGamepads,
      configurable: true,
      writable: true,
    });
  } catch (_) {
    try {
      navigator.getGamepads = patchedGetGamepads;
    } catch (_) {}
  }

  // ==========================================================================
  // Mode Secours : Émulation Clavier (ArrowLeft / ArrowRight / ArrowUp / ArrowDown)
  // ==========================================================================

  const keyMeta = {
    ArrowLeft: { code: "ArrowLeft", keyCode: 37 },
    ArrowUp: { code: "ArrowUp", keyCode: 38 },
    ArrowRight: { code: "ArrowRight", keyCode: 39 },
    ArrowDown: { code: "ArrowDown", keyCode: 40 },
  };
  const pressedKeys = {
    ArrowLeft: false,
    ArrowRight: false,
    ArrowUp: false,
    ArrowDown: false,
  };

  function isEditableElement(el) {
    if (!el || el === document.body || el === document.documentElement) return false;
    const tag = el.tagName;
    return tag === "INPUT" || tag === "TEXTAREA" || tag === "SELECT" || !!el.isContentEditable;
  }

  function emitKey(type, key) {
    const meta = keyMeta[key];
    if (!meta) return;
    const activeEl = document.activeElement;
    // Ne pas polluer un champ texte/formulaire quand l'utilisateur tape dedans
    if (type === "keydown" && isEditableElement(activeEl)) return;
    const ev = new KeyboardEvent(type, {
      key,
      code: meta.code,
      keyCode: meta.keyCode,
      which: meta.keyCode,
      bubbles: true,
      cancelable: true,
    });
    // bubbles:true propage déjà de target -> document -> window (pas de double dispatch)
    const target =
      activeEl && activeEl !== document.body && !isEditableElement(activeEl) ? activeEl : window;
    target.dispatchEvent(ev);
  }

  function releaseAllKeys() {
    for (const k of Object.keys(pressedKeys)) {
      if (pressedKeys[k]) {
        pressedKeys[k] = false;
        emitKey("keyup", k);
      }
    }
  }

  window.addEventListener("blur", releaseAllKeys);
  document.addEventListener("visibilitychange", () => {
    if (document.hidden) releaseAllKeys();
  });

  function updateKeyboardOutput() {
    if (!state.active || state.mode !== "keyboard" || state.failsafe || document.hidden) {
      releaseAllKeys();
      return;
    }
    const [ch1, ch2] = getEffectiveAxes();
    const th = clamp(state.keyboardThreshold || 0.2, 0.05, 0.8);

    const desired = {
      ArrowLeft: ch1 <= -th,
      ArrowRight: ch1 >= th,
      ArrowUp: ch2 >= th,
      ArrowDown: ch2 <= -th,
    };
    for (const k of Object.keys(desired)) {
      if (desired[k] !== pressedKeys[k]) {
        pressedKeys[k] = desired[k];
        emitKey(desired[k] ? "keydown" : "keyup", k);
      }
    }
  }

  // ==========================================================================
  // Synchronisation de l'état & transitions gamepadconnected / disconnected
  // ==========================================================================

  function findInitialFreeSlot() {
    try {
      const realPads = Array.from(origGetGamepads());
      const idx = realPads.findIndex((p) => p === null);
      return idx >= 0 ? idx : realPads.length;
    } catch (_) {
      return 0;
    }
  }

  function syncConnectionState() {
    const shouldBeGamepad = state.active && state.mode !== "keyboard";
    const desiredId = getGamepadIdForMode(state.mode);

    if (shouldBeGamepad) {
      if (state.connected && state.lastDispatchedId && state.lastDispatchedId !== desiredId) {
        // Changement de profil (RC <-> Standard) : déconnecte l'ANCIEN ID/mapping puis connecte le nouveau
        const prevMode = state.lastDispatchedMode || (state.mode === "standard" ? "rc" : "standard");
        const oldGp = buildVirtualGamepad(state.slotIndex, prevMode, false);
        dispatchGamepadEvent("gamepaddisconnected", oldGp);

        state.lastDispatchedId = desiredId;
        state.lastDispatchedMode = state.mode;
        dispatchGamepadEvent("gamepadconnected", buildVirtualGamepad(state.slotIndex, state.mode, true));
      } else if (!state.connected) {
        state.slotIndex = findInitialFreeSlot();
        state.connected = true;
        state.lastDispatchedId = desiredId;
        state.lastDispatchedMode = state.mode;
        dispatchGamepadEvent("gamepadconnected", buildVirtualGamepad(state.slotIndex, state.mode, true));
      }
    } else if (state.connected) {
      const prevMode = state.lastDispatchedMode || state.mode;
      state.connected = false;
      const gp = buildVirtualGamepad(state.slotIndex, prevMode, false);
      state.lastDispatchedId = null;
      state.lastDispatchedMode = null;
      dispatchGamepadEvent("gamepaddisconnected", gp);
    }

    updateKeyboardOutput();
  }

  function applyIncomingState(data, origin) {
    // Si WebSerial direct est actif, il a la priorité sur le Bridge WebSocket
    if (origin === "bridge" && state.source === "webserial") return;

    state.source = data.active ? origin : state.source === origin ? "none" : state.source;
    state.active = !!data.active;
    if (data.mode === "rc" || data.mode === "standard" || data.mode === "keyboard") {
      state.mode = data.mode;
    }
    state.failsafe = !!data.failsafe;
    if (Array.isArray(data.axes) && data.axes.length >= 2) {
      state.axes = [
        cleanZero(data.axes[0]),
        cleanZero(data.axes[1]),
        cleanZero(data.axes[2] || 0),
        cleanZero(data.axes[3] || 0),
      ];
    }
    if (Array.isArray(data.buttons)) {
      state.buttons = [!!data.buttons[0], !!data.buttons[1]];
    }
    if (data.config && typeof data.config.keyboardThreshold === "number") {
      state.keyboardThreshold = data.config.keyboardThreshold;
    }
    state.timestamp = performance.now();
    syncConnectionState();
  }

  // Messages provenant de content_bridge.js (ISOLATED world via window.postMessage)
  window.addEventListener("message", (e) => {
    if (e.source !== window || !e.data || e.data.__hotrc !== "to-main") return;
    if (e.data.type === "bridge-state" && e.data.detail) {
      applyIncomingState(e.data.detail, "bridge");
    } else if (e.data.type === "local-opts" && e.data.detail) {
      const d = e.data.detail;
      if (typeof d.mode === "string" && ["rc", "standard", "keyboard"].includes(d.mode)) {
        state.mode = d.mode;
      }
      if (typeof d.invertSt === "boolean") state.localInvertSt = d.invertSt;
      if (typeof d.invertTh === "boolean") state.localInvertTh = d.invertTh;
      if (d.tuning && typeof d.tuning === "object") {
        if (d.tuning.steering) {
          state.localTuning.steering = { ...state.localTuning.steering, ...d.tuning.steering };
        }
        if (d.tuning.throttle) {
          state.localTuning.throttle = { ...state.localTuning.throttle, ...d.tuning.throttle };
        }
      }
      state.timestamp = performance.now();
      syncConnectionState();
    }
  });

  // ==========================================================================
  // WebSerial direct dans Chrome (0 script Python requis pour Arduino Nano/ESP32)
  // ==========================================================================

  let serialPort = null;
  let serialReader = null;
  let serialPipePromise = null;
  let serialWatchdogTimer = null;
  let serialLastFrameMs = 0;
  let serialKeepReading = false;
  let serialConnecting = false;
  let serialDisconnecting = false;
  let serialFrameTimes = [];
  let autoWebSerial = false;

  function emitSerialStatus(statusObj) {
    window.postMessage(
      { __hotrc: "to-isolated", type: "webserial-status", detail: statusObj },
      TARGET_ORIGIN
    );
  }

  function stopSerialWatchdog() {
    if (serialWatchdogTimer) {
      clearInterval(serialWatchdogTimer);
      serialWatchdogTimer = null;
    }
  }

  function startSerialWatchdog() {
    stopSerialWatchdog();
    serialWatchdogTimer = setInterval(() => {
      if (!serialKeepReading || state.source !== "webserial") return;
      const now = performance.now();
      if (serialLastFrameMs > 0 && now - serialLastFrameMs > SERIAL_STALE_TIMEOUT_MS) {
        if (!state.failsafe) {
          state.failsafe = true;
          state.axes = [0, 0, 0, 0];
          state.buttons = [false, false];
          state.timestamp = now;
          syncConnectionState();
        }
        serialFrameTimes = [];
        emitSerialStatus({
          connected: true,
          status: "FAILSAFE",
          hz: 0,
          axes: [0, 0, 0, 0],
          failsafe: true,
        });
      }
    }, 100);
  }

  async function disconnectWebSerial(userInitiated = false, preserveError = "") {
    if (serialDisconnecting) return;
    serialDisconnecting = true;
    serialKeepReading = false;
    stopSerialWatchdog();
    if (userInitiated) {
      autoWebSerial = false;
    }

    const reader = serialReader;
    const pipePromise = serialPipePromise;
    const port = serialPort;
    serialReader = null;
    serialPipePromise = null;
    serialPort = null;

    // 1. Annuler le lecteur et attendre la fin du pipe AVANT port.close() pour éviter le verrouillage
    if (reader) {
      try {
        await reader.cancel();
      } catch (_) {}
      try {
        reader.releaseLock();
      } catch (_) {}
    }
    if (pipePromise) {
      try {
        await pipePromise;
      } catch (_) {}
    }
    if (port) {
      try {
        await port.close();
      } catch (_) {}
    }

    serialConnecting = false;
    serialLastFrameMs = 0;
    serialFrameTimes = [];

    if (state.source === "webserial") {
      state.source = "none";
      state.active = false;
      state.failsafe = true;
      state.axes = [0, 0, 0, 0];
      state.buttons = [false, false];
      syncConnectionState();
    }

    emitSerialStatus({
      connected: false,
      status: preserveError ? "ERROR" : "DISCONNECTED",
      hz: 0,
      axes: [0, 0, 0, 0],
      failsafe: true,
      userInitiated,
      error: preserveError || "",
    });
    serialDisconnecting = false;
  }

  async function openWebSerialPort(port, silentErrors = false) {
    if (!port || serialPort || serialConnecting || serialDisconnecting) return;
    serialConnecting = true;
    let caughtError = "";
    try {
      await port.open({ baudRate: SERIAL_BAUDRATE });
      serialPort = port;
      serialKeepReading = true;
      serialLastFrameMs = 0;
      serialFrameTimes = [];
      state.source = "webserial";
      state.active = true;
      state.failsafe = true;
      syncConnectionState();
      startSerialWatchdog();

      emitSerialStatus({
        connected: true,
        status: "WAITING",
        hz: 0,
        axes: [0, 0, 0, 0],
        failsafe: true,
        rememberAuto: !silentErrors,
      });

      const decoder = new TextDecoderStream();
      serialPipePromise = port.readable.pipeTo(decoder.writable).catch(() => {});
      const reader = decoder.readable.getReader();
      serialReader = reader;

      let buffer = "";
      let lastHudEmit = 0;

      while (serialKeepReading) {
        const { value, done } = await reader.read();
        if (done) break;
        if (!value) continue;
        buffer += value;
        if (buffer.length > SERIAL_BUFFER_MAX) {
          buffer = buffer.slice(-512);
        }
        const lines = buffer.split(/\r?\n/);
        buffer = lines.pop() || "";
        for (const rawLine of lines) {
          const line = rawLine.trim();
          if (!line) continue;
          const parts = line.split(",");
          if (parts.length < 5) continue;
          const v0 = parseInt(parts[0], 10);
          const v1 = parseInt(parts[1], 10);
          const v2 = parseInt(parts[2], 10);
          const v3 = parseInt(parts[3], 10);
          const fs = parseInt(parts[4], 10) !== 0;
          if ([v0, v1, v2, v3].some((n) => Number.isNaN(n))) continue;

          const now = performance.now();
          serialLastFrameMs = now;
          serialFrameTimes.push(now);
          while (serialFrameTimes.length && serialFrameTimes[0] < now - 1000) {
            serialFrameTimes.shift();
          }

          const rawAxes = fs
            ? [0, 0, 0, 0]
            : [
                cleanZero(v0 / AXIS_MAX),
                cleanZero(v1 / AXIS_MAX),
                cleanZero(v2 / AXIS_MAX),
                cleanZero(v3 / AXIS_MAX),
              ];
          const buttons = fs ? [false, false] : [v2 >= AUX_THRESHOLD, v3 >= AUX_THRESHOLD];

          applyIncomingState(
            {
              active: true,
              mode: state.mode,
              failsafe: fs,
              axes: rawAxes,
              buttons,
            },
            "webserial"
          );

          if (now - lastHudEmit > 45) {
            lastHudEmit = now;
            emitSerialStatus({
              connected: true,
              status: fs ? "FAILSAFE" : "OK",
              hz: serialFrameTimes.length,
              axes: getEffectiveAxes(),
              failsafe: fs,
            });
          }
        }
      }
    } catch (err) {
      if (!silentErrors && err && err.name !== "NotFoundError") {
        caughtError = String(err.message || err);
        if (caughtError.toLowerCase().includes("already open") || caughtError.toLowerCase().includes("failed to open")) {
          caughtError += " (fermez pitboard_driver.py ou le Serial Monitor si ouverts)";
        }
      }
    } finally {
      serialConnecting = false;
      if (serialPort || state.source === "webserial") {
        await disconnectWebSerial(false, caughtError);
      } else if (caughtError) {
        emitSerialStatus({
          connected: false,
          status: "ERROR",
          hz: 0,
          axes: [0, 0, 0, 0],
          failsafe: true,
          error: caughtError,
        });
      }
    }
  }

  async function connectWebSerial() {
    if (!("serial" in navigator)) {
      emitSerialStatus({
        connected: false,
        status: "UNSUPPORTED",
        error: "WebSerial requiert Google Chrome ou Microsoft Edge.",
      });
      return;
    }
    try {
      const port = await navigator.serial.requestPort();
      autoWebSerial = true;
      await openWebSerialPort(port, false);
    } catch (err) {
      if (err && err.name !== "NotFoundError") {
        emitSerialStatus({
          connected: false,
          status: "ERROR",
          error: String(err.message || err),
        });
      }
    }
  }

  async function tryAutoConnectWebSerial() {
    if (!autoWebSerial || !("serial" in navigator)) return;
    if (serialPort || serialConnecting || serialDisconnecting || state.source === "bridge") return;
    try {
      const ports = await navigator.serial.getPorts();
      if (ports && ports.length > 0) {
        await openWebSerialPort(ports[0], true);
      }
    } catch (_) {}
  }

  if ("serial" in navigator && typeof navigator.serial.addEventListener === "function") {
    navigator.serial.addEventListener("connect", () => {
      if (autoWebSerial) {
        setTimeout(tryAutoConnectWebSerial, 400);
      }
    });
    navigator.serial.addEventListener("disconnect", (ev) => {
      if (serialPort && ev.target === serialPort) {
        disconnectWebSerial(false, "Adaptateur USB débranché.");
      }
    });
  }

  window.addEventListener("pagehide", () => {
    if (serialPort) {
      disconnectWebSerial(false);
    }
  });

  window.addEventListener("hotrc:webserial-connect", () => {
    connectWebSerial();
  });
  window.addEventListener("hotrc:webserial-disconnect", () => {
    disconnectWebSerial(true);
  });
  window.addEventListener("hotrc:webserial-autoconnect", () => {
    autoWebSerial = true;
    tryAutoConnectWebSerial();
  });
})();
