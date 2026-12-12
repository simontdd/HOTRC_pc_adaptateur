(() => {
  "use strict";

  const WS_URL = "ws://127.0.0.1:8766/ws";
  const WS_BACKOFF_STEPS = [1500, 3000, 5000, 10000];
  const TARGET_ORIGIN =
    window.location.origin && window.location.origin !== "null" ? window.location.origin : "*";

  const DEFAULT_TUNING = {
    steering: { deadzone: 0.02, expo: 0.15, dualRate: 1.0, trim: 0.0 },
    throttle: { deadzone: 0.03, expo: 0.10, dualRate: 1.0, trim: 0.0 },
  };

  let ws = null;
  let reconnectTimer = null;
  let reconnectAttempt = 0;
  let bridgeConnected = false;
  let webSerialConnected = false;
  let autoWebSerial = false;
  let currentMode = "rc";
  let invertSt = false;
  let invertTh = false;
  let localTuning = {
    steering: { ...DEFAULT_TUNING.steering },
    throttle: { ...DEFAULT_TUNING.throttle },
  };
  let latestTelemetry = {
    source: "none",
    status: "DISCONNECTED",
    hz: 0,
    axes: [0, 0, 0, 0],
    failsafe: true,
    error: "",
  };

  function mergeTuning(saved) {
    if (!saved || typeof saved !== "object") return;
    if (saved.steering && typeof saved.steering === "object") {
      localTuning.steering = { ...localTuning.steering, ...saved.steering };
    }
    if (saved.throttle && typeof saved.throttle === "object") {
      localTuning.throttle = { ...localTuning.throttle, ...saved.throttle };
    }
  }

  // Charge les préférences locales sauvegardées (mode + inversions + auto-WebSerial + tuning)
  try {
    if (chrome && chrome.storage && chrome.storage.local) {
      chrome.storage.local.get(
        ["mode", "invertSt", "invertTh", "autoWebSerial", "webSerialTuning"],
        (res) => {
          if (res.mode) currentMode = res.mode;
          if (typeof res.invertSt === "boolean") invertSt = res.invertSt;
          if (typeof res.invertTh === "boolean") invertTh = res.invertTh;
          if (typeof res.autoWebSerial === "boolean") autoWebSerial = res.autoWebSerial;
          if (res.webSerialTuning) mergeTuning(res.webSerialTuning);
          pushLocalOpts();
          updateHud();
          if (autoWebSerial) {
            // Laisse 450 ms au bridge Python éventuel avant de reprendre le port en WebSerial direct
            setTimeout(() => {
              if (autoWebSerial && !bridgeConnected && !webSerialConnected) {
                window.dispatchEvent(new CustomEvent("hotrc:webserial-autoconnect"));
              }
            }, 450);
          }
        }
      );

      // Synchronise en temps réel les changements faits depuis la popup ou un autre onglet
      if (chrome.storage.onChanged) {
        chrome.storage.onChanged.addListener((changes, area) => {
          if (area !== "local") return;
          let changed = false;
          if (changes.mode && changes.mode.newValue) {
            currentMode = changes.mode.newValue;
            changed = true;
          }
          if (changes.invertSt && typeof changes.invertSt.newValue === "boolean") {
            invertSt = changes.invertSt.newValue;
            changed = true;
          }
          if (changes.invertTh && typeof changes.invertTh.newValue === "boolean") {
            invertTh = changes.invertTh.newValue;
            changed = true;
          }
          if (changes.webSerialTuning && changes.webSerialTuning.newValue) {
            mergeTuning(changes.webSerialTuning.newValue);
            changed = true;
          }
          if (changed) {
            pushLocalOpts();
            updateHud();
          }
        });
      }
    }
  } catch (_) {}

  // Répond aux requêtes de la popup Chrome (permet d'afficher USB Direct en direct dans la popup)
  try {
    if (chrome && chrome.runtime && chrome.runtime.onMessage) {
      chrome.runtime.onMessage.addListener((msg, _sender, sendResponse) => {
        if (!msg || typeof msg !== "object") return false;
        if (msg.type === "get-live-status") {
          sendResponse({
            bridgeConnected,
            webSerialConnected,
            mode: currentMode,
            invertSt,
            invertTh,
            telemetry: latestTelemetry,
          });
          return false;
        }
        if (msg.type === "set-mode" && ["rc", "standard", "keyboard"].includes(msg.mode)) {
          currentMode = msg.mode;
          savePrefs();
          pushLocalOpts();
          if (bridgeConnected) sendWs({ type: "set_mode", mode: currentMode });
          updateHud();
          sendResponse({ ok: true });
          return false;
        }
        return false;
      });
    }
  } catch (_) {}

  function savePrefs() {
    try {
      if (chrome && chrome.storage && chrome.storage.local) {
        chrome.storage.local.set({
          mode: currentMode,
          invertSt,
          invertTh,
          autoWebSerial,
          webSerialTuning: localTuning,
        });
      }
    } catch (_) {}
  }

  function postToMain(type, detail) {
    window.postMessage({ __hotrc: "to-main", type, detail }, TARGET_ORIGIN);
  }

  function pushLocalOpts() {
    postToMain("local-opts", {
      mode: currentMode,
      invertSt,
      invertTh,
      tuning: localTuning,
    });
  }

  function sendWs(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      try {
        ws.send(JSON.stringify(obj));
      } catch (_) {}
    }
  }

  function clearReconnectTimer() {
    if (reconnectTimer) {
      clearTimeout(reconnectTimer);
      reconnectTimer = null;
    }
  }

  function connectBridge() {
    clearReconnectTimer();
    // Inutile de poller le bridge Python quand USB Direct WebSerial est déjà actif ou onglet masqué
    if (webSerialConnected || document.hidden) return;
    if (ws && (ws.readyState === WebSocket.OPEN || ws.readyState === WebSocket.CONNECTING)) return;

    try {
      ws = new WebSocket(WS_URL);
    } catch (_) {
      scheduleReconnect();
      return;
    }

    ws.onopen = () => {
      bridgeConnected = true;
      reconnectAttempt = 0;
      sendWs({ type: "hello", role: "extension" });
      updateHud();
    };

    ws.onmessage = (ev) => {
      try {
        const data = JSON.parse(ev.data);
        if (data && data.type === "state") {
          if (!webSerialConnected) {
            if (data.mode) currentMode = data.mode;
            if (data.config && data.config.steering && typeof data.config.steering.invert === "boolean") {
              invertSt = data.config.steering.invert;
            }
            if (data.config && data.config.throttle && typeof data.config.throttle.invert === "boolean") {
              invertTh = data.config.throttle.invert;
            }
            latestTelemetry = {
              source:
                data.source === "emulator"
                  ? "emulator"
                  : data.source === "serial"
                  ? "bridge"
                  : "none",
              status: data.status || "DISCONNECTED",
              hz: data.hz || 0,
              axes: data.axes || [0, 0, 0, 0],
              failsafe: !!data.failsafe,
              error: data.error || "",
            };
          }
          postToMain("bridge-state", data);
          updateHud();
        }
      } catch (_) {}
    };

    ws.onclose = () => {
      const wasConnected = bridgeConnected;
      bridgeConnected = false;
      ws = null;
      if (wasConnected && !webSerialConnected) {
        latestTelemetry = {
          source: "none",
          status: "DISCONNECTED",
          hz: 0,
          axes: [0, 0, 0, 0],
          failsafe: true,
          error: "",
        };
        postToMain("bridge-state", {
          active: false,
          failsafe: true,
          axes: [0, 0, 0, 0],
          buttons: [false, false],
        });
      }
      updateHud();
      scheduleReconnect();
    };

    ws.onerror = () => {
      try {
        if (ws) ws.close();
      } catch (_) {}
    };
  }

  function scheduleReconnect() {
    if (reconnectTimer || webSerialConnected || document.hidden) return;
    const delay = WS_BACKOFF_STEPS[Math.min(reconnectAttempt, WS_BACKOFF_STEPS.length - 1)];
    reconnectAttempt++;
    reconnectTimer = setTimeout(connectBridge, delay);
  }

  document.addEventListener("visibilitychange", () => {
    if (!document.hidden && !bridgeConnected && !webSerialConnected) {
      reconnectAttempt = 0;
      connectBridge();
    }
  });

  window.addEventListener("message", (e) => {
    if (e.source !== window || !e.data || e.data.__hotrc !== "to-isolated") return;
    if (e.data.type !== "webserial-status") return;
    const d = e.data.detail;
    if (!d) return;
    const wasWebSerial = webSerialConnected;
    webSerialConnected = !!d.connected;
    if (d.rememberAuto) {
      autoWebSerial = true;
      savePrefs();
    } else if (d.userInitiated && !webSerialConnected) {
      autoWebSerial = false;
      savePrefs();
    }
    if (webSerialConnected) {
      // Met en pause le polling WebSocket tant que USB Direct est connecté
      clearReconnectTimer();
      latestTelemetry = {
        source: "webserial",
        status: d.status || "OK",
        hz: d.hz || 0,
        axes: d.axes || [0, 0, 0, 0],
        failsafe: !!d.failsafe,
        error: d.error || "",
      };
    } else if (!bridgeConnected) {
      latestTelemetry = {
        source: "none",
        status: d.status || "DISCONNECTED",
        hz: 0,
        axes: [0, 0, 0, 0],
        failsafe: true,
        error: d.error || "",
      };
      if (wasWebSerial) {
        reconnectAttempt = 0;
        scheduleReconnect();
      }
    }
    updateHud();
  });

  // ==========================================================================
  // Mini HUD flottant en Shadow DOM (discret, replié par défaut)
  // ==========================================================================

  let hudRoot = null;
  let hudExpanded = false;

  function mountHud() {
    if (hudRoot || !document.body) return;
    const host = document.createElement("div");
    host.id = "hotrc-pitboard-hud-host";
    host.style.cssText =
      "position:fixed;right:14px;bottom:14px;z-index:2147483647;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;";
    const shadow = host.attachShadow({ mode: "open" });
    shadow.innerHTML = `
      <style>
        .pill {
          display:flex;align-items:center;gap:8px;padding:7px 11px;border-radius:999px;
          background:rgba(13,18,28,0.92);color:#f1f5f9;border:1px solid #2b3a55;
          font-size:12px;font-weight:700;cursor:pointer;user-select:none;
          box-shadow:0 6px 20px rgba(0,0,0,0.45);backdrop-filter:blur(8px);
        }
        .dot { width:9px;height:9px;border-radius:50%;background:#64748b;flex-shrink:0; }
        .dot.ok { background:#22c55e;box-shadow:0 0 8px #22c55e; }
        .dot.emu { background:#a855f7;box-shadow:0 0 8px #a855f7; }
        .dot.fs { background:#ef4444;box-shadow:0 0 8px #ef4444; }
        .mini-bars { display:flex;flex-direction:column;gap:3px;width:44px; }
        .mtrack { height:4px;background:#1e293b;border-radius:99px;position:relative;overflow:hidden; }
        .mfill { position:absolute;top:0;bottom:0;background:#22d3ee; }
        .panel {
          display:none;margin-bottom:8px;width:278px;background:rgba(13,18,28,0.96);
          color:#f1f5f9;border:1px solid #2b3a55;border-radius:12px;padding:12px;
          box-shadow:0 12px 30px rgba(0,0,0,0.55);font-size:12px;
          flex-direction:column;gap:9px;
        }
        .panel.open { display:flex; }
        .hdr { display:flex;justify-content:space-between;align-items:center;font-weight:800;color:#ff6b1a; }
        .row { display:flex;gap:6px;align-items:center; }
        button {
          flex:1;padding:6px 8px;border-radius:7px;border:1px solid #2b3a55;
          background:#162033;color:#f1f5f9;font-size:11.5px;font-weight:700;cursor:pointer;
        }
        button:hover { filter:brightness(1.18); }
        button.active { background:#ff6b1a;border-color:#ff6b1a;color:#0b0e14; }
        button.usb { background:#2563eb;border-color:#2563eb;color:#fff; }
        button.usb.on { background:#dc2626;border-color:#dc2626; }
        label { display:flex;align-items:center;gap:5px;color:#cbd5e1;font-size:11.5px;cursor:pointer; }
        details { border-top:1px solid #1e293b;padding-top:7px; }
        summary { color:#94a3b8;font-size:11px;font-weight:700;cursor:pointer;user-select:none; }
        .tune-box { display:flex;flex-direction:column;gap:5px;margin-top:7px; }
        .trow { display:grid;grid-template-columns:68px 1fr 34px;gap:6px;align-items:center;font-size:11px;color:#cbd5e1; }
        .trow input[type="range"] { width:100%;accent-color:#ff6b1a; }
        .tval { font-family:monospace;text-align:right;color:#94a3b8; }
        .err { color:#fca5a5;font-size:11px;display:none;line-height:1.35; }
        .meta { color:#94a3b8;font-size:11px;display:flex;justify-content:space-between; }
        a { color:#38bdf8;text-decoration:none;font-weight:700;font-size:11px; }
      </style>
      <div class="panel" id="panel">
        <div class="hdr">
          <span>HOTRC VIRTUAL GAMEPAD</span>
          <a href="http://127.0.0.1:8766/" target="_blank">Dashboard ↗</a>
        </div>
        <div class="meta">
          <span id="p-src">Source : —</span>
          <span id="p-hz">0 Hz</span>
        </div>
        <div class="row">
          <button class="usb" id="btn-usb">USB Direct (Sans Python)</button>
        </div>
        <div class="row">
          <button data-m="rc">Radio RC</button>
          <button data-m="standard">Xbox / PS</button>
          <button data-m="keyboard">Clavier</button>
        </div>
        <div class="row" style="justify-content:space-between;">
          <label><input type="checkbox" id="inv-st" /> Inv. Volant</label>
          <label><input type="checkbox" id="inv-th" /> Inv. Gaz</label>
        </div>
        <details id="ws-tune-details">
          <summary>Réglages USB Direct (Expo / DZ / D/R)</summary>
          <div class="tune-box">
            <div class="trow"><span>DZ Volant</span><input id="t-st-dz" type="range" min="0" max="0.25" step="0.01" /><span id="v-st-dz" class="tval">2%</span></div>
            <div class="trow"><span>Expo Vol.</span><input id="t-st-ex" type="range" min="-0.3" max="0.7" step="0.05" /><span id="v-st-ex" class="tval">15%</span></div>
            <div class="trow"><span>D/R Vol.</span><input id="t-st-dr" type="range" min="0.3" max="1.0" step="0.05" /><span id="v-st-dr" class="tval">100%</span></div>
            <div class="trow"><span>DZ Gaz</span><input id="t-th-dz" type="range" min="0" max="0.25" step="0.01" /><span id="v-th-dz" class="tval">3%</span></div>
            <div class="trow"><span>Expo Gaz</span><input id="t-th-ex" type="range" min="-0.3" max="0.7" step="0.05" /><span id="v-th-ex" class="tval">10%</span></div>
          </div>
        </details>
        <div class="err" id="p-err"></div>
      </div>
      <div class="pill" id="pill" title="Cliquez pour configurer HotRC">
        <span class="dot" id="dot"></span>
        <span id="lbl">HotRC</span>
        <div class="mini-bars">
          <div class="mtrack"><div class="mfill" id="mb-st" style="left:50%;width:0%"></div></div>
          <div class="mtrack"><div class="mfill" id="mb-th" style="left:50%;width:0%;background:#22c55e;"></div></div>
        </div>
      </div>
    `;
    document.body.appendChild(host);
    hudRoot = shadow;

    shadow.getElementById("pill").addEventListener("click", () => {
      hudExpanded = !hudExpanded;
      shadow.getElementById("panel").classList.toggle("open", hudExpanded);
    });

    shadow.getElementById("btn-usb").addEventListener("click", () => {
      if (webSerialConnected) {
        window.dispatchEvent(new CustomEvent("hotrc:webserial-disconnect"));
      } else {
        // Dispatch synchrone pour préserver la user-activation exigée par navigator.serial.requestPort()
        window.dispatchEvent(new CustomEvent("hotrc:webserial-connect"));
      }
    });

    shadow.querySelectorAll("button[data-m]").forEach((btn) => {
      btn.addEventListener("click", () => {
        currentMode = btn.dataset.m;
        savePrefs();
        pushLocalOpts();
        if (bridgeConnected) sendWs({ type: "set_mode", mode: currentMode });
        updateHud();
      });
    });

    shadow.getElementById("inv-st").addEventListener("change", (e) => {
      invertSt = !!e.target.checked;
      if (bridgeConnected && !webSerialConnected) {
        sendWs({ type: "set_config", config: { steering: { invert: invertSt } } });
      } else {
        savePrefs();
        pushLocalOpts();
      }
    });
    shadow.getElementById("inv-th").addEventListener("change", (e) => {
      invertTh = !!e.target.checked;
      if (bridgeConnected && !webSerialConnected) {
        sendWs({ type: "set_config", config: { throttle: { invert: invertTh } } });
      } else {
        savePrefs();
        pushLocalOpts();
      }
    });

    const bindTune = (id, axisKey, prop) => {
      const el = shadow.getElementById(id);
      el.addEventListener("input", () => {
        localTuning[axisKey][prop] = parseFloat(el.value);
        pushLocalOpts();
        updateHudTuningLabels();
      });
      el.addEventListener("change", () => {
        savePrefs();
      });
    };
    bindTune("t-st-dz", "steering", "deadzone");
    bindTune("t-st-ex", "steering", "expo");
    bindTune("t-st-dr", "steering", "dualRate");
    bindTune("t-th-dz", "throttle", "deadzone");
    bindTune("t-th-ex", "throttle", "expo");

    updateHud();
  }

  function updateHudTuningLabels() {
    if (!hudRoot) return;
    const s = localTuning.steering;
    const t = localTuning.throttle;
    hudRoot.getElementById("t-st-dz").value = s.deadzone;
    hudRoot.getElementById("v-st-dz").textContent = `${Math.round(s.deadzone * 100)}%`;
    hudRoot.getElementById("t-st-ex").value = s.expo;
    hudRoot.getElementById("v-st-ex").textContent = `${Math.round(s.expo * 100)}%`;
    hudRoot.getElementById("t-st-dr").value = s.dualRate;
    hudRoot.getElementById("v-st-dr").textContent = `${Math.round(s.dualRate * 100)}%`;
    hudRoot.getElementById("t-th-dz").value = t.deadzone;
    hudRoot.getElementById("v-th-dz").textContent = `${Math.round(t.deadzone * 100)}%`;
    hudRoot.getElementById("t-th-ex").value = t.expo;
    hudRoot.getElementById("v-th-ex").textContent = `${Math.round(t.expo * 100)}%`;
  }

  function updateHud() {
    if (!hudRoot) return;
    const t = latestTelemetry;
    const dot = hudRoot.getElementById("dot");
    dot.className =
      "dot " +
      (t.status === "OK"
        ? "ok"
        : t.status === "EMULATOR"
        ? "emu"
        : t.status === "FAILSAFE" || t.status === "EMU_FAILSAFE" || t.status === "ERROR"
        ? "fs"
        : "");

    const modeLbl = currentMode === "rc" ? "RC" : currentMode === "standard" ? "PAD" : "KB";
    hudRoot.getElementById("lbl").textContent =
      t.source === "none" ? "HotRC (off)" : `HotRC • ${modeLbl}`;

    // Les axes reçus (Bridge ou WebSerial) sont déjà mis en forme + inversés
    const st = t.axes[0] || 0;
    const th = t.axes[1] || 0;
    const mbSt = hudRoot.getElementById("mb-st");
    mbSt.style.left = st >= 0 ? "50%" : `${50 + st * 50}%`;
    mbSt.style.width = `${Math.abs(st) * 50}%`;
    const mbTh = hudRoot.getElementById("mb-th");
    mbTh.style.background = th >= 0 ? "#22c55e" : "#ef4444";
    mbTh.style.left = th >= 0 ? "50%" : `${50 + th * 50}%`;
    mbTh.style.width = `${Math.abs(th) * 50}%`;

    const srcName =
      t.source === "webserial"
        ? "USB Direct"
        : t.source === "emulator"
        ? "Émulateur Python"
        : t.source === "bridge"
        ? "Série Python"
        : "Déconnecté";
    hudRoot.getElementById("p-src").textContent = `Source : ${srcName}`;
    hudRoot.getElementById("p-hz").textContent = `${t.hz || 0} Hz`;

    const usbBtn = hudRoot.getElementById("btn-usb");
    usbBtn.textContent = webSerialConnected ? "Déconnecter USB Direct" : "USB Direct (Sans Python)";
    usbBtn.classList.toggle("on", webSerialConnected);

    hudRoot.querySelectorAll("button[data-m]").forEach((b) => {
      b.classList.toggle("active", b.dataset.m === currentMode);
    });
    hudRoot.getElementById("inv-st").checked = invertSt;
    hudRoot.getElementById("inv-th").checked = invertTh;

    // Affiche la section tuning local uniquement en mode USB Direct / hors bridge
    const tuneDetails = hudRoot.getElementById("ws-tune-details");
    tuneDetails.style.display = bridgeConnected && !webSerialConnected ? "none" : "block";
    updateHudTuningLabels();

    const errEl = hudRoot.getElementById("p-err");
    if (t.error) {
      errEl.style.display = "block";
      errEl.textContent = t.error;
    } else {
      errEl.style.display = "none";
    }
  }

  if (document.readyState === "loading") {
    document.addEventListener("DOMContentLoaded", mountHud, { once: true });
  } else {
    mountHud();
  }

  connectBridge();
})();
