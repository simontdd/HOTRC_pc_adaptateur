(() => {
  "use strict";

  const API = "http://127.0.0.1:8766";
  let savedMode = "rc";

  try {
    chrome.storage.local.get(["mode"], (res) => {
      if (res && res.mode) {
        savedMode = res.mode;
        highlightMode(savedMode);
      }
    });
  } catch (_) {}

  function highlightMode(mode) {
    document.querySelectorAll("button[data-m]").forEach((b) => {
      b.classList.toggle("active", b.dataset.m === mode);
    });
  }

  function renderBars(st, th) {
    const s = Number.isFinite(st) ? st : 0;
    const t = Number.isFinite(th) ? th : 0;
    document.getElementById("v-st").textContent = s.toFixed(2);
    document.getElementById("v-th").textContent = t.toFixed(2);
    const bSt = document.getElementById("b-st");
    bSt.style.left = s >= 0 ? "50%" : `${50 + s * 50}%`;
    bSt.style.width = `${Math.abs(s) * 50}%`;
    const bTh = document.getElementById("b-th");
    bTh.style.background = t >= 0 ? "#22c55e" : "#ef4444";
    bTh.style.left = t >= 0 ? "50%" : `${50 + t * 50}%`;
    bTh.style.width = `${Math.abs(t) * 50}%`;
  }

  function queryActiveTabStatus() {
    return new Promise((resolve) => {
      try {
        if (!chrome.tabs || !chrome.tabs.query) return resolve(null);
        chrome.tabs.query({ active: true, currentWindow: true }, (tabs) => {
          const tab = tabs && tabs[0];
          if (!tab || typeof tab.id !== "number") return resolve(null);
          chrome.tabs.sendMessage(tab.id, { type: "get-live-status" }, (resp) => {
            if (chrome.runtime.lastError || !resp) return resolve(null);
            resolve(resp);
          });
        });
      } catch (_) {
        resolve(null);
      }
    });
  }

  async function queryBridgeState() {
    const ctrl = new AbortController();
    const timer = setTimeout(() => ctrl.abort(), 350);
    try {
      const res = await fetch(`${API}/api/state`, { cache: "no-store", signal: ctrl.signal });
      if (!res.ok) return null;
      return await res.json();
    } catch (_) {
      return null;
    } finally {
      clearTimeout(timer);
    }
  }

  async function poll() {
    const stBadge = document.getElementById("status");
    const [tabStatus, bridgeState] = await Promise.all([
      queryActiveTabStatus(),
      queryBridgeState(),
    ]);

    // 1. Priorité à USB Direct WebSerial si actif dans l'onglet PitboardRC courant
    if (tabStatus && tabStatus.webSerialConnected && tabStatus.telemetry) {
      const t = tabStatus.telemetry;
      const lbl = t.status === "OK" ? "USB DIRECT" : t.status;
      stBadge.textContent = `${lbl} • ${t.hz || 0} Hz`;
      stBadge.className =
        "badge " +
        (t.status === "OK"
          ? "ok"
          : t.status === "FAILSAFE" || t.status === "ERROR"
          ? "fs"
          : "");
      renderBars(t.axes && t.axes[0], t.axes && t.axes[1]);
      highlightMode(tabStatus.mode || savedMode);
      return;
    }

    // 2. Sinon état du Bridge Python si actif
    if (bridgeState && Array.isArray(bridgeState.axes)) {
      stBadge.textContent = `${bridgeState.status} • ${bridgeState.hz || 0} Hz`;
      stBadge.className =
        "badge " +
        (bridgeState.status === "OK"
          ? "ok"
          : bridgeState.status === "EMULATOR"
          ? "emu"
          : bridgeState.status === "FAILSAFE" || bridgeState.status === "EMU_FAILSAFE"
          ? "fs"
          : "");
      renderBars(bridgeState.axes[0], bridgeState.axes[1]);
      highlightMode(bridgeState.mode || savedMode);
      return;
    }

    // 3. Ni USB Direct ni Bridge actif
    stBadge.textContent = "HORS LIGNE";
    stBadge.className = "badge";
    renderBars(0, 0);
    highlightMode((tabStatus && tabStatus.mode) || savedMode);
  }

  document.querySelectorAll("button[data-m]").forEach((b) => {
    b.addEventListener("click", async () => {
      const mode = b.dataset.m;
      savedMode = mode;
      highlightMode(mode);
      try {
        chrome.storage.local.set({ mode });
      } catch (_) {}
      try {
        if (chrome.tabs && chrome.tabs.query) {
          chrome.tabs.query({ active: true, currentWindow: true }, (tabs) => {
            const tab = tabs && tabs[0];
            if (tab && typeof tab.id === "number") {
              chrome.tabs.sendMessage(tab.id, { type: "set-mode", mode }, () => {
                void chrome.runtime.lastError;
              });
            }
          });
        }
      } catch (_) {}
      try {
        await fetch(`${API}/api/config`, {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ mode }),
        });
      } catch (_) {}
      poll();
    });
  });

  poll();
  setInterval(poll, 150);
})();
