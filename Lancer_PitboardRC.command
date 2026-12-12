#!/bin/bash
cd "$(dirname "$0")" || exit 1

echo "============================================================"
echo "  HotRC -> PitboardRC Driver (macOS)"
echo "============================================================"
echo ""

if ! command -v python3 >/dev/null 2>&1 || ! python3 --version >/dev/null 2>&1; then
  echo "[ERREUR] python3 introuvable ou non initialise."
  echo "Utilisez le mode 'USB Direct (Sans Python)' dans l'extension Chrome"
  echo "ou installez Python 3 (xcode-select --install)."
  read -r -p "Appuyez sur Entree pour fermer..."
  exit 1
fi

PY_BIN="python3"
if [ -x ".venv/bin/python" ]; then
  PY_BIN=".venv/bin/python"
fi

if ! "$PY_BIN" -c "import serial" >/dev/null 2>&1; then
  echo "Installation automatique de pyserial..."
  if ! "$PY_BIN" -m pip install --user pyserial >/dev/null 2>&1; then
    echo "Creation d'un environnement virtuel local (.venv)..."
    python3 -m venv .venv && .venv/bin/python -m pip install pyserial || {
      echo "[ERREUR] Impossible d'installer pyserial."
      read -r -p "Appuyez sur Entree pour fermer..."
      exit 1
    }
    PY_BIN=".venv/bin/python"
  fi
fi

echo "Demarrage du driver HotRC (Ctrl+C pour quitter)..."
echo ""
"$PY_BIN" tools/pitboard_driver.py "$@"
