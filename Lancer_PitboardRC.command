#!/bin/bash
cd "$(dirname "$0")" || exit 1

echo "============================================================"
echo "  HotRC -> PitboardRC Driver (macOS)"
echo "============================================================"
echo ""

if ! command -v python3 >/dev/null 2>&1; then
  echo "[ERREUR] python3 introuvable."
  echo "Utilisez le mode 'USB Direct (Sans Python)' dans l'extension Chrome"
  echo "ou installez Python 3 (xcode-select --install)."
  read -r -p "Appuyez sur Entree pour fermer..."
  exit 1
fi

if ! python3 -c "import serial" >/dev/null 2>&1; then
  echo "Installation automatique de pyserial..."
  python3 -m pip install --user pyserial || {
    echo "[ERREUR] Impossible d'installer pyserial."
    read -r -p "Appuyez sur Entree pour fermer..."
    exit 1
  }
fi

echo "Demarrage du driver HotRC (Ctrl+C pour quitter)..."
echo ""
python3 tools/pitboard_driver.py "$@"
