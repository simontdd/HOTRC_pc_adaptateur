# RC USB Dongle — Adaptateur Récepteur HotRC vers Manette PC

Firmware C++ modulaire sous **PlatformIO** permettant de transformer un récepteur RC standard (HotRC, sorties PWM 1000–2000 µs à 50 Hz) en :
- **Manette PC USB HID Plug & Play** (sur Arduino Pro Micro, ESP32-S2, ESP32-S3) ;
- **Passerelle Série CSV** (sur Arduino Nano et ESP32 classique) pour le prototypage immédiat, la calibration et la lecture par script Python.

L'architecture est strictement découpée en **3 couches découplées** afin de changer de carte ou de transport sans modifier la logique métier.

---

## Architecture (3 couches)

```text
[Couche 1 : Acquisition]     [Couche 2 : Cœur métier]      [Couche 3 : Transport PC]
IInputReader                 SignalProcessor               IOutputTransport
 ├── Input_AVR_ISR      --->  • Rejet hors [800, 2200] µs ---> ├── Output_Serial (CSV)
 └── Input_ESP32_RMT          • Filtre passe-bas EMA            ├── Output_AVR_HID (32U4)
                              • Calibration & deadzone          ├── Output_ESP32_HID (S2/S3)
                              • Inversion & Failsafe            └── (Futur: BLE HID)
```

### Environnements PlatformIO disponibles

| Environnement | Carte / MCU | Driver Entrée | Driver Sortie | Usage |
| :--- | :--- | :--- | :--- | :--- |
| `nano` | Arduino Nano (ATmega328P) | `Input_AVR_ISR` | `Output_Serial` | Prototypage immédiat (CSV 115200 bauds) |
| `promicro` | Arduino Pro Micro (ATmega32U4) | `Input_AVR_ISR` | `Output_AVR_HID` | Manette USB HID native (`ArduinoJoystickLibrary`) |
| `esp32` | ESP32 classique (WROOM / DevKit) | `Input_ESP32_RMT` | `Output_Serial` | Prototypage Série (prêt pour BLE HID) |
| `esp32c3` | ESP32-C3 SuperMini (RISC-V) | `Input_ESP32_RMT` | `Output_Serial` | Prototypage Série USB-CDC (pas d'USB HID matériel ; prêt pour BLE 5.0 HID) |
| `esp32s2` | ESP32-S2 (`lolin_s2_mini`) | `Input_ESP32_RMT` | `Output_ESP32_HID` | Manette USB HID native (`USBHIDGamepad`) |
| `esp32s3` | ESP32-S3 (`esp32-s3-devkitc-1`) | `Input_ESP32_RMT` | `Output_ESP32_HID` | Manette USB HID native (`USBHIDGamepad`) |

---

## Câblage par carte (Récepteur HotRC)

![Schéma de câblage PC, MCU et récepteur HotRC](docs/wiring_diagram.svg)

Sur un récepteur HotRC standard (connecteurs servo 3 broches), les fils sont généralement :
- **Signal (S)** : Blanc / Jaune / Orange
- **Alimentation (+ / VCC)** : Rouge (**5 V**)
- **Masse (- / GND)** : Noir / Marron

> **Rappel :** Il suffit de raccorder le **5 V** et le **GND** sur un seul canal du récepteur (les rails `+` et `-` sont communs à tous les canaux sur le récepteur HotRC), puis chaque fil **Signal** sur sa broche dédiée.
> **Ergonomie :** Sur les 6 cartes ci-dessous, **tous les branchements (CH1..CH4, 5V et GND) sont regroupés sur un seul et même côté** de la carte.

| Carte (`env`) | Côté utilisé | CH1 (Direction) | CH2 (Gaz) | CH3 (Aux 1) | CH4 (Aux 2) | Alim. (+5V) | Masse (GND) | Remarque broches |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Arduino Nano** (`nano`) | Gauche *(USB haut)* | `A0` (`14`) | `A1` (`15`) | `A2` (`16`) | `A3` (`17`) | `5V` | `GND` | `PORTC` / `PCINT1` ; ne pas utiliser `A6`/`A7` |
| **Arduino Pro Micro** (`promicro`) | Droite *(USB haut)* | `15` (SCK) | `14` (MISO) | `16` (MOSI) | `10` | `VCC` (5V) | `GND` | 4 pins adjacentes `PORTB` (`PCINT0`) côté `VCC`/`GND` |
| **ESP32 classique** (`esp32`) | Gauche *(USB bas)* | `GPIO 32` | `GPIO 33` | `GPIO 25` | `GPIO 26` | `VIN` / `5V` | `GND` | **Adapter en 3,3 V** ; 4 pins adjacentes côté `VIN`/`GND` (30p & 38p) |
| **ESP32-C3 SuperMini** (`esp32c3`) | Droite *(USB haut)* | `GPIO 4` | `GPIO 3` | `GPIO 1` | `GPIO 0` | `5V` | `GND` | **Adapter en 3,3 V** ; saute `GPIO 2` (strapping) ; BOOT est sur `GPIO 9` |
| **ESP32-S2** (`esp32s2`, Lolin S2 Mini) | Gauche ext. *(USB bas)* | `GPIO 16` | `GPIO 18` | `GPIO 33` | `GPIO 35` | `VBUS` | `GND` | **Adapter en 3,3 V** ; 6 broches consécutives (`VBUS, GND, 16, 18, 33, 35`) |
| **ESP32-S3** (`esp32s3`, DevKitC-1) | Gauche `J1` *(USB bas)* | `GPIO 4` | `GPIO 5` | `GPIO 6` | `GPIO 7` | `5V` (`J1-21`) | `GND` (`J1-22`) | **Adapter en 3,3 V** ; 4 pins adjacentes sur `J1` hors USB/PSRAM |

---

## ⚠️ Avertissement important : Niveaux logiques 3,3 V (ESP32) vs 5 V (AVR)

- **Arduino Nano & Pro Micro (5 V / 16 MHz)** : leurs entrées numériques sont nativement compatibles **5 V**. Les broches Signal du récepteur HotRC peuvent être branchées directement.
- **ESP32, ESP32-C3, ESP32-S2 et ESP32-S3** : leurs broches GPIO fonctionnent en **3,3 V maximum** et ne sont **pas officiellement tolérantes au 5 V** (risque d'endommagement irréversible du SoC si la sortie PWM du récepteur atteint 5 V).
  - Même si certains récepteurs HotRC modernes génèrent une logique PWM en 3,3 V (microcontrôleur interne régulé à 3,3 V) malgré une alimentation 5 V, **vérifiez toujours au multimètre / oscilloscope** avant un branchement direct.
  - **Protection recommandée (sur chaque fil Signal CH1..CH4)** :
    - Soit un **convertisseur de niveau logique** (level shifter 5 V → 3,3 V) ;
    - Soit un simple **pont diviseur résistif** par canal :
      ```text
      Signal HotRC (5 V) ──[ 1 kΩ ]──┬──> GPIO ESP32 (≈ 3,33 V)
                                     │
                                  [ 2 kΩ ]
                                     │
                                    GND
      ```
      *(Des valeurs 10 kΩ / 20 kΩ ou 4,7 kΩ / 10 kΩ fonctionnent également très bien pour un signal PWM à 50 Hz).*
  - Alimentez le récepteur HotRC depuis la broche **5V / VIN / VBUS** de la carte ESP32 (jamais depuis `3V3`), en partageant toujours la masse **GND**.

---

## Compilation et téléversement (PlatformIO)

```bash
# Compiler un environnement précis
pio run -e nano
pio run -e promicro
pio run -e esp32
pio run -e esp32c3
pio run -e esp32s2
pio run -e esp32s3

# Téléverser sur la carte (exemples Nano, ESP32 classique et ESP32-C3 SuperMini)
pio run -e nano -t upload
pio run -e esp32 -t upload
pio run -e esp32c3 -t upload

# Ouvrir le moniteur Série (115200 bauds) pour les cibles Output_Serial
pio device monitor -b 115200
```

> **Note Arduino Nano :** si le téléversement échoue avec `stk500_recv()`, remplacez `board = nanoatmega328` par `board = nanoatmega328new` dans `platformio.ini` (nouveau bootloader officiel).

> **Note ESP32-S3 DevKitC-1 :** utilisez le port étiqueté **USB** (OTG natif, GPIO 19/20) pour la reconnaissance en manette HID par le PC.

> **Note ESP32-C3 SuperMini :** si le port USB ne répond plus au flashage, maintenez **BOOT**, appuyez brièvement sur **RST**, relâchez **BOOT**, puis relancez `pio run -e esp32c3 -t upload`.

> **Détection automatique de la carte :** le code C++ (`include/config.h`) détecte automatiquement le microcontrôleur à la compilation via les macros du compilateur/SDK (`__AVR_ATmega328P__`, `__AVR_ATmega32U4__`, `CONFIG_IDF_TARGET_ESP32*`). Il reste toutefois nécessaire de sélectionner l'environnement PlatformIO correspondant (`-e nano`, `-e esp32c3`, etc.) au moment du build car chaque famille (AVR 8 bits, ESP32 Xtensa, ESP32-C3 RISC-V) utilise un compilateur différent.

---

## Format de sortie Série (`Output_Serial`) & Calibration

En mode `nano`, `esp32` ou `esp32c3`, chaque ligne transmise à `OUTPUT_RATE_HZ` (100 Hz par défaut) respecte le format CSV :

```text
ch1,ch2,ch3,ch4,failsafe
```

- `ch1..ch4` : valeurs normalisées en `int16_t` (`-32767` à `+32767`, `0` au neutre).
- `failsafe` : `0` si le signal RC est valide, `1` si aucun signal valide n'a été reçu depuis plus de `FAILSAFE_TIMEOUT_MS` (100 ms par défaut — tous les axes sont alors forcés à `0`).

Pour ajuster la calibration (min / neutre / max / deadzone / inversion), le nombre de canaux (`MAX_CHANNELS`), ou le lissage (`EMA_ALPHA`), éditez uniquement :
- `include/config.h` (pins, fréquence, failsafe, filtrage EMA) ;
- `include/types.h` (`DEFAULT_CALIBRATION`).

### Visualisateur graphique temps réel (style écran LCD HotRC)

Un visualisateur graphique Web local Python (`pyserial` + serveur HTTP local, sans dépendance Tk) inspiré de l'écran TFT des radios **HotRC CT-8A / CT-10B** est fourni dans `tools/hotrc_visualizer.py` :

```bash
python3 tools/hotrc_visualizer.py
```

Il s'ouvre automatiquement dans votre navigateur (`http://127.0.0.1:8765`) et affiche en direct le **volant CH1 (ST)**, la **jauge Gaz/Frein CH2 (TH)**, le **Servo Monitor 4 canaux** (`1000–2000 µs`, `%`, `int16`, témoins `ON/OFF` pour AUX1/AUX2, mémoires Min/Max) ainsi qu'un **Mode Démo** intégré.

---

## Jouer à PitboardRC Podium (`pitboardrc.com`) avec votre radio HotRC

Le simulateur **Podium** sur [pitboardrc.com](https://pitboardrc.com/jeu-de-course-rc/) tourne dans le navigateur (**Google Chrome recommandé** sur macOS et Windows) et lit les manettes / radios RC en **analogique proportionnel** via l'API Web Gamepad (`navigator.getGamepads()`). Contrairement au clavier (tout-ou-rien), l'API Gamepad préserve la finesse progressive du volant et de la gâchette.

### Quelle méthode choisir selon votre carte ?

| Carte utilisée | Transport | Procédure pour PitboardRC |
| :--- | :--- | :--- |
| **Arduino Nano / ESP32 / ESP32-C3** *(Série CSV)* | **Driver virtuel 100 Hz** (`tools/pitboard_driver.py` + `chrome_extension/`) | **Mode optimal sans pilote noyau** : injecte une vraie manette analogique dans Chrome (`navigator.getGamepads()`). Fonctionne aussi en **USB Direct WebSerial** sans lancer Python. |
| **Arduino Pro Micro / ESP32-S2 / ESP32-S3** *(USB HID natif)* | USB HID matériel | Plug & Play direct dans Chrome : ouvrez simplement PitboardRC → *Paramètres → Manette & radio → Calibration*. |

### Installation rapide — Windows & macOS (zéro terminal)

1. **Télécharger le projet :** cliquez sur **Code → Download ZIP** sur GitHub puis dézippez le dossier.
2. **Charger l'extension `HotRC Virtual Gamepad` (1 seule fois) :**
   - Dans **Google Chrome** (`chrome://extensions/`) ou **Microsoft Edge** sur Windows (`edge://extensions/`), activez le **Mode développeur**.
   - Cliquez sur **Charger l'extension non empaquetée** et sélectionnez le dossier `chrome_extension/`.
3. **Connecter la radio (2 méthodes sans taper de commande) :**
   - **Méthode A — USB Direct (le plus simple : 0 Python, 0 terminal) :**
     - Branchez l'Arduino en USB, allumez la radio, puis ouvrez `https://pitboardrc.com/podium/` dans Chrome ou Edge.
     - Cliquez sur la pastille flottante **HotRC** en bas à droite → **USB Direct (Sans Python)** → choisissez le port Série de votre Arduino (`COMx` sur Windows, `/dev/cu.usbserial-*` sur Mac).
     - Les réglages **Inversion, Deadzone, Expo RC, Dual-Rate** et le **Failsafe automatique** fonctionnent directement dans l'extension (avec reconnexion automatique à l'ouverture et au rebranchement USB) !
   - **Méthode B — Avec le Dashboard & réglages Expo / Dual-Rate / Émulateur (double-clic) :**
     - **Windows :** double-cliquez sur **`Lancer_PitboardRC.bat`** *(vérifie Python, installe `pyserial` si besoin et ouvre le dashboard dans Chrome/Edge)*.
     - **macOS :** double-cliquez sur **`Lancer_PitboardRC.command`** *(ou `python3 tools/pitboard_driver.py` dans un terminal)*.
     - Tableau de bord : `http://127.0.0.1:8766/` — Banc de test Web Gamepad (mini-buggy) : `http://127.0.0.1:8766/test`.
     - Pour tester **sans carte branchée** : `python3 tools/pitboard_driver.py --emu --emu-pattern slalom`.
4. **Calibrer dans PitboardRC Podium :**
   - Laissez le mode par défaut **Radio RC (`rc`)** (4 axes analogiques `[-1..+1]`), recommandé pour la calibration native de PitboardRC.
   - Dans PitboardRC → *Paramètres → Manette & radio*, lancez la calibration en mettant votre radio au neutre puis en butée gauche / droite / gaz / frein.
   - Deux autres modes sont basculables à chaud depuis le dashboard ou la pastille HUD :
     - **Xbox / PS (`standard`)** : émulation manette standard (`mapping: "standard"`, direction sur Stick Gauche X, gaz sur gâchette analogique `RT`, frein sur `LT`).
     - **Clavier (`keyboard`)** : mode secours envoyant `ArrowLeft` / `ArrowRight` / `ArrowUp` / `ArrowDown`.

> **Note Windows (clones Arduino Nano CH340) :** Windows 10/11 installe généralement le pilote USB-Série automatiquement. Si aucun port `COM` n'apparaît dans la liste, installez une fois le pilote officiel WCH **CH341SER** puis rebranchez la carte.

> **Attention :** fermez `tools/hotrc_visualizer.py` et le Serial Monitor PlatformIO avant de lancer `tools/pitboard_driver.py` (un port Série ne peut être ouvert que par un seul programme à la fois).

### Vérification automatisée End-to-End (PTY → Driver → Extension Chrome)

Un test automatisé complet émule un Arduino Nano sur un port Série virtuel (PTY), lance `tools/pitboard_driver.py`, charge `chrome_extension/` dans Google Chrome et vérifie `navigator.getGamepads()`, `gamepadconnected`, le pilotage du buggy, les modes RC / Xbox / Clavier et le failsafe :

```bash
python3 tools/test_pitboard_e2e.py
```

---

## Ajouter un futur driver (ex. `Output_ESP32_BLE_HID` sur ESP32 classique)

Grâce au découplage strict entre les 3 couches, transformer l'ESP32 classique en **manette sans fil Bluetooth BLE HID Plug & Play** ne nécessite **aucune modification** dans `SignalProcessor` ni dans `Input_ESP32_RMT` :

1. **Créer le driver** `src/output/Output_ESP32_BLE_HID.h` et `.cpp` en implémentant `IOutputTransport` (par ex. avec la bibliothèque `lemmingdev/ESP32-BLE-Gamepad`) :
   ```cpp
   class Output_ESP32_BLE_HID : public IOutputTransport {
   public:
       void begin() override;
       void send(const ControlState& state) override;
   };
   ```
2. **Ajouter un environnement** `[env:esp32_ble]` dans `platformio.ini` :
   ```ini
   [env:esp32_ble]
   platform = espressif32
   board = esp32dev
   lib_deps =
       lemmingdev/ESP32-BLE-Gamepad
   build_flags =
       -D TARGET_ESP32_BLE
   build_src_filter =
       -<*>
       +<main.cpp>
       +<core/>
       +<input/Input_ESP32_RMT.cpp>
       +<output/Output_ESP32_BLE_HID.cpp>
   ```
3. **Déclarer la cible** dans `src/main.cpp` (4 lignes) :
   ```cpp
   #elif defined(TARGET_ESP32_BLE)
     #include "input/Input_ESP32_RMT.h"
     #include "output/Output_ESP32_BLE_HID.h"
     using ActiveInputDriver = Input_ESP32_RMT;
     using ActiveOutputDriver = Output_ESP32_BLE_HID;
   ```

La boucle principale, l'acquisition PWM, le filtrage EMA, la calibration et le failsafe restent 100 % inchangés.
