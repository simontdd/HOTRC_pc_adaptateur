# HotRC PC Adapter

Adaptateur matériel et logiciel open-source permettant d'utiliser un récepteur radiocommande **HotRC** (PWM 1000–2000 µs à 50 Hz) comme **manette PC analogique proportionnelle** (USB HID natif ou Web Gamepad via Chrome/Edge).

Conçu avec un firmware C++ modulaire sous **PlatformIO**, un pont local Python sans dépendance lourde et une extension Chrome Manifest V3 compatible **WebSerial** (zéro script requis).

---

## Architecture

Le firmware suit une séparation stricte en trois couches indépendantes :

```text
[Acquisition]               [Traitement métier]             [Transport PC]
IInputReader                SignalProcessor                 IOutputTransport
 ├── Input_AVR_ISR     --->  • Validation [800, 2200] µs ---> ├── Output_Serial (CSV 100 Hz)
 └── Input_ESP32_RMT         • Médian-3 + EMA adaptatif       ├── Output_AVR_HID (ATmega32U4)
                             • Hystérésis, calibration        └── Output_ESP32_HID (ESP32-S2/S3)
                             • Deadzone, inversion, failsafe
```

### Cartes supportées

| Environnement | Microcontrôleur | Acquisition | Transport | Usage |
| :--- | :--- | :--- | :--- | :--- |
| `nano` | Arduino Nano (ATmega328P) | `Input_AVR_ISR` | `Output_Serial` | Flux Série CSV 115200 bauds (WebSerial / Bridge Python) |
| `promicro` | Arduino Pro Micro (ATmega32U4) | `Input_AVR_ISR` | `Output_AVR_HID` | Manette USB HID native Plug & Play |
| `esp32` | ESP32 DevKit (WROOM) | `Input_ESP32_RMT` | `Output_Serial` | Flux Série CSV (extensible BLE HID) |
| `esp32c3` | ESP32-C3 SuperMini | `Input_ESP32_RMT` | `Output_Serial` | Flux Série USB-CDC (extensible BLE 5.0 HID) |
| `esp32s2` | ESP32-S2 (`lolin_s2_mini`) | `Input_ESP32_RMT` | `Output_ESP32_HID` | Manette USB HID native (TinyUSB) |
| `esp32s3` | ESP32-S3 (`esp32-s3-devkitc-1`) | `Input_ESP32_RMT` | `Output_ESP32_HID` | Manette USB HID native (TinyUSB) |

---

## Câblage

![Schéma de câblage PC, MCU et récepteur HotRC](docs/wiring_diagram.svg)

Sur chaque carte, l'ensemble des broches (`CH1..CH4`, `+5V`, `GND`) est regroupé sur un seul côté. Les rails `+5V` et `GND` étant communs à tous les canaux du récepteur HotRC, un seul raccordement d'alimentation suffit.

| Carte (`env`) | CH1 (Direction) | CH2 (Gaz) | CH3 (Aux 1) | CH4 (Aux 2) | +5V | GND |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **Arduino Nano** (`nano`) | `A0` (`14`) | `A1` (`15`) | `A2` (`16`) | `A3` (`17`) | `5V` | `GND` |
| **Arduino Pro Micro** (`promicro`) | `15` (SCK) | `14` (MISO) | `16` (MOSI) | `10` | `VCC` | `GND` |
| **ESP32** (`esp32`) | `GPIO 32` | `GPIO 33` | `GPIO 25` | `GPIO 26` | `VIN` / `5V` | `GND` |
| **ESP32-C3 SuperMini** (`esp32c3`) | `GPIO 4` | `GPIO 3` | `GPIO 1` | `GPIO 0` | `5V` | `GND` |
| **ESP32-S2** (`esp32s2`) | `GPIO 16` | `GPIO 18` | `GPIO 33` | `GPIO 35` | `VBUS` | `GND` |
| **ESP32-S3** (`esp32s3`) | `GPIO 4` | `GPIO 5` | `GPIO 6` | `GPIO 7` | `5V` (`J1-21`) | `GND` (`J1-22`) |

*Niveaux logiques : les cartes AVR (Nano / Pro Micro) acceptent nativement 5 V. Sur la famille ESP32 (GPIO 3,3 V), utilisez un convertisseur de niveau logique ou un pont diviseur résistif (ex. 1 kΩ / 2 kΩ) sur chaque fil signal si la sortie PWM du récepteur est en 5 V.*

---

## Compilation et téléversement

Prérequis : [PlatformIO CLI](https://platformio.org/) ou l'extension PlatformIO IDE.

```bash
# Compiler une cible
pio run -e nano
pio run -e promicro
pio run -e esp32s3

# Téléverser sur la carte
pio run -e nano -t upload

# Moniteur Série (cibles Output_Serial)
pio device monitor -b 115200
```

Les paramètres matériels et de calibration par défaut se trouvent dans [`include/config.h`](include/config.h) et [`include/types.h`](include/types.h).

---

## Protocole Série & Outils

Les cibles `Output_Serial` émettent à 100 Hz (115200 bauds) des trames CSV :

```text
ch1,ch2,ch3,ch4,failsafe,raw1,raw2,raw3,raw4
```

- `ch1..ch4` : axes normalisés (`-32767` à `+32767`, `0` au neutre) ;
- `failsafe` : `0` (signal valide) ou `1` (perte de signal > 100 ms, axes à `0`) ;
- `raw1..raw4` : largeurs d'impulsion brutes en microsecondes.

### Outils inclus (`tools/`)

Dépendance Python : `pip install -r requirements.txt` (`pyserial`).

- **Visualiseur & assistant d'étalonnage (`tools/hotrc_visualizer.py`)** : interface Web locale (`http://127.0.0.1:8765`) affichant les axes, les impulsions brutes en µs, les pics Min/Max et un étalonnage guidé écrivant directement dans `include/types.h`.
- **Driver WebSocket & émulateur (`tools/pitboard_driver.py`)** : pont Série → WebSocket 100 Hz avec dashboard (`http://127.0.0.1:8766`), réglages Expo / Deadzone / Dual-Rate / Trim, banc de test Gamepad (`/test`) et mode émulateur sans carte (`--emu`).
- **Test End-to-End (`tools/test_pitboard_e2e.py`)** : valide automatiquement la chaîne PTY → Driver → Extension Chrome → `navigator.getGamepads()`.

---

## Utilisation navigateur & PitboardRC

Le projet permet notamment de piloter le simulateur RC navigateur **[PitboardRC Podium](https://pitboardrc.com/podium/)** en analogique proportionnel via l'API Web Gamepad :

- **Cartes USB HID natives** (`promicro`, `esp32s2`, `esp32s3`) : Plug & Play direct dans Chrome/Edge.
- **Cartes Série** (`nano`, `esp32`, `esp32c3`) :
  1. Charger [`chrome_extension/`](chrome_extension/) en extension non empaquetée dans Chrome (`chrome://extensions/`) ou Edge (`edge://extensions/`).
  2. Connecter directement la carte depuis la pastille **HotRC** en mode **USB Direct (WebSerial)** — avec réglages Expo/Deadzone/Dual-Rate et failsafe intégrés — ou lancer le dashboard complet via `Lancer_PitboardRC.bat` (Windows) / `Lancer_PitboardRC.command` (macOS).

---

## Structure du dépôt

```text
├── include/               # Configuration et types partagés (config.h, types.h)
├── src/
│   ├── core/              # SignalProcessor (portable, testable sur hôte)
│   ├── input/             # Drivers PWM non bloquants (AVR PCINT, ESP32 ISR)
│   ├── output/            # Transports (Serial CSV, AVR HID, ESP32 TinyUSB HID)
│   └── main.cpp           # Boucle principale unique
├── chrome_extension/      # Extension Chrome MV3 (WebSerial + pont WebSocket + HUD)
├── tools/                 # Driver Python, visualiseur LCD, test E2E
├── docs/                  # Schéma de câblage SVG
├── platformio.ini         # 6 environnements PlatformIO
└── LICENSE                # Licence MIT
```

## Licence

Distribué sous licence [MIT](LICENSE).
