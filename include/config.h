#pragma once

#include <stdint.h>

// ============================================================================
// Configuration générale du firmware RC-to-PC (HotRC PWM -> USB HID / Serial)
// Ce fichier ne doit contenir AUCUNE dépendance Arduino/matérielle afin que
// le cœur métier (SignalProcessor) reste 100 % portable et testable sur hôte.
// ============================================================================

// Nombre de canaux RC lus (CH1=Direction, CH2=Gaz, CH3/CH4=Auxiliaires)
// Extensible facilement (ex. 6 ou 8) en ajoutant les pins correspondantes ci-dessous.
static constexpr uint8_t MAX_CHANNELS = 4;

// Indice du premier canal auxiliaire (utilisé pour mapper les boutons HID)
static constexpr uint8_t AUX_START_CHANNEL = 2;

// Fréquence d'envoi vers le PC (Hz) — 100 Hz = 1 trame toutes les 10 ms
static constexpr uint16_t OUTPUT_RATE_HZ = 100;
static constexpr uint32_t OUTPUT_INTERVAL_US = 1000000UL / OUTPUT_RATE_HZ;

// Débit UART pour les cibles utilisant Output_Serial (Nano, ESP32 classique, ESP32-C3)
static constexpr uint32_t SERIAL_BAUDRATE = 115200;

// Ajoute les largeurs brutes en µs (avant filtre/deadzone) à la fin de la ligne CSV :
//   ch1,ch2,ch3,ch4,failsafe,raw1,raw2,raw3,raw4
// Reste 100 % compatible avec les parseurs ne lisant que les 5 premières colonnes.
static constexpr bool SERIAL_INCLUDE_RAW_US = true;

// ============================================================================
// Validation PWM, Failsafe et filtrage
// ============================================================================

// Plage d'impulsions PWM valides (µs) — toute impulsion hors plage est rejetée
static constexpr uint16_t PULSE_MIN_VALID_US = 800;
static constexpr uint16_t PULSE_MAX_VALID_US = 2200;

// Délai sans impulsion valide avant activation du failsafe (ms)
static constexpr uint32_t FAILSAFE_TIMEOUT_MS = 100;

// Si false : le failsafe global s'active seulement si AUCUN canal ne reçoit de signal
// valide (pratique pour tester 1 ou 2 canaux sur établi ; les canaux non branchés
// restent au neutre).
// Si true  : le failsafe global s'active dès qu'un seul canal configuré est perdu.
static constexpr bool FAILSAFE_REQUIRE_ALL_CHANNELS = false;

// Pré-filtre médian sur 3 échantillons (supprime les pics haute fréquence isolés
// avant le filtre adaptatif, avec une latence négligeable).
static constexpr bool ENABLE_MEDIAN_FILTER = true;

// Valeur EMA de repli (les filtres adaptatifs par canal sont configurés dans types.h)
static constexpr float EMA_ALPHA = 0.20f;

// Bornes de normalisation des axes proportionnels
static constexpr int16_t AXIS_MIN = -32767;
static constexpr int16_t AXIS_NEUTRAL = 0;
static constexpr int16_t AXIS_MAX = 32767;

// Seuil par défaut sur l'axe normalisé [-32767, +32767] pour activer un bouton auxiliaire
static constexpr int16_t DEFAULT_AUX_THRESHOLD = 8000;

// ============================================================================
// Auto-détection de la cible matérielle à la compilation
// Si aucune macro TARGET_* n'est forcée dans platformio.ini, le firmware
// détecte automatiquement le MCU via les macros standards du compilateur/SDK.
// ============================================================================

#if defined(ARDUINO_ARCH_ESP32) || defined(ESP32)
  #if defined(__has_include)
    #if __has_include(<sdkconfig.h>)
      #include <sdkconfig.h>
    #endif
  #endif
#endif

#if !defined(TARGET_NANO) && !defined(TARGET_PROMICRO) && \
    !defined(TARGET_ESP32) && !defined(TARGET_ESP32C3) && \
    !defined(TARGET_ESP32S2) && !defined(TARGET_ESP32S3)

  #if defined(__AVR_ATmega328P__)
    #define TARGET_NANO
  #elif defined(__AVR_ATmega32U4__)
    #define TARGET_PROMICRO
  #elif defined(CONFIG_IDF_TARGET_ESP32C3)
    #define TARGET_ESP32C3
  #elif defined(CONFIG_IDF_TARGET_ESP32S2)
    #define TARGET_ESP32S2
  #elif defined(CONFIG_IDF_TARGET_ESP32S3)
    #define TARGET_ESP32S3
  #elif defined(CONFIG_IDF_TARGET_ESP32) || defined(ARDUINO_ARCH_ESP32)
    #define TARGET_ESP32
  #endif

#endif

// ============================================================================
// Sélection des broches (pins) par cible matérielle
// Règle d'ergonomie : tous les branchements (CH1..CH4 + 5V + GND) sont regroupés
// sur UN SEUL CÔTÉ de chaque carte pour simplifier le câblage et l'intégration.
// ============================================================================

#if defined(TARGET_NANO)
  // Arduino Nano (ATmega328P) — Côté gauche (USB en haut), côté 5V / GND :
  // A0=14, A1=15, A2=16, A3=17 (PORTC / PCINT1_vect).
  // Extensions même côté si MAX_CHANNELS > 4 : A4=18, A5=19 (NE PAS utiliser A6/A7).
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {14, 15, 16, 17};

#elif defined(TARGET_PROMICRO)
  // Arduino Pro Micro (ATmega32U4) — Côté droit (USB en haut), côté VCC (5V) / GND :
  // 4 broches adjacentes toutes sur PORTB (PCINT0_vect) :
  // 15 (PB1/PCINT1/SCK), 14 (PB3/PCINT3/MISO), 16 (PB2/PCINT2/MOSI), 10 (PB6/PCINT6).
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {15, 14, 16, 10};

#elif defined(TARGET_ESP32)
  // ESP32 classique (DevKit V1 30p / DevKitC 38p) — Côté gauche (USB en bas), côté VIN/5V & GND :
  // 4 GPIOs adjacents sûrs (hors strapping, flash, UART0) avec pull-down interne.
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {32, 33, 25, 26};

#elif defined(TARGET_ESP32C3)
  // ESP32-C3 SuperMini (RISC-V) — Côté droit (USB-C en haut), côté 5V / GND :
  // GPIO 4, 3, 1, 0 (saute volontairement GPIO 2 qui est une broche de strapping ;
  // sur ESP32-C3 le bouton BOOT est sur GPIO 9, donc GPIO 0 est libre et sûr).
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {4, 3, 1, 0};

#elif defined(TARGET_ESP32S2)
  // ESP32-S2 (Lolin S2 Mini) — Côté gauche, rangée extérieure (USB-C en bas), côté VBUS / GND :
  // 6 broches consécutives : VBUS, GND, 16, 18, 33, 35 (hors USB 19/20, PSRAM 26..32, LED 15, BOOT 0).
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {16, 18, 33, 35};

#elif defined(TARGET_ESP32S3)
  // ESP32-S3 (DevKitC-1) — Côté gauche / header J1 (USB en bas), côté 5V (J1-21) & GND (J1-22) :
  // 4 GPIOs adjacents sûrs (hors USB 19/20, Flash/PSRAM 26..37 et strapping 0/3/45/46).
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {4, 5, 6, 7};

#else
  // Fallback pour compilation hôte (tests unitaires natifs sans cible MCU)
  static constexpr uint8_t CHANNEL_PINS[MAX_CHANNELS] = {0, 1, 2, 3};
#endif
