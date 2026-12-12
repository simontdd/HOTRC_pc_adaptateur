#include <Arduino.h>

#include "config.h"
#include "types.h"
#include "core/SignalProcessor.h"
#include "input/IInputReader.h"
#include "output/IOutputTransport.h"

// ============================================================================
// Sélection des drivers matériels uniquement via la cible PlatformIO
// (build_flags + build_src_filter dans platformio.ini)
// ============================================================================

#if defined(TARGET_NANO)
  #include "input/Input_AVR_ISR.h"
  #include "output/Output_Serial.h"
  using ActiveInputDriver = Input_AVR_ISR;
  using ActiveOutputDriver = Output_Serial;

#elif defined(TARGET_PROMICRO)
  #include "input/Input_AVR_ISR.h"
  #include "output/Output_AVR_HID.h"
  using ActiveInputDriver = Input_AVR_ISR;
  using ActiveOutputDriver = Output_AVR_HID;

#elif defined(TARGET_ESP32) || defined(TARGET_ESP32C3)
  #include "input/Input_ESP32_RMT.h"
  #include "output/Output_Serial.h"
  using ActiveInputDriver = Input_ESP32_RMT;
  using ActiveOutputDriver = Output_Serial;

#elif defined(TARGET_ESP32S2) || defined(TARGET_ESP32S3)
  #include "input/Input_ESP32_RMT.h"
  #include "output/Output_ESP32_HID.h"
  using ActiveInputDriver = Input_ESP32_RMT;
  using ActiveOutputDriver = Output_ESP32_HID;

#else
  #error "Cible non reconnue ! Cartes supportees : TARGET_NANO, TARGET_PROMICRO, TARGET_ESP32, TARGET_ESP32C3, TARGET_ESP32S2, TARGET_ESP32S3."
#endif

// ============================================================================
// Instanciation des 3 couches découplées
// ============================================================================

namespace {
ActiveInputDriver g_inputDriver(CHANNEL_PINS);
ActiveOutputDriver g_outputDriver;

IInputReader& g_input = g_inputDriver;
IOutputTransport& g_output = g_outputDriver;
SignalProcessor g_processor(DEFAULT_CALIBRATION, EMA_ALPHA, FAILSAFE_TIMEOUT_MS,
                            FAILSAFE_REQUIRE_ALL_CHANNELS);

RawChannels g_rawChannels;
ControlState g_controlState;
uint32_t g_lastOutputUs = 0;
} // namespace

// ============================================================================
// Boucle principale unique, identique pour toutes les cartes
// ============================================================================

void setup() {
    g_input.begin();
    g_output.begin();
    g_lastOutputUs = micros();
}

void loop() {
    // 1. Acquisition non bloquante des largeurs d'impulsion PWM
    g_input.read(g_rawChannels);

    // 2. Traitement métier 100 % portable (rejet aberrant, EMA, calibration, failsafe)
    const uint32_t nowMs = millis();
    g_processor.process(g_rawChannels, nowMs, g_controlState);

    // 3. Envoi cadencé vers le PC (OUTPUT_RATE_HZ exact, sans dérive cumulative)
    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = static_cast<uint32_t>(nowUs - g_lastOutputUs);
    if (elapsedUs >= OUTPUT_INTERVAL_US) {
        g_lastOutputUs = (elapsedUs >= (2UL * OUTPUT_INTERVAL_US))
                             ? nowUs
                             : (g_lastOutputUs + OUTPUT_INTERVAL_US);
        g_output.send(g_controlState);
    }
}
