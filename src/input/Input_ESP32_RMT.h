#pragma once

#include <stdint.h>
#include "config.h"
#include "input/IInputReader.h"

/**
 * Driver d'entrée PWM non bloquant pour la famille ESP32 (ESP32 classique, ESP32-S2, ESP32-S3).
 *
 * Implémentation par interruptions GPIO dédiées placées en IRAM (IRAM_ATTR) avec
 * horodatage matériel microseconde 64 bits (esp_timer_get_time) et sections critiques
 * portMUX_TYPE. Ce choix offre une compatibilité identique sur ESP32 / S2 / S3,
 * sur Arduino-ESP32 v2.x (IDF 4.4) comme v3.x (IDF 5.x), et supporte librement
 * plus de 4 canaux (contrairement au RMT RX limité à 4 canaux sur S2/S3).
 */
class Input_ESP32_RMT : public IInputReader {
public:
    explicit Input_ESP32_RMT(const uint8_t pins[MAX_CHANNELS]);

    void begin() override;
    void read(RawChannels& out) override;

private:
    struct ChannelIsrState {
        uint8_t pin;
        int64_t riseTimeUs;
        volatile uint16_t pulseUs;
        volatile bool newSample;
    };

    static void isrHandler(void* arg);

    uint8_t pins_[MAX_CHANNELS];
    ChannelIsrState channels_[MAX_CHANNELS];
    RawChannels cached_;
};
