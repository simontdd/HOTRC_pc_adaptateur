#include "input/Input_ESP32_RMT.h"

#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>

namespace {
// Spinlock FreeRTOS partagé entre l'ISR et la boucle principale (sûr en dual-core)
portMUX_TYPE g_inputMux = portMUX_INITIALIZER_UNLOCKED;
} // namespace

Input_ESP32_RMT::Input_ESP32_RMT(const uint8_t pins[MAX_CHANNELS]) {
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        pins_[i] = pins[i];
        channels_[i] = {pins[i], 0, 0, false};
    }
}

void Input_ESP32_RMT::begin() {
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        channels_[i].pin = pins_[i];
        channels_[i].riseTimeUs = 0;
        channels_[i].pulseUs = 0;
        channels_[i].newSample = false;

        cached_.pulseUs[i] = 0;
        cached_.lastUpdateMs[i] = 0;
        cached_.valid[i] = false;

        // Pull-down interne pour éviter les parasites sur les canaux non branchés
        pinMode(pins_[i], INPUT_PULLDOWN);
        attachInterruptArg(pins_[i], isrHandler, &channels_[i], CHANGE);
    }
}

void IRAM_ATTR Input_ESP32_RMT::isrHandler(void* arg) {
    auto* ch = static_cast<ChannelIsrState*>(arg);
    const int64_t nowUs = esp_timer_get_time();

    // Lecture matérielle directe IRAM-safe (évite digitalRead() en flash pendant une ISR)
    if (gpio_get_level(static_cast<gpio_num_t>(ch->pin)) != 0) {
        // Front montant
        ch->riseTimeUs = nowUs;
    } else if (ch->riseTimeUs > 0) {
        // Front descendant
        const int64_t widthUs = nowUs - ch->riseTimeUs;
        ch->riseTimeUs = 0;
        if (widthUs > 0 && widthUs <= 65535) {
            portENTER_CRITICAL_ISR(&g_inputMux);
            ch->pulseUs = static_cast<uint16_t>(widthUs);
            ch->newSample = true;
            portEXIT_CRITICAL_ISR(&g_inputMux);
        }
    }
}

void Input_ESP32_RMT::read(RawChannels& out) {
    const uint32_t nowMs = millis();

    uint16_t localPulse[MAX_CHANNELS];
    bool localNew[MAX_CHANNELS];

    // Section critique portMUX (protège contre l'ISR, y compris sur l'autre cœur)
    portENTER_CRITICAL(&g_inputMux);
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        localPulse[i] = channels_[i].pulseUs;
        localNew[i] = channels_[i].newSample;
        channels_[i].newSample = false;
    }
    portEXIT_CRITICAL(&g_inputMux);

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        if (localNew[i]) {
            cached_.pulseUs[i] = localPulse[i];
            cached_.lastUpdateMs[i] = nowMs;
            cached_.valid[i] = true;
        }
    }

    out = cached_;
}
