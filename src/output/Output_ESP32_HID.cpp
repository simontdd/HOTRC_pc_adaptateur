#include "output/Output_ESP32_HID.h"

#include <Arduino.h>

#if !defined(ARDUINO_USB_MODE)
  #error "Cette cible ESP32 ne dispose pas d'interface USB native."
#elif ARDUINO_USB_MODE == 1
  #error "Output_ESP32_HID requiert le mode USB-OTG TinyUSB (-D ARDUINO_USB_MODE=0 dans platformio.ini)."
#endif

#include <USB.h>
#include "config.h"

namespace {
inline int16_t axisAt(const ControlState& state, uint8_t index) {
    return (index < MAX_CHANNELS) ? state.axes[index] : AXIS_NEUTRAL;
}
} // namespace

int8_t Output_ESP32_HID::scaleAxisToInt8(int16_t value) {
    // Convertit [-32767, +32767] vers [-127, +127] avec arrondi symétrique
    const int32_t scaled = (static_cast<int32_t>(value) * 127L) / static_cast<int32_t>(AXIS_MAX);
    if (scaled > 127) {
        return 127;
    }
    if (scaled < -127) {
        return -127;
    }
    return static_cast<int8_t>(scaled);
}

void Output_ESP32_HID::begin() {
    // Enregistrer l'interface HID AVANT de démarrer la pile USB TinyUSB
    gamepad_.begin();
    USB.begin();
}

void Output_ESP32_HID::send(const ControlState& state) {
    const int8_t x = scaleAxisToInt8(axisAt(state, 0));
    const int8_t y = scaleAxisToInt8(axisAt(state, 1));
    const int8_t z = scaleAxisToInt8(axisAt(state, 2));
    const int8_t rz = scaleAxisToInt8(axisAt(state, 3));
    const int8_t rx = scaleAxisToInt8(axisAt(state, 4));
    const int8_t ry = scaleAxisToInt8(axisAt(state, 5));

    uint32_t buttons = 0;
    for (uint8_t ch = AUX_START_CHANNEL; ch < MAX_CHANNELS; ++ch) {
        const uint8_t bitIndex = ch - AUX_START_CHANNEL;
        if (bitIndex < 32 && state.auxButtons[ch]) {
            buttons |= (1UL << bitIndex);
        }
    }

    // Envoi atomique de tous les axes et boutons dans un seul rapport USB HID
    gamepad_.send(x, y, z, rz, rx, ry, HAT_CENTER, buttons);
}
