#pragma once

#include <stdint.h>
#include <USBHIDGamepad.h>
#include "output/IOutputTransport.h"

/**
 * Driver de sortie USB HID Gamepad natif pour ESP32-S2 et ESP32-S3
 * s'appuyant sur la classe USBHIDGamepad du Core Arduino-ESP32 (TinyUSB).
 *
 * Mapping par défaut (4 canaux) :
 *  - CH1 (Direction) -> Axe X  [-127, +127] (mis à l'échelle depuis int16_t)
 *  - CH2 (Gaz)       -> Axe Y  [-127, +127]
 *  - CH3 (Aux 1)     -> Axe Z  [-127, +127] + Bouton 1 (bit 0)
 *  - CH4 (Aux 2)     -> Axe Rz [-127, +127] + Bouton 2 (bit 1)
 */
class Output_ESP32_HID : public IOutputTransport {
public:
    Output_ESP32_HID() = default;

    void begin() override;
    void send(const ControlState& state) override;

private:
    static int8_t scaleAxisToInt8(int16_t value);

    USBHIDGamepad gamepad_;
};
