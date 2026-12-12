#pragma once

#include "types.h"

/**
 * Couche 3 — Interface abstraite commune pour tous les drivers de transport vers le PC.
 *
 * Exemples d'implémentations :
 *  - Output_Serial       : UART CSV 115200 bauds (prototypage Nano / ESP32 classique)
 *  - Output_AVR_HID      : Gamepad USB HID natif sur ATmega32U4 (Pro Micro)
 *  - Output_ESP32_HID    : Gamepad USB HID natif sur ESP32-S2 / ESP32-S3
 *  - Output_ESP32_BLE_HID: Extension future en manette Bluetooth BLE HID sur ESP32 classique
 */
class IOutputTransport {
public:
    virtual ~IOutputTransport() = default;

    /**
     * Initialise le périphérique de sortie (port Série, pile USB HID, BLE, etc.).
     */
    virtual void begin() = 0;

    /**
     * Transmet l'état normalisé courant vers l'ordinateur hôte.
     */
    virtual void send(const ControlState& state) = 0;
};
