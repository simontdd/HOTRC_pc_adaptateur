#pragma once

#include "output/IOutputTransport.h"

/**
 * Driver de sortie Série (UART) pour le prototypage et le débogage (Arduino Nano, ESP32 classique).
 *
 * Format CSV par ligne (115200 bauds par défaut) :
 *   ch1,ch2,ch3,ch4,failsafe\n
 * Exemple :
 *   0,-16384,32767,-32767,0
 */
class Output_Serial : public IOutputTransport {
public:
    Output_Serial() = default;

    void begin() override;
    void send(const ControlState& state) override;
};
