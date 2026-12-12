#pragma once

#include <stdint.h>
#include "config.h"
#include "input/IInputReader.h"

/**
 * Driver d'entrée PWM non bloquant pour microcontrôleurs AVR (Arduino Nano ATmega328P
 * et Arduino Pro Micro ATmega32U4) basé sur les Pin Change Interrupts (PCINT).
 *
 * Utilise une lecture directe des registres de port dans l'ISR et des sections critiques
 * (SREG / noInterrupts()) pour protéger le transfert vers la boucle principale.
 */
class Input_AVR_ISR : public IInputReader {
public:
    explicit Input_AVR_ISR(const uint8_t pins[MAX_CHANNELS]);

    void begin() override;
    void read(RawChannels& out) override;

    // Point d'entrée appelé par les vecteurs ISR(PCINTx_vect)
    static void handlePcint(uint8_t pcintGroup);

private:
    struct ChannelIsrState {
        volatile uint8_t* portInputReg;
        uint8_t bitMask;
        uint8_t pcintGroup;
        bool configured;
        bool lastLevel;
        bool hasRise;
        uint32_t riseTimeUs;
        volatile uint16_t pulseUs;
        volatile bool newSample;
    };

    uint8_t pins_[MAX_CHANNELS];
    RawChannels cached_;

    static ChannelIsrState channels_[MAX_CHANNELS];
};
