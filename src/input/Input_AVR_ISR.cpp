#include "input/Input_AVR_ISR.h"

#include <Arduino.h>
#include <avr/interrupt.h>

Input_AVR_ISR::ChannelIsrState Input_AVR_ISR::channels_[MAX_CHANNELS] = {};

Input_AVR_ISR::Input_AVR_ISR(const uint8_t pins[MAX_CHANNELS]) {
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        pins_[i] = pins[i];
    }
}

void Input_AVR_ISR::begin() {
    const uint8_t oldSreg = SREG;
    cli();

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        const uint8_t pin = pins_[i];
        pinMode(pin, INPUT);

        ChannelIsrState& ch = channels_[i];
        ch.portInputReg = portInputRegister(digitalPinToPort(pin));
        ch.bitMask = digitalPinToBitMask(pin);
        ch.configured = false;
        ch.lastLevel = ((*ch.portInputReg & ch.bitMask) != 0);
        ch.hasRise = false;
        ch.riseTimeUs = 0;
        ch.pulseUs = 0;
        ch.newSample = false;

        volatile uint8_t* pcicr = digitalPinToPCICR(pin);
        volatile uint8_t* pcmsk = digitalPinToPCMSK(pin);

        if (pcicr != nullptr && pcmsk != nullptr) {
            const uint8_t group = digitalPinToPCICRbit(pin);
            ch.pcintGroup = group;
            ch.configured = true;

            *pcmsk |= static_cast<uint8_t>(1U << digitalPinToPCMSKbit(pin));
            PCIFR |= static_cast<uint8_t>(1U << group); // Acquitte un éventuel drapeau en attente
            *pcicr |= static_cast<uint8_t>(1U << group);
        }

        cached_.pulseUs[i] = 0;
        cached_.lastUpdateMs[i] = 0;
        cached_.valid[i] = false;
    }

    SREG = oldSreg;
}

void Input_AVR_ISR::handlePcint(uint8_t pcintGroup) {
    const uint32_t nowUs = micros();

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        ChannelIsrState& ch = channels_[i];
        if (!ch.configured || ch.pcintGroup != pcintGroup) {
            continue;
        }

        const bool currentLevel = ((*ch.portInputReg & ch.bitMask) != 0);
        if (currentLevel == ch.lastLevel) {
            continue;
        }
        ch.lastLevel = currentLevel;

        if (currentLevel) {
            // Front montant : début de l'impulsion PWM
            ch.riseTimeUs = nowUs;
            ch.hasRise = true;
        } else if (ch.hasRise) {
            // Front descendant : fin de l'impulsion, calcul de durée (sûr face au wrap 32 bits)
            ch.hasRise = false;
            const uint32_t widthUs = nowUs - ch.riseTimeUs;
            if (widthUs <= 65535UL) {
                ch.pulseUs = static_cast<uint16_t>(widthUs);
                ch.newSample = true;
            }
        }
    }
}

void Input_AVR_ISR::read(RawChannels& out) {
    const uint32_t nowMs = millis();

    uint16_t localPulse[MAX_CHANNELS];
    bool localNew[MAX_CHANNELS];

    // Section critique : copie atomique des données partagées avec les ISR
    const uint8_t oldSreg = SREG;
    noInterrupts();
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        localPulse[i] = channels_[i].pulseUs;
        localNew[i] = channels_[i].newSample;
        channels_[i].newSample = false;
    }
    SREG = oldSreg;

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        if (localNew[i]) {
            cached_.pulseUs[i] = localPulse[i];
            cached_.lastUpdateMs[i] = nowMs;
            cached_.valid[i] = true;
        }
    }

    out = cached_;
}

// ============================================================================
// Vecteurs d'interruption Pin Change (compatibles ATmega328P & ATmega32U4)
// ATmega32U4 ne dispose que de PCINT0_vect (PORTB) ; ATmega328P dispose des 3.
// ============================================================================

#if defined(PCINT0_vect)
ISR(PCINT0_vect) {
    Input_AVR_ISR::handlePcint(0);
}
#endif

#if defined(PCINT1_vect)
ISR(PCINT1_vect) {
    Input_AVR_ISR::handlePcint(1);
}
#endif

#if defined(PCINT2_vect)
ISR(PCINT2_vect) {
    Input_AVR_ISR::handlePcint(2);
}
#endif
