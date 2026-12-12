#pragma once

#include "types.h"

/**
 * Couche 1 — Interface abstraite commune pour tous les drivers d'acquisition RC.
 *
 * Chaque implémentation matérielle (AVR PCINT, ESP32 RMT/ISR, etc.) doit fournir
 * une lecture 100 % non bloquante (jamais de pulseIn()).
 */
class IInputReader {
public:
    virtual ~IInputReader() = default;

    /**
     * Initialise les broches et les périphériques/interruptions matériels.
     */
    virtual void begin() = 0;

    /**
     * Copie de manière thread-safe / ISR-safe les dernières largeurs d'impulsion mesurées.
     */
    virtual void read(RawChannels& out) = 0;
};
