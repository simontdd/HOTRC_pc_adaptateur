#pragma once

#include <stdint.h>
#include "config.h"
#include "types.h"

/**
 * Couche 2 — Traitement du signal RC (100 % portable, zéro dépendance matérielle).
 *
 * Responsabilités :
 *  - Rejet des impulsions aberrantes hors [PULSE_MIN_VALID_US, PULSE_MAX_VALID_US]
 *  - Filtrage passe-bas EMA pour lisser le jitter PWM (±4 µs)
 *  - Détection du failsafe si perte de signal > failsafeTimeoutMs
 *  - Calibration (min/centre/max), zone morte, inversion et normalisation vers int16_t / bool
 */
class SignalProcessor {
public:
    SignalProcessor(const ChannelCalibration calibration[MAX_CHANNELS],
                    float emaAlpha = EMA_ALPHA,
                    uint32_t failsafeTimeoutMs = FAILSAFE_TIMEOUT_MS,
                    bool requireAllChannels = FAILSAFE_REQUIRE_ALL_CHANNELS,
                    bool enableMedianFilter = ENABLE_MEDIAN_FILTER);

    /**
     * Réinitialise les filtres et l'état interne (repasse en failsafe jusqu'au prochain signal valide).
     */
    void reset();

    /**
     * Met à jour dynamiquement la calibration d'un canal.
     */
    void setChannelCalibration(uint8_t channel, const ChannelCalibration& cal);

    /**
     * Transforme les impulsions brutes en état de contrôle normalisé.
     *
     * @param raw   Dernières impulsions mesurées par le driver d'entrée.
     * @param nowMs Horodatage courant en millisecondes (fourni par l'appelant).
     * @param out   Structure de sortie remplie (axes, boutons, failsafe).
     */
    void process(const RawChannels& raw, uint32_t nowMs, ControlState& out);

private:
    static bool isValidPulse(uint16_t pulseUs);
    static float median3(float a, float b, float c);
    static float clampFloat(float v, float lo, float hi);
    static int16_t normalizePulse(float pulseUs, const ChannelCalibration& cal);

    ChannelCalibration calibration_[MAX_CHANNELS];
    float emaAlpha_;
    uint32_t failsafeTimeoutMs_;
    bool requireAllChannels_;
    bool enableMedianFilter_;

    float medianBuf_[MAX_CHANNELS][3];
    uint8_t medianIdx_[MAX_CHANNELS];
    float filteredUs_[MAX_CHANNELS];
    float stableUs_[MAX_CHANNELS];
    uint16_t lastRawValidUs_[MAX_CHANNELS];
    uint32_t lastSeenRawMs_[MAX_CHANNELS];
    uint32_t lastValidMs_[MAX_CHANNELS];
    bool hasSeenRaw_[MAX_CHANNELS];
    bool channelActive_[MAX_CHANNELS];
};
