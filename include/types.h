#pragma once

#include <stdint.h>
#include "config.h"

// ============================================================================
// Structures de données partagées entre les 3 couches :
//   Input (Acquisition) -> Core (SignalProcessor) -> Output (Transport PC)
// ============================================================================

/**
 * Mesures brutes issues du driver d'entrée matériel (Couche 1).
 */
struct RawChannels {
    uint16_t pulseUs[MAX_CHANNELS] = {0};      // Dernière largeur d'impulsion mesurée (µs)
    uint32_t lastUpdateMs[MAX_CHANNELS] = {0}; // Horodatage millis() de la dernière mesure
    bool valid[MAX_CHANNELS] = {false};        // Indique qu'au moins une impulsion a été capturée
};

/**
 * Paramètres de calibration et de filtrage adaptatif indépendants par canal RC.
 */
struct ChannelCalibration {
    uint16_t minUs;        // Impulsion minimale globale (ex. 1000 µs — préserve le D/R radio)
    uint16_t centerUs;     // Impulsion au neutre / Trim (ex. 1500 µs)
    uint16_t maxUs;        // Impulsion maximale globale (ex. 2000 µs — préserve le D/R radio)
    uint16_t deadzoneUs;   // Demi-largeur de zone morte autour du neutre (µs)
    bool reverse;          // Inversion du sens du canal
    int16_t auxThreshold;  // Seuil normalisé [-32767, +32767] pour la sortie booléenne
    float alphaSlow;       // EMA lent au repos / faible variation (anti-jitter fort, ex. 0.08)
    float alphaFast;       // EMA rapide lors d'un mouvement franc (réactivité, ex. 0.65)
    float fastDeltaUs;     // Écart (µs) au-delà duquel le filtre passe à alphaFast (ex. 30.0)
    float hysteresisUs;    // Seuil d'hystérésis en sortie (µs) anti-tremblement (ex. 4.0)
};

/**
 * Calibration et filtrage par défaut (radio HotRC standard 1000–1500–2000 µs).
 * CH1 (Direction) et CH2 (Gaz) disposent de filtres adaptatifs indépendants.
 */
static constexpr ChannelCalibration DEFAULT_CALIBRATION[MAX_CHANNELS] = {
    // CH1 : Direction (Steering) — lissage fort au repos, très réactif en braquage
    {1000, 1500, 2000, 15, false, DEFAULT_AUX_THRESHOLD, 0.08f, 0.65f, 30.0f, 4.0f},
    // CH2 : Gaz / Frein (Throttle) — filtre indépendant optimisé pour la gâchette
    {1000, 1500, 2000, 20, false, DEFAULT_AUX_THRESHOLD, 0.14f, 0.75f, 25.0f, 3.0f},
    // CH3 : Auxiliaire 1 (interrupteur ou potentiomètre)
    {1000, 1500, 2000, 15, false, DEFAULT_AUX_THRESHOLD, 0.25f, 0.80f, 30.0f, 2.0f},
    // CH4 : Auxiliaire 2 (interrupteur ou potentiomètre)
    {1000, 1500, 2000, 15, false, DEFAULT_AUX_THRESHOLD, 0.25f, 0.80f, 30.0f, 2.0f}
};

/**
 * État normalisé prêt à être transmis vers le PC (Couche 3).
 */
struct ControlState {
    int16_t axes[MAX_CHANNELS] = {0};        // Axes proportionnels normalisés [-32767, +32767]
    bool auxButtons[MAX_CHANNELS] = {false}; // État booléen seuillé par canal (notamment CH3, CH4...)
    uint16_t rawPulseUs[MAX_CHANNELS] = {0}; // Dernière impulsion brute valide (µs) pour diagnostic/étalonnage
    bool failsafeActive = true;              // true si perte de signal > FAILSAFE_TIMEOUT_MS
};
