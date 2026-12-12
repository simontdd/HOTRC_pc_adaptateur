#include "SignalProcessor.h"

SignalProcessor::SignalProcessor(const ChannelCalibration calibration[MAX_CHANNELS],
                                 float emaAlpha,
                                 uint32_t failsafeTimeoutMs,
                                 bool requireAllChannels,
                                 bool enableMedianFilter)
    : emaAlpha_(emaAlpha),
      failsafeTimeoutMs_(failsafeTimeoutMs),
      requireAllChannels_(requireAllChannels),
      enableMedianFilter_(enableMedianFilter) {
    if (emaAlpha_ < 0.01f) {
        emaAlpha_ = 0.01f;
    } else if (emaAlpha_ > 1.0f) {
        emaAlpha_ = 1.0f;
    }

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        calibration_[i] = calibration[i];
    }

    reset();
}

void SignalProcessor::reset() {
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        const float center = static_cast<float>(calibration_[i].centerUs);
        medianBuf_[i][0] = center;
        medianBuf_[i][1] = center;
        medianBuf_[i][2] = center;
        medianIdx_[i] = 0;
        filteredUs_[i] = center;
        stableUs_[i] = center;
        lastRawValidUs_[i] = 0;
        lastSeenRawMs_[i] = 0;
        lastValidMs_[i] = 0;
        hasSeenRaw_[i] = false;
        channelActive_[i] = false;
    }
}

void SignalProcessor::setChannelCalibration(uint8_t channel, const ChannelCalibration& cal) {
    if (channel < MAX_CHANNELS) {
        calibration_[channel] = cal;
    }
}

bool SignalProcessor::isValidPulse(uint16_t pulseUs) {
    return (pulseUs >= PULSE_MIN_VALID_US) && (pulseUs <= PULSE_MAX_VALID_US);
}

float SignalProcessor::median3(float a, float b, float c) {
    if (a > b) {
        const float t = a;
        a = b;
        b = t;
    }
    if (b > c) {
        const float t = b;
        b = c;
        c = t;
    }
    if (a > b) {
        b = a;
    }
    return b;
}

float SignalProcessor::clampFloat(float v, float lo, float hi) {
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

int16_t SignalProcessor::normalizePulse(float pulseUs, const ChannelCalibration& cal) {
    const float center = static_cast<float>(cal.centerUs);
    const float deadzone = static_cast<float>(cal.deadzoneUs);
    const float delta = pulseUs - center;
    const float absDelta = (delta < 0.0f) ? -delta : delta;

    float normalized = 0.0f;

    if (absDelta > deadzone) {
        if (delta > 0.0f) {
            const float span = static_cast<float>(cal.maxUs) - center - deadzone;
            normalized = (span > 1.0f) ? ((delta - deadzone) / span) : 1.0f;
        } else {
            const float span = center - static_cast<float>(cal.minUs) - deadzone;
            normalized = (span > 1.0f) ? ((delta + deadzone) / span) : -1.0f;
        }
    }

    if (normalized > 1.0f) {
        normalized = 1.0f;
    } else if (normalized < -1.0f) {
        normalized = -1.0f;
    }

    if (cal.reverse) {
        normalized = -normalized;
    }

    const float scaledF = normalized * static_cast<float>(AXIS_MAX);
    int32_t scaled = static_cast<int32_t>((scaledF >= 0.0f) ? (scaledF + 0.5f) : (scaledF - 0.5f));

    if (scaled > AXIS_MAX) {
        scaled = AXIS_MAX;
    } else if (scaled < AXIS_MIN) {
        scaled = AXIS_MIN;
    }

    return static_cast<int16_t>(scaled);
}

void SignalProcessor::process(const RawChannels& raw, uint32_t nowMs, ControlState& out) {
    uint8_t activeCount = 0;

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        const bool isNewSample =
            raw.valid[i] && (!hasSeenRaw_[i] || (raw.lastUpdateMs[i] != lastSeenRawMs_[i]));

        if (isNewSample) {
            hasSeenRaw_[i] = true;
            lastSeenRawMs_[i] = raw.lastUpdateMs[i];

            if (isValidPulse(raw.pulseUs[i])) {
                const float sampleUs = static_cast<float>(raw.pulseUs[i]);
                lastRawValidUs_[i] = raw.pulseUs[i];

                if (!channelActive_[i]) {
                    // Amorçage immédiat des filtres (médian, EMA adaptatif et hystérésis)
                    medianBuf_[i][0] = sampleUs;
                    medianBuf_[i][1] = sampleUs;
                    medianBuf_[i][2] = sampleUs;
                    medianIdx_[i] = 0;
                    filteredUs_[i] = sampleUs;
                    stableUs_[i] = sampleUs;
                } else {
                    float inputUs = sampleUs;
                    if (enableMedianFilter_) {
                        medianBuf_[i][medianIdx_[i]] = sampleUs;
                        medianIdx_[i] = static_cast<uint8_t>((medianIdx_[i] + 1U) % 3U);
                        inputUs = median3(medianBuf_[i][0], medianBuf_[i][1], medianBuf_[i][2]);
                    }

                    // Filtre EMA adaptatif par canal :
                    //  - faible écart (bruit HF)  -> alphaSlow (très stable)
                    //  - grand écart (mouvement)  -> alphaFast (très réactif)
                    const ChannelCalibration& cal = calibration_[i];
                    const float aSlow = (cal.alphaSlow > 0.0f) ? clampFloat(cal.alphaSlow, 0.01f, 1.0f) : emaAlpha_;
                    const float aFast = (cal.alphaFast >= aSlow) ? clampFloat(cal.alphaFast, aSlow, 1.0f) : aSlow;
                    const float fastDelta = (cal.fastDeltaUs > 1.0f) ? cal.fastDeltaUs : 30.0f;

                    float diff = inputUs - filteredUs_[i];
                    if (diff < 0.0f) {
                        diff = -diff;
                    }
                    // Rampe quadratique au-dessus d'un plancher de bruit (10 µs) :
                    // tout jitter <= 15 µs reste bloqué sur alphaSlow, tandis qu'un
                    // mouvement franc (> 40 µs) bascule instantanément sur alphaFast.
                    float blend = clampFloat((diff - 10.0f) / fastDelta, 0.0f, 1.0f);
                    blend = blend * blend;
                    const float dynamicAlpha = aSlow + (aFast - aSlow) * blend;

                    filteredUs_[i] = (dynamicAlpha * inputUs) + ((1.0f - dynamicAlpha) * filteredUs_[i]);

                    // Hystérésis de sortie par canal : supprime tout micro-tremblement résiduel
                    float outDiff = filteredUs_[i] - stableUs_[i];
                    if (outDiff < 0.0f) {
                        outDiff = -outDiff;
                    }
                    if (cal.hysteresisUs <= 0.0f || outDiff >= cal.hysteresisUs) {
                        stableUs_[i] = filteredUs_[i];
                    }
                }
                lastValidMs_[i] = raw.lastUpdateMs[i];
                channelActive_[i] = true;
            }
            // Les impulsions hors [PULSE_MIN_VALID_US, PULSE_MAX_VALID_US] sont ignorées :
            // lastValidMs_[i] n'est pas rafraîchi afin de laisser le failsafe se déclencher
            // si le signal reste corrompu.
        }

        if (channelActive_[i]) {
            const int32_t ageMs = static_cast<int32_t>(nowMs - lastValidMs_[i]);
            if (ageMs > static_cast<int32_t>(failsafeTimeoutMs_)) {
                channelActive_[i] = false;
            }
        }

        if (channelActive_[i]) {
            ++activeCount;
        }
    }

    const bool failsafe = requireAllChannels_
                              ? (activeCount < MAX_CHANNELS)
                              : (activeCount == 0);

    out.failsafeActive = failsafe;

    if (failsafe) {
        for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
            out.axes[i] = AXIS_NEUTRAL;
            out.auxButtons[i] = false;
            out.rawPulseUs[i] = 0;
        }
        return;
    }

    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        if (!channelActive_[i]) {
            out.axes[i] = AXIS_NEUTRAL;
            out.auxButtons[i] = false;
            out.rawPulseUs[i] = 0;
            continue;
        }

        out.rawPulseUs[i] = lastRawValidUs_[i];
        const int16_t axisVal = normalizePulse(stableUs_[i], calibration_[i]);
        out.axes[i] = axisVal;
        out.auxButtons[i] = (axisVal >= calibration_[i].auxThreshold);
    }
}
