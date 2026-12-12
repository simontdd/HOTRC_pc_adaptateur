#include "output/Output_Serial.h"

#include <Arduino.h>
#include "config.h"

void Output_Serial::begin() {
    Serial.begin(SERIAL_BAUDRATE);
}

void Output_Serial::send(const ControlState& state) {
    for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
        Serial.print(state.axes[i]);
        Serial.print(',');
    }
    Serial.print(state.failsafeActive ? 1 : 0);

    if (SERIAL_INCLUDE_RAW_US) {
        for (uint8_t i = 0; i < MAX_CHANNELS; ++i) {
            Serial.print(',');
            Serial.print(state.rawPulseUs[i]);
        }
    }
    Serial.println();
}
