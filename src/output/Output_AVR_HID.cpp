#include "output/Output_AVR_HID.h"

#include "config.h"

namespace {
inline int16_t axisAt(const ControlState& state, uint8_t index) {
    return (index < MAX_CHANNELS) ? state.axes[index] : AXIS_NEUTRAL;
}
} // namespace

Output_AVR_HID::Output_AVR_HID()
    : joystick_(
          JOYSTICK_DEFAULT_REPORT_ID,
          JOYSTICK_TYPE_GAMEPAD,
          AUX_BUTTON_COUNT,     // Nombre de boutons (canaux auxiliaires CH3+)
          0,                    // Pas de hat switch
          true,                 // Axe X  (CH1 : Direction)
          (MAX_CHANNELS > 1),   // Axe Y  (CH2 : Gaz)
          (MAX_CHANNELS > 2),   // Axe Z  (CH3 : Aux 1 proportionnel)
          (MAX_CHANNELS > 3),   // Axe Rx (CH4 : Aux 2 proportionnel)
          (MAX_CHANNELS > 4),   // Axe Ry (CH5 si MAX_CHANNELS > 4)
          (MAX_CHANNELS > 5),   // Axe Rz (CH6 si MAX_CHANNELS > 5)
          false,                // Rudder
          false,                // Throttle
          false,                // Accelerator
          false,                // Brake
          false                 // Steering
      ) {}

void Output_AVR_HID::begin() {
    joystick_.setXAxisRange(AXIS_MIN, AXIS_MAX);
    if (MAX_CHANNELS > 1) {
        joystick_.setYAxisRange(AXIS_MIN, AXIS_MAX);
    }
    if (MAX_CHANNELS > 2) {
        joystick_.setZAxisRange(AXIS_MIN, AXIS_MAX);
    }
    if (MAX_CHANNELS > 3) {
        joystick_.setRxAxisRange(AXIS_MIN, AXIS_MAX);
    }
    if (MAX_CHANNELS > 4) {
        joystick_.setRyAxisRange(AXIS_MIN, AXIS_MAX);
    }
    if (MAX_CHANNELS > 5) {
        joystick_.setRzAxisRange(AXIS_MIN, AXIS_MAX);
    }

    // initAutoSendState = false : un seul rapport HID envoyé par appel à sendState()
    joystick_.begin(false);
}

void Output_AVR_HID::send(const ControlState& state) {
    joystick_.setXAxis(axisAt(state, 0));

    if (MAX_CHANNELS > 1) {
        joystick_.setYAxis(axisAt(state, 1));
    }
    if (MAX_CHANNELS > 2) {
        joystick_.setZAxis(axisAt(state, 2));
    }
    if (MAX_CHANNELS > 3) {
        joystick_.setRxAxis(axisAt(state, 3));
    }
    if (MAX_CHANNELS > 4) {
        joystick_.setRyAxis(axisAt(state, 4));
    }
    if (MAX_CHANNELS > 5) {
        joystick_.setRzAxis(axisAt(state, 5));
    }

    for (uint8_t b = 0; b < AUX_BUTTON_COUNT; ++b) {
        const uint8_t chIdx = AUX_START_CHANNEL + b;
        joystick_.setButton(b, state.auxButtons[chIdx] ? 1 : 0);
    }

    joystick_.sendState();
}
