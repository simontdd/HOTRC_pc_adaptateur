#pragma once

#include <Joystick.h>
#include "output/IOutputTransport.h"

/**
 * Driver de sortie USB HID Gamepad natif pour AVR ATmega32U4 (Arduino Pro Micro / Leonardo)
 * s'appuyant sur ArduinoJoystickLibrary (MHeironimus).
 *
 * Mapping par défaut (4 canaux) :
 *  - CH1 (Direction) -> Axe X  [-32767, +32767]
 *  - CH2 (Gaz)       -> Axe Y  [-32767, +32767]
 *  - CH3 (Aux 1)     -> Axe Z  [-32767, +32767] + Bouton 1
 *  - CH4 (Aux 2)     -> Axe Rx [-32767, +32767] + Bouton 2
 */
class Output_AVR_HID : public IOutputTransport {
public:
    Output_AVR_HID();

    void begin() override;
    void send(const ControlState& state) override;

private:
    static constexpr uint8_t AUX_BUTTON_COUNT =
        (MAX_CHANNELS > AUX_START_CHANNEL) ? (MAX_CHANNELS - AUX_START_CHANNEL) : 0;

    Joystick_ joystick_;
};
