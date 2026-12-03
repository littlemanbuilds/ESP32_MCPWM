/**
 * MIT License
 *
 * @brief Drive one motor forward, coast, reverse, then disable its outputs.
 *
 * @file 01_BasicMotorControl.ino
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-06-22
 * @copyright Copyright (c) 2026 Little Man Builds
 *
 * Wiring (ESP32-S3 DevKitC-1 -> H-bridge logic input):
 * For the first run, observe GPIO 4 (LPWM), 5 (RPWM) and 6 (EN) with
 * a logic analyser and common ground. Leave the bridge and motor disconnected.
 * A powered setup requires a verified bridge truth table, defined inactive
 * input bias and an independent default-disable circuit.
 *
 * The sketch requests forward drive, coast, reverse drive and then disable.
 * Coast time is a display interval. Confirm mechanical standstill independently
 * before reversing a powered mechanism.
 */

#include <ESP32_MCPWM.h>

// ---- Hardware configuration ---- //

const int LPWM_PIN = 4;
const int RPWM_PIN = 5;
const int EN_PIN = 6;
const bool USE_FINE_DUTY = false; // Optional on ESP32-S3 with Arduino-ESP32 2.0.17 or 3.3.8.

// This group tells the driver which bridge pins and MCPWM resources it owns.
MotorMCPWMConfig hardware{LPWM_PIN, RPWM_PIN, EN_PIN, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
Motor motor;

// ---- Setup ---- //

void setup()
{
    Serial.begin(115200);
    if (USE_FINE_DUTY)
    {
        // A 20 kHz center-aligned waveform has 0.4 percentage-point physical
        // steps in this mode. The default logical drive range is still 1 to 1023.
        hardware.pwm_freq_hz = 20000;
        hardware.counter = MCPWM_UP_DOWN_COUNTER;
        hardware.pwm_resolution = MotorPwmResolution::CenterAligned20kHzHighResolution;
    }
    const MotorSetupResult setup_result = motor.setup(hardware);

    // Never command the bridge when its hardware setup did not complete.
    if (!setup_result.ok())
    {
        Serial.print("Motor setup failed. Error code ");
        Serial.println(static_cast<int>(setup_result.error));
        while (true)
            delay(1000);
    }
}

// End the demonstration before issuing any further output request.
void requireSuccess(MotorOperationResult operation)
{
    if (operation.ok())
        return;

    Serial.print("Operation failed. Error code ");
    Serial.println(static_cast<int>(operation.error));
    if (!motor.disableOutputs().ok())
        Serial.println("Disable failed. Use the independent hardware inhibit.");
    while (true)
        delay(1000);
}

// ---- Main loop ---- //

void loop()
{
    const float forward_duty = USE_FINE_DUTY ? 59.5f : 50.0f;
    Serial.print("Forward duty request: ");
    Serial.print(forward_duty);
    Serial.println("%.");
    // The timer selects a representable pulse width for this request.
    requireSuccess(motor.drivePercent(forward_duty, Dir::CW));
    delay(2000);

    Serial.println("Coast.");
    // Coast releases the bridge using the configured freewheel semantics.
    // Zero drive demand is not a stop command in v2, so choose this explicitly.
    requireSuccess(motor.coast());
    delay(2000);

    Serial.println("Reverse at 50%.");
    requireSuccess(motor.drivePercent(50, Dir::CCW));
    delay(2000);

    Serial.println("Disable outputs.");
    // Disable is the explicit containment/lifecycle action: it deasserts EN
    // when configured and stops MCPWM output generation.
    requireSuccess(motor.disableOutputs());

    while (true)
        delay(1000);
}
