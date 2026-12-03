/**
 * MIT License
 *
 * @brief Change the drive PWM frequency and check whether it succeeded.
 *
 * @file 04_RuntimeFrequencyChange.ino
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-06-22
 * @copyright Copyright (c) 2026 Little Man Builds
 *
 * Wiring (ESP32-S3 DevKitC-1):
 * GPIO 4 -> LPWM, GPIO 5 -> RPWM, GPIO 6 -> EN, and common GND.
 * Reconfiguration first brings the bridge to a quiet zero-duty coast state.
 * Submit a new drive command after a successful change. This sketch uses the
 * legacy timer. The high-resolution option is fixed at 20 kHz.
 */

#include <ESP32_MCPWM.h>

// ---- Hardware configuration ---- //

const int LPWM_PIN = 4;
const int RPWM_PIN = 5;
const int EN_PIN = 6;

MotorMCPWMConfig hardware{LPWM_PIN, RPWM_PIN, EN_PIN, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
Motor motor;

// ---- Setup ---- //

void setup()
{
    Serial.begin(115200);
    hardware.pwm_freq_hz = 20000;
    const MotorSetupResult setup_result = motor.setup(hardware);

    if (!setup_result.ok())
    {
        Serial.println("Motor setup failed. Check the configured pins and frequency.");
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
    Serial.print("Configured PWM frequency: ");
    Serial.print(motor.status().pwm_frequency_hz);
    Serial.println(" Hz.");
    requireSuccess(motor.drivePercent(50, Dir::CW));
    delay(2500);

    requireSuccess(motor.reconfigureFrequency(25000));
    Serial.print("Configured PWM frequency after retune: ");
    Serial.print(motor.status().pwm_frequency_hz);
    Serial.println(" Hz. Sending fresh drive.");
    requireSuccess(motor.drivePercent(50, Dir::CW));
    delay(2500);

    requireSuccess(motor.coast());
    delay(1500);
    requireSuccess(motor.reconfigureFrequency(20000));
}
