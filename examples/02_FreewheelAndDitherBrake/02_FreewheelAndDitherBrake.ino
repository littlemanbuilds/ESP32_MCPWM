/**
 * MIT License
 *
 * @brief Compare Hi-Z coast, hard brake, and gentle dither brake.
 *
 * @file 02_FreewheelAndDitherBrake.ino
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-06-22
 * @copyright Copyright (c) 2026 Little Man Builds
 *
 * Wiring (ESP32-S3 DevKitC-1):
 * Observe GPIO 4 (LPWM), 5 (RPWM) and 6 (EN) with a logic analyser and
 * common ground. Leave the motor, bridge and external power disconnected.
 * This sequence shows electrical commands. A powered brake test needs
 * separate validation of the bridge, load and regenerated energy.
 */

#include <ESP32_MCPWM.h>

// ---- Hardware and behavior configuration ---- //

const int LPWM_PIN = 4;
const int RPWM_PIN = 5;
const int EN_PIN = 6;
const int DITHER_HZ = 100;
const int MIN_PHASE_US = 50;

MotorMCPWMConfig hardware{LPWM_PIN, RPWM_PIN, EN_PIN, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
// Start with explicit Hi-Z coast; softBrakeNow() supplies each demonstrated
// dither strength while this group owns timing and coast-phase behavior.
MotorBehaviorConfig behavior{FreewheelMode::HiZ, DITHER_HZ, 0, 0, MIN_PHASE_US, true};
Motor motor;

// ---- Helpers ---- //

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

void showDrive()
{
    requireSuccess(motor.drivePercent(60, Dir::CW));
    delay(2000);
}

// ---- Setup ---- //

void setup()
{
    Serial.begin(115200);
    const MotorSetupResult setup_result = motor.setup(hardware, behavior);

    if (!setup_result.ok())
    {
        Serial.println("Motor setup failed. Check the configured pins and timing.");
        while (true)
            delay(1000);
    }
}

// ---- Main loop ---- //

void loop()
{
    Serial.println("Hi-Z coast: EN goes low.");
    showDrive();
    requireSuccess(motor.applyFreewheel(FreewheelMode::HiZ));
    delay(2500);

    Serial.println("Hard brake: both bridge inputs are asserted.");
    showDrive();
    requireSuccess(motor.setHardBrake());
    delay(1000);
    requireSuccess(motor.coast());
    delay(1500);

    // Strength selects the brake share of each cycle. Minimum phase times
    // can limit the resulting share, especially near the two endpoints.
    Serial.println("Dither brake at about 8% of the phase cycle.");
    showDrive();
    requireSuccess(motor.softBrakeNow(static_cast<uint16_t>(motor.getMaxPwmInput() * 8 / 100)));
    delay(2500);

    Serial.println("Zero dither: Hi-Z coast with no scheduled brake phase.");
    requireSuccess(motor.softBrakeNow(0));
    delay(2500);
    requireSuccess(motor.disableOutputs());
    while (true)
        delay(1000);
}
