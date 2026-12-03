/**
 * MIT License
 *
 * @brief Drive two motors forward, reverse, and turn in place.
 *
 * @file 06_TwoMotors.ino
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-06-22
 * @copyright Copyright (c) 2026 Little Man Builds
 *
 * Wiring (ESP32-S3 DevKitC-1):
 * Left bridge: GPIO 4 -> LPWM, GPIO 5 -> RPWM, GPIO 6 -> EN.
 * Right bridge: GPIO 9 -> LPWM, GPIO 10 -> RPWM, GPIO 11 -> EN.
 * Connect the ESP32 and both bridge logic grounds together.
 */

#include <ESP32_MCPWM.h>

// ---- Motor configuration ---- //

// Each Motor instance owns one MCPWM timer and one bridge. The application is
// the single command owner for both instances in this sketch.
MotorMCPWMConfig left_hardware{4, 5, 6, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
MotorMCPWMConfig right_hardware{9, 10, 11, MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM1A, MCPWM1B};
Motor left_motor;
Motor right_motor;

const Dir LEFT_FORWARD = Dir::CW;
const Dir RIGHT_FORWARD = Dir::CW;

// ---- Helpers ---- //

void stopDemonstration()
{
    const bool left_stopped = !left_motor.isSetupComplete() || left_motor.disableOutputs().ok();
    const bool right_stopped = !right_motor.isSetupComplete() || right_motor.disableOutputs().ok();
    if (!left_stopped || !right_stopped)
        Serial.println("Disable failed. Use the independent hardware inhibit.");
    while (true)
        delay(1000);
}

void driveBoth(float percent, Dir left, Dir right)
{
    // Do not admit the second drive if the first fails.
    if (!left_motor.drivePercent(percent, left).ok() || !right_motor.drivePercent(percent, right).ok())
    {
        Serial.println("Drive failed. Stopping both instances.");
        stopDemonstration();
    }
}

void coastBoth()
{
    const MotorOperationResult left_result = left_motor.coast();
    const MotorOperationResult right_result = right_motor.coast();
    if (!left_result.ok() || !right_result.ok())
    {
        Serial.println("Coast failed. Stopping both instances.");
        stopDemonstration();
    }
    delay(1000);
}

// ---- Setup ---- //

void setup()
{
    Serial.begin(115200);
    // Configure both timers in the shared group before sending either drive.
    if (!left_motor.setup(left_hardware).ok() || !right_motor.setup(right_hardware).ok())
    {
        Serial.println("Setup failed. Check both pin and timer configurations.");
        stopDemonstration();
    }
}

// ---- Main loop ---- //

void loop()
{
    Serial.println("Forward.");
    driveBoth(50, LEFT_FORWARD, RIGHT_FORWARD);
    delay(2000);
    coastBoth();

    Serial.println("Reverse.");
    driveBoth(50, IMotorDriver::changeDir(LEFT_FORWARD), IMotorDriver::changeDir(RIGHT_FORWARD));
    delay(2000);
    coastBoth();

    Serial.println("Turn left in place.");
    driveBoth(40, IMotorDriver::changeDir(LEFT_FORWARD), RIGHT_FORWARD);
    delay(1500);
    coastBoth();
}
