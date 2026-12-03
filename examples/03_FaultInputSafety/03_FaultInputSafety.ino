/**
 * MIT License
 *
 * @brief Use a software-observed active-low fault to latch a coast command.
 *
 * @file 03_FaultInputSafety.ino
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-06-22
 * @copyright Copyright (c) 2026 Little Man Builds
 *
 * Wiring (ESP32-S3 DevKitC-1):
 * GPIO 4 -> LPWM, GPIO 5 -> RPWM, GPIO 6 -> EN, and common GND.
 * GPIO 7 is the active-low software fault observer. For a low-current bench
 * test, connect GPIO 7 to GND with a pushbutton. This path requires pollFaults()
 * and responds on the application task's schedule. Observe the pins first
 * with the bridge disconnected. Use independent emergency inhibition for
 * powered operation.
 */

#include <ESP32_MCPWM.h>

// ---- Hardware and fault configuration ---- //

const int LPWM_PIN = 4;
const int RPWM_PIN = 5;
const int EN_PIN = 6;
const int FAULT_PIN = 7;

MotorMCPWMConfig hardware{LPWM_PIN, RPWM_PIN, EN_PIN, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
// This is a software observer configuration, not a hardware emergency stop.
MotorSafetyConfig safety;
Motor motor;
bool fault_reported = false;
bool drive_armed = false;
// Keep application recovery intent until the library reports a successful clear.
bool recovery_required = false;

// ---- Setup ---- //

void setup()
{
    Serial.begin(115200);

    safety.fault_gpio = FAULT_PIN;
    safety.fault_active_high = false;
    safety.oneshot = true;
    safety.fault_action = FaultAction::Coast;

    const MotorSetupResult setup_result = motor.setup(hardware, MotorBehaviorConfig{}, safety, MotorCaptureConfig{});
    if (!setup_result.ok())
    {
        Serial.println("Motor setup failed. Check the configured pins.");
        while (true)
            delay(1000);
    }

    const MotorOperationResult poll_result = motor.pollFaults();
    recovery_required = !poll_result.ok() || motor.hasFault();
    if (!poll_result.ok() && !motor.disableOutputs().ok())
        Serial.println("Initial fault containment failed. Use independent inhibition.");
    if (!recovery_required)
        Serial.println("Outputs idle. Send d for the first drive. Ground GPIO 7 to assert a fault.");
}

// ---- Main loop ---- //

void loop()
{
    // The GPIO ISR only records fault state; polling owns the bridge action.
    const MotorOperationResult poll_result = motor.pollFaults();
    if (!poll_result.ok() || motor.hasFault())
    {
        recovery_required = true;
        drive_armed = false;
        if (!poll_result.ok() && !motor.disableOutputs().ok())
            Serial.println("Fault containment failed. Use independent inhibition.");
    }

    if (recovery_required && !fault_reported)
    {
        Serial.println("Drive inhibited. Release GPIO 7, then send c to clear.");
        fault_reported = true;
    }

    if (Serial.available())
    {
        const int command = Serial.read();
        // Retry failed recovery; new drive still requires a separate command.
        if (command == 'c' && recovery_required)
        {
            const MotorOperationResult clear_result = motor.clearFault();
            if (clear_result.ok())
            {
                recovery_required = false;
                fault_reported = false;
                Serial.println("Cleared at zero output. Send d for a new drive command.");
            }
            else
                Serial.println("Recovery failed. Drive remains inhibited; send c to retry.");
        }
        else if (command == 'd' && !drive_armed)
        {
            if (recovery_required || motor.hasFault())
                Serial.println("Drive inhibited. Successful recovery is required first.");
            else
            {
                const MotorOperationResult drive_result = motor.drivePercent(30, Dir::CW);
                drive_armed = drive_result.ok();
                if (drive_armed)
                    Serial.println("New drive command accepted.");
                else
                {
                    recovery_required = true;
                    if (!motor.disableOutputs().ok())
                        Serial.println("Disable failed. Use independent inhibition.");
                    Serial.println("Drive failed. Send c for recovery before sending d again.");
                }
            }
        }
    }

    delay(10); // Polling and scheduler delays both contribute to response time.
}
