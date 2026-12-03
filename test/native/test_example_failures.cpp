/**
 * MIT License
 *
 * @file test_example_failures.cpp
 * @brief Exercise public demonstrations with deterministic hardware failures.
 *
 * @author Little Man Builds (Darren Osborne)
 * @date 2026-12-03
 * @copyright Copyright (c) 2026 Little Man Builds
 */

#include <Arduino.h>
#include <ESP32_MCPWM.h>
#include <iostream>

HostSerial Serial;

namespace
{
struct DemonstrationHalted {};
unsigned drive_intervals = 0;

void exampleDelay(unsigned long duration)
{
#if EXAMPLE_CASE == 3
    (void)duration;
#else
    if (duration == 1000)
        throw DemonstrationHalted{};
#if EXAMPLE_CASE == 1
    if (duration == 2000 && ++drive_intervals == 1)
        mock_hal::duty_results = {-1, ESP_OK, ESP_OK};
#elif EXAMPLE_CASE == 2
    if (duration == 2000 && ++drive_intervals == 2)
        mock_hal::duty_results = {-1, ESP_OK, ESP_OK};
#elif EXAMPLE_CASE == 4
    if (duration == 2500 && ++drive_intervals == 1)
        mock_hal::frequency_result = -1;
#endif
#endif
}
}

#define delay exampleDelay
#if EXAMPLE_CASE == 1
#include "../../examples/01_BasicMotorControl/01_BasicMotorControl.ino"
#elif EXAMPLE_CASE == 2
#include "../../examples/02_FreewheelAndDitherBrake/02_FreewheelAndDitherBrake.ino"
#elif EXAMPLE_CASE == 3
#include "../../examples/03_FaultInputSafety/03_FaultInputSafety.ino"
#elif EXAMPLE_CASE == 4
#include "../../examples/04_RuntimeFrequencyChange/04_RuntimeFrequencyChange.ino"
#elif EXAMPLE_CASE == 5
#include "../../examples/05_CaptureInput/05_CaptureInput.ino"
#elif EXAMPLE_CASE == 6
#include "../../examples/06_TwoMotors/06_TwoMotors.ino"
#endif
#undef delay

int main()
{
    mock_hal::reset();
    setup();
#if EXAMPLE_CASE == 3
    if (motor.status().enable_asserted || drive_armed || drive_intervals)
        return 1;
#elif EXAMPLE_CASE == 5
    mock_hal::micros_value = 100;
    mock_hal::invokeInterrupt(8);
    mock_hal::micros_value = 600;
    mock_hal::invokeInterrupt(8);
    mock_hal::critical_exit_hook = [] {
        mock_hal::micros_value = 1150;
        mock_hal::invokeInterrupt(8);
    };
    loop();
    if (Serial.unsigned_prints || drive_intervals)
        return 5;
    loop();
    loop();
    if (Serial.unsigned_prints != 1 || Serial.last_unsigned != 550)
        return 6;
#else
#if EXAMPLE_CASE == 6
    // Fail the second motor's fresh compare, just after the first motor writes.
    mock_hal::duty_hook = [] { mock_hal::duty_results = {-1, ESP_OK, ESP_OK}; };
#endif
    try
    {
        loop();
        return 2;
    }
    catch (const DemonstrationHalted &)
    {
#if EXAMPLE_CASE == 6
        if (left_motor.status().enable_asserted || right_motor.status().enable_asserted ||
            left_motor.status().mcpwm_running || right_motor.status().mcpwm_running || drive_intervals)
            return 3;
#else
        if (motor.status().enable_asserted || motor.status().mcpwm_running ||
            drive_intervals != (EXAMPLE_CASE == 2 ? 2U : 1U))
            return 4;
#endif
    }
#endif
    std::cout << "[PASS] Example " << EXAMPLE_CASE << " admission or failure path\n";
    return 0;
}
