#pragma once
// ESP32-S3 capability values from the pinned SDK; host tests do not add targets.
#ifndef CONFIG_IDF_TARGET_ESP32S3
#define CONFIG_IDF_TARGET_ESP32S3 1
#endif
#define SOC_MCPWM_GROUPS 2
#define SOC_MCPWM_TIMERS_PER_GROUP 3
#define SOC_MCPWM_OPERATORS_PER_GROUP 3
#define SOC_MCPWM_GPIO_FAULTS_PER_GROUP 3
