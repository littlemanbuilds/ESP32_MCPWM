#include "trace.h"

#include <Arduino.h>
#include <ESP32_MCPWM.h>
#include <driver/gpio.h>
#include <driver/pcnt.h>
#include <esp_ota_ops.h>
#include <esp_timer.h>
#include <soc/gpio_reg.h>
#include <soc/mcpwm_reg.h>
#include <soc/soc.h>
#include <new>

namespace
{
constexpr gpio_num_t outputs[]{GPIO_NUM_15, GPIO_NUM_16, GPIO_NUM_17};
constexpr gpio_num_t inputs[]{GPIO_NUM_4, GPIO_NUM_6, GPIO_NUM_2};
constexpr gpio_num_t fault_pin = GPIO_NUM_7;  // Input with software-controlled internal pulls.
constexpr mcpwm_unit_t capture_unit = MCPWM_UNIT_1;
constexpr unsigned capacity = 96;

struct Edge
{
    uint32_t tick;
    unsigned channel;
    unsigned rising;
};

HBridgeMotor motor;
Edge edges[capacity];
portMUX_TYPE capture_lock = portMUX_INITIALIZER_UNLOCKED;
unsigned used = 0;
bool overflow = false;
bool recording = false;
uint32_t last_rise_us[2]{};
unsigned captured_route = 0;
bool ready = false;
unsigned next_id = 0;
unsigned pending_kind = 0;
bool recovery_pending = false;
bool resolution_campaign = false;
bool falling_witness = false;

bool IRAM_ATTR capture(mcpwm_unit_t, mcpwm_capture_channel_id_t channel, const cap_event_data_t *event, void *)
{
    const auto capture_channel = static_cast<unsigned>(channel);
    const unsigned rising = event->cap_edge == MCPWM_POS_EDGE;
    portENTER_CRITICAL_ISR(&capture_lock);
    if (recording)
    {
        const auto input_channel = capture_channel == 2 ? 2U : captured_route;
        if (used == capacity)
            overflow = true;
        else
            edges[used++] = {event->cap_value, input_channel, rising};
        if (rising && input_channel < 2)
            last_rise_us[input_channel] = static_cast<uint32_t>(esp_timer_get_time());
    }
    portEXIT_CRITICAL_ISR(&capture_lock);
    return false;
}

bool beginWindow()
{
    for (unsigned channel = 0; channel < 3; ++channel)
    {
        if (pcnt_counter_clear(static_cast<pcnt_unit_t>(channel)) != ESP_OK)
        {
            Serial.printf("FAIL counter_clear %u\n", channel);
            return false;
        }
    }
    if (falling_witness && pcnt_counter_clear(PCNT_UNIT_3) != ESP_OK)
        return false;
    portENTER_CRITICAL(&capture_lock);
    used = 0;
    overflow = false;
    last_rise_us[0] = last_rise_us[1] = 0;
    recording = true;
    portEXIT_CRITICAL(&capture_lock);
    return true;
}

bool endWindow(const char *name, unsigned id, uint32_t request_us = 0, uint32_t return_us = 0,
               int witness = -1)
{
    portENTER_CRITICAL(&capture_lock);
    recording = false;
    portEXIT_CRITICAL(&capture_lock);
    int16_t counts[3]{};
    int status[3]{};
    unsigned levels = 0;
    for (unsigned channel = 0; channel < 3; ++channel)
    {
        status[channel] = pcnt_get_counter_value(static_cast<pcnt_unit_t>(channel), &counts[channel]);
        levels |= static_cast<unsigned>(gpio_get_level(inputs[channel])) << channel;
    }
    int16_t falls = 0;
    const int fall_status = falling_witness ? pcnt_get_counter_value(PCNT_UNIT_3, &falls) : ESP_OK;
    char line[128]{};
    const int header_length = formatWindow(line, sizeof(line), name, id, used, static_cast<unsigned>(overflow),
                                           levels, request_us, return_us, counts, status);
    if (header_length < 0 || static_cast<unsigned>(header_length) >= sizeof(line))
    {
        Serial.println("FAIL window_format");
        return false;
    }
    Serial.println(line);
    for (unsigned i = 0; i < used; ++i)
    {
        const int edge_length = formatEdge(line, sizeof(line), edges[i].tick, edges[i].channel, edges[i].rising);
        if (edge_length < 0 || static_cast<unsigned>(edge_length) >= sizeof(line))
        {
            Serial.println("FAIL edge_format");
            return false;
        }
        Serial.println(line);
    }
    Serial.println("END");
    if (falling_witness)
        Serial.printf("FALLS %d %d\n", static_cast<int>(falls), fall_status);
    if (overflow || levels || status[0] || status[1] || status[2])
        return false;
    if (request_us != 0)
        return true;
    if (witness < 0)
        return used == 0 && counts[0] == 0 && counts[1] == 0 && counts[2] == 0;
    return used == 2 && counts[0] == (witness == 0) && counts[1] == (witness == 1) &&
           counts[2] == (witness == 2) && edges[0].channel == static_cast<unsigned>(witness) &&
           edges[1].channel == static_cast<unsigned>(witness) && edges[0].rising == 1 && edges[1].rising == 0;
}

bool operation(const char *name, MotorOperationResult result)
{
    if (result.ok())
        return true;
    Serial.printf("FAIL %s %d\n", name, static_cast<int>(result.error));
    return false;
}

bool setFaultPull(gpio_pull_mode_t mode)
{
    const esp_err_t result = gpio_set_pull_mode(fault_pin, mode);
    if (result != ESP_OK)
        Serial.printf("FAIL fault_pull %d\n", result);
    return result == ESP_OK;
}

bool selectPwmCapture(unsigned route)
{
    // A single both-edge hardware latch can lose the active rise when the
    // next falling edge arrives before the capture ISR services the first.
    // Give the active route two latches. The other input retains its own PCNT
    // witness, so any unexpected pulse still fails the scored window.
    const int levels = gpio_get_level(inputs[0]) | gpio_get_level(inputs[1]);
    const int rising = mcpwm_gpio_init(capture_unit, MCPWM_CAP_0, inputs[route]);
    const int falling = mcpwm_gpio_init(capture_unit, MCPWM_CAP_1, inputs[route]);
    portENTER_CRITICAL(&capture_lock);
    captured_route = route;
    portEXIT_CRITICAL(&capture_lock);
    Serial.printf("ROUTE %u %d %d %d\n", route, rising, falling, levels);
    return rising == ESP_OK && falling == ESP_OK && levels == 0;
}

bool transition(unsigned id, unsigned duty, unsigned kind, unsigned offset, unsigned route)
{
    if (!selectPwmCapture(route) || !beginWindow())
        return false;
    const Dir direction = route == 0 ? Dir::CW : Dir::CCW;
    if (!operation("drive", motor.drivePercent(static_cast<float>(duty), direction)))
    {
        (void)motor.stop();
        return false;
    }
    delayMicroseconds(450);
    portENTER_CRITICAL(&capture_lock);
    const uint32_t epoch = last_rise_us[route];
    portEXIT_CRITICAL(&capture_lock);
    if (epoch == 0)
    {
        (void)motor.stop();
        Serial.println("FAIL missing_active_epoch");
        return false;
    }
    while (static_cast<uint32_t>(micros()) - epoch < 75U + offset)
    {
    }

    const uint32_t request = static_cast<uint32_t>(micros());
    bool requested = false;
    if (kind == 0)
        requested = operation("coast", motor.coast());
    else if (kind == 1)
        requested = operation("stop", motor.stop());
    else
    {
        const bool pulled = setFaultPull(GPIO_PULLUP_ONLY);
        delayMicroseconds(4);
        const bool active = gpio_get_level(fault_pin) != 0 && motor.hasFault();
        if (!active)
            Serial.println("FAIL missing_fault_assertion");
        if (pulled && active)
            requested = operation("fault_poll", motor.pollFaults()) && motor.hasFault();
    }
    const uint32_t returned = static_cast<uint32_t>(micros());
    if (!requested)
    {
        (void)motor.stop();
        return false;
    }
    delayMicroseconds(300);
    if (!endWindow("shutdown", id, request, returned))
    {
        (void)motor.stop();
        Serial.println("FAIL shutdown_window");
        return false;
    }
    return true;
}

bool recover(unsigned id, unsigned kind)
{
    if (!beginWindow())
        return false;
    const uint32_t started = static_cast<uint32_t>(micros());
    bool recovered = false;
    if (kind == 0)
        recovered = operation("repeat_coast", motor.coast());
    else if (kind == 1)
        recovered = operation("repeat_stop", motor.stop()) && operation("start", motor.start());
    else
    {
        recovered = setFaultPull(GPIO_PULLDOWN_ONLY);
        delayMicroseconds(4);
        recovered = recovered && operation("clear_fault", motor.clearFault()) && !motor.hasFault();
    }
    const uint32_t completed = static_cast<uint32_t>(micros());
    delayMicroseconds(300);
    recovered = endWindow("recovery", id) && recovered;
    if (!recovered)
    {
        (void)motor.stop();
        Serial.println("FAIL recovery");
    }
    if (recovered && resolution_campaign)
        Serial.printf("RECOVERY_US %lu\n", static_cast<unsigned long>(completed - started));
    return recovered;
}

bool setupMotor(unsigned high = 0)
{
    MotorMCPWMConfig config{outputs[0], outputs[1], outputs[2], MCPWM_UNIT_0, MCPWM_TIMER_0,
                            MCPWM0A, MCPWM0B, 20000, 1023};
    config.counter = MCPWM_UP_DOWN_COUNTER;
#if ESP32_MCPWM_VERSION_MINOR >= 2
    config.pwm_resolution = high == 0 ? MotorPwmResolution::Legacy :
                                       MotorPwmResolution::CenterAligned20kHzHighResolution;
#else
    if (high != 0)
        return false;
#endif
    MotorBehaviorConfig behavior{};
    behavior.freewheel_mode = FreewheelMode::HiZ;
    MotorSafetyConfig safety{};
    safety.fault_gpio = fault_pin;
    safety.fault_action = FaultAction::Coast;
    const auto result = motor.setup(config, behavior, safety, MotorCaptureConfig{});
    Serial.printf("MOTOR %d %u\n", static_cast<int>(result.error), static_cast<unsigned>(result.software_fault_enabled));
    return result.ok() && result.software_fault_enabled;
}

bool selectResolution(unsigned high)
{
    next_id = 0;
    resolution_campaign = true;
    if (!beginWindow() || !setupMotor(high))
        return false;
    const uint32_t group = REG_READ(MCPWM_CLK_CFG_REG(0));
    const uint32_t timer = REG_READ(MCPWM_TIMER0_CFG0_REG(0));
    Serial.printf("TIMER %u %u %u %u\n",
                  static_cast<unsigned>(((group & MCPWM_CLK_PRESCALE_M) >> MCPWM_CLK_PRESCALE_S) + 1U),
                  static_cast<unsigned>((timer & MCPWM_TIMER0_PRESCALE_M) + 1U),
                  static_cast<unsigned>((timer & MCPWM_TIMER0_PERIOD_M) >> MCPWM_TIMER0_PERIOD_S),
                  static_cast<unsigned>(motor.readback().frequency_hz));
    delayMicroseconds(350);
    return endWindow("selected", high);
}

bool waveform(unsigned id, unsigned route, const unsigned *commands, unsigned size, bool separated = false)
{
    pcnt_config_t counter{};
    counter.pulse_gpio_num = inputs[route];
    counter.ctrl_gpio_num = PCNT_PIN_NOT_USED;
    counter.channel = PCNT_CHANNEL_0;
    counter.unit = PCNT_UNIT_3;
    counter.pos_mode = PCNT_COUNT_DIS;
    counter.neg_mode = PCNT_COUNT_INC;
    counter.counter_h_lim = 32767;
    if (!selectPwmCapture(route) || pcnt_unit_config(&counter) != ESP_OK ||
        pcnt_counter_resume(counter.unit) != ESP_OK)
        return false;
    falling_witness = true;
    if (!beginWindow())
    {
        falling_witness = false;
        return false;
    }
    const Dir direction = route == 0 ? Dir::CW : Dir::CCW;
    const uint32_t started = static_cast<uint32_t>(micros());
    bool applied = true;
    for (unsigned index = 0; index < size && applied; ++index)
    {
        const unsigned count = commands[index];
        applied = count == 0 ? operation("wave_coast", motor.coast()) :
                              operation("wave_drive", motor.drive(static_cast<int>(count), direction));
        if (size == 1)
            delayMicroseconds(separated ? 610 : 650);
        else
            // Around four cycles at each level, with varied update phase.
            delayMicroseconds(195U + 5U * (index % 4U));
    }
    bool aligned = !separated;
    if (separated && applied)
    {
        // Near full duty, cutting the first few microseconds of a HIGH pulse
        // can overwrite the preceding natural fall in the single fall latch.
        // Place the *fixture* coast request well inside the measured cycle.
        while (static_cast<uint32_t>(micros()) - started < 810U)
        {
            portENTER_CRITICAL(&capture_lock);
            const uint32_t rise = last_rise_us[route];
            portEXIT_CRITICAL(&capture_lock);
            const uint32_t now = static_cast<uint32_t>(micros());
            const uint32_t age = now - rise;
            if (rise != 0 && now - started >= 620U && age >= 20U && age <= 25U)
            {
                aligned = true;
                break;
            }
            delayMicroseconds(2);
        }
    }
    const uint32_t finishing = static_cast<uint32_t>(micros());
    const bool coasted = operation("wave_end", motor.coast());
    delayMicroseconds(120);
    const bool observed = endWindow("wave", id, started, finishing);
    falling_witness = false;
    return observed && applied && coasted && aligned;
}

bool isolateLifecycle(unsigned route, unsigned high)
{
    if (!selectPwmCapture(route) || !beginWindow())
        return false;
    const bool stopped = operation("lifecycle_stop", motor.stop());
    delayMicroseconds(120);
    const bool quiet_stop = endWindow("lifecycle_stop", route);
    if (!stopped || !beginWindow())
        return false;
    motor.~HBridgeMotor();
    const bool quiet_release = endWindow("lifecycle_release", route);
    if (!beginWindow())
    {
        new (&motor) HBridgeMotor();
        return false;
    }
    delayMicroseconds(250);
    const bool quiet_gap = endWindow("lifecycle_gap", route);
    new (&motor) HBridgeMotor();
    if (!beginWindow())
        return false;
    const bool acquired = setupMotor(high);
    delayMicroseconds(120);
    const bool quiet_setup = endWindow("lifecycle_acquire", route);
    return quiet_stop && quiet_release && quiet_gap && quiet_setup && acquired;
}

bool measureAdmission(unsigned id, unsigned route, unsigned duty, unsigned kind, unsigned predecessor,
                      unsigned offset, unsigned high)
{
    const gpio_num_t marker = GPIO_NUM_18;
    if (gpio_set_level(marker, 0) != ESP_OK || gpio_set_direction(marker, GPIO_MODE_OUTPUT) != ESP_OK ||
        !selectPwmCapture(route) || !beginWindow())
        return false;

    const Dir direction = route == 0 ? Dir::CW : Dir::CCW;
    const uint32_t started = static_cast<uint32_t>(micros());
    bool prepared = setupMotor(high);
    if (prepared && predecessor != 0)
    {
        prepared = operation("admission_predecessor", motor.drive(static_cast<int>(predecessor), direction));
        delayMicroseconds(160);
    }
    if (prepared)
    {
        switch (kind)
        {
        case 0:
            break;  // First request after setup.
        case 1:
            prepared = operation("admission_coast", motor.coast());
            break;
        case 2:
            prepared = operation("admission_stop", motor.stop()) && operation("admission_start", motor.start());
            break;
        case 3:
            prepared = setFaultPull(GPIO_PULLUP_ONLY);
            delayMicroseconds(10);
            prepared = prepared && motor.hasFault() && operation("admission_fault", motor.pollFaults());
            prepared = setFaultPull(GPIO_PULLDOWN_ONLY) && prepared;
            delayMicroseconds(10);
            prepared = prepared && operation("admission_clear", motor.clearFault());
            break;
        case 4:
            prepared = setupMotor(high);
            break;
        case 5:
            prepared = operation("admission_retune", motor.reconfigureFrequency(16000));
            break;
        }
    }
    delayMicroseconds(250U + offset);
    const bool marked = prepared && gpio_set_level(marker, 1) == ESP_OK;
    const bool applied = marked && (duty == 0 ? operation("admission_zero", motor.coast()) :
                                    operation("admission_drive", motor.drive(static_cast<int>(duty), direction)));
    const bool unmarked = gpio_set_level(marker, 0) == ESP_OK;
    delayMicroseconds(560);
    const uint32_t finishing = static_cast<uint32_t>(micros());
    const bool coasted = operation("admission_end", motor.coast());
    delayMicroseconds(120);
    const bool observed = endWindow("admission", id, started, finishing);
    return observed && applied && unmarked && coasted;
}

bool mixedTimers(unsigned centered, bool secondary_witness = false)
{
#if ESP32_MCPWM_VERSION_MINOR >= 2
    MotorMCPWMConfig high{outputs[0], outputs[1], -1, MCPWM_UNIT_0, MCPWM_TIMER_0, MCPWM0A, MCPWM0B};
    high.counter = MCPWM_UP_DOWN_COUNTER;
    high.pwm_resolution = MotorPwmResolution::CenterAligned20kHzHighResolution;
    MotorMCPWMConfig legacy{outputs[2], 18, -1, MCPWM_UNIT_0, MCPWM_TIMER_1, MCPWM1A, MCPWM1B};
    legacy.counter = centered == 0 ? MCPWM_UP_COUNTER : MCPWM_UP_DOWN_COUNTER;
    if (!selectPwmCapture(0) || !beginWindow())
        return false;
    {
        Motor sibling;
        const bool setup = motor.setup(high).ok() && sibling.setup(legacy).ok();
        delayMicroseconds(120);
        if (!endWindow("mixed_setup", centered) || !setup || !beginWindow())
            return false;
        const uint32_t started = static_cast<uint32_t>(micros());
        const bool drove_high = operation("mixed_high", motor.drive(609, Dir::CW));
        const bool drove_sibling = operation("mixed_legacy", sibling.drive(512, secondary_witness ? Dir::CCW : Dir::CW));
        delayMicroseconds(650);
        const uint32_t finishing = static_cast<uint32_t>(micros());
        const bool stopped_high = operation("mixed_stop_high", motor.stop());
        const bool stopped_sibling = operation("mixed_stop_legacy", sibling.stop());
        delayMicroseconds(120);
        if (!endWindow("mixed", centered, started, finishing) || !drove_high || !drove_sibling ||
            !stopped_high || !stopped_sibling || !beginWindow())
            return false;
        // The sibling releases its timer and pins while the witness is active.
    }
    delayMicroseconds(120);
    return endWindow("mixed_release", centered);
#else
    (void)centered;
    (void)secondary_witness;
    return false;
#endif
}
}

void setup()
{
    Serial.begin(115200);
    delay(350);
    const auto *app = esp_ota_get_app_description();
    Serial.print("IDENTITY ");
    for (const uint8_t byte : app->app_elf_sha256)
        Serial.printf("%02x", static_cast<unsigned>(byte));
    Serial.printf(" %lu\n", static_cast<unsigned long>(getApbFrequency()));
    ready = true;
    for (unsigned channel = 0; channel < 3; ++channel)
    {
        const auto output = outputs[channel];
        const auto input = inputs[channel];
        const int latch = gpio_set_level(output, 0);
        gpio_config_t output_config{};
        output_config.pin_bit_mask = UINT64_C(1) << static_cast<unsigned>(output);
        output_config.mode = GPIO_MODE_OUTPUT;
        const int output_mode = gpio_config(&output_config);
        gpio_config_t input_config{};
        input_config.pin_bit_mask = UINT64_C(1) << static_cast<unsigned>(input);
        input_config.mode = GPIO_MODE_INPUT;
        input_config.pull_down_en = GPIO_PULLDOWN_ENABLE;
        const int input_mode = gpio_config(&input_config);
        pcnt_config_t counter{};
        counter.pulse_gpio_num = input;
        counter.ctrl_gpio_num = PCNT_PIN_NOT_USED;
        counter.channel = PCNT_CHANNEL_0;
        counter.unit = static_cast<pcnt_unit_t>(channel);
        counter.pos_mode = PCNT_COUNT_INC;
        counter.neg_mode = PCNT_COUNT_DIS;
        counter.counter_h_lim = 32767;
        const int configured = pcnt_unit_config(&counter);
        const int resumed = configured == ESP_OK ? pcnt_counter_resume(counter.unit) : ESP_FAIL;
        const uint32_t direction_mask = REG_READ(GPIO_ENABLE_REG);
        const bool output_enabled = (direction_mask & (UINT32_C(1) << static_cast<unsigned>(output))) != 0;
        const bool input_enabled = (direction_mask & (UINT32_C(1) << static_cast<unsigned>(input))) != 0;
        const int level = gpio_get_level(input);
        Serial.printf("INIT %u %d %d %d %d %d %d %d %d %u %u\n",
                      channel, static_cast<int>(output), static_cast<int>(input), latch, output_mode,
                      input_mode, configured, resumed, level,
                      static_cast<unsigned>(output_enabled), static_cast<unsigned>(input_enabled));
        ready = ready && latch == ESP_OK && output_mode == ESP_OK && input_mode == ESP_OK &&
                configured == ESP_OK && resumed == ESP_OK && level == 0 && output_enabled && !input_enabled;
    }
    for (unsigned channel = 0; channel < 3; ++channel)
    {
        const auto id = static_cast<mcpwm_capture_channel_id_t>(channel);
        const auto signal = static_cast<mcpwm_io_signals_t>(MCPWM_CAP_0 + channel);
        const int routed = mcpwm_gpio_init(capture_unit, signal, inputs[channel == 2 ? 2 : 0]);
        mcpwm_capture_config_t config{};
        const unsigned polarity = channel == 0 ? MCPWM_POS_EDGE :
                                  channel == 1 ? MCPWM_NEG_EDGE : MCPWM_POS_EDGE | MCPWM_NEG_EDGE;
        config.cap_edge = static_cast<mcpwm_capture_on_edge_t>(polarity);
        config.cap_prescale = 1;
        config.capture_cb = capture;
        const int enabled = mcpwm_capture_enable_channel(capture_unit, id, &config);
        Serial.printf("CAPTURE %u %u %d %d\n", channel, polarity, routed, enabled);
        ready = ready && routed == ESP_OK && enabled == ESP_OK;
    }
    if (!ready)
    {
        Serial.println("FAIL init");
        return;
    }
    ready = beginWindow();
    if (!ready)
        return;
    delayMicroseconds(350);
    ready = endWindow("idle", 0);
    if (!ready)
    {
        Serial.println("FAIL idle");
        return;
    }
    for (unsigned channel = 0; channel < 3; ++channel)
    {
        ready = (channel == 2 || selectPwmCapture(channel)) && beginWindow();
        if (!ready)
            return;
        const int high = gpio_set_level(outputs[channel], 1);
        delayMicroseconds(40);
        const int low = gpio_set_level(outputs[channel], 0);
        delayMicroseconds(100);
        const bool quiet_after_witness = endWindow("witness", channel, 0, 0, static_cast<int>(channel));
        if (high != ESP_OK || low != ESP_OK || !quiet_after_witness)
        {
            Serial.printf("FAIL witness_gpio %u %d %d\n", channel, high, low);
            ready = false;
            return;
        }
    }
    ready = beginWindow() && setupMotor();
    if (!ready)
        return;
    delayMicroseconds(350);
    ready = endWindow("preflight", 0);
    Serial.println(ready ? "READY" : "FAIL setup");
}

void loop()
{
    if (!ready || !Serial.available())
    {
        delay(1);
        return;
    }
    char line[64]{};
    const auto size = Serial.readBytesUntil('\n', line, sizeof(line) - 1U);
    if (size == 0 || size == sizeof(line) - 1U)
    {
        ready = false;
        Serial.println("FAIL command_length");
        return;
    }
    if (recovery_pending)
    {
        ready = strcmp(line, "recover") == 0 && recover(next_id, pending_kind);
        if (ready)
        {
            recovery_pending = false;
            ++next_id;
            Serial.println("READY");
        }
        else
            Serial.println("FAIL recovery_command");
        return;
    }
    if (strcmp(line, "finish") == 0)
    {
        const bool started_window = beginWindow();
        const bool stopped = operation("final_stop", motor.stop()) && started_window;
        delayMicroseconds(350);
        const bool valid = stopped && endWindow("final", next_id);
        Serial.println(valid ? "DONE" : "FAIL final_stop");
        ready = false;
        return;
    }
    unsigned id = 0, duty = 0, kind = 0, offset = 0, route = 0;
    char trailing = 0;
    unsigned selected = 0;
    unsigned predecessor = 0;
    if (sscanf(line, "admit %u %u %u %u %u %u %u %c", &id, &route, &duty, &kind,
               &predecessor, &offset, &selected, &trailing) == 7 &&
        route <= 1 && duty <= 1023 && kind <= 5 && predecessor <= 1023 && offset < 50 && selected <= 1 &&
        (kind != 0 || predecessor == 0) && (kind != 5 || selected == 0))
    {
        ready = measureAdmission(id, route, duty, kind, predecessor, offset, selected);
        Serial.println(ready ? "READY" : "FAIL admission");
        return;
    }
    if (sscanf(line, "lifecycle %u %u %c", &route, &selected, &trailing) == 2 && route <= 1 && selected <= 1)
    {
        ready = isolateLifecycle(route, selected);
        Serial.println(ready ? "READY" : "FAIL lifecycle");
        return;
    }
    if (sscanf(line, "resolution %u %c", &selected, &trailing) == 1 && selected <= 1)
    {
        ready = selectResolution(selected);
        Serial.println(ready ? "READY" : "FAIL resolution");
        return;
    }
    if (sscanf(line, "wave %u %u %u %c", &id, &route, &duty, &trailing) == 3 && route <= 1 && duty <= 1023)
    {
        ready = waveform(id, route, &duty, 1);
        Serial.println(ready ? "READY" : "FAIL wave");
        return;
    }
    if (sscanf(line, "closure_wave %u %u %u %c", &id, &route, &duty, &trailing) == 3 &&
        route <= 1 && duty >= 982 && duty < 1023)
    {
        ready = waveform(id, route, &duty, 1, true);
        Serial.println(ready ? "READY" : "FAIL closure_wave");
        return;
    }
    if (sscanf(line, "sweep %u %u %c", &id, &route, &trailing) == 2 && route <= 1)
    {
        const unsigned commands[]{605, 609, 613, 617, 617, 612, 608, 612, 617};
        ready = waveform(id, route, commands, sizeof(commands) / sizeof(commands[0]));
        Serial.println(ready ? "READY" : "FAIL sweep");
        return;
    }
    const bool secondary_witness = sscanf(line, "mixed_witness %u %c", &selected, &trailing) == 1;
    if ((secondary_witness || sscanf(line, "mixed %u %c", &selected, &trailing) == 1) && selected <= 1)
    {
        const bool passed = mixedTimers(selected, secondary_witness);
        (void)motor.stop();
        ready = passed && selected == 0;
        Serial.println(passed ? (ready ? "READY" : "DONE") : "FAIL mixed");
        return;
    }
    const int parsed = sscanf(line, "%u %u %u %u %u %c", &id, &duty, &kind, &offset, &route, &trailing);
    if (parsed != 5 || id != next_id || (duty != 15 && duty != 40) || kind > 2 || offset >= 50 || route > 1)
    {
        ready = false;
        Serial.println("FAIL command");
        return;
    }
    ready = transition(id, duty, kind, offset, route);
    if (ready)
    {
        pending_kind = kind;
        recovery_pending = true;
        Serial.println("RECOVER");
    }
}
