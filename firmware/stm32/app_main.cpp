// Starts the 200 Hz control task under FreeRTOS. Call app_init() from the
// CubeMX main.c (USER CODE BEGIN 2), after the MX_*_Init() calls.
// All objects and the task stack are statically allocated.
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"

#include "../core/balance_controller.h"
#include "../core/config.h"
#include "board_config.h"
#include "stm32_hardware.h"

// Global so they can be watched in the debugger (Live Expressions).
ControllerTelemetry g_telemetry;
Stm32Hardware g_hardware;
BalanceController g_controller;

namespace {

static_assert(configTICK_RATE_HZ == 1000, "Set configTICK_RATE_HZ to 1000 in CubeMX");
constexpr uint32_t LOOP_PERIOD_MS = static_cast<uint32_t>(config::DT * 1000.0f + 0.5f);

constexpr uint32_t CONTROL_STACK_WORDS = 512;  // 2 KB
StackType_t g_controlStack[CONTROL_STACK_WORDS];
StaticTask_t g_controlTaskBuffer;

void controlTask(void* /*unused*/) {
    TickType_t lastWake = xTaskGetTickCount();

    for (;;) {
        // Absolute wake times, so execution time doesn't stretch the period.
        vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(LOOP_PERIOD_MS));

        g_controller.step(g_hardware);
        g_telemetry = g_controller.telemetry();

        // TODO: toggle a spare GPIO here to check the loop rate on a scope.
    }
}

}  // namespace

extern "C" void app_init(void) {
    if (!g_hardware.init()) {
        // TODO: blink an error pattern on an LED.
        return;
    }

    xTaskCreateStatic(controlTask, "control", CONTROL_STACK_WORDS, nullptr,
                      configMAX_PRIORITIES - 1, g_controlStack, &g_controlTaskBuffer);

    // TODO: low-priority task streaming g_telemetry over UART/Bluetooth.
    // Only the control task may call g_controller.step().
}
