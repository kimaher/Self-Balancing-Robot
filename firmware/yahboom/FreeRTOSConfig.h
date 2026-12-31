// FreeRTOS settings for the Yahboom board (STM32F103RC, 72 MHz).
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif
void rtos_failed(void);  // turns the motors off and stops everything (main.c)
#ifdef __cplusplus
}
#endif

// ---- Scheduler ----
#define configCPU_CLOCK_HZ                      72000000
#define configTICK_RATE_HZ                      1000  // vTaskDelay() counts in ms
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS
#define configUSE_PREEMPTION                    1     // a more important task takes over at once
#define configUSE_TIME_SLICING                  0     // every task has its own priority
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1
#define configMAX_PRIORITIES                    5
#define configMINIMAL_STACK_SIZE                128   // the idle task's stack [4 bytes each]
#define configMAX_TASK_NAME_LEN                 8
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0

// ---- Memory: everything is static, so the linker already knows how much RAM it takes ----
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        0
#define configKERNEL_PROVIDED_STATIC_MEMORY     1

// ---- Interrupts ----
// Smaller number = more important, 0 to 15. Interrupts with priority 0 are never held
// back by FreeRTOS, but must not call it. The IMU interrupt calls it and has priority 2.
#define configPRIO_BITS                         4
#define configKERNEL_INTERRUPT_PRIORITY         (15 << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY    (1 << (8 - configPRIO_BITS))

// FreeRTOS's handlers under the names in the interrupt table. The empty ones in the
// kit's stm32f10x_it.c must not be in the build.
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

// ---- Finding mistakes ----
#define configCHECK_FOR_STACK_OVERFLOW          2
#define configASSERT(ok)                        do { if (!(ok)) { rtos_failed(); } } while (0)

// ---- Only the functions that are used ----
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1

#endif
