// Replaces the kit's USER/main.c. Sets up the board and starts four FreeRTOS tasks:
//
//   task      priority   runs                       what it does
//   control   4 (most)   every 5 ms, woken by IMU   balances (yahboom_hardware.cpp)
//   tuner     3          when a sample arrives      finds the gains (yahboom_hardware.cpp)
//   monitor   2          every 10 ms                battery, LED, buzzer, ultrasonic
//   display   1 (least)  every 100 ms               KEY1, OLED, Bluetooth
//
// A task runs until it waits for something or a more important one is ready.
#include "AllHeader.h"  // from the Yahboom kit
#include "yahboom_hardware.h"

#include "FreeRTOS.h"
#include "task.h"

// ---- Variables that the kit's other files expect to find in main.c ----
uint8_t GET_Angle_Way = 2;
float Angle_Balance, Gyro_Balance, Gyro_Turn;
int Motor_Left, Motor_Right;
int Temperature;
float Acceleration_Z;
int Mid_Angle = 1;
float Move_X, Move_Z;
u8 Stop_Flag = 1;  // 1 until KEY1 is pressed, then 0

extern u8 newLineReceived;  // app_bluetooth.c: a whole message has arrived
extern u16 led_count;       // bsp_timer.c: cotrol_led() counts its 10 ms steps with it

// ---- Memory for the tasks ----
#define CONTROL_STACK 256  // [4 bytes each]
#define TUNER_STACK   256
#define MONITOR_STACK 192
#define DISPLAY_STACK 512  // snprintf needs a lot

static StackType_t control_stack[CONTROL_STACK];
static StackType_t tuner_stack[TUNER_STACK];
static StackType_t monitor_stack[MONITOR_STACK];
static StackType_t display_stack[DISPLAY_STACK];
static StaticTask_t control_memory, tuner_memory, monitor_memory, display_memory;

// Does what the kit's TIM6 interrupt did every 10 ms.
static void monitor_task(void* unused)
{
    float voltage_sum = 0.0f;
    int voltage_count = 0;
    int step = 0;
    TickType_t last_wake = xTaskGetTickCount();
    (void)unused;

    while (1)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));

        Get_Distane();  // ultrasonic sensor, only used in the Bluetooth report

        // A new average of 50 readings every 1.5 s.
        step++;
        if (step == 3)
        {
            step = 0;
            voltage_sum += Get_Battery_Volotage();
            voltage_count++;
            if (voltage_count == 50)
            {
                battery = voltage_sum / 50;
                voltage_sum = 0.0f;
                voltage_count = 0;
                power_decect();  // sets or clears the low battery alarm
            }
        }

        led_count++;
        cotrol_led();  // blinks the LED, or beeps when the battery is low
    }
}

static void show_tuner(void)
{
    char text[32];  // 18 characters fit on the screen
    float b, shake, sway;
    int settled = tuner_status(&b, &shake, &sway);

    snprintf(text, sizeof(text), "b=%d s=%.1f %s  ", (int)b, shake, settled ? "ok" : "..");
    OLED_Draw_Line(text, 2, false, false);
    snprintf(text, sizeof(text), "sway=%.1f cm  ", sway);
    OLED_Draw_Line(text, 3, false, true);
}

static void display_task(void* unused)
{
    (void)unused;

    OLED_Draw_Line("put down key start!", 1, true, true);
    while (!Key1_State(1))
    {
        vTaskDelay(pdMS_TO_TICKS(20));  // ignores button bounce
    }
    Stop_Flag = 0;
    OLED_Draw_Line("start control!", 1, true, true);

    while (1)
    {
        if (newLineReceived)
        {
            ProtocolCpyData();
            Protocol();
        }
        SendAutoUp();  // only sends if the app asked for it
        show_tuner();
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

int main(void)
{
    bsp_init();

    // monitor_task() does this timer's work now.
    TIM_Cmd(TIM6, DISABLE);
    TIM_ITConfig(TIM6, TIM_IT_Update, DISABLE);

    // FreeRTOS needs all 4 priority bits to decide which interrupt can pause which. Must
    // come before MPU6050_EXTI_Init(), which control_task() calls.
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    balance_init();

    xTaskCreateStatic(control_task, "control", CONTROL_STACK, NULL, 4, control_stack, &control_memory);
    xTaskCreateStatic(tuner_task, "tuner", TUNER_STACK, NULL, 3, tuner_stack, &tuner_memory);
    xTaskCreateStatic(monitor_task, "monitor", MONITOR_STACK, NULL, 2, monitor_stack, &monitor_memory);
    xTaskCreateStatic(display_task, "display", DISPLAY_STACK, NULL, 1, display_stack, &display_memory);

    vTaskStartScheduler();  // never returns
    rtos_failed();
}

// ---- When something is wrong with the RTOS ----

void rtos_failed(void)
{
    taskDISABLE_INTERRUPTS();
    motors_off();
    LED = 1;  // stays on instead of blinking
    while (1)
    {
    }
}

// FreeRTOS calls this when a task used more stack than it has.
void vApplicationStackOverflowHook(TaskHandle_t task, char* name)
{
    (void)task;
    (void)name;  // look at this in the debugger
    rtos_failed();
}
