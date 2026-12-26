// Motor test: find the PWM count where the wheels start to turn.
//
// WHEELS OFF THE GROUND. Each press of KEY1 runs both motors at a constant
// count for 2 seconds and then stops. The next press uses a higher count.
// The OLED shows the count. The balance controller is not running.
//
// Full voltage is 2880 counts. Nothing is added to the count here, unlike
// yahboom_hardware.cpp, which adds PWM_DEADBAND.
//
// To use it, call motor_test() in the kit's main.c straight after bsp_init().
// It never returns, so remove that call to get the balancing robot back.
#include "AllHeader.h"  // from the Yahboom kit

#define START_COUNTS 1370   // first level
#define STEP_COUNTS    10   // added after each run (0 = repeat the same level)
#define MAX_COUNTS   2600   // after this it goes back to START_COUNTS
#define DIRECTION       1   // 1 = forward, -1 = backward

void motor_test(void)
{
    char text[20];
    int counts = START_COUNTS;

    // The kit's 10 ms timer interrupt calls delay_us(), which uses the same
    // hardware timer as delay_ms() and cuts it short. Nothing here needs that
    // interrupt, so turn it off. This also turns off the low battery alarm.
    TIM_Cmd(TIM6, DISABLE);

    Set_Pwm(0, 0);

    while (1)
    {
        sprintf(text, "next: %d", counts);
        OLED_Draw_Line("KEY1 = run", 1, true, false);
        OLED_Draw_Line(text, 2, false, true);

        while (!Key1_State(1))
        {
            delay_ms(20);   // ignores button bounce
        }

        sprintf(text, "RUNNING: %d", counts);
        OLED_Draw_Line(text, 1, true, true);

        Set_Pwm(DIRECTION * counts, DIRECTION * counts);   // left, right
        delay_ms(1000);     // delay_ms can't wait longer than 1864 ms,
        delay_ms(1000);     // so wait twice
        Set_Pwm(0, 0);

        counts = counts + STEP_COUNTS;
        if (counts > MAX_COUNTS)
        {
            counts = START_COUNTS;
        }
    }
}
