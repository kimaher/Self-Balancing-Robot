// Spin-up test: how fast the motors spin, and how quickly they get there.
//
// WHEELS OFF THE GROUND, battery charged. Each press of KEY1 runs both motors
// at a constant count for 1.4 s, then shows for each wheel:
//     top speed [rad/s] and spin-up time [ms]
// Let the wheels stop before the next press. The next press uses a higher count.
//
// How the spin-up time is found: a motor that reached top speed instantly
// would turn (top speed * time). A real one falls behind while speeding up, and
//     spin-up time = time - (angle turned / top speed)
//
// To use it, call spinup_test() in the kit's main.c straight after bsp_init().
// It never returns, so remove that call to get the balancing robot back.
#include "AllHeader.h"  // from the Yahboom kit

#define START_COUNTS     2300   // first level
#define STEP_COUNTS       300   // 2300, 2600, then 2300 again
#define MAX_COUNTS       2600

#define SPINUP_MS         800   // long enough to reach top speed
#define TOP_SPEED_MS      600   // then measure the top speed for this long

#define RADIANS_PER_COUNT (2.0f * 3.14159265f / 1320.0f)   // 11 lines * 4 * 30 gears

// Works out one wheel's results and writes them on one line of the screen.
static void show_wheel(char name, int spinup_counts, int top_speed_counts, int line)
{
    char text[24];

    // The right encoder counts backwards, so ignore the sign.
    float spinup_angle = abs(spinup_counts) * RADIANS_PER_COUNT;
    float top_speed_angle = abs(top_speed_counts) * RADIANS_PER_COUNT;

    float top_speed = top_speed_angle / (TOP_SPEED_MS / 1000.0f);   // [rad/s]
    float spinup_ms = 0.0f;
    if (top_speed > 0.0f)
    {
        spinup_ms = SPINUP_MS - 1000.0f * spinup_angle / top_speed;
    }

    sprintf(text, "%c %.1frad/s %.0fms", name, top_speed, spinup_ms);
    OLED_Draw_Line(text, line, false, true);
}

void spinup_test(void)
{
    char text[20];
    int counts = START_COUNTS;

    // The kit's 10 ms timer interrupt cuts delay_ms() short, so turn it off.
    // This also turns off the low battery alarm.
    TIM_Cmd(TIM6, DISABLE);

    Set_Pwm(0, 0);
    OLED_Draw_Line("KEY1 = run", 1, true, true);

    while (1)
    {
        while (!Key1_State(1))
        {
            delay_ms(20);   // ignores button bounce
        }

        // Read_Encoder returns the counts since the last read, then resets to 0.
        Read_Encoder(MOTOR_ID_ML);
        Read_Encoder(MOTOR_ID_MR);

        Set_Pwm(counts, counts);
        delay_ms(SPINUP_MS);
        int left_spinup = Read_Encoder(MOTOR_ID_ML);
        int right_spinup = Read_Encoder(MOTOR_ID_MR);

        delay_ms(TOP_SPEED_MS);
        int left_top_speed = Read_Encoder(MOTOR_ID_ML);
        int right_top_speed = Read_Encoder(MOTOR_ID_MR);
        Set_Pwm(0, 0);

        sprintf(text, "count %d", counts);
        OLED_Draw_Line(text, 1, true, false);
        show_wheel('L', left_spinup, left_top_speed, 2);
        show_wheel('R', right_spinup, right_top_speed, 3);

        counts = counts + STEP_COUNTS;
        if (counts > MAX_COUNTS)
        {
            counts = START_COUNTS;
        }
    }
}

// ---- Results, 2026-12-25 (wheels off the ground, 3 runs per level) ----------
//
//            LEFT                              RIGHT
// counts     top speed [rad/s]  spin-up [ms]   top speed [rad/s]  spin-up [ms]
// 1700        6.5   6.5   6.6    96  99 100     5.5   5.6   5.7    97  87  93
// 2000       13.5  13.4  13.6    77  76  77    12.1  12.3  12.3    74  72  74
// 2300       20.6  20.6  21.0    72  72  73    19.2  19.3  19.3    67  67  66
// 2600       28.1  28.3  28.2    71  72  71    26.1  26.2  26.3    67  66  67
//
// Average of both wheels at 2600 counts: 27.2 rad/s, 69 ms.
//
// Those runs used SPINUP_MS 400 and TOP_SPEED_MS 200. With 800 and 600, the top
// speed at 2600 was about 29.1 (left) and 27 (right), average 28: the wheels
// keep gaining a little speed after 400 ms. So the longer times are better for
// top speed, and the shorter ones for spin-up time.
//
// Straight-line fit of top speed: zero at 1434 counts (left), 1460 (right).
//
// What they mean:
// - Speed rises in a straight line from 0 at about 1440 counts, half of 2880.
//   So the motor acts as if it gets (2 * counts / 2880 - 1) of full voltage.
// - 69 ms is slow for such light wheels. Most of the effort goes into spinning up
//   the motors' own rotors, which turn 30 times faster than the wheels.
// - The right wheel is about 7% slower than the left.
//
// The first values they gave simulator/physics.py (since tuned to 0.515 and 27, so
// that the sim moves like the real robot):
//   stall_torque  = 0.47 * (2 * 2600 / 2880 - 1) = 0.38 N m per motor
//                   0.47 is a reseller's figure for this motor, not measured.
//   no_load_speed = 30 rad/s. The sim also subtracts a little friction, so this
//                   is set slightly high to end up at about the measured 28.
//   rotor_inertia = spin-up time * torque of both motors / top speed - wheel_inertia
//                 = 0.069 * (2 * 0.38) / 27.2 - 0.00005 = 0.0019 kg m^2
