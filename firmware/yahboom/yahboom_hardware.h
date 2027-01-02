// C entry points for running BalanceController on the Yahboom STM32 balance car.
// Called from Yahboom's C code (main.c and app_control.c).
#ifndef YAHBOOM_BALANCE_H
#define YAHBOOM_BALANCE_H
 
#ifdef __cplusplus
extern "C" {
#endif
 
// Call once in main(), after bsp_init() and before MPU6050_EXTI_Init().
void balance_init(void);
 
// Call from the MPU6050 data-ready interrupt (EXTI15_10_IRQHandler), 200 Hz.
void balance_tick(void);
 
// Call from the while(1) loop in main(), at least every 0.3 s. If the robot
// shakes for 4 s or sways for 8 s, it wiggles for 3.5 s to measure what is standing on
// it and uses the gains for that (see gain_tuner.h). The gains in config.h aren't used.
// Returns 0 while it is wiggling, otherwise 1.
// b: what the gains are for. shake: how much it shakes, above 2 is too much.
// sway: how far the wheels rolled in the last second [cm], above 1 is too much. It is
// updated once a second and stands still during the wiggle.
int tuner_poll(float* b, float* shake, float* sway);
 
#ifdef __cplusplus
}
#endif
 
#endif
 