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
 
// Call from the while(1) loop in main(), at least every 0.3 s. Lets the robot find
// its own gains for whatever is standing on it (see gain_tuner.h) and uses them
// instead of the ones in config.h. Returns 1 once it has settled on them.
// b: its guess of b. shake: how much it shakes; above 3 is too much.
int tuner_poll(float* b, float* shake);
 
 
#ifdef __cplusplus
}
#endif
 
#endif
 