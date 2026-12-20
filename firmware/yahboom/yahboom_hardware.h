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
 
#ifdef __cplusplus
}
#endif
 
#endif
 