// C entry points for running BalanceController on the Yahboom STM32 balance car, as
// FreeRTOS tasks. Used by main.c and the kit's app_control.c.
#ifndef YAHBOOM_BALANCE_H
#define YAHBOOM_BALANCE_H

#ifdef __cplusplus
extern "C" {
#endif

// Call once in main(), after bsp_init() and before the tasks are created.
void balance_init(void);

// The IMU interrupt (EXTI15_10_IRQHandler) calls this every 5 ms. It only wakes up
// control_task().
void balance_tick(void);

// Task: one control step for every IMU signal. Must be the most important task.
void control_task(void* unused);

// Task: if the robot shakes or sways for too long, it makes the robot wiggle to measure
// what is standing on it, and gives the controller the gains for that (gain_tuner.h).
void tuner_task(void* unused);

// For the screen. Returns 0 while the robot is wiggling, otherwise 1.
// b: what the gains are for. shake: how much it shakes. sway: how far the wheels rolled
// in the last second [cm], stands still during the wiggle.
int tuner_status(float* b, float* shake, float* sway);

void motors_off(void);

#ifdef __cplusplus
}
#endif

#endif
