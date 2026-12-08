#ifndef MOTOR_H
#define MOTOR_H

#include <stdint.h>

/* 2026-10-07 bench test: the original positive GPIO polarity drove both
 * wheels backwards. Logical positive PWM now means vehicle forward. */
#define LEFT_MOTOR_DIRECTION_SIGN (-1)
#define RIGHT_MOTOR_DIRECTION_SIGN (-1)

void motor_init_pwm(void);

void motor_run(int32_t duty1, int32_t duty2);

#endif /* MOTOR_H */
