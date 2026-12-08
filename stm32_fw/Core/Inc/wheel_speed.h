#ifndef WHEEL_SPEED_H
#define WHEEL_SPEED_H

#include <stdint.h>

#include "encoder.h"

#define WHEEL_SPEED_CONTROL_PERIOD_S 1.0f

/* 根据实际手动转轮时的符号修改为 1 或 -1。 */
#define LEFT_ENCODER_SIGN (-1)
#define RIGHT_ENCODER_SIGN (-1)

void wheel_speed_init(encoder_t *p_left_encoder, encoder_t *p_right_encoder);

void wheel_speed_set_target(int32_t left_target, int32_t right_target);
void wheel_speed_stop(void);
void wheel_speed_control10ms(void);

int32_t wheel_speed_get_left_target(void);
int32_t wheel_speed_get_right_target(void);
int32_t wheel_speed_get_left_actual(void);
int32_t wheel_speed_get_right_actual(void);
int32_t wheel_speed_get_left_pwm(void);
int32_t wheel_speed_get_right_pwm(void);

#endif /* WHEEL_SPEED_H */
