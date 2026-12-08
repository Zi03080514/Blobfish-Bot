#ifndef ENCODER_H
#define ENCODER_H

#include <stdint.h>

#include "tim.h"

/* 编码器物理量配置。左右轮参数独立，单位分别为 m、count/rev。 */
#define LEFT_WHEEL_DIAMETER_M 0.068f
#define RIGHT_WHEEL_DIAMETER_M 0.068f

/* 2026-10-07: forward wheel rotation over 10 revolutions gave -8958 / -8978.
 * Counts/rev are positive magnitudes; encoder direction is in wheel_speed.h.
 * These are empirical averages, without an additional gearing/x4 multiplier. */
#define LEFT_COUNTS_PER_WHEEL_REV 895.8f
#define RIGHT_COUNTS_PER_WHEEL_REV 897.8f

typedef struct {
    TIM_HandleTypeDef *p_timer;
    volatile int32_t speed_pulses;
    float wheel_diameter_m;
    float counts_per_wheel_rev;
} encoder_t;

void encoder_init(encoder_t *p_encoder, TIM_HandleTypeDef *p_timer);
void encoder_set_wheel_parameters(encoder_t *p_encoder, float wheel_diameter_m,
                                  float counts_per_wheel_rev);
HAL_StatusTypeDef encoder_start(encoder_t *p_encoder);
void encoder_sample(encoder_t *p_encoder);
void encoder_sample_all(encoder_t *p_left, encoder_t *p_right);
int32_t encoder_get_speed(const encoder_t *p_encoder);

#endif /* ENCODER_H */
