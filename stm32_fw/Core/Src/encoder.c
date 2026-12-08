#include <stddef.h>

#include "encoder.h"

void encoder_init(encoder_t *p_encoder, TIM_HandleTypeDef *p_timer)
{
    if ((p_encoder == NULL) || (p_timer == NULL)) {
        return;
    }

    p_encoder->p_timer = p_timer;
    p_encoder->speed_pulses = 0;
    p_encoder->wheel_diameter_m = 0.0f;
    p_encoder->counts_per_wheel_rev = 0.0f;
}

void encoder_set_wheel_parameters(encoder_t *p_encoder, float wheel_diameter_m,
                                  float counts_per_wheel_rev)
{
    if (p_encoder == NULL) {
        return;
    }

    p_encoder->wheel_diameter_m = wheel_diameter_m;
    p_encoder->counts_per_wheel_rev = counts_per_wheel_rev;
}

HAL_StatusTypeDef encoder_start(encoder_t *p_encoder)
{
    if ((p_encoder == NULL) || (p_encoder->p_timer == NULL)) {
        return HAL_ERROR;
    }

    __HAL_TIM_SET_COUNTER(p_encoder->p_timer, 0);
    return HAL_TIM_Encoder_Start(p_encoder->p_timer, TIM_CHANNEL_ALL);
}

void encoder_sample(encoder_t *p_encoder)
{
    int32_t pulses;

    if ((p_encoder == NULL) || (p_encoder->p_timer == NULL)) {
        return;
    }

    /*
     * 采样后立即清零，因此将 16 位计数器按补码解释即可区分方向：
     * 65535 表示 -1，而不是 65535。前提是单个 10 ms 窗口的绝对计数小于
     * 32768；在当前轮速应用中这也是定时器回绕处理的有效范围。
     */
    pulses = (int16_t)__HAL_TIM_GET_COUNTER(p_encoder->p_timer);
    __HAL_TIM_SET_COUNTER(p_encoder->p_timer, 0);

    p_encoder->speed_pulses = pulses;
}

void encoder_sample_all(encoder_t *p_left, encoder_t *p_right)
{
    encoder_sample(p_left);
    encoder_sample(p_right);
}

int32_t encoder_get_speed(const encoder_t *p_encoder)
{
    return (p_encoder == NULL) ? 0 : p_encoder->speed_pulses;
}
