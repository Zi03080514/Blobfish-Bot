#include "main.h"
#include "tim.h"

#include "motor.h"
#define MOTOR1_TIM &htim2
#define MOTOR2_TIM &htim3

#define MOTOR1_PWM_MAX 99
#define MOTOR2_PWM_MAX 99

static int32_t motor_clamp_duty(int32_t duty, int32_t maximum)
{
    if (duty > maximum) {
        return maximum;
    }

    if (duty < -maximum) {
        return -maximum;
    }

    return duty;
}

void motor_init_pwm(void)
{

    HAL_TIM_PWM_Start(MOTOR1_TIM, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(MOTOR2_TIM, TIM_CHANNEL_1);
}

void motor_run(int32_t duty1, int32_t duty2)
{
    /* Clamp before applying polarity, including INT32_MIN inputs. */
    duty1 = motor_clamp_duty(duty1, MOTOR1_PWM_MAX) * LEFT_MOTOR_DIRECTION_SIGN;
    duty2 = motor_clamp_duty(duty2, MOTOR2_PWM_MAX) * RIGHT_MOTOR_DIRECTION_SIGN;

    if (duty1 > 0) {

        HAL_GPIO_WritePin(MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(MOTOR1_TIM, TIM_CHANNEL_1, duty1);

    } else if (duty1 < 0) {

        HAL_GPIO_WritePin(MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(MOTOR1_TIM, TIM_CHANNEL_1, -duty1);

    } else {

        HAL_GPIO_WritePin(MOTOR1_IN1_GPIO_Port, MOTOR1_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR1_IN2_GPIO_Port, MOTOR1_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(MOTOR1_TIM, TIM_CHANNEL_1, 0);
    }

    if (duty2 > 0) {

        HAL_GPIO_WritePin(MOTOR2_IN1_GPIO_Port, MOTOR2_IN1_Pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR2_IN2_GPIO_Port, MOTOR2_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(MOTOR2_TIM, TIM_CHANNEL_1, duty2);

    } else if (duty2 < 0) {

        HAL_GPIO_WritePin(MOTOR2_IN1_GPIO_Port, MOTOR2_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR2_IN2_GPIO_Port, MOTOR2_IN2_Pin, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(MOTOR2_TIM, TIM_CHANNEL_1, -duty2);

    } else {

        HAL_GPIO_WritePin(MOTOR2_IN1_GPIO_Port, MOTOR2_IN1_Pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR2_IN2_GPIO_Port, MOTOR2_IN2_Pin, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(MOTOR2_TIM, TIM_CHANNEL_1, 0);
    }
}
