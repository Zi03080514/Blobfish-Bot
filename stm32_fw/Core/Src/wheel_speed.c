#include "wheel_speed.h"
#include "motor.h"
#include "pid.h"
#include "serial_port.h"

#define WHEEL_PWM_MIN (-99.0f)
#define WHEEL_PWM_MAX (99.0f)

/* 这是起始参数，实际值需要通过 VOFA+ 调试。 */
#define LEFT_WHEEL_KP 5.0f
#define LEFT_WHEEL_KI 0.2f
#define RIGHT_WHEEL_KP 5.0f
#define RIGHT_WHEEL_KI 0.2f

static encoder_t *s_p_left_encoder;
static encoder_t *s_p_right_encoder;
static pi_controller_t s_left_pi;
static pi_controller_t s_right_pi;

static volatile int32_t s_left_target_speed;
static volatile int32_t s_right_target_speed;
static volatile int32_t s_left_actual_speed;
static volatile int32_t s_right_actual_speed;
static volatile int32_t s_left_pwm;
static volatile int32_t s_right_pwm;

void wheel_speed_init(encoder_t *p_left_encoder, encoder_t *p_right_encoder)
{
    s_p_left_encoder = p_left_encoder;
    s_p_right_encoder = p_right_encoder;

    s_left_target_speed = 0;
    s_right_target_speed = 0;
    s_left_actual_speed = 0;
    s_right_actual_speed = 0;
    s_left_pwm = 0;
    s_right_pwm = 0;

    pi_init(&s_left_pi, LEFT_WHEEL_KP, LEFT_WHEEL_KI, WHEEL_SPEED_CONTROL_PERIOD_S, WHEEL_PWM_MIN,
            WHEEL_PWM_MAX);
    pi_init(&s_right_pi, RIGHT_WHEEL_KP, RIGHT_WHEEL_KI, WHEEL_SPEED_CONTROL_PERIOD_S,
            WHEEL_PWM_MIN, WHEEL_PWM_MAX);
}

void wheel_speed_set_target(int32_t left_target, int32_t right_target)
{
    uint32_t mask = serial_enter_critical();
    s_left_target_speed = left_target;
    s_right_target_speed = right_target;
    serial_exit_critical(mask);
}

void wheel_speed_stop(void)
{
    s_left_target_speed = 0;
    s_right_target_speed = 0;
    s_left_pwm = 0;
    s_right_pwm = 0;

    pi_reset(&s_left_pi);
    pi_reset(&s_right_pi);
    motor_run(0, 0);
}

void wheel_speed_control10ms(void)
{
    if ((s_p_left_encoder == 0) || (s_p_right_encoder == 0)) {
        return;
    }

    s_left_actual_speed = LEFT_ENCODER_SIGN * encoder_get_speed(s_p_left_encoder);
    s_right_actual_speed = RIGHT_ENCODER_SIGN * encoder_get_speed(s_p_right_encoder);

    s_left_pwm =
        (int32_t)pi_update(&s_left_pi, (float)s_left_target_speed, (float)s_left_actual_speed);
    s_right_pwm =
        (int32_t)pi_update(&s_right_pi, (float)s_right_target_speed, (float)s_right_actual_speed);

    motor_run(s_left_pwm, s_right_pwm);
}

int32_t wheel_speed_get_left_target(void)
{
    return s_left_target_speed;
}

int32_t wheel_speed_get_right_target(void)
{
    return s_right_target_speed;
}

int32_t wheel_speed_get_left_actual(void)
{
    return s_left_actual_speed;
}

int32_t wheel_speed_get_right_actual(void)
{
    return s_right_actual_speed;
}

int32_t wheel_speed_get_left_pwm(void)
{
    return s_left_pwm;
}

int32_t wheel_speed_get_right_pwm(void)
{
    return s_right_pwm;
}
