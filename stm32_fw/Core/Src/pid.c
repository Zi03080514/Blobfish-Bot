#include "pid.h"

static float pi_clamp(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }

    if (value > maximum) {
        return maximum;
    }

    return value;
}

static void pi_reset(pi_controller_t *p_pi)
{
    if (p_pi == 0) {
        return;
    }

    p_pi->previous_error = 0.0f;
    p_pi->output = 0.0f;
}

void pi_init(pi_controller_t *p_pi, float kp, float ki, float ts, float output_min,
             float output_max)
{
    if (p_pi == 0) {
        return;
    }

    p_pi->kp = kp;
    p_pi->ki = ki;
    p_pi->ts = ts;
    p_pi->output_min = output_min;
    p_pi->output_max = output_max;
    pi_reset(p_pi);
}

float pi_update(pi_controller_t *p_pi, float target, float measurement)
{
    float error;
    float delta_output;
    float next_output;

    if (p_pi == 0) {
        return 0.0f;
    }

    if (target == 0.0f) {
        pi_reset(p_pi);
        return 0.0f;
    }

    error = target - measurement;
    delta_output = p_pi->kp * (error - p_pi->previous_error) + p_pi->ki * p_pi->ts * error;
    next_output = pi_clamp(p_pi->output + delta_output, p_pi->output_min, p_pi->output_max);

    p_pi->previous_error = error;
    p_pi->output = next_output;

    return next_output;
}
