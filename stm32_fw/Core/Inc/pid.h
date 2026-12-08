#ifndef PID_H
#define PID_H

typedef struct {
    float kp;
    float ki;
    float ts;
    float previous_error;
    float output;
    float output_min;
    float output_max;
} pi_controller_t;

void pi_init(pi_controller_t *p_pi, float kp, float ki, float ts, float output_min,
             float output_max);

float pi_update(pi_controller_t *p_pi, float target, float measurement);
void pi_reset(pi_controller_t *p_pi);

#endif /* PID_H */
