#ifndef SERIAL_MOTION_H
#define SERIAL_MOTION_H
#include <stdint.h>

typedef struct {
    float track_m, left_diameter_m, right_diameter_m;
    float left_counts_rev, right_counts_rev, sample_s;
} serial_motion_parameters_t;

int serial_motion_valid(const serial_motion_parameters_t *p_parameters);
int serial_motion_targets(const serial_motion_parameters_t *p_parameters, float vx, float wz,
                          int32_t *p_left, int32_t *p_right);
int serial_motion_speeds(const serial_motion_parameters_t *p_parameters, int32_t left,
                         int32_t right, float *p_left_mps, float *p_right_mps);
#endif /* SERIAL_MOTION_H */
