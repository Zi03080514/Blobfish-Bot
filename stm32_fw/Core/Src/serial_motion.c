#include <math.h>
#include <stddef.h>
#include <limits.h>

#include "serial_motion.h"
#define SERIAL_PI 3.14159265358979323846

int serial_motion_valid(const serial_motion_parameters_t *p_parameters)
{
    return p_parameters != NULL && isfinite(p_parameters->track_m) &&
           p_parameters->track_m > 0.0f && isfinite(p_parameters->left_diameter_m) &&
           p_parameters->left_diameter_m > 0.0f && isfinite(p_parameters->right_diameter_m) &&
           p_parameters->right_diameter_m > 0.0f && isfinite(p_parameters->left_counts_rev) &&
           p_parameters->left_counts_rev > 0.0f && isfinite(p_parameters->right_counts_rev) &&
           p_parameters->right_counts_rev > 0.0f && isfinite(p_parameters->sample_s) &&
           p_parameters->sample_s > 0.0f;
}

static int serial_motion_to_pulses(double value, int32_t *p_pulses)
{
    double rounded = value < 0.0 ? value - 0.5 : value + 0.5;
    /* Conversion truncates the fractional part; allow the exact endpoint
     * integers without admitting a rounded integer outside int32_t. */
    if (!isfinite(rounded) || rounded >= (double)INT32_MAX + 1.0 ||
        rounded <= (double)INT32_MIN - 1.0)
        return 0;
    *p_pulses = (int32_t)rounded;
    return 1;
}

int serial_motion_targets(const serial_motion_parameters_t *p_parameters, float vx, float wz,
                          int32_t *p_left, int32_t *p_right)
{
    if (!serial_motion_valid(p_parameters) || !isfinite(vx) || !isfinite(wz))
        return 0;
    double turn = (double)wz * p_parameters->track_m / 2.0;
    int32_t left_pulses, right_pulses;
    if (!serial_motion_to_pulses(((double)vx - turn) * p_parameters->left_counts_rev *
                                     p_parameters->sample_s /
                                     (SERIAL_PI * p_parameters->left_diameter_m),
                                 &left_pulses) ||
        !serial_motion_to_pulses(((double)vx + turn) * p_parameters->right_counts_rev *
                                     p_parameters->sample_s /
                                     (SERIAL_PI * p_parameters->right_diameter_m),
                                 &right_pulses))
        return 0;
    *p_left = left_pulses;
    *p_right = right_pulses;
    return 1;
}

int serial_motion_speeds(const serial_motion_parameters_t *p_parameters, int32_t left,
                         int32_t right, float *p_left_mps, float *p_right_mps)
{
    if (!serial_motion_valid(p_parameters))
        return 0;
    float left_speed_mps =
        (float)((double)left * SERIAL_PI * p_parameters->left_diameter_m /
                ((double)p_parameters->left_counts_rev * p_parameters->sample_s));
    float right_speed_mps =
        (float)((double)right * SERIAL_PI * p_parameters->right_diameter_m /
                ((double)p_parameters->right_counts_rev * p_parameters->sample_s));
    if (!isfinite(left_speed_mps) || !isfinite(right_speed_mps))
        return 0;
    *p_left_mps = left_speed_mps;
    *p_right_mps = right_speed_mps;
    return 1;
}
