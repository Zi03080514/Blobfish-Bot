#ifndef SERIAL_MOTION_CONFIG_H
#define SERIAL_MOTION_CONFIG_H
/* Geometry/counts measured; bench test found original motor positive PWM
 * drives both wheels backwards, so motor.h reverses both output polarities.
 * Forward encoder samples are negative and normalized in wheel_speed.h.
 * Host tests may override this switch independently of the firmware default. */
#ifndef SERIAL_MOTION_CALIBRATED
#define SERIAL_MOTION_CALIBRATED 1U
#endif
#define SERIAL_TRACK_WIDTH_M 0.188f /* Measured contact-center spacing: 18.8 cm. */
/* Physical TIM10 sampling interval (100 MHz / 100 / 10000 = 100 Hz).
 * Deliberately independent of the existing PI tuning period macro. */
#define SERIAL_ENCODER_SAMPLE_PERIOD_S 0.010f
#endif /* SERIAL_MOTION_CONFIG_H */
