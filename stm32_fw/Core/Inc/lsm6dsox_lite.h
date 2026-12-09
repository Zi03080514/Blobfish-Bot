#ifndef LSM6DSOX_LITE_H
#define LSM6DSOX_LITE_H

#include <stdint.h>

#include "main.h"

/* Registers */
#define LSM6DSOX_WHO_AM_I_REG           0x0FU
#define LSM6DSOX_WHO_AM_I_VAL           0x6CU
#define LSM6DSOX_CTRL2_G_REG            0x11U
#define LSM6DSOX_CTRL3_C_REG            0x12U
#define LSM6DSOX_OUTZ_L_G_REG           0x26U

/* Register configuration values */
#define LSM6DSOX_CTRL2_G_208HZ_2000DPS  0x5CU
#define LSM6DSOX_CTRL3_C_BDU_IF_INC     0x44U

/* Gyroscope parameters */
#define LSM6DSOX_GYRO_SENSITIVITY_2000DPS 0.07f
#define LSM6DSOX_GYRO_DEADZONE_DPS        0.15f
#define LSM6DSOX_Z_SIGN                   1.0f /* Set to -1.0f if mounted upside down; ROS REP-103 expects CCW positive. */

/* Timing and calibration limits */
#define LSM6DSOX_SPI_TIMEOUT_MS         10U
#define LSM6DSOX_STARTUP_DELAY_MS       100U
#define LSM6DSOX_CALIB_STABILITY_MAX_DPS 5.0f
#define LSM6DSOX_CALIB_MAX_ATTEMPTS     3U

/* Unit conversion parameter: Degrees per second (dps) to Radians per second (rad/s) */
#define LSM6DSOX_DEG_TO_RAD             0.01745329251f

/* Sensor device structure */
typedef struct {
    SPI_HandleTypeDef *hspi;
    GPIO_TypeDef *cs_port;
    uint16_t cs_pin;
    uint8_t initialized;
    float gyro_z_bias;
    volatile float gyro_z;
    volatile float yaw_angle;
} lsm6dsox_t;

/* Public API */
uint8_t lsm6dsox_init(lsm6dsox_t *p_dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port,
                      uint16_t cs_pin);

uint8_t lsm6dsox_read_gyro_z_raw(lsm6dsox_t *p_dev, int16_t *p_raw);

uint8_t lsm6dsox_calibrate_gyro_z(lsm6dsox_t *p_dev, uint16_t samples);

void lsm6dsox_update_integration(lsm6dsox_t *p_dev, float dt);

void lsm6dsox_reset_angle(lsm6dsox_t *p_dev);

float lsm6dsox_get_angle_deg(const lsm6dsox_t *p_dev);

float lsm6dsox_get_angle_rad(const lsm6dsox_t *p_dev);

float lsm6dsox_get_gyro_z_dps(const lsm6dsox_t *p_dev);

float lsm6dsox_get_gyro_z_rad(const lsm6dsox_t *p_dev);

#endif /* LSM6DSOX_LITE_H */
