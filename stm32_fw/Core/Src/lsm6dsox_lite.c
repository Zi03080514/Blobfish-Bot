#include <math.h>
#include <stddef.h>

#include "lsm6dsox_lite.h"

static HAL_StatusTypeDef _spi_read_reg(lsm6dsox_t *p_dev, uint8_t reg, uint8_t *p_value)
{
    uint8_t tx_buf[2] = {(uint8_t)(reg | 0x80U), 0x00U};
    uint8_t rx_buf[2] = {0};

    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(p_dev->hspi, tx_buf, rx_buf, 2U, LSM6DSOX_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_SET);

    if (status == HAL_OK) {
        *p_value = rx_buf[1];
    }
    return status;
}

static HAL_StatusTypeDef _spi_write_reg(lsm6dsox_t *p_dev, uint8_t reg, uint8_t data)
{
    uint8_t tx_buf[2] = {(uint8_t)(reg & 0x7FU), data};

    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(p_dev->hspi, tx_buf, 2U, LSM6DSOX_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_SET);

    return status;
}

uint8_t lsm6dsox_init(lsm6dsox_t *p_dev, SPI_HandleTypeDef *hspi, GPIO_TypeDef *cs_port,
                      uint16_t cs_pin)
{
    if (p_dev == NULL || hspi == NULL || cs_port == NULL) {
        return 0U;
    }

    p_dev->hspi = hspi;
    p_dev->cs_port = cs_port;
    p_dev->cs_pin = cs_pin;
    p_dev->initialized = 0U;
    p_dev->gyro_z_bias = 0.0f;
    p_dev->gyro_z = 0.0f;
    p_dev->yaw_angle = 0.0f;

    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_SET);

    uint8_t who_am_i = 0U;
    if (_spi_read_reg(p_dev, LSM6DSOX_WHO_AM_I_REG, &who_am_i) != HAL_OK ||
        who_am_i != LSM6DSOX_WHO_AM_I_VAL) {
        return 0U;
    }

    if (_spi_write_reg(p_dev, LSM6DSOX_CTRL3_C_REG, LSM6DSOX_CTRL3_C_BDU_IF_INC) != HAL_OK ||
        _spi_write_reg(p_dev, LSM6DSOX_CTRL2_G_REG, LSM6DSOX_CTRL2_G_208HZ_2000DPS) != HAL_OK) {
        return 0U;
    }

    /* Wait for gyroscope turn-on transient to settle before sampling or calibrating. */
    HAL_Delay(LSM6DSOX_STARTUP_DELAY_MS);
    p_dev->initialized = 1U;
    return 1U;
}

uint8_t lsm6dsox_read_gyro_z_raw(lsm6dsox_t *p_dev, int16_t *p_raw)
{
    if (p_dev == NULL || p_raw == NULL || p_dev->hspi == NULL || p_dev->cs_port == NULL) {
        return 0U;
    }

    uint8_t tx_buf[3] = {(uint8_t)(LSM6DSOX_OUTZ_L_G_REG | 0x80U), 0x00U, 0x00U};
    uint8_t rx_buf[3] = {0};

    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status =
        HAL_SPI_TransmitReceive(p_dev->hspi, tx_buf, rx_buf, 3U, LSM6DSOX_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(p_dev->cs_port, p_dev->cs_pin, GPIO_PIN_SET);

    if (status != HAL_OK) {
        return 0U;
    }

    *p_raw = (int16_t)(((uint16_t)rx_buf[2] << 8U) | (uint16_t)rx_buf[1]);
    return 1U;
}

uint8_t lsm6dsox_calibrate_gyro_z(lsm6dsox_t *p_dev, uint16_t samples)
{
    if (p_dev == NULL || !p_dev->initialized || samples == 0U) {
        return 0U;
    }

    float last_valid_avg = 0.0f;
    uint8_t have_valid_avg = 0U;

    for (uint8_t attempt = 0U; attempt < LSM6DSOX_CALIB_MAX_ATTEMPTS; ++attempt) {
        float sum = 0.0f;
        float min_dps = 0.0f;
        float max_dps = 0.0f;
        uint8_t read_ok = 1U;

        for (uint16_t i = 0U; i < samples; ++i) {
            int16_t raw_z = 0;
            if (!lsm6dsox_read_gyro_z_raw(p_dev, &raw_z)) {
                read_ok = 0U;
                break;
            }

            float dps = (float)raw_z * LSM6DSOX_GYRO_SENSITIVITY_2000DPS;
            if (i == 0U || dps < min_dps) {
                min_dps = dps;
            }
            if (i == 0U || dps > max_dps) {
                max_dps = dps;
            }
            sum += dps;
            HAL_Delay(5U);
        }

        if (!read_ok) {
            continue;
        }

        last_valid_avg = sum / (float)samples;
        have_valid_avg = 1U;

        if ((max_dps - min_dps) <= LSM6DSOX_CALIB_STABILITY_MAX_DPS) {
            p_dev->gyro_z_bias = last_valid_avg;
            return 1U;
        }
    }

    if (have_valid_avg) {
        p_dev->gyro_z_bias = last_valid_avg;
    }
    return 0U;
}

void lsm6dsox_update_integration(lsm6dsox_t *p_dev, float dt)
{
    if (p_dev == NULL || !p_dev->initialized) {
        return;
    }

    int16_t raw_z = 0;
    if (!lsm6dsox_read_gyro_z_raw(p_dev, &raw_z)) {
        return;
    }

    float gz =
        (((float)raw_z * LSM6DSOX_GYRO_SENSITIVITY_2000DPS) - p_dev->gyro_z_bias) * LSM6DSOX_Z_SIGN;

    /* Deadzone filtering for static noise */
    if (fabsf(gz) < LSM6DSOX_GYRO_DEADZONE_DPS) {
        gz = 0.0f;
    }

    p_dev->gyro_z = gz;

    float yaw = p_dev->yaw_angle + gz * dt;
    while (yaw > 180.0f) {
        yaw -= 360.0f;
    }
    while (yaw < -180.0f) {
        yaw += 360.0f;
    }
    p_dev->yaw_angle = yaw;
}

void lsm6dsox_reset_angle(lsm6dsox_t *p_dev)
{
    if (p_dev == NULL) {
        return;
    }
    p_dev->yaw_angle = 0.0f;
}

float lsm6dsox_get_angle_deg(const lsm6dsox_t *p_dev)
{
    if (p_dev == NULL || !p_dev->initialized) {
        return 0.0f;
    }
    return p_dev->yaw_angle;
}

float lsm6dsox_get_angle_rad(const lsm6dsox_t *p_dev)
{
    if (p_dev == NULL || !p_dev->initialized) {
        return 0.0f;
    }
    return p_dev->yaw_angle * LSM6DSOX_DEG_TO_RAD;
}

float lsm6dsox_get_gyro_z_dps(const lsm6dsox_t *p_dev)
{
    if (p_dev == NULL || !p_dev->initialized) {
        return 0.0f;
    }
    return p_dev->gyro_z;
}

float lsm6dsox_get_gyro_z_rad(const lsm6dsox_t *p_dev)
{
    if (p_dev == NULL || !p_dev->initialized) {
        return 0.0f;
    }
    return p_dev->gyro_z * LSM6DSOX_DEG_TO_RAD;
}
