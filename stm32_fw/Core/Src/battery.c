/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    battery.c
  * @brief   Battery voltage measurement.
  ******************************************************************************
  */
/* USER CODE END Header */

#include <stdint.h>

#include "battery.h"

/*
 * The divider is three 10 kOhm resistors in the upper arm and one 10 kOhm
 * resistor in the lower arm. These are temporary calibration defaults for a
 * 3S Li-ion battery and should be updated after measuring the real circuit.
 */
#define BATTERY_R_TOP_OHM 30000.0f
#define BATTERY_R_BOTTOM_OHM 10000.0f
#define BATTERY_ADC_VDDA_V 3.3f
#define BATTERY_ADC_MAX_VALUE 4095.0f
#define BATTERY_ADC_MAX_RAW_VALUE 4095U
#define BATTERY_ADC_SAMPLE_NUM 16U

/* Plausible limits for the measured 3S pack voltage. */
#define BATTERY_MIN_VALID_VOLTAGE_MV 0U
#define BATTERY_MAX_VALID_VOLTAGE_MV 15000U

static ADC_HandleTypeDef *s_p_battery_adc;
static uint32_t s_battery_voltage_mv;

void battery_init(ADC_HandleTypeDef *p_adc)
{
    s_p_battery_adc = p_adc;
    s_battery_voltage_mv = 0U;
}

HAL_StatusTypeDef battery_update(void)
{
    uint32_t adc_sum = 0U;

    if (s_p_battery_adc == NULL) {
        return HAL_ERROR;
    }

    for (uint32_t i = 0U; i < BATTERY_ADC_SAMPLE_NUM; ++i) {
        HAL_StatusTypeDef status = HAL_ADC_Start(s_p_battery_adc);
        if (status != HAL_OK) {
            return status;
        }

        status = HAL_ADC_PollForConversion(s_p_battery_adc, 10U);
        if (status != HAL_OK) {
            (void)HAL_ADC_Stop(s_p_battery_adc);
            return status;
        }

        uint32_t raw_value = HAL_ADC_GetValue(s_p_battery_adc);
        if (raw_value > BATTERY_ADC_MAX_RAW_VALUE) {
            raw_value = BATTERY_ADC_MAX_RAW_VALUE;
        }
        adc_sum += raw_value;

        status = HAL_ADC_Stop(s_p_battery_adc);
        if (status != HAL_OK) {
            return status;
        }
    }

    const uint32_t adc_average = (adc_sum + BATTERY_ADC_SAMPLE_NUM / 2U) / BATTERY_ADC_SAMPLE_NUM;
    const float adc_voltage = (float)adc_average * BATTERY_ADC_VDDA_V / BATTERY_ADC_MAX_VALUE;
    const float battery_voltage =
        adc_voltage * (BATTERY_R_TOP_OHM + BATTERY_R_BOTTOM_OHM) / BATTERY_R_BOTTOM_OHM;

    uint32_t measured_voltage_mv = (uint32_t)(battery_voltage * 1000.0f + 0.5f);
    if (measured_voltage_mv < BATTERY_MIN_VALID_VOLTAGE_MV) {
        measured_voltage_mv = BATTERY_MIN_VALID_VOLTAGE_MV;
    }
    if (measured_voltage_mv > BATTERY_MAX_VALID_VOLTAGE_MV) {
        measured_voltage_mv = BATTERY_MAX_VALID_VOLTAGE_MV;
    }

    s_battery_voltage_mv = measured_voltage_mv;

    return HAL_OK;
}

uint32_t battery_get_voltage_mv(void)
{
    return s_battery_voltage_mv;
}
