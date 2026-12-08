/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    battery.h
  * @brief   Battery voltage measurement.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef BATTERY_H
#define BATTERY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

void battery_init(ADC_HandleTypeDef *p_adc);
HAL_StatusTypeDef battery_update(void);
uint32_t battery_get_voltage_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* BATTERY_H */
