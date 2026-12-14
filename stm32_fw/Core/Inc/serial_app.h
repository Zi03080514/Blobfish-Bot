#ifndef SERIAL_APP_H
#define SERIAL_APP_H
#include "serial_transport.h"
#include "serial_protocol.h"
#include "lsm6dsox_lite.h"

#define SERIAL_CMD_TIMEOUT_MS 300U

typedef struct {
    serial_command_t latest_command;
    uint32_t commands_received, commands_unconfigured, commands_rejected;
    uint32_t command_timeouts;
    uint32_t status_enqueue_failures;
    uint8_t motion_calibrated;
} serial_app_diagnostics_t;

HAL_StatusTypeDef serial_app_init(UART_HandleTypeDef *p_uart, const lsm6dsox_t *p_imu);
void serial_app_poll(void);
void serial_app_get_diagnostics(serial_app_diagnostics_t *p_diagnostics);
#endif /* SERIAL_APP_H */
