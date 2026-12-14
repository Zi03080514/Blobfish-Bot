#include <string.h>

#include "serial_app.h"
#include "serial_motion.h"
#include "serial_motion_config.h"
#include "serial_port.h"
#include "wheel_speed.h"
#include "battery.h"
static serial_parser_t s_parser;
static serial_app_diagnostics_t s_diagnostics;
static uint32_t s_status_tick;
static uint32_t s_last_cmd_tick;
static uint8_t s_cmd_active;
static const lsm6dsox_t *s_p_imu;
static const serial_motion_parameters_t s_motion = {
    SERIAL_TRACK_WIDTH_M,      LEFT_WHEEL_DIAMETER_M,      RIGHT_WHEEL_DIAMETER_M,
    LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, SERIAL_ENCODER_SAMPLE_PERIOD_S};

HAL_StatusTypeDef serial_app_init(UART_HandleTypeDef *p_uart, const lsm6dsox_t *p_imu)
{
    s_p_imu = p_imu;
    serial_parser_init(&s_parser);
    memset(&s_diagnostics, 0, sizeof(s_diagnostics));
    s_diagnostics.motion_calibrated =
        (uint8_t)(SERIAL_MOTION_CALIBRATED && serial_motion_valid(&s_motion));
    s_status_tick = HAL_GetTick();
    s_last_cmd_tick = s_status_tick;
    s_cmd_active = 0U;
    return serial_transport_init(p_uart);
}

void serial_app_poll(void)
{
    serial_transport_service();
    serial_command_t candidate;
    uint32_t candidate_epoch = 0U;
    uint8_t have_candidate = 0U;
    /* Bound parsing work so an uninterrupted stream cannot starve telemetry/ADC. */
    for (uint32_t i = 0U; i < SERIAL_RX_RING_SIZE; ++i) {
        uint8_t value;
        uint32_t epoch;
        serial_read_result_t result = serial_transport_read_byte(&value, &epoch);
        if (result == SERIAL_READ_GAP) {
            serial_parser_reset(&s_parser);
            have_candidate = 0U;
            break;
        }
        if (result == SERIAL_READ_EMPTY)
            break;
        serial_command_t command;
        if (serial_parser_push(&s_parser, value, &command)) {
            candidate = command;
            candidate_epoch = epoch;
            have_candidate = 1U;
            ++s_diagnostics.commands_received;
        }
    }
    uint32_t now = HAL_GetTick();
    if (have_candidate) {
        int32_t left = 0, right = 0;
        int converted = s_diagnostics.motion_calibrated &&
                        serial_motion_targets(&s_motion, candidate.vx, candidate.wz, &left, &right);
        uint32_t mask = serial_enter_critical();
        /* ISR can mark a gap even after parsing; do not publish an old candidate. */
        if (candidate_epoch == serial_transport_rx_epoch()) {
            s_diagnostics.latest_command = candidate;
            if (!s_diagnostics.motion_calibrated)
                ++s_diagnostics.commands_unconfigured;
            else if (!converted)
                ++s_diagnostics.commands_rejected;
            else {
                wheel_speed_set_target(left, right);
                s_last_cmd_tick = now;
                s_cmd_active = 1U;
            }
        }
        serial_exit_critical(mask);
    }
    if (s_cmd_active && (now - s_last_cmd_tick >= SERIAL_CMD_TIMEOUT_MS)) {
        wheel_speed_set_target(0, 0);
        s_cmd_active = 0U;
        ++s_diagnostics.command_timeouts;
    }
    if (now - s_status_tick >= 10U) {
        s_status_tick = now; /* Skip missed periods, never burst stale telemetry. */
        uint32_t mask = serial_enter_critical();
        int32_t left = wheel_speed_get_left_actual(), right = wheel_speed_get_right_actual();
        float yaw_rad = (s_p_imu != NULL) ? lsm6dsox_get_angle_rad(s_p_imu) : 0.0f;
        float wz_rad_s = (s_p_imu != NULL) ? lsm6dsox_get_gyro_z_rad(s_p_imu) : 0.0f;
        serial_exit_critical(mask);
        float left_mps = 0.0f, right_mps = 0.0f;
        /* Uncalibrated zeros are placeholders, not physical measurements. */
        if (s_diagnostics.motion_calibrated)
            (void)serial_motion_speeds(&s_motion, left, right, &left_mps, &right_mps);
        uint8_t frame[SERIAL_UPLINK_SIZE];
        if (!serial_protocol_encode_status(frame, left_mps, right_mps, yaw_rad, wz_rad_s,
                                           battery_get_voltage_mv()) ||
            serial_transport_send_frame(frame, sizeof(frame)) != HAL_OK)
            ++s_diagnostics.status_enqueue_failures;
    }
}

void serial_app_get_diagnostics(serial_app_diagnostics_t *p_diagnostics)
{
    *p_diagnostics = s_diagnostics;
}
