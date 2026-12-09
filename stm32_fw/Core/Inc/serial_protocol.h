#ifndef SERIAL_PROTOCOL_H
#define SERIAL_PROTOCOL_H
#include <stdint.h>
#define SERIAL_DOWNLINK_SIZE 13U
#define SERIAL_UPLINK_SIZE 22U

typedef struct {
    float vx;
    float wz;
} serial_command_t;

typedef struct {
    uint8_t data[SERIAL_DOWNLINK_SIZE];
    uint8_t used;
    uint32_t valid_frames;
    uint32_t invalid_frames;
} serial_parser_t;

void serial_parser_init(serial_parser_t *p_parser);
void serial_parser_reset(serial_parser_t *p_parser);
int serial_parser_push(serial_parser_t *p_parser, uint8_t value, serial_command_t *p_command);
int serial_protocol_encode_status(uint8_t p_frame[SERIAL_UPLINK_SIZE], float left_mps,
                                  float right_mps, float yaw_rad, float wz_rad_s,
                                  uint32_t voltage_mv);
#endif /* SERIAL_PROTOCOL_H */
