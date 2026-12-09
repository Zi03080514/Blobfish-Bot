#include <string.h>
#include <math.h>
#include <float.h>

#include "serial_protocol.h"
_Static_assert(sizeof(float) == 4 && FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "Protocol requires IEEE 754 binary32");

static uint8_t serial_protocol_sum8(const uint8_t *p_data, uint32_t length)
{
    uint8_t sum = 0U;
    for (uint32_t i = 0U; i < length; ++i)
        sum = (uint8_t)(sum + p_data[i]);
    return sum;
}

static float serial_protocol_read_float(const uint8_t *p_data)
{
    uint32_t bits = (uint32_t)p_data[0] | ((uint32_t)p_data[1] << 8) | ((uint32_t)p_data[2] << 16) |
                    ((uint32_t)p_data[3] << 24);
    float value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static void serial_protocol_write_float(uint8_t *p_data, float value)
{
    uint32_t bits;
    memcpy(&bits, &value, sizeof(bits));
    for (uint32_t i = 0U; i < 4U; ++i)
        p_data[i] = (uint8_t)(bits >> (8U * i));
}

void serial_parser_init(serial_parser_t *p_parser)
{
    memset(p_parser, 0, sizeof(*p_parser));
}

void serial_parser_reset(serial_parser_t *p_parser)
{
    p_parser->used = 0U;
}

static void serial_parser_slide(serial_parser_t *p_parser)
{
    --p_parser->used;
    memmove(p_parser->data, p_parser->data + 1, p_parser->used);
}

int serial_parser_push(serial_parser_t *p_parser, uint8_t value, serial_command_t *p_command)
{
    p_parser->data[p_parser->used++] = value;
    while (p_parser->used != 0U) {
        if (p_parser->data[0] != 0xAAU) {
            serial_parser_slide(p_parser);
            continue;
        }
        if (p_parser->used < 2U)
            return 0;
        if (p_parser->data[1] != 0x55U) {
            serial_parser_slide(p_parser);
            continue;
        }
        if (p_parser->used < 3U)
            return 0;
        if (p_parser->data[2] != 0x01U) {
            ++p_parser->invalid_frames;
            serial_parser_slide(p_parser);
            continue;
        }
        if (p_parser->used < SERIAL_DOWNLINK_SIZE)
            return 0;
        float vx = serial_protocol_read_float(&p_parser->data[3]);
        float wz = serial_protocol_read_float(&p_parser->data[7]);
        if (p_parser->data[12] != 0x0DU ||
            serial_protocol_sum8(p_parser->data, 11U) != p_parser->data[11] || !isfinite(vx) ||
            !isfinite(wz)) {
            ++p_parser->invalid_frames;
            serial_parser_slide(p_parser);
            continue;
        }
        p_command->vx = vx;
        p_command->wz = wz;
        p_parser->used = 0U;
        ++p_parser->valid_frames;
        return 1;
    }
    return 0;
}

int serial_protocol_encode_status(uint8_t p_frame[SERIAL_UPLINK_SIZE], float left_mps,
                                  float right_mps, float yaw_rad, float wz_rad_s,
                                  uint32_t voltage_mv)
{
    if (!isfinite(left_mps) || !isfinite(right_mps) || !isfinite(yaw_rad) || !isfinite(wz_rad_s))
        return 0;
    memset(p_frame, 0, SERIAL_UPLINK_SIZE);
    p_frame[0] = 0xAAU;
    p_frame[1] = 0x55U;
    p_frame[2] = 0x02U;
    serial_protocol_write_float(&p_frame[3], left_mps);
    serial_protocol_write_float(&p_frame[7], right_mps);
    serial_protocol_write_float(&p_frame[11], yaw_rad);
    serial_protocol_write_float(&p_frame[15], wz_rad_s);
    uint32_t decivolts = voltage_mv >= 25500U ? 255U : (voltage_mv + 50U) / 100U;
    p_frame[19] = (uint8_t)decivolts;
    p_frame[20] = serial_protocol_sum8(p_frame, 20U);
    p_frame[21] = 0x0DU;
    return 1;
}
