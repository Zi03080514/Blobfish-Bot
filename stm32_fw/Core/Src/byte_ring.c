#include <string.h>

#include "byte_ring.h"
#include "serial_port.h"

void byte_ring_init(byte_ring_t *p_ring, uint8_t *p_data, uint32_t capacity)
{
    p_ring->p_data = p_data;
    p_ring->capacity = capacity;
    p_ring->head = 0U;
    p_ring->tail = 0U;
}

uint32_t byte_ring_count(const byte_ring_t *p_ring)
{
    uint32_t head = p_ring->head;
    uint32_t tail = p_ring->tail;
    __DMB();
    return head - tail;
}

uint32_t byte_ring_free(const byte_ring_t *p_ring)
{
    return p_ring->capacity - byte_ring_count(p_ring);
}

int byte_ring_write(byte_ring_t *p_ring, const uint8_t *p_data, uint32_t length)
{
    uint32_t head = p_ring->head;
    uint32_t tail = p_ring->tail;
    uint32_t index = head & (p_ring->capacity - 1U);
    uint32_t first = p_ring->capacity - index;
    __DMB();
    if (length > p_ring->capacity - (head - tail))
        return 0;
    if (first > length)
        first = length;
    memcpy(&p_ring->p_data[index], p_data, first);
    memcpy(p_ring->p_data, p_data + first, length - first);
    __DMB(); /* Publish only after the entire reservation has been copied. */
    p_ring->head = head + length;
    return 1;
}

int byte_ring_read_byte(byte_ring_t *p_ring, uint8_t *p_value)
{
    uint32_t tail = p_ring->tail;
    uint32_t head = p_ring->head;
    __DMB();
    if (tail == head)
        return 0;
    *p_value = p_ring->p_data[tail & (p_ring->capacity - 1U)];
    __DMB();
    p_ring->tail = tail + 1U;
    return 1;
}

const uint8_t *byte_ring_peek(const byte_ring_t *p_ring, uint32_t *p_length)
{
    uint32_t tail = p_ring->tail;
    uint32_t count = byte_ring_count(p_ring);
    uint32_t index = tail & (p_ring->capacity - 1U);
    uint32_t span = p_ring->capacity - index;
    *p_length = count < span ? count : span;
    return &p_ring->p_data[index];
}

void byte_ring_release(byte_ring_t *p_ring, uint32_t length)
{
    __DMB();
    p_ring->tail += length;
}

void byte_ring_flush(byte_ring_t *p_ring)
{
    __DMB();
    p_ring->tail = p_ring->head;
}
