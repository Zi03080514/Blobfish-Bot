#ifndef BYTE_RING_H
#define BYTE_RING_H
#include <stdint.h>
#include <stddef.h>

/* Single producer/head owner and single consumer/tail owner. Power-of-two
 * capacity; monotonic unsigned positions permit use of every storage byte.
 * DMA consumers release bytes only after transfer completion. Flush requires
 * externally excluding producer/consumer (or pausing the producer). */
typedef struct {
    uint8_t *p_data;
    uint32_t capacity;
    volatile uint32_t head;
    volatile uint32_t tail;
} byte_ring_t;

void byte_ring_init(byte_ring_t *p_ring, uint8_t *p_data, uint32_t capacity);
uint32_t byte_ring_count(const byte_ring_t *p_ring);
uint32_t byte_ring_free(const byte_ring_t *p_ring);
int byte_ring_write(byte_ring_t *p_ring, const uint8_t *p_data, uint32_t length);
int byte_ring_read_byte(byte_ring_t *p_ring, uint8_t *p_value);
const uint8_t *byte_ring_peek(const byte_ring_t *p_ring, uint32_t *p_length);
void byte_ring_release(byte_ring_t *p_ring, uint32_t length);
void byte_ring_flush(byte_ring_t *p_ring);
#endif /* BYTE_RING_H */
