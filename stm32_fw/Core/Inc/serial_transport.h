#ifndef SERIAL_TRANSPORT_H
#define SERIAL_TRANSPORT_H
#include "stm32f4xx_hal.h"
#define SERIAL_DMA_RX_SIZE 512U
#define SERIAL_RX_RING_SIZE 4096U
#define SERIAL_TX_RING_SIZE 1024U

typedef enum {
    SERIAL_READ_EMPTY,
    SERIAL_READ_BYTE,
    SERIAL_READ_GAP
} serial_read_result_t;

typedef struct {
    uint32_t rx_overflows;
    uint32_t rx_dropped_bytes;
    uint32_t uart_errors;
    uint32_t tx_queue_full;
    uint32_t tx_busy;
    uint32_t tx_errors;
    uint32_t tx_discarded_bytes;
    uint32_t recoveries;
} serial_transport_stats_t;

HAL_StatusTypeDef serial_transport_init(UART_HandleTypeDef *p_uart);
void serial_transport_service(void); /* Main context only. */
serial_read_result_t serial_transport_read_byte(uint8_t *p_value, uint32_t *p_epoch);
HAL_StatusTypeDef serial_transport_send_frame(const uint8_t *p_data, uint16_t length);
uint32_t
serial_transport_rx_epoch(void); /* Check with command publication under critical section. */
void serial_transport_get_stats(serial_transport_stats_t *p_stats);
#endif /* SERIAL_TRANSPORT_H */
