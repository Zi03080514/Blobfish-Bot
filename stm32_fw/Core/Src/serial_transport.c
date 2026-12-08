#include <string.h>

#include "serial_transport.h"
#include "byte_ring.h"
#include "serial_port.h"
_Static_assert((SERIAL_RX_RING_SIZE & (SERIAL_RX_RING_SIZE - 1U)) == 0U, "RX power of two");
_Static_assert((SERIAL_TX_RING_SIZE & (SERIAL_TX_RING_SIZE - 1U)) == 0U, "TX power of two");
static UART_HandleTypeDef *s_p_serial_uart;
static uint8_t s_dma_rx[SERIAL_DMA_RX_SIZE];
static uint8_t s_rx_storage[SERIAL_RX_RING_SIZE], s_tx_storage[SERIAL_TX_RING_SIZE];
static byte_ring_t s_rx_ring, s_tx_ring;
static uint16_t s_rx_position;
static volatile uint32_t s_rx_epoch;
static volatile uint8_t s_rx_blocked, s_recovery_needed, s_recovering;
static volatile uint16_t s_tx_active_length;
static serial_transport_stats_t s_counters;

static void serial_transport_mark_gap(void)
{
    /* Producer stops publishing until consumer has discarded the old stream.
     * Only consumer owns tail. Epoch invalidates commands parsed before gap. */
    if (!s_rx_blocked) {
        ++s_rx_epoch;
        __DMB();
        s_rx_blocked = 1U;
    }
}

/* Caller excludes UART/DMA IRQs, either by IRQ priority or a short PRIMASK. */
static void serial_transport_kick_tx(void)
{
    if (s_p_serial_uart == NULL || s_tx_active_length || s_recovery_needed || s_recovering)
        return;
    uint32_t length;
    const uint8_t *p_data = byte_ring_peek(&s_tx_ring, &length);
    if (!length)
        return;
    s_tx_active_length = (uint16_t)length;
    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(s_p_serial_uart, p_data, (uint16_t)length);
    if (status != HAL_OK) {
        s_tx_active_length = 0U; /* No bytes released on a failed start. */
        if (status == HAL_BUSY)
            ++s_counters.tx_busy;
        else {
            ++s_counters.tx_errors;
            s_recovery_needed = 1U;
            serial_transport_mark_gap();
        }
    }
}

HAL_StatusTypeDef serial_transport_init(UART_HandleTypeDef *p_uart)
{
    if (p_uart == NULL || p_uart->hdmarx == NULL || p_uart->hdmatx == NULL)
        return HAL_ERROR;
    s_p_serial_uart = p_uart;
    byte_ring_init(&s_rx_ring, s_rx_storage, sizeof(s_rx_storage));
    byte_ring_init(&s_tx_ring, s_tx_storage, sizeof(s_tx_storage));
    memset(&s_counters, 0, sizeof(s_counters));
    s_rx_position = 0U;
    s_rx_epoch = 0U;
    s_rx_blocked = 0U;
    s_tx_active_length = 0U;
    s_recovering = 0U;
    s_recovery_needed = 0U;
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(p_uart, s_dma_rx, sizeof(s_dma_rx));
    if (status != HAL_OK) {
        s_recovery_needed = 1U;
        serial_transport_mark_gap();
    }
    return status;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *p_uart, uint16_t size)
{
    if (p_uart != s_p_serial_uart || s_recovering || s_recovery_needed)
        return;
    if (size == 0U || size > SERIAL_DMA_RX_SIZE) {
        serial_transport_mark_gap();
        s_recovery_needed = 1U;
        return;
    }
    /* Use the live DMA cursor rather than a stale HT/TC endpoint. UART IDLE
     * and DMA events can be pending together; IRQ service order must not copy
     * old bytes twice. HT remains enabled to bound latency to half a buffer. */
    uint32_t remaining = __HAL_DMA_GET_COUNTER(p_uart->hdmarx);
    if (remaining > SERIAL_DMA_RX_SIZE) {
        serial_transport_mark_gap();
        s_recovery_needed = 1U;
        return;
    }
    uint16_t position = (uint16_t)(SERIAL_DMA_RX_SIZE - remaining);
    if (position == SERIAL_DMA_RX_SIZE)
        position = 0U;
    uint16_t old = s_rx_position;
    if (position == old)
        return;
    uint32_t length =
        position > old ? (uint32_t)position - old : SERIAL_DMA_RX_SIZE - old + position;
    s_rx_position = position;
    if (s_rx_blocked) {
        s_counters.rx_dropped_bytes += length;
        return;
    }
    if (length > byte_ring_free(&s_rx_ring)) {
        ++s_counters.rx_overflows;
        s_counters.rx_dropped_bytes += length;
        serial_transport_mark_gap();
        return;
    }
    if (position > old)
        (void)byte_ring_write(&s_rx_ring, &s_dma_rx[old], length);
    else {
        if (old < SERIAL_DMA_RX_SIZE)
            (void)byte_ring_write(&s_rx_ring, &s_dma_rx[old], SERIAL_DMA_RX_SIZE - old);
        (void)byte_ring_write(&s_rx_ring, s_dma_rx, position);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *p_uart)
{
    if (p_uart != s_p_serial_uart || s_recovery_needed || s_recovering)
        return;
    if (s_tx_active_length) {
        byte_ring_release(&s_tx_ring, s_tx_active_length);
        s_tx_active_length = 0U;
        serial_transport_kick_tx();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *p_uart)
{
    if (p_uart != s_p_serial_uart)
        return;
    ++s_counters.uart_errors;
    if (p_uart->ErrorCode & HAL_UART_ERROR_DMA)
        ++s_counters.tx_errors;
    serial_transport_mark_gap();
    s_recovery_needed = 1U;
    /* HAL DMA errors can stop both directions. Defer quiesce/restart to main. */
}

serial_read_result_t serial_transport_read_byte(uint8_t *p_value, uint32_t *p_epoch)
{
    uint32_t mask = serial_enter_critical();
    *p_epoch = s_rx_epoch;
    if (s_rx_blocked) {
        byte_ring_flush(&s_rx_ring);
        if (!s_recovery_needed && !s_recovering)
            s_rx_blocked = 0U;
        serial_exit_critical(mask);
        return SERIAL_READ_GAP;
    }
    int available = byte_ring_read_byte(&s_rx_ring, p_value);
    serial_exit_critical(mask);
    return available ? SERIAL_READ_BYTE : SERIAL_READ_EMPTY;
}

uint32_t serial_transport_rx_epoch(void)
{
    __DMB();
    return s_rx_epoch;
}

HAL_StatusTypeDef serial_transport_send_frame(const uint8_t *p_data, uint16_t length)
{
    if (s_p_serial_uart == NULL || p_data == NULL || length == 0U || length > SERIAL_TX_RING_SIZE)
        return HAL_ERROR;
    if (s_recovering || s_recovery_needed)
        return HAL_BUSY;
    /* Main is the only producer; callback releases tail but never modifies head.
     * Copy outside IRQ mask, so even an entire frame cannot delay TIM10. */
    if (!byte_ring_write(&s_tx_ring, p_data, length)) {
        ++s_counters.tx_queue_full;
        return HAL_BUSY;
    }
    uint32_t mask = serial_enter_critical();
    serial_transport_kick_tx();
    serial_exit_critical(mask);
    return HAL_OK; /* Accepted into queue; asynchronous errors are in diagnostics. */
}

void serial_transport_service(void)
{
    if (s_p_serial_uart == NULL)
        return;
    if (s_recovery_needed) {
        /* Disable only communication IRQs. Blocking abort timeout still has
         * SysTick, and TIM10 remains enabled throughout hardware recovery. */
        s_recovering = 1U;
        HAL_NVIC_DisableIRQ(USART6_IRQn);
        HAL_NVIC_DisableIRQ(DMA2_Stream1_IRQn);
        HAL_NVIC_DisableIRQ(DMA2_Stream6_IRQn);
        HAL_StatusTypeDef status = HAL_UART_Abort(s_p_serial_uart);
        if (status == HAL_OK) {
            __HAL_UART_CLEAR_OREFLAG(s_p_serial_uart);
            s_counters.tx_discarded_bytes += byte_ring_count(&s_tx_ring);
            byte_ring_flush(&s_tx_ring); /* DMA has stopped before memory reuse. */
            s_tx_active_length = 0U;
            s_rx_position = 0U;
            HAL_NVIC_ClearPendingIRQ(USART6_IRQn);
            HAL_NVIC_ClearPendingIRQ(DMA2_Stream1_IRQn);
            HAL_NVIC_ClearPendingIRQ(DMA2_Stream6_IRQn);
            status = HAL_UARTEx_ReceiveToIdle_DMA(s_p_serial_uart, s_dma_rx, sizeof(s_dma_rx));
            if (status == HAL_OK) {
                s_recovery_needed = 0U;
                ++s_counters.recoveries;
            }
        }
        s_recovering = 0U;
        HAL_NVIC_EnableIRQ(DMA2_Stream1_IRQn);
        HAL_NVIC_EnableIRQ(DMA2_Stream6_IRQn);
        HAL_NVIC_EnableIRQ(USART6_IRQn);
    }
    uint32_t mask = serial_enter_critical();
    serial_transport_kick_tx();
    serial_exit_critical(mask);
}

void serial_transport_get_stats(serial_transport_stats_t *p_stats)
{
    uint32_t mask = serial_enter_critical();
    *p_stats = s_counters;
    serial_exit_critical(mask);
}
