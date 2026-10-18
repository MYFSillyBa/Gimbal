/**
 * @file    bsp_uart.h
 * @brief   UART BSP layer. VT03 uses the DBUS-style UART IDLE DMA path.
 */

#ifndef BSP_UART_H
#define BSP_UART_H

#include "main.h"

void BSP_USART_DBUS_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len);
void BSP_USART_VT03_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len);
void BSP_USART_PC_Init(uint8_t *buf, uint16_t buf_len);
void BSP_USART_PC_Service(void);

/* HAL 循环 DMA 的 Size 是写入位置，不是本次字节数；满缓冲位置保留为 capacity。 */
typedef struct {
    uint16_t offset[2];
    uint16_t length[2];
} PC_DMA_Ranges_t;
static inline PC_DMA_Ranges_t BSP_PC_DMA_Ranges(uint16_t previous, uint16_t position, uint16_t capacity)
{
    PC_DMA_Ranges_t range = {{0u, 0u}, {0u, 0u}};
    if (capacity == 0u || previous > capacity || position == 0u || position > capacity || previous == position) {
        return range;
    }
    range.offset[0] = previous;
    if (position > previous) {
        range.length[0] = position - previous;
    } else {
        range.length[0] = capacity - previous;
        range.length[1] = position;
    }
    return range;
}
void BSP_USART_IMU_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len);
void BSP_USART_IMU_Service(void);

void bsp_uart_idle_handler(UART_HandleTypeDef *huart);
void bsp_uart_irq_handler(UART_HandleTypeDef *huart);
void bsp_uart_dma_handler(DMA_HandleTypeDef *hdma);

extern volatile uint32_t g_uart_cb_count;
extern volatile uint32_t g_uart_dma_counter;
extern volatile uint16_t g_uart_rx_size;

/* USART2 / VT03-only diagnostics. The generic counters above are shared by
 * all UART receivers and therefore cannot identify a VT03 event. */
extern volatile uint16_t g_uart2_vt03_rx_size;
extern volatile uint16_t g_uart2_vt03_dma_counter;
extern volatile uint8_t  g_uart2_vt03_event_type;
extern volatile uint8_t  g_uart2_vt03_completed_buffer;
extern volatile uint32_t g_uart2_vt03_m0ar;
extern volatile uint32_t g_uart2_vt03_m1ar;
extern volatile uint8_t  g_uart2_vt03_m0_header_0;
extern volatile uint8_t  g_uart2_vt03_m0_header_1;
extern volatile uint8_t  g_uart2_vt03_m1_header_0;
extern volatile uint8_t  g_uart2_vt03_m1_header_1;
extern volatile uint32_t g_uart2_vt03_tc_count;
extern volatile uint32_t g_uart2_vt03_idle_count;
extern volatile uint32_t g_uart2_vt03_error_count;
extern volatile uint32_t g_uart2_vt03_error_code;
extern volatile uint32_t g_uart2_vt03_restart_count;
extern volatile uint32_t g_uart2_vt03_restart_fail_count;

#endif /* BSP_UART_H */
