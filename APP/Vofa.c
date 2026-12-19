#include "Vofa.h"
#include "usart.h"
#include <string.h>

__attribute__((section(".AXI_SRAM"), aligned(32)))
static uint8_t vofa_tx_buf[32]; /* DMA 发送缓冲区，独占一个缓存行 */
__attribute__((section(".AXI_SRAM"), aligned(32)))
static uint8_t vofa_rx_buf[VOFA_RX_BUF_NUM]; /* RX DMA 缓冲区，避免放入 DTCM */
volatile uint32_t g_vofa_rx_count;   /* 已收到的 VOFA 帧数 */
volatile uint16_t g_vofa_last_len;   /* 最近一帧长度 */
volatile uint8_t  g_vofa_last_frame[VOFA_RX_BUF_NUM]; /* 最近一帧原始数据 */

/* 启动 USART10 的 DMA 空闲接收，VOFA 上位机发来的数据从这里进入。 */
void Vofa_Init(void)
{
    g_vofa_rx_count = 0u;
    g_vofa_last_len = 0u;
    SCB_InvalidateDCache_by_Addr(vofa_rx_buf, sizeof(vofa_rx_buf));
    (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, vofa_rx_buf, VOFA_RX_BUF_NUM);
}

/* 返回接收缓冲首地址，供 bsp_uart 在回调中取数据。 */
uint8_t *Vofa_GetRxBuffer(void)
{
    return vofa_rx_buf;
}

/* 保存一帧原始接收数据；HAL 已停掉接收时重新挂起。 */
void Vofa_RxCallback(const uint8_t *buf, uint16_t len)
{
    uint16_t copy = (len < VOFA_RX_BUF_NUM) ? len : VOFA_RX_BUF_NUM;

    g_vofa_last_len = copy;
    if(buf != NULL && copy > 0u)
    {
        SCB_InvalidateDCache_by_Addr(vofa_rx_buf, sizeof(vofa_rx_buf));
        memcpy((void *)g_vofa_last_frame, buf, copy);
    }
    g_vofa_rx_count++;

    if(huart10.RxState != HAL_UART_STATE_BUSY_RX)
    {
        SCB_InvalidateDCache_by_Addr(vofa_rx_buf, sizeof(vofa_rx_buf));
        (void)HAL_UARTEx_ReceiveToIdle_DMA(&huart10, vofa_rx_buf, VOFA_RX_BUF_NUM);
    }
}

/* 异步发送 JustFloat 帧，串口忙时跳过本帧，避免覆盖正在发送的数据。 */
void Vofa_Send4Float(fp32 data1, fp32 data2, fp32 data3, fp32 data4)
{
    if(huart10.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    memcpy(&vofa_tx_buf[0], &data1, sizeof(fp32));
    memcpy(&vofa_tx_buf[4], &data2, sizeof(fp32));
    memcpy(&vofa_tx_buf[8], &data3, sizeof(fp32));
    memcpy(&vofa_tx_buf[12], &data4, sizeof(fp32));
    vofa_tx_buf[16] = 0x00u;
    vofa_tx_buf[17] = 0x00u;
    vofa_tx_buf[18] = 0x80u;
    vofa_tx_buf[19] = 0x7fu;

    SCB_CleanDCache_by_Addr((uint32_t *)vofa_tx_buf, sizeof(vofa_tx_buf));
    (void)HAL_UART_Transmit_DMA(&huart10, vofa_tx_buf, 20u);
}
