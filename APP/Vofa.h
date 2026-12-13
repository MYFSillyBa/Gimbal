#ifndef VOFA_H
#define VOFA_H

#include "struct_typedef.h"
#include <stdint.h>

/* VOFA 调试串口：USART10，921600，接收走 DMA 空闲中断，发送走 DMA。 */
#define VOFA_RX_BUF_NUM         128u

extern volatile uint32_t g_vofa_rx_count;   /* 已收到的 VOFA 帧数 */
extern volatile uint16_t g_vofa_last_len;   /* 最近一帧长度 */
extern volatile uint8_t  g_vofa_last_frame[VOFA_RX_BUF_NUM]; /* 最近一帧原始数据 */

/* 启动 USART10 的 DMA 空闲接收。 */
void Vofa_Init(void);
/* 把一帧原始数据复制到快照并重新挂起接收，由 bsp_uart 调用。 */
void Vofa_RxCallback(const uint8_t *buf, uint16_t len);
/* 返回接收缓冲首地址，供 bsp_uart 在回调中取数据。 */
uint8_t *Vofa_GetRxBuffer(void);
/* 发送 4 个 float 的 VOFA JustFloat 帧（20 字节，忙时跳过）。 */
void Vofa_Send4Float(fp32 data1, fp32 data2, fp32 data3, fp32 data4);

#endif /* VOFA_H */
