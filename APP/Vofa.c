#include "Vofa.h"

#include "usart.h"
#include <string.h>

#define VOFA_TAIL_0                 0x00u
#define VOFA_TAIL_1                 0x00u
#define VOFA_TAIL_2                 0x80u
#define VOFA_TAIL_3                 0x7fu

__attribute__((section(".AXI_SRAM"), aligned(32)))
static uint8_t vofa_tx_buf[32];

void Vofa_Send4Float(fp32 data1, fp32 data2, fp32 data3, fp32 data4)
{
    if (huart10.gState != HAL_UART_STATE_READY) {
        return;
    }

    memcpy(&vofa_tx_buf[0],  &data1, sizeof(fp32));
    memcpy(&vofa_tx_buf[4],  &data2, sizeof(fp32));
    memcpy(&vofa_tx_buf[8],  &data3, sizeof(fp32));
    memcpy(&vofa_tx_buf[12], &data4, sizeof(fp32));

    vofa_tx_buf[16] = VOFA_TAIL_0;
    vofa_tx_buf[17] = VOFA_TAIL_1;
    vofa_tx_buf[18] = VOFA_TAIL_2;
    vofa_tx_buf[19] = VOFA_TAIL_3;

    SCB_CleanDCache_by_Addr((uint32_t *)vofa_tx_buf, sizeof(vofa_tx_buf));
    (void)HAL_UART_Transmit_DMA(&huart10, vofa_tx_buf, 20u);
}
