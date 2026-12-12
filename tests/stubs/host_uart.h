#ifndef HOST_UART_H
#define HOST_UART_H
#include <stdint.h>
#include "fdcan.h"
typedef struct { uint32_t CR, NDTR, PAR, M0AR, M1AR, FCR; } DMA_Stream_TypeDef;
typedef struct TestDMA { DMA_Stream_TypeDef *Instance; uint32_t flags; struct { unsigned Mode; } Init; } DMA_HandleTypeDef;
typedef struct { uint32_t CR1, CR3, RDR, ISR; } USART_TypeDef;
typedef struct TestUART {
    USART_TypeDef *Instance;
    DMA_HandleTypeDef *hdmarx;
    uint32_t ReceptionType, RxXferSize, RxState, ErrorCode, gState;
} UART_HandleTypeDef;
extern USART_TypeDef test_uart2, test_uart4, test_uart8, test_uart6, test_uart10;
extern UART_HandleTypeDef huart2, huart4, huart8, huart6;
extern DMA_HandleTypeDef hdma_usart2_rx;
#define USART2 (&test_uart2)
#define UART4 (&test_uart4)
#define UART8 (&test_uart8)
#define USART6 (&test_uart6)
#define USART10 (&test_uart10)
#define RESET 0u
#define SET_BIT(r,b) ((r) |= (b))
#define CLEAR_BIT(r,b) ((r) &= ~(b))
#define DMA_SxCR_EN 1u
#define DMA_SxCR_DBM (1u<<18)
#define DMA_SxCR_CT (1u<<19)
#define DMA_SxCR_CIRC (1u<<8)
#define DMA_SxCR_TCIE (1u<<4)
#define DMA_SxCR_HTIE (1u<<3)
#define DMA_SxCR_TEIE (1u<<2)
#define DMA_SxCR_DMEIE (1u<<1)
#define DMA_SxFCR_FEIE (1u<<7)
#define USART_CR3_DMAR (1u<<6)
#define USART_CR3_EIE 1u
#define UART_FLAG_ORE (1u<<3)
#define UART_FLAG_FE (1u<<1)
#define UART_FLAG_NE (1u<<2)
#define UART_FLAG_PE 1u
#define UART_FLAG_IDLE (1u<<4)
#define UART_IT_IDLE UART_FLAG_IDLE
#define UART_CLEAR_OREF UART_FLAG_ORE
#define UART_CLEAR_FEF UART_FLAG_FE
#define UART_CLEAR_NEF UART_FLAG_NE
#define UART_CLEAR_PEF UART_FLAG_PE
#define UART_CLEAR_IDLEF UART_FLAG_IDLE
#define HAL_UART_ERROR_NONE 0u
#define HAL_UART_ERROR_ORE 1u
#define HAL_UART_ERROR_FE 2u
#define HAL_UART_ERROR_NE 4u
#define HAL_UART_ERROR_PE 8u
#define HAL_UART_ERROR_DMA 16u
#define HAL_UART_RECEPTION_TOIDLE 1u
#define HAL_UART_STATE_READY 0u
#define HAL_UART_RXEVENT_IDLE 1u
#define HAL_UART_RXEVENT_TC 2u
#define __HAL_DMA_DISABLE(h) CLEAR_BIT((h)->Instance->CR,DMA_SxCR_EN)
#define __HAL_DMA_ENABLE(h) SET_BIT((h)->Instance->CR,DMA_SxCR_EN)
#define __HAL_DMA_SET_COUNTER(h,n) ((h)->Instance->NDTR=(n))
#define __HAL_DMA_GET_COUNTER(h) ((h)->Instance->NDTR)
#define __HAL_DMA_GET_TC_FLAG_INDEX(h) 1u
#define __HAL_DMA_GET_HT_FLAG_INDEX(h) 2u
#define __HAL_DMA_GET_TE_FLAG_INDEX(h) 4u
#define __HAL_DMA_GET_DME_FLAG_INDEX(h) 8u
#define __HAL_DMA_GET_FE_FLAG_INDEX(h) 16u
#define __HAL_DMA_CLEAR_FLAG(h,f) ((h)->flags &= ~(f))
#define __HAL_DMA_GET_FLAG(h,f) ((h)->flags & (f))
#define __HAL_UART_ENABLE_IT(h,f) SET_BIT((h)->Instance->CR1,(f))
#define __HAL_UART_GET_IT_SOURCE(h,f) ((h)->Instance->CR1 & (f))
#define __HAL_UART_CLEAR_FLAG(h,f) CLEAR_BIT((h)->Instance->ISR,(f))
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *,uint8_t *,uint16_t);
void HAL_UART_IRQHandler(UART_HandleTypeDef *);
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *);
#endif
