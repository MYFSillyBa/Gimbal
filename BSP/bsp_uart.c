/**
 * @file    bsp_uart.c
 * @brief   UART receive BSP. VT03 uses a DBUS-style IDLE DMA path.
 */

#include "bsp_uart.h"
#include "BSP_VT03.h"
#include "app_DBUS.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "Vofa.h"
#include "stm32h723xx.h"

/* ----------------------- External HAL handles ----------------------------- */
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart6;

/* ----------------------- Receive buffers ---------------------------------- */
extern uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];

#define VT03_DMA_RX_LENGTH      VT03_DMA_BUFFER_SIZE

static void USER_USART_DBUS_RxHandler(UART_HandleTypeDef *huart, uint16_t size);
static void USER_USART_VT03_RxHandler(UART_HandleTypeDef *huart,
                                      uint8_t from_transfer_complete);
static void USER_USART_PC_RxHandler(UART_HandleTypeDef *huart, uint16_t size);
static void USER_USART_IMU_RxHandler(UART_HandleTypeDef *huart, uint16_t size);
static void USART_RxDMA_VT03_Init(UART_HandleTypeDef *huart,
                                  uint32_t *buf0, uint32_t *buf1,
                                  uint32_t data_len);
static void VT03_DMA_Rearm(UART_HandleTypeDef *huart);
static void VT03_UART_ClearError(UART_HandleTypeDef *huart);
static void VT03_DMA_ClearState(UART_HandleTypeDef *huart);
static void VT03_DMA_EnableInterrupts(UART_HandleTypeDef *huart);

/* The DMA buffer is restarted before parsing. This copy keeps the input
 * stable while the parser runs and lets the UART continue receiving. */
static uint8_t vt03_dispatch_buf[VT03_DMA_RX_LENGTH];
static uint8_t *pc_dma_buf;
static uint16_t pc_dma_capacity;
static uint16_t pc_dma_position;
static volatile uint8_t pc_dma_restart_pending;
static uint8_t *imu_dma_buf;
static uint16_t imu_dma_capacity;
static uint16_t imu_dma_position;
static volatile uint8_t imu_dma_restart_pending;

/* debug counters: same style as chassis, extended to all UART rx events. */
volatile uint32_t g_uart_cb_count;
volatile uint32_t g_uart_dma_counter;
volatile uint16_t g_uart_rx_size;
volatile uint16_t g_uart2_vt03_rx_size;
volatile uint16_t g_uart2_vt03_dma_counter;
volatile uint8_t  g_uart2_vt03_event_type;
volatile uint8_t  g_uart2_vt03_completed_buffer;
volatile uint32_t g_uart2_vt03_m0ar;
volatile uint32_t g_uart2_vt03_m1ar;
volatile uint8_t  g_uart2_vt03_m0_header_0;
volatile uint8_t  g_uart2_vt03_m0_header_1;
volatile uint8_t  g_uart2_vt03_m1_header_0;
volatile uint8_t  g_uart2_vt03_m1_header_1;
volatile uint32_t g_uart2_vt03_tc_count;
volatile uint32_t g_uart2_vt03_idle_count;
volatile uint32_t g_uart2_vt03_error_count;
volatile uint32_t g_uart2_vt03_error_code;
volatile uint32_t g_uart2_vt03_restart_count;
volatile uint32_t g_uart2_vt03_restart_fail_count;

/* ===================================================================
 *  DMA Multi-Buffer Init - legacy receivers.
 *  CIRCULAR (CubeMX) + DBM.
 * =================================================================== */

static void USART_RxDMA_MultiBuffer_Init(UART_HandleTypeDef *huart,
                                         uint32_t *buf0, uint32_t *buf1,
                                         uint32_t data_len)
{
    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->RxXferSize    = data_len * 2;

    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);

    do {
        __HAL_DMA_DISABLE(huart->hdmarx);
    } while (((DMA_Stream_TypeDef *)huart->hdmarx->Instance)->CR & DMA_SxCR_EN);

    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    dma->PAR  = (uint32_t)&huart->Instance->RDR;
    dma->M0AR = (uint32_t)buf0;
    dma->M1AR = (uint32_t)buf1;
    dma->NDTR = data_len;
    SET_BIT(dma->CR, DMA_SxCR_DBM);

    __HAL_DMA_ENABLE(huart->hdmarx);
}

/* VT03 follows the proven DBUS receive path: one DMA bank with room for two
 * frames, stopped and rearmed on every UART IDLE event. */
static void USART_RxDMA_VT03_Init(UART_HandleTypeDef *huart,
                                  uint32_t *buf0, uint32_t *buf1,
                                  uint32_t data_len)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;

    (void)buf1;

    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->RxXferSize = data_len * 2u;

    do {
        __HAL_DMA_DISABLE(huart->hdmarx);
    } while ((dma->CR & DMA_SxCR_EN) != RESET);

    VT03_DMA_ClearState(huart);
    dma->PAR = (uint32_t)&huart->Instance->RDR;
    dma->M0AR = (uint32_t)buf0;
    dma->M1AR = 0u;
    dma->NDTR = data_len * 2u;
    VT03_DMA_EnableInterrupts(huart);

    VT03_UART_ClearError(huart);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR | USART_CR3_EIE);

    __HAL_DMA_ENABLE(huart->hdmarx);
}

static void VT03_DMA_Rearm(UART_HandleTypeDef *huart)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;

    do {
        __HAL_DMA_DISABLE(huart->hdmarx);
    } while ((dma->CR & DMA_SxCR_EN) != RESET);

    VT03_DMA_ClearState(huart);
    dma->PAR = (uint32_t)&huart->Instance->RDR;
    dma->M0AR = (uint32_t)vt03_rx_buf[0];
    dma->M1AR = 0u;
    __HAL_DMA_SET_COUNTER(huart->hdmarx, VT03_DMA_RX_LENGTH);
    VT03_DMA_EnableInterrupts(huart);

    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    huart->RxXferSize = VT03_DMA_RX_LENGTH;
    VT03_UART_ClearError(huart);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR | USART_CR3_EIE);

    __HAL_DMA_ENABLE(huart->hdmarx);
}

static void VT03_UART_ClearError(UART_HandleTypeDef *huart)
{
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_IDLEF |
                                 UART_CLEAR_OREF  |
                                 UART_CLEAR_FEF   |
                                 UART_CLEAR_NEF   |
                                 UART_CLEAR_PEF);
    huart->ErrorCode = HAL_UART_ERROR_NONE;
}

static void VT03_DMA_ClearState(UART_HandleTypeDef *huart)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    uint32_t flags = __HAL_DMA_GET_TC_FLAG_INDEX(huart->hdmarx) |
                     __HAL_DMA_GET_HT_FLAG_INDEX(huart->hdmarx) |
                     __HAL_DMA_GET_TE_FLAG_INDEX(huart->hdmarx) |
                     __HAL_DMA_GET_DME_FLAG_INDEX(huart->hdmarx) |
                     __HAL_DMA_GET_FE_FLAG_INDEX(huart->hdmarx);

    /* UART2 uses one ordinary DMA buffer. IDLE handles short packets and the
     * transfer-complete IRQ handles a full buffer when frames have no gap. */
    CLEAR_BIT(dma->CR, DMA_SxCR_DBM | DMA_SxCR_CT | DMA_SxCR_CIRC |
                       DMA_SxCR_TCIE | DMA_SxCR_HTIE |
                       DMA_SxCR_TEIE | DMA_SxCR_DMEIE);
    CLEAR_BIT(dma->FCR, DMA_SxFCR_FEIE);
    __HAL_DMA_CLEAR_FLAG(huart->hdmarx, flags);
}

static void VT03_DMA_EnableInterrupts(UART_HandleTypeDef *huart)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;

    SET_BIT(dma->CR, DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE);
    SET_BIT(dma->FCR, DMA_SxFCR_FEIE);
}

/* ===================================================================
 *  Init - called from app layer, same form as chassis DBUS init.
 * =================================================================== */

void BSP_USART_DBUS_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len)
{
    USART_RxDMA_MultiBuffer_Init(&huart6, buf0, buf1, buf_len);
}

void BSP_USART_VT03_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len)
{
    USART_RxDMA_VT03_Init(&huart2, buf0, buf1, buf_len);
}

void BSP_USART_PC_Init(uint8_t *buf, uint16_t buf_len)
{
    pc_dma_buf = buf;
    pc_dma_capacity = buf_len;
    pc_dma_restart_pending = 1u;
    BSP_USART_PC_Service();
}

void BSP_USART_PC_Service(void)
{
    /* 只重建 USART6 接收；TX、串口配置及其他接收器完全保留。 */
    if (pc_dma_restart_pending == 0u || pc_dma_buf == NULL || pc_dma_capacity == 0u) {
        return;
    }
    HAL_UART_AbortReceive(&huart8);
    __HAL_UART_CLEAR_FLAG(&huart8, UART_CLEAR_OREF | UART_CLEAR_NEF |
                         UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
    CLEAR_BIT(((DMA_Stream_TypeDef *)huart8.hdmarx->Instance)->CR, DMA_SxCR_DBM | DMA_SxCR_CT);
    pc_dma_position = 0u;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart8, pc_dma_buf, pc_dma_capacity) == HAL_OK) {
        pc_dma_restart_pending = 0u;
    }
}

void BSP_USART_IMU_Init(uint32_t *buf0, uint32_t *buf1, uint32_t buf_len)
{
    (void)buf1;
    imu_dma_buf = (uint8_t *)buf0;
    imu_dma_capacity = (uint16_t)buf_len;
    imu_dma_restart_pending = 1u;
    BSP_USART_IMU_Service();
}

void BSP_USART_IMU_Service(void)
{
    if (imu_dma_restart_pending == 0u || imu_dma_buf == NULL || imu_dma_capacity == 0u) return;
    HAL_UART_AbortReceive(&huart4);
    __HAL_UART_CLEAR_FLAG(&huart4, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
    CLEAR_BIT(((DMA_Stream_TypeDef *)huart4.hdmarx->Instance)->CR, DMA_SxCR_DBM | DMA_SxCR_CT);
    imu_dma_position = 0u;
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart4, imu_dma_buf, imu_dma_capacity) == HAL_OK) {
        imu_dma_restart_pending = 0u;
    }
}

static void USER_USART_DBUS_RxHandler(UART_HandleTypeDef *huart, uint16_t size)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;

    g_uart_cb_count++;
    g_uart_rx_size = size;
    g_uart_dma_counter = (uint32_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);

    if ((dma->CR & DMA_SxCR_CT) == RESET) {
        __HAL_DMA_DISABLE(huart->hdmarx);
        dma->CR |= DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, SBUS_RX_BUF_NUM);
        if (size == RC_FRAME_LENGTH) {
            app_DBUS_rx_callback(sbus_rx_buf[0], size);
        }
    } else {
        __HAL_DMA_DISABLE(huart->hdmarx);
        dma->CR &= ~DMA_SxCR_CT;
        __HAL_DMA_SET_COUNTER(huart->hdmarx, SBUS_RX_BUF_NUM);
        if (size == RC_FRAME_LENGTH) {
            app_DBUS_rx_callback(sbus_rx_buf[1], size);
        }
    }
}

static void USER_USART_VT03_RxHandler(UART_HandleTypeDef *huart,
                                      uint8_t from_transfer_complete)
{
    DMA_Stream_TypeDef *dma = (DMA_Stream_TypeDef *)huart->hdmarx->Instance;
    uint16_t remain;
    uint16_t size;

    do {
        __HAL_DMA_DISABLE(huart->hdmarx);
    } while ((dma->CR & DMA_SxCR_EN) != RESET);

    remain = (uint16_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    size = from_transfer_complete != 0u
         ? VT03_DMA_RX_LENGTH
         : (remain <= VT03_DMA_RX_LENGTH
            ? (uint16_t)(VT03_DMA_RX_LENGTH - remain)
            : 0u);

    g_uart_cb_count++;
    g_uart_rx_size = size;
    g_uart_dma_counter = remain;
    g_uart2_vt03_rx_size = size;
    g_uart2_vt03_dma_counter = remain;
    g_uart2_vt03_event_type = from_transfer_complete != 0u
                            ? (uint8_t)HAL_UART_RXEVENT_TC
                            : (uint8_t)HAL_UART_RXEVENT_IDLE;
    g_uart2_vt03_completed_buffer = 0u;
    g_uart2_vt03_m0ar = dma->M0AR;
    g_uart2_vt03_m1ar = dma->M1AR;
    g_uart2_vt03_m0_header_0 = vt03_rx_buf[0][0];
    g_uart2_vt03_m0_header_1 = vt03_rx_buf[0][1];
    g_uart2_vt03_m1_header_0 = vt03_rx_buf[1][0];
    g_uart2_vt03_m1_header_1 = vt03_rx_buf[1][1];
    if (from_transfer_complete != 0u) {
        g_uart2_vt03_tc_count++;
    } else {
        g_uart2_vt03_idle_count++;
    }

    if (size != 0u) {
        for (uint16_t index = 0u; index < size; index++) {
            vt03_dispatch_buf[index] = vt03_rx_buf[0][index];
        }
    }

    VT03_DMA_Rearm(huart);

    if (size != 0u) {
        VT03_rx_callback(vt03_dispatch_buf, size);
    }
}

static void USER_USART_PC_RxHandler(UART_HandleTypeDef *huart, uint16_t size)
{
    g_uart_cb_count++;
    g_uart_rx_size = size;
    g_uart_dma_counter = (uint32_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    if (pc_dma_restart_pending != 0u || size == 0u || size > pc_dma_capacity) {
        return;
    }
    PC_DMA_Ranges_t ranges = BSP_PC_DMA_Ranges(pc_dma_position, size, pc_dma_capacity);
    pc_dma_position = size;
    for (uint8_t i = 0u; i < 2u; i++) {
        if (ranges.length[i] != 0u) {
            app_PC_rx_callback(pc_dma_buf + ranges.offset[i], ranges.length[i]);
        }
    }
}

static void USER_USART_IMU_RxHandler(UART_HandleTypeDef *huart, uint16_t size)
{
    g_uart_cb_count++;
    g_uart_rx_size = size;
    g_uart_dma_counter = (uint32_t)__HAL_DMA_GET_COUNTER(huart->hdmarx);
    if (imu_dma_restart_pending != 0u || size == 0u || size > imu_dma_capacity) return;
    PC_DMA_Ranges_t ranges = BSP_PC_DMA_Ranges(imu_dma_position, size, imu_dma_capacity);
    imu_dma_position = size;
    for (uint8_t i = 0u; i < 2u; i++) {
        if (ranges.length[i] != 0u) {
            app_IMU_rx_callback(imu_dma_buf + ranges.offset[i], ranges.length[i]);
        }
    }
}

void bsp_uart_idle_handler(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        USER_USART_VT03_RxHandler(huart, 0u);
    }
}

void bsp_uart_irq_handler(UART_HandleTypeDef *huart)
{
    uint32_t isr;
    uint32_t error_code = HAL_UART_ERROR_NONE;

    if (huart == NULL || huart->Instance != USART2) {
        return;
    }

    isr = huart->Instance->ISR;
    if ((isr & UART_FLAG_ORE) != 0u) {
        error_code |= HAL_UART_ERROR_ORE;
    }
    if ((isr & UART_FLAG_FE) != 0u) {
        error_code |= HAL_UART_ERROR_FE;
    }
    if ((isr & UART_FLAG_NE) != 0u) {
        error_code |= HAL_UART_ERROR_NE;
    }
    if ((isr & UART_FLAG_PE) != 0u) {
        error_code |= HAL_UART_ERROR_PE;
    }

    if (error_code != HAL_UART_ERROR_NONE) {
        g_uart2_vt03_error_count++;
        g_uart2_vt03_error_code = error_code;
        VT03_ResetRxStream();
        VT03_DMA_Rearm(huart);
        g_uart2_vt03_restart_count++;
        return;
    }

    if (((isr & UART_FLAG_IDLE) != 0u) &&
        (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET)) {
        __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_IDLEF);
        bsp_uart_idle_handler(huart);
    }
}

void bsp_uart_dma_handler(DMA_HandleTypeDef *hdma)
{
    uint32_t transfer_error_flags;

    if (hdma == NULL || hdma != huart2.hdmarx) {
        return;
    }

    transfer_error_flags = __HAL_DMA_GET_TE_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_DME_FLAG_INDEX(hdma) |
                           __HAL_DMA_GET_FE_FLAG_INDEX(hdma);

    if (__HAL_DMA_GET_FLAG(hdma, transfer_error_flags) != 0u) {
        g_uart2_vt03_error_count++;
        g_uart2_vt03_error_code = HAL_UART_ERROR_DMA;
        VT03_ResetRxStream();
        VT03_DMA_Rearm(&huart2);
        g_uart2_vt03_restart_count++;
        return;
    }

    if (__HAL_DMA_GET_FLAG(hdma, __HAL_DMA_GET_TC_FLAG_INDEX(hdma)) != 0u) {
        USER_USART_VT03_RxHandler(&huart2, 1u);
    }
}

/* ===================================================================
 *  HAL UART Rx Event Callback - interrupt receive dispatch.
 * =================================================================== */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
    if (huart->Instance == USART2) {
        return;
    } else if (huart->Instance == USART6) {
        USER_USART_DBUS_RxHandler(huart, Size);
    } else if (huart->Instance == UART8) {
        USER_USART_PC_RxHandler(huart, Size);
        return; /* 循环 DMA 不停、不重装；HT/TC/IDLE 共用写入位置。 */
    } else if (huart->Instance == UART4) {
        USER_USART_IMU_RxHandler(huart, Size);
        return;
    } else if (huart->Instance == USART10) {
        Vofa_RxCallback(Vofa_GetRxBuffer(), Size);
        return;
    } else {
        return;
    }

    huart->ReceptionType = HAL_UART_RECEPTION_TOIDLE;
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);
    __HAL_DMA_ENABLE(huart->hdmarx);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART4) {
        app_IMU_rx_error();
        imu_dma_restart_pending = 1u;
        return;
    }
    if (huart->Instance == UART8) {
        app_PC_rx_error();
        pc_dma_restart_pending = 1u;
        /* HAL 错误处理结束后，在心跳任务重启，避免与 DMA abort 回调竞争。 */
        return;
    }
    if (huart->Instance != USART2) {
        return;
    }

    g_uart2_vt03_error_count++;
    g_uart2_vt03_error_code = huart->ErrorCode;

    /* Rebuild the single-buffer IDLE-DMA transfer so one bad byte cannot leave
     * VT03 reception permanently disabled. */
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                          UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
    VT03_ResetRxStream();
    USART_RxDMA_VT03_Init(huart, (uint32_t *)vt03_rx_buf[0],
                          (uint32_t *)vt03_rx_buf[1],
                          VT03_FRAME_LENGTH);
    g_uart2_vt03_restart_count++;
}
