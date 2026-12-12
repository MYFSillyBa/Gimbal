#include <stdio.h>
#include <string.h>
#include <math.h>
#include "FreeRTOS.h"
#include "host_uart.h"
#include "../BSP/bsp_uart.c"
#include "../BSP/BSP_VT03.c"
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "../APP/app_DBUS.c"
#pragma GCC diagnostic pop
#include "../APP/app_IMU.c"
#include "../APP/app_PC.c"
#include "irq_under_test.h"
USART_TypeDef test_uart2, test_uart4, test_uart8, test_uart6, test_uart10;
static DMA_Stream_TypeDef stream2,stream4,stream8,stream6;
DMA_HandleTypeDef hdma_usart2_rx={.Instance=&stream2};
static DMA_HandleTypeDef dma4={.Instance=&stream4},dma8={.Instance=&stream8},dma6={.Instance=&stream6};
UART_HandleTypeDef huart2={.Instance=USART2,.hdmarx=&hdma_usart2_rx};
UART_HandleTypeDef huart4={.Instance=UART4,.hdmarx=&dma4};
UART_HandleTypeDef huart8={.Instance=UART8,.hdmarx=&dma8};
UART_HandleTypeDef huart6={.Instance=USART6,.hdmarx=&dma6};
BTB_Message_struct BTB_Message;
void Vofa_RxCallback(const uint8_t *b,uint16_t n){(void)b;(void)n;}
uint8_t *Vofa_GetRxBuffer(void){return NULL;}
static unsigned failures, starts, fail_start;
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *h) { h->hdmarx->Instance->CR=0; return HAL_OK; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *h,uint8_t *b,uint16_t n)
{ starts++; if(fail_start) return HAL_ERROR; h->RxXferSize=n; h->hdmarx->Instance->NDTR=n; h->hdmarx->Instance->CR=DMA_SxCR_EN|DMA_SxCR_CIRC; return HAL_OK; }
HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *h,uint8_t *b,uint16_t n) { return HAL_OK; }
void HAL_UART_IRQHandler(UART_HandleTypeDef *h) {}
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *d) {}
static void hi83(uint8_t f[50],float yaw)
{
    memset(f,0,50); f[0]=0x5a; f[1]=0xa5; f[2]=44; f[6]=0x83; f[10]=0x0b;
    memcpy(f+46,&yaw,4); uint16_t crc=0; crc16_update(&crc,f,4); crc16_update(&crc,f+6,44);
    f[4]=(uint8_t)crc; f[5]=(uint8_t)(crc>>8);
}
int main(void)
{
    DBus_Control_init();
    CHECK(stream6.NDTR <= sizeof(sbus_rx_buf[0]), "initial DBUS DMA length fits a bank");
    HAL_UARTEx_RxEventCallback(&huart6, 0u);
    CHECK(stream6.NDTR <= sizeof(sbus_rx_buf[1]), "DBUS rearm fits the second bank");
    HAL_UARTEx_RxEventCallback(&huart6, 0u);
    CHECK(stream6.NDTR <= sizeof(sbus_rx_buf[0]), "DBUS rearm fits the first bank");

    uint8_t f[50]; hi83(f,10); IMU_control_init();
    CHECK(huart4.RxXferSize==IMU_RX_BUF_NUM && stream4.NDTR==IMU_RX_BUF_NUM, "UART4 transfer fits its actual DMA bank");
    memcpy(imu_rx_buf[0],f,32); HAL_UARTEx_RxEventCallback(&huart4,32);
    CHECK(mpu_data.init_flag!=0, "HT half-frame does not publish attitude");
    memcpy(imu_rx_buf[0]+32,f+32,18); HAL_UARTEx_RxEventCallback(&huart4,50);
    CHECK(mpu_data.init_flag==0 && fabsf(mpu_data.INS_angle[0]-10)<.01f, "IDLE completes a frame spanning HT");
    mpu_data.offline_cnt=3; HAL_UARTEx_RxEventCallback(&huart4,50);
    CHECK(mpu_data.offline_cnt==3, "duplicate IDLE position does not replay data");
    hi83(f,22); memcpy(imu_rx_buf[0]+50,f,14); HAL_UARTEx_RxEventCallback(&huart4,64);
    memcpy(imu_rx_buf[0],f+14,36); HAL_UARTEx_RxEventCallback(&huart4,36);
    CHECK(fabsf(mpu_data.INS_angle[0]-22)<.01f && stream4.NDTR==64, "IMU frame crosses circular DMA boundary without rearming");
    HAL_UART_ErrorCallback(&huart4); CHECK(mpu_data.init_flag!=0, "UART4 error invalidates attitude immediately");
    fail_start=1; BSP_USART_IMU_Service(); fail_start=0; BSP_USART_IMU_Service();
    CHECK(imu_dma_restart_pending==0 && huart4.RxXferSize==64, "failed HAL restart is retried by service");
    VT03_Control_init(); memset(vt03_rx_buf[0],0,42); vt03_rx_buf[0][0]=0xa9; vt03_rx_buf[0][1]=0x53;
    vt03_rx_buf[0][7]=0x10; stream2.NDTR=21; test_uart2.ISR=UART_FLAG_IDLE;
    USART2_IRQHandler();
    CHECK(g_vt03_frame_ok_count==1 && stream2.NDTR==42, "real USART2 IRQ dispatches VT03 IDLE and rearms");
    memcpy(vt03_rx_buf[0]+21,vt03_rx_buf[0],21); stream2.NDTR=0; hdma_usart2_rx.flags=1;
    DMA1_Stream6_IRQHandler();
    CHECK(g_vt03_frame_ok_count==3 && stream2.NDTR==42, "real DMA IRQ handles full VT03 bank");
    printf("uart: %u failure(s)\n",failures); return failures!=0;
}
