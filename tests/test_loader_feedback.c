#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../BSP/BSP_FDCAN.c"

FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan2={FDCAN2}, hfdcan3={FDCAN3}; /*主机CAN句柄*/

uint32_t HAL_GetTick(void) { return 0u; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h,FDCAN_FilterTypeDef *f) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) { return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h,uint32_t f) { return 0u; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t f,FDCAN_RxHeaderTypeDef *r,uint8_t *b) { return HAL_ERROR; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *t,uint8_t *b) { return HAL_OK; }

int main(void)
{
    const float speeds[]={0.0f,8.37758f,-8.37758f,314.0f,-314.0f}; /*按截图VMAX=314编码的实测速度样本*/
    unsigned failures=0u; /*反馈解码失败数*/

    for(unsigned i=0u;i<sizeof(speeds)/sizeof(speeds[0]);i++) /*样本序号*/
    {
        const uint16_t velocity=(uint16_t)lroundf((speeds[i]+314.0f)/628.0f*4095.0f); /*真实电机12位速度字*/
        uint8_t data[8]={0x15u,0x80u,0x00u,0u,0u,0u,40u,41u}; /*电机ID5已使能的反馈报文*/
        motor_measure_t motor={0}; /*由生产解码器填写的电机反馈*/

        data[3]=(uint8_t)(velocity>>4);
        data[4]=(uint8_t)((velocity&0x0fu)<<4);
        get_motor_measure_dm_loader(&motor,data);
        if(fabsf(motor.DM_speed_rad_s-speeds[i])>0.154f)
        {
            printf("FAIL: loader speed %.5f decoded as %.5f\n",speeds[i],motor.DM_speed_rad_s);
            failures++;
        }
        if(fabsf(motor.DM_ecd)>0.001f || motor.ID!=5u || motor.ERR!=1u)
        {
            printf("FAIL: loader position or identity changed\n");
            failures++;
        }
    }
    printf("loader feedback: %u failure(s)\n",failures);
    return failures!=0u;
}
