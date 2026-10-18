#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../BSP/BSP_FDCAN.c"
static unsigned failures;
static uint8_t pending, payload[8], tx[8];
static FDCAN_RxHeaderTypeDef header;
static uint32_t tx_id;
FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan2={FDCAN2}, hfdcan3={FDCAN3};
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
uint32_t HAL_GetTick(void) { return 100; }
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *h,FDCAN_FilterTypeDef *f) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b,uint32_t c,uint32_t d) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *h) { return HAL_OK; }
uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h,uint32_t f) { return pending; }
HAL_StatusTypeDef HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h,uint32_t f,FDCAN_RxHeaderTypeDef *r,uint8_t *b)
{ *r=header; memcpy(b,payload,8); pending=0; return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *h,uint32_t a,uint32_t b) { return HAL_OK; }
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *h,FDCAN_TxHeaderTypeDef *t,uint8_t *b)
{ tx_id=t->Identifier; memcpy(tx,b,8); return HAL_OK; }
static void receive(uint32_t id,uint16_t ecd,uint32_t length)
{
    memset(payload,0,8); payload[0]=(uint8_t)(ecd>>8); payload[1]=(uint8_t)ecd;
    header=(FDCAN_RxHeaderTypeDef){id,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,length};
    pending=1; HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
}
int main(void)
{
    receive(0x12,2,8);
    uint16_t pitch_word=gimbal_motor[0].raw_ecd;
    CHECK(gimbal_motor[0].init_flag==0, "CAN1 DM4310 ID 2 feedback is decoded");
    receive(0x12,1000,4);
    CHECK(gimbal_motor[0].raw_ecd==pitch_word, "short motor frame cannot alter feedback");
    receive(0x201,6000,8);
    CHECK(shooter_motor[0].flag_ecd==6000, "initial loader encoder is not mistaken for a wrap");
    receive(0x201,8000,8); receive(0x201,100,8);
    CHECK(shooter_motor[0].flag_ecd==8292, "loader position advances across encoder wrap");
    receive(0x201,8000,8);
    CHECK(shooter_motor[0].flag_ecd==8000, "loader reverse wrap retains position");
    printf("can: %u failure(s)\n",failures); return failures != 0;
}
