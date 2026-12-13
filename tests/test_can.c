#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../BSP/BSP_FDCAN.c"
static unsigned failures;
static uint8_t pending, payload[8], tx[8];
static FDCAN_RxHeaderTypeDef header;
static uint32_t tx_id;
static void *tx_bus;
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
{ tx_id=t->Identifier; tx_bus=h->Instance; memcpy(tx,b,8); return HAL_OK; }
static void receive(uint32_t id,uint16_t ecd,uint32_t length)
{
    memset(payload,0,8); payload[0]=(uint8_t)(ecd>>8); payload[1]=(uint8_t)ecd;
    header=(FDCAN_RxHeaderTypeDef){id,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,length};
    pending=1; HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
}
static void receive_dm(FDCAN_HandleTypeDef *bus,uint32_t id,uint8_t motor_id,uint16_t position,uint32_t length)
{
    const uint8_t data[8]={motor_id,(uint8_t)(position>>8),(uint8_t)position,0x12,0x34,0x56,40,41};
    memcpy(payload,data,8);
    header=(FDCAN_RxHeaderTypeDef){id,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,length};
    pending=1; HAL_FDCAN_RxFifo0Callback(bus,0);
}
int main(void)
{
    CHECK(gimbal_motor[0].init_flag==1 && gimbal_motor[1].init_flag==1,"gimbal feedback starts offline");
    receive_dm(&hfdcan1,0x12,2,1000,8);
    CHECK(gimbal_motor[0].init_flag==1 && gimbal_motor[0].raw_ecd==0,
          "CAN1 no longer accepts Pitch feedback");
    receive_dm(&hfdcan3,0x12,2,2000,8);
    uint16_t pitch_word=gimbal_motor[0].raw_ecd;
    CHECK(gimbal_motor[0].init_flag==0 && pitch_word==2000 && gimbal_motor[0].ID==2,
          "CAN3 DM4310 ID 2 feedback updates Pitch");
    receive_dm(&hfdcan3,0x12,2,3000,4);
    CHECK(gimbal_motor[0].raw_ecd==pitch_word, "short motor frame cannot alter feedback");
    receive_dm(&hfdcan1,0x12,2,3000,8);
    CHECK(gimbal_motor[0].raw_ecd==pitch_word,"old Pitch bus cannot overwrite CAN3 feedback");

    receive_dm(&hfdcan3,0x11,1,4000,8);
    CHECK(gimbal_motor[1].init_flag==1,"Yaw feedback is ignored on CAN3");
    receive_dm(&hfdcan1,0x11,1,4000,8);
    CHECK(gimbal_motor[1].init_flag==1,"retired DM Yaw feedback is ignored");
    CHECK(shooter_motor[0].init_flag==0 && shooter_motor[0].raw_ecd==4000,
          "loader also accepts the 0x11 master-id alias");
    const uint8_t yaw_feedback[8]={0x0f,0xa0,0xff,0xc4,0xff,0x9c,60,0xff};
    memcpy(payload,yaw_feedback,8);
    header=(FDCAN_RxHeaderTypeDef){0x205,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,8};
    pending=1; HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
    CHECK(gimbal_motor[1].init_flag==0 && gimbal_motor[1].raw_ecd==4000 &&
          gimbal_motor[1].speed_rpm==-60 && gimbal_motor[1].given_current==-100 &&
          gimbal_motor[1].temperate==60 && gimbal_motor[1].ERR==0,
          "CAN1 GM6020 ID 1 decodes DJI feedback and ignores reserved fault byte");
    CHECK(fabsf(gimbal_motor[1].DM_ecd-4000.0f*6.283185307f/8192.0f)<1e-5f,
          "GM6020 feedback preserves the radian coordinate used by calibration and chassis");

    motor_measure_t *fold=NULL;
    if(sizeof(gimbal_motor)/sizeof(gimbal_motor[0])>=3)fold=&gimbal_motor[2];
    CHECK(fold!=NULL,"a third feedback record is reserved for the folding DM4310");
    if(fold!=NULL)
    {
        CHECK(fold->init_flag==1,"fold feedback starts offline");
        receive_dm(&hfdcan1,0x13,3,5000,8);
        receive_dm(&hfdcan2,0x13,3,5000,8);
        CHECK(fold->init_flag==1,"fold feedback is ignored outside CAN3");
        receive_dm(&hfdcan3,0x13,3,5000,8);
        CHECK(fold->init_flag==0 && fold->raw_ecd==5000 && fold->ID==3,
              "CAN3 ID 3 feedback updates the independent folding motor");
        CHECK(gimbal_motor[0].raw_ecd==pitch_word && gimbal_motor[1].raw_ecd==4000,
              "fold feedback does not alter Pitch or Yaw");
        CHECK(fold->T_MOS==40 && fold->T_Rotor==41 && isfinite(fold->DM_ecd) && isfinite(fold->Torque),
              "fold uses the existing complete DM feedback decoder");
        receive_dm(&hfdcan3,0x13,3,6000,4);
        CHECK(fold->raw_ecd==5000,"short fold feedback is ignored");
        for(unsigned i=0;i<=FDCAN_OFFLINE_MAX;i++)fold->heart_beat(fold);
        CHECK(fold->init_flag==1,"fold heartbeat can detect offline state");
        receive_dm(&hfdcan3,0x13,3,6000,8);
        CHECK(fold->init_flag==0 && fold->offline_cnt==0,"new fold feedback restores heartbeat state");
        CHECK(get_Gimbal_fold_motor_measure_point()==fold,"fold getter returns its own feedback record");
    }

    CAN_TX_init(&hTxHeader);
    CAN_cmd_yaw(&hfdcan1,32000);
    CHECK(tx_bus==FDCAN1 && tx_id==0x1ff && tx[0]==0x61 && tx[1]==0xa8,
          "GM6020 ID1 positive voltage is clamped to 25000 in the first slot");
    CHECK(tx[2]==0 && tx[3]==0 && tx[4]==0 && tx[5]==0 && tx[6]==0 && tx[7]==0,
          "Yaw output leaves the other three slots zero");
    CAN_cmd_yaw(&hfdcan1,-32000);
    CHECK(tx[0]==0x9e && tx[1]==0x58,"GM6020 negative voltage is clamped to -25000");
    CAN_cmd_yaw(&hfdcan1,0);
    CHECK(tx[0]==0 && tx[1]==0,"GM6020 stop sends zero voltage");
    CAN_cmd_dm_enable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    CHECK(tx_bus==FDCAN3 && tx_id==3 && tx[7]==0xFC,"fold enable uses CAN3 ID 3");
    CAN_cmd_dm_disable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    CHECK(tx_bus==FDCAN3 && tx_id==3 && tx[7]==0xFD,"fold disable uses CAN3 ID 3");
    CAN_cmd_dm_clear_error(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    CHECK(tx_bus==FDCAN3 && tx_id==3 && tx[7]==0xFB,"fold clear-error uses CAN3 ID 3");
    CAN_cmd_dm_mit(&hfdcan3,CAN3_DM_FOLD_TX_ID,0,0,20,.5f,0);
    CHECK(tx_bus==FDCAN3 && tx_id==3,"existing MIT sender supports the folding motor on CAN3");

    /* 拨弹改为 CAN1 上的 DM4310：反馈 Master ID 0x15（兼容 0x11），位置速度模式指令 0x105。 */
    receive_dm(&hfdcan1,0x15,5,7000,8);
    CHECK(shooter_motor[0].init_flag==0 && shooter_motor[0].raw_ecd==7000 && shooter_motor[0].ID==5,
          "CAN1 ID 5 feedback updates the DM4310 loader");
    receive_dm(&hfdcan1,0x15,5,8000,4);
    CHECK(shooter_motor[0].raw_ecd==7000,"short loader feedback is ignored");
    receive(0x201,6000,8);
    receive(0x201,8000,8);
    CHECK(shooter_motor[0].raw_ecd==7000 && shooter_motor[0].ID==5,
          "the retired M2006 frame cannot overwrite the DM4310 loader");

    CAN_cmd_dm_pos_speed(&hfdcan1,CAN1_DM_LOADER_TX_ID,1.25f,2.5f);
    float loader_position=0.0f, loader_speed=0.0f;
    memcpy(&loader_position,tx,4); memcpy(&loader_speed,tx+4,4);
    CHECK(tx_bus==FDCAN1 && tx_id==0x105,"loader position/speed frame uses 0x100+motor ID");
    CHECK(fabsf(loader_position-1.25f)<1e-6f && fabsf(loader_speed-2.5f)<1e-6f,
          "loader frame carries the output-shaft position and speed limit");
    printf("can: %u failure(s)\n",failures); return failures != 0;
}
