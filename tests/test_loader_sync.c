#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../BSP/BSP_FDCAN.c"
static unsigned failures;
static uint8_t pending, payload[8], tx[8];
static FDCAN_RxHeaderTypeDef header;
static uint32_t tx_id;
static void *tx_bus;
static uint8_t reject_query; /*模拟位置查询发送入队失败*/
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
{ tx_id=t->Identifier; tx_bus=h->Instance; memcpy(tx,b,8); return reject_query && tx_id==0x7ffu?HAL_ERROR:HAL_OK; }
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
/*只验证新增的位置查询和应答分流，不重复其他CAN功能测试*/
int main(void)
{
    const float positions[]={56.596f,-43.404f,0.0f}; /*电机保留的跨圈位置样本，rad*/
    float actual=0.0f; /*从生产驱动读取的位置，rad*/

    CAN_TX_init(&hTxHeader);
    for(unsigned i=0u;i<sizeof(positions)/sizeof(positions[0]);i++) /*位置应答样本序号*/
    {
        const uint16_t raw_before=shooter_motor[0].raw_ecd; /*查询前的普通反馈位置字*/
        const uint8_t online_before=shooter_motor[0].init_flag; /*查询前的普通反馈在线状态*/

        CAN_read_loader_position();
        CHECK(tx_bus==FDCAN1 && tx_id==0x7ffu && tx[0]==5u && tx[1]==0u && tx[2]==0x33u && tx[3]==0x50u,
              "position query addresses CAN1 loader5 register0x50 through0x7ff");
        CHECK(loader_read_tx_status==HAL_OK && loader_read_rx_count==0u,
              "a new query records its own successful enqueue and clears old receive records");
        CHECK(!CAN_get_loader_position(&actual),"a new query cannot reuse a previous position response");
        memset(payload,0,sizeof(payload));
        payload[0]=5u;
        payload[2]=0x33u;
        payload[3]=0x50u;
        memcpy(payload+4,&positions[i],sizeof(float));
        header=(FDCAN_RxHeaderTypeDef){0x15u,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,8u};
        pending=1u;
        HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
        CHECK(!CAN_get_loader_position(&actual),"a complete-position reply alone cannot pair with old ordinary feedback");
        CAN_retry_loader_position();
        CHECK(loader_position_ready && !loader_feedback_ready && loader_read_rx_count==1u &&
              tx_id==0x7ffu && tx[2]==0x33u && tx[3]==0x50u,
              "retry resends the query without discarding an already received position reply");
        CHECK(shooter_motor[0].raw_ecd==raw_before && shooter_motor[0].init_flag==online_before,
              "parameter replies are not misdecoded as16bit motor feedback");
        receive_dm(&hfdcan1,0x15u,5u,32768u,8u);
        CHECK(CAN_get_loader_position(&actual) && fabsf(actual-positions[i])<0.00001f,
              "fresh ordinary feedback and full position form the current query result");
        CAN_retry_loader_position();
        CHECK(CAN_get_loader_position(&actual) && fabsf(actual-positions[i])<0.00001f,
              "retry also preserves fresh ordinary feedback already received in this attempt");
    }
    /*参数自身携带电机ID，接收不应只依赖普通反馈的Master ID*/
    for(unsigned i=0u;i<2u;i++) /*本机ID及原有别名两种返回帧ID*/
    {
        const uint32_t reply_id=i?0x11u:0x05u; /*参数应答返回帧ID*/
        const float position=56.596f; /*完整位置应答，rad*/

        CAN_read_loader_position();
        receive_dm(&hfdcan1,0x15u,5u,32768u,8u);
        memset(payload,0,sizeof(payload));
        payload[0]=5u;
        payload[2]=0x33u;
        payload[3]=0x50u;
        memcpy(payload+4,&position,sizeof(position));
        header=(FDCAN_RxHeaderTypeDef){reply_id,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,8u};
        pending=1u;
        HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
        CHECK(CAN_get_loader_position(&actual) && fabsf(actual-position)<0.00001f,
              "position reply is recognized by motor ID and register before normal frame-ID routing");
        CHECK(loader_read_rx_count==1u && loader_read_rx_id==reply_id &&
              memcmp((const void *)loader_read_rx_data,payload,8u)==0,
              "query diagnostics preserve the actual response ID and bytes");
    }
    /*管理请求本身不能被误认为返回的实际位置*/
    CAN_read_loader_position();
    receive_dm(&hfdcan1,0x15u,5u,32768u,8u);
    memset(payload,0,sizeof(payload));
    payload[0]=5u;
    payload[2]=0x33u;
    payload[3]=0x50u;
    header=(FDCAN_RxHeaderTypeDef){0x7ffu,FDCAN_STANDARD_ID,FDCAN_DATA_FRAME,8u};
    pending=1u;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1,0);
    CHECK(!CAN_get_loader_position(&actual),"a register read request is not a position reply");
    receive_dm(&hfdcan1,0x15u,5u,32768u,8u);
    CHECK(shooter_motor[0].raw_ecd==32768u && shooter_motor[0].init_flag==0u,
          "ordinary loader feedback still follows its existing decoder");
    CHECK(!CAN_get_loader_position(&actual),
          "ordinary feedback alone cannot manufacture a complete-position answer");
    reject_query=1u;
    CAN_read_loader_position();
    CHECK(loader_read_tx_status==HAL_ERROR && loader_read_rx_count==0u,
          "query enqueue failure is captured even though the disable frame succeeded");
    printf("loader sync: %u failure(s)\n",failures);
    return failures!=0u;
}
