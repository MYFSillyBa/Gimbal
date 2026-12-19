#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../Task/GimbalTask.c"
#include "../APP/app_PID.c"
static unsigned failures,fold_sends,fold_disables,fold_enables;
static fp32 sent_position,sent_kp,sent_kd,sent_torque;
static uint16_t keys;
static uint8_t online=1;
motor_measure_t gimbal_motor[3];
Main_Control_t Main_Control;
IMU_Data_t mpu_data;
PC_Data_t PC_data;
BTB_Message_struct BTB_Message;
FDCAN_HandleTypeDef hfdcan1={FDCAN1},hfdcan3={FDCAN3};
#define CHECK(c,m) do{if(!(c)){printf("FAIL: %s\n",m);failures++;}}while(0)
TickType_t xTaskGetTickCount(void){return 0;}
uint32_t HAL_GetTick(void){return 0;}
void vTaskDelayUntil(TickType_t *t,TickType_t n){(void)t;(void)n;}
void osDelay(unsigned n){(void)n;}
RC_ctrl_t *MainControl_GetNowInput(void){static RC_ctrl_t rc;return &rc;}
uint8_t MainControl_IsOnline(void){return online;}
uint8_t MainControl_IsKMOnline(void){return 0;}
uint8_t MainControl_KeyCheck(uint16_t k){return (uint8_t)(online && (keys&k)!=0);}
MainControl_StickInput_t MainControl_GetStickInput(void){return (MainControl_StickInput_t){0};}
uint8_t Allow_TurnAround(void){return 0;}
uint8_t BTB_RefereeIsValid(void){return 1;}
uint8_t PC_target_available(void){return 0;}
void PC_calculate_feedforward(const PC_Data_t *p,uint8_t a,const fp32 y[6],const fp32 z[6],PC_Feedforward_t *out)
{(void)p;(void)a;(void)y;(void)z;memset(out,0,sizeof(*out));}
void SendData_PC(void){}
motor_measure_t *get_Gimbal_pitch_motor_measure_point(void){return &gimbal_motor[0];}
motor_measure_t *get_Gimbal_yaw_motor_measure_point(void){return &gimbal_motor[1];}
motor_measure_t *get_Gimbal_fold_motor_measure_point(void){return &gimbal_motor[2];}
HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id){(void)h;if(id==3)fold_disables++;
    return HAL_OK;
}
HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id){(void)h;if(id==3)fold_enables++;
    return HAL_OK;
}
void CAN_cmd_dm_clear_error(FDCAN_HandleTypeDef *h,uint32_t id){(void)h;(void)id;}
void CAN_cmd_yaw(FDCAN_HandleTypeDef *h,int16_t v){(void)h;(void)v;}
void CAN_cmd_dm_mit_current(FDCAN_HandleTypeDef *h,uint32_t id,fp32 t){(void)h;(void)id;(void)t;}
void CAN_cmd_dm_mit(FDCAN_HandleTypeDef *h,uint32_t id,fp32 p,fp32 v,fp32 kp,fp32 kd,fp32 t)
{
    (void)h;
    if(id==3)
    {
        CHECK(v==0,"fold MIT position command keeps zero feedforward velocity");
        fold_sends++;sent_position=p;sent_kp=kp;sent_kd=kd;sent_torque=t;
    }
}
static void set_ecd(fp32 ecd){gimbal_motor[2].DM_ecd=ecd*6.28318530718f/8192.0f;}
static fp32 target_ecd(void){return sent_position*8192.0f/6.28318530718f;}

/* 折叠加双姿态所需的机械标定、Pitch 限位和在线状态。 */
static void reset(void)
{
    memset(gimbal_motor,0,sizeof(gimbal_motor));
    memset(&BTB_Message,0,sizeof(BTB_Message));
    online=1;keys=0;
    Main_Control.Control_type=Control_Mode;
    BTB_Message.init_flag=0;BTB_Message.HP_state=1;
    fold_lower_limit=0;fold_high_limit=2000;
    fold_extend_ecd=2000;fold_close_ecd=0;
    fold_speed_limit=1000;
    PITCH_FOLD_MIT_PARAM[0]=5;PITCH_FOLD_MIT_PARAM[1]=.5f;PITCH_FOLD_MIT_PARAM[2]=0;
    pitch_prefold_limit[0]=30;pitch_prefold_limit[1]=-30;
    pitch_afterfold_limit[0]=30;pitch_afterfold_limit[1]=-30;
    Gimbal_Calibration.pitch_level_rad=0;Gimbal_Calibration.pitch_min_deg=-30;
    Gimbal_Calibration.pitch_max_deg=30;Gimbal_Calibration.pitch_encoder_sign=1;
    Gimbal_Calibration.imu_pitch_sign=1;Gimbal_Calibration.imu_pitch_zero_deg=0;
    Gimbal_Calibration.yaw_forward_rad=0;Gimbal_Calibration.ready=1;
    mpu_data.init_flag=0;
    gimbal_motor[0].init_flag=0;gimbal_motor[1].init_flag=0;gimbal_motor[2].init_flag=0;
    Gimbal_Init();
    Gimbal_Control.active=1;
    set_ecd(2000);
    fold_sends=fold_disables=fold_enables=0;
}

int main(void)
{
    /* 1. 限位未配置时失能，且不发送任何位置指令。 */
    reset();fold_high_limit=0;Fold_control();
    CHECK(fold_disables>0 && fold_sends==0,"unconfigured limits inhibit folding");

    /* 2. 上电从伸展位识别姿态，保持原位并确认到位。 */
    reset();
    for(unsigned i=0;i<400;i++)Fold_control();
    CHECK(fold_enables>0,"fold enables after the rearm wait");
    CHECK(Gimbal_Control.fold_active,"fold becomes active after the rearm wait");
    CHECK(Gimbal_Control.fold_pose==1,"existing extend pose is recognized on power-up");
    CHECK(fabsf(target_ecd()-2000)<.02f,"target stays at the actual extend position instead of jumping");
    CHECK(Gimbal_Control.fold_ready,"extend pose is confirmed after the hold window");
    CHECK(sent_kp==5 && sent_kd==.5f,"fold uses its independent MIT gains");

    /* 3. E 按下沿切换一次，长按不重复切换。 */
    keys=KEY_E;Fold_control();
    CHECK(Gimbal_Control.fold_pose==2 && !Gimbal_Control.fold_ready,"E switches to the close pose once");
    for(unsigned i=0;i<20;i++)Fold_control();
    CHECK(Gimbal_Control.fold_pose==2,"holding E does not toggle again");

    /* 4. 目标按 fold_speed_limit 限速推进，每 2 ms 最多 2 刻度。 */
    fp32 before=fold_target_ecd;Fold_control();
    CHECK(before-fold_target_ecd<=2.001f && before-fold_target_ecd>0.0f,
          "target slew limit uses the 2 ms control period");
    for(unsigned i=0;i<1200;i++){set_ecd(fold_target_ecd);gimbal_motor[2].DM_speed_rad_s=-10;Fold_control();}
    CHECK(fabsf(fold_target_ecd)<.01f,"target reaches the close preset");
    gimbal_motor[2].DM_speed_rad_s=0;set_ecd(0);
    for(unsigned i=0;i<60;i++)Fold_control();
    CHECK(Gimbal_Control.fold_ready && Gimbal_Control.fold_pose==2,"close pose is confirmed after settling");

    /* 5. 再按 E 回到伸展位。 */
    keys=0;Fold_control();keys=KEY_E;Fold_control();
    CHECK(Gimbal_Control.fold_pose==1 && !Gimbal_Control.fold_ready,"a second E press selects extend again");
    keys=0;
    for(unsigned i=0;i<1200;i++){set_ecd(fold_target_ecd);gimbal_motor[2].DM_speed_rad_s=10;Fold_control();}
    gimbal_motor[2].DM_speed_rad_s=0;set_ecd(2000);
    for(unsigned i=0;i<60;i++)Fold_control();
    CHECK(Gimbal_Control.fold_ready,"extend pose is confirmed again");

    /* 6. Pitch 公共安全范围无效时暂停推进，不丢实际位置。 */
    pitch_prefold_limit[0]=0;pitch_prefold_limit[1]=0;
    keys=0;Fold_control();keys=KEY_E;Fold_control();
    fp32 held=fold_target_ecd;
    for(unsigned i=0;i<50;i++){set_ecd(held);Fold_control();}
    CHECK(fabsf(fold_target_ecd-held)<.01f,"unconfigured Pitch range pauses the fold travel");
    pitch_prefold_limit[0]=30;pitch_prefold_limit[1]=-30;

    /* 7. 各类失效都必须失能折叠，且不再发送位置指令。 */
    for(unsigned fault=0;fault<7;fault++)
    {
        reset();
        for(unsigned i=0;i<200;i++)Fold_control();
        unsigned before_disables=fold_disables,sends=fold_sends;
        if(fault==0)Main_Control.Control_type=Security_Mode;
        else if(fault==1)online=0;
        else if(fault==2)BTB_Message.init_flag=1;
        else if(fault==3)BTB_Message.HP_state=0;
        else if(fault==4)gimbal_motor[2].init_flag=1;
        else if(fault==5)gimbal_motor[2].ERR=8;
        else PITCH_FOLD_MIT_PARAM[1]=0;
        keys=KEY_E;Fold_control();
        CHECK(fold_disables>before_disables && fold_sends==sends,
              "fault disables folding without sending another position command");
    }

    /* 8. 反馈超出软件限位时不重新使能，也不跳向边界。 */
    reset();set_ecd(2500);Fold_control();
    CHECK(fold_disables>0 && fold_enables==0 && fold_sends==0,
          "feedback outside the limits stays disabled without jumping to the boundary");

    printf("fold presets: %u failure(s)\n",failures);return failures!=0;
}
