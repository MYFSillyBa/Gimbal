#include <stdio.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#include "../Task/GimbalTask.c"
#include "../APP/app_PID.c"
static unsigned failures,fold_sends,fold_disables,fold_enables;
static fp32 sent_position,sent_kp,sent_kd,sent_torque;
static uint16_t keys;
static uint8_t online=1;
static unsigned task_cycles;
static jmp_buf task_exit;
motor_measure_t gimbal_motor[3];
Main_Control_t Main_Control;
IMU_Data_t mpu_data;
PC_Data_t PC_data;
BTB_Message_struct BTB_Message;
FDCAN_HandleTypeDef hfdcan1={FDCAN1},hfdcan3={FDCAN3};
#define CHECK(c,m) do{if(!(c)){printf("FAIL: %s\n",m);failures++;}}while(0)
TickType_t xTaskGetTickCount(void){return task_cycles*2;}
uint32_t HAL_GetTick(void){return task_cycles*2;}
static void set_ecd(fp32 ecd){gimbal_motor[2].DM_ecd=ecd*6.28318530718f/8192.0f;}
void vTaskDelayUntil(TickType_t *t,TickType_t n)
{
    task_cycles++;
    if(task_cycles==1){Main_Control.Control_type=Control_Mode;BTB_Message.init_flag=0;BTB_Message.HP_state=1;}
    if(task_cycles==105)keys=KEY_Q;
    if(task_cycles==110){keys=0;set_ecd(1080);}
    if(task_cycles==111)CHECK(fabsf(sent_position*8192/6.28318530718f-1080)<.02f,"task release holds actual fold position");
    if(task_cycles==112)online=0;
    if(task_cycles>=115)longjmp(task_exit,1);
}
RC_ctrl_t *MainControl_GetNowInput(void){static RC_ctrl_t rc;return &rc;}
uint8_t MainControl_IsOnline(void){return online;}
uint8_t MainControl_IsKMOnline(void){return online;}
uint8_t MainControl_KeyCheck(uint16_t k){return (uint8_t)(online && (keys&k)!=0);}
MainControl_StickInput_t MainControl_GetStickInput(void){return (MainControl_StickInput_t){0};}
uint8_t Allow_TurnAround(void){return 0;}
uint8_t BTB_RefereeIsValid(void){return 1;}
uint8_t PC_target_available(void){return 0;}
void PC_calculate_feedforward(const PC_Data_t *p,uint8_t a,const fp32 y[6],const fp32 z[6],PC_Feedforward_t *out){memset(out,0,sizeof(*out));}
void SendData_PC(void){}
motor_measure_t *get_Gimbal_pitch_motor_measure_point(void){return &gimbal_motor[0];}
motor_measure_t *get_Gimbal_yaw_motor_measure_point(void){return &gimbal_motor[1];}
motor_measure_t *get_Gimbal_fold_motor_measure_point(void){return &gimbal_motor[2];}
void CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id){if(id==3){CHECK(h->Instance==FDCAN3,"fold disable uses CAN3");fold_disables++;}}
void CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id){if(id==3){CHECK(h->Instance==FDCAN3,"fold enable uses CAN3");fold_enables++;}}
void CAN_cmd_dm_clear_error(FDCAN_HandleTypeDef *h,uint32_t id){}
void CAN_cmd_dm_mit_current(FDCAN_HandleTypeDef *h,uint32_t id,fp32 t){}
void CAN_cmd_dm_mit(FDCAN_HandleTypeDef *h,uint32_t id,fp32 p,fp32 v,fp32 kp,fp32 kd,fp32 t)
{
    if(id==3){CHECK(h->Instance==FDCAN3 && v==0,"fold uses MIT position with damping on CAN3 ID 3");
    fold_sends++;sent_position=p;sent_kp=kp;sent_kd=kd;sent_torque=t;}
}

static fp32 target_ecd(void){return sent_position*8192.0f/6.28318530718f;}
static void reset(void)
{
    memset(gimbal_motor,0,sizeof(gimbal_motor));memset(&BTB_Message,0,sizeof(BTB_Message));
    online=1;keys=0;task_cycles=0;Main_Control.Control_type=Control_Mode;BTB_Message.HP_state=1;
    fold_lower_limit=0;fold_high_limit=2000;fold_ecd_scale=20;fold_speed_limit=50000;
    PITCH_FOLD_MIT_PARAM[0]=5;PITCH_FOLD_MIT_PARAM[1]=.5f;PITCH_FOLD_MIT_PARAM[2]=0;
    Gimbal_Init();set_ecd(1000);pitch_fold_length=0;
    fold_sends=fold_disables=fold_enables=0;
}
static void warm(void){for(unsigned i=0;i<101;i++)Fold_control();}
int main(void)
{
    reset();fold_high_limit=0;Fold_control();
    CHECK(fold_disables>0 && fold_sends==0,"unconfigured limits inhibit folding");
    reset();set_ecd(-500);Fold_control();
    CHECK(fold_disables>0 && fold_enables==0 && fold_sends==0,"startup below lower limit stays disabled without jumping to boundary");
    reset();set_ecd(2500);Fold_control();
    CHECK(fold_disables>0 && fold_enables==0 && fold_sends==0,"startup above upper limit stays disabled without jumping to boundary");
    reset();warm();
    CHECK(fold_enables>0 && fold_sends>0 && fabsf(target_ecd()-1000)<.02f,"enable synchronizes to actual position");
    CHECK(sent_kp==5 && sent_kd==.5f,"fold uses its independent MIT gains");
    keys=KEY_Q;Fold_control();
    CHECK(fabsf(target_ecd()-1100)<.02f,"Q changes target by 5 times 20 virtual encoder counts");
    Fold_control();CHECK(fabsf(target_ecd()-1200)<.02f,"holding Q continues raising target");
    keys=KEY_E;Fold_control();CHECK(fabsf(target_ecd()-1100)<.02f,"holding E lowers target");
    keys=KEY_Q|KEY_E;Fold_control();CHECK(fabsf(target_ecd()-1000)<.02f,"E retains priority when Q and E are both pressed");
    set_ecd(1040);keys=0;Fold_control();CHECK(fabsf(target_ecd()-1040)<.02f,"release cancels pending travel and holds feedback position");
    set_ecd(1060);Fold_control();CHECK(fabsf(target_ecd()-1040)<.02f,"released target stays fixed instead of following drift");

    reset();set_ecd(1950);warm();keys=KEY_Q;
    for(unsigned i=0;i<20;i++)Fold_control();
    CHECK(fabsf(target_ecd()-2000)<.02f,"upper limit caps target while Q is held");
    keys=KEY_E;Fold_control();CHECK(fabsf(target_ecd()-1900)<.02f,"limit does not accumulate hidden demand before reversing");
    reset();set_ecd(50);warm();keys=KEY_E;
    for(unsigned i=0;i<20;i++)Fold_control();
    CHECK(fabsf(target_ecd())<.02f,"lower limit caps target while E is held");
    keys=KEY_Q;Fold_control();CHECK(fabsf(target_ecd()-100)<.02f,"reverse responds immediately at lower limit");

    reset();fold_speed_limit=1000;warm();keys=KEY_Q;Fold_control();
    CHECK(fabsf(target_ecd()-1002)<.02f,"target slew limit uses the actual 2ms control period");
    reset();fold_ecd_scale=-20;warm();keys=KEY_Q;Fold_control();
    CHECK(fabsf(target_ecd()-900)<.02f,"signed scale supports opposite mechanical installation direction");

    for(unsigned fault=0;fault<9;fault++)
    {
        reset();warm();unsigned before=fold_disables,sends=fold_sends;
        if(fault==0)Main_Control.Control_type=Security_Mode;
        else if(fault==1)online=0;
        else if(fault==2)BTB_Message.init_flag=1;
        else if(fault==3)BTB_Message.HP_state=0;
        else if(fault==4)gimbal_motor[2].init_flag=1;
        else if(fault==5)gimbal_motor[2].ERR=8;
        else if(fault==6)gimbal_motor[2].DM_ecd=NAN;
        else if(fault==7)gimbal_motor[2].DM_speed_rpm=INFINITY;
        else PITCH_FOLD_MIT_PARAM[1]=0;
        keys=KEY_Q;Fold_control();
        CHECK(fold_disables>before && fold_sends==sends,"fault disables folding without sending another position command");
    }
    reset();warm();keys=KEY_Q;Fold_control();online=0;Fold_control();
    online=1;keys=0;set_ecd(1400);warm();
    CHECK(fabsf(target_ecd()-1400)<.02f,"recovery synchronizes to new feedback instead of replaying old targets");
    online=0;Fold_control();online=1;set_ecd(-500);
    unsigned enables=fold_enables,sends=fold_sends;
    Fold_control();
    CHECK(fold_enables==enables && fold_sends==sends && !fold_enable_sent,"out-of-range recovery does not re-enable or send a boundary target");
    set_ecd(800);warm();
    CHECK(fabsf(target_ecd()-800)<.02f && Gimbal_Control.fold_active,"recovery resumes only after feedback returns inside limits");

    reset();Main_Control.Control_type=Security_Mode;
    if(setjmp(task_exit)==0)GimbalTask(NULL);
    CHECK(task_cycles==115,"gimbal task keeps scheduling through safety and rearm instead of returning");
    CHECK(fold_sends>100 && fold_disables>1,"task runs folding even while Yaw/Pitch are uncalibrated and stops on remote loss");
    printf("fold MIT control: %u failure(s)\n",failures);return failures!=0;
}

