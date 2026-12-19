#include <stdio.h>
#include <string.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "../APP/app_DBUS.c"
#pragma GCC diagnostic pop
#include "../BSP/BSP_VT03.c"
#include "../Task/MainControlTask.c"
#include "../Task/ShooterTask.c"
#include "../APP/app_PID.c"

static unsigned failures; /*完整发射链路的失败数*/
static uint32_t tick; /*模拟控制周期时刻，ms*/
static uint8_t loader_feedback_available=1u; /*模拟电机能否返回查询和普通反馈*/
static fp32 loader_read_position; /*模拟完整位置寄存器查询应答*/
static unsigned home_starts; /*实际进入回零运动的次数*/
static int16_t right_command, left_command; /*捕获的摩擦轮电流指令*/
volatile uint32_t loader_feedback_sequence;
motor_measure_t shooter_motor[3]; /*模拟三台发射电机反馈*/
BTB_Message_struct BTB_Message; /*模拟裁判和底盘状态*/
PC_Data_t PC_data; /*模拟视觉状态*/
volatile uint8_t Gimbal_turnaround_active; /*模拟云台掉头状态*/
FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan2={FDCAN2}; /*模拟发射CAN句柄*/
#define CHECK(c,m) do { if(!(c)) { printf("FAIL: %s\n",m); failures++; } } while(0)

TickType_t xTaskGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
void vTaskDelayUntil(TickType_t *t,TickType_t n) {}
void BSP_USART_DBUS_Init(uint32_t *a,uint32_t *b,uint32_t n) {}
void BSP_USART_VT03_Init(uint32_t *a,uint32_t *b,uint32_t n) {}
void Vofa_Send4Float(float a,float b,float c,float d) {}
void CAN_read_loader_position(void)
{
    CAN_retry_loader_position();
}
void CAN_retry_loader_position(void)
{
    CAN_cmd_dm_disable(&hfdcan1,CAN1_DM_LOADER_TX_ID);
    if(loader_feedback_available)
    {
        shooter_motor[0].init_flag=0u;
        loader_read_position=shooter_motor[0].DM_ecd;
    }
}
uint8_t CAN_get_loader_position(fp32 *position) { *position=loader_read_position; return loader_feedback_available; }
uint8_t BTB_RefereeIsValid(void) { return 0u; }
uint8_t Gimbal_AutoFireReady(void) { return 0u; }
uint8_t PC_target_available(void) { return 0u; }
uint8_t PC_next_aim_mode(uint8_t m) { return 0u; }
void Gimbal_RequestLeft90Toggle(void) {}
motor_measure_t *get_Shooter_loader_motor_measure_point(void) { return &shooter_motor[0]; }
motor_measure_t *get_Shooter_right_motor_measure_point(void) { return &shooter_motor[1]; }
motor_measure_t *get_Shooter_left_motor_measure_point(void) { return &shooter_motor[2]; }
HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id)
{
    CHECK(h==&hfdcan1 && id==0x105u,"loader enable uses CAN1 position-speed mode");
    shooter_motor[0].ERR=1u;
    loader_feedback_sequence++;
    return HAL_OK;
}
HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id)
{
    CHECK(h==&hfdcan1 && id==0x105u,"loader disable uses CAN1 position-speed mode");
    shooter_motor[0].ERR=0u;
    return HAL_OK;
}
void CAN_cmd_dm_pos_speed(FDCAN_HandleTypeDef *h,uint32_t id,float p,float v)
{
    CHECK(h==&hfdcan1 && id==0x105u && v>=0.0f,"loader position target uses CAN1 and a nonnegative speed limit");
    if(loader_home.state==LOADER_HOME_MOVE || loader_home.state==LOADER_HOME_HOLD)
    {
        CHECK(fabsf(p-loader_home.target_rad)<0.0001f,"homing exclusively owns the transmitted position target");
        CHECK(!BTB_Message.Fire_Control,"homing is never reported as normal feeding");
    }
    if(shooter_motor[0].ERR==1u)
    {
        const float delta=fmaxf(-v*0.002f,fminf(v*0.002f,p-shooter_motor[0].DM_ecd)); /*按速度上限模拟位移*/
        shooter_motor[0].DM_speed_rad_s=delta/0.002f;
        shooter_motor[0].DM_ecd+=delta;
    }
}
void CAN_cmd_friction(FDCAN_HandleTypeDef *h,int16_t r,int16_t l)
{
    CHECK(h==&hfdcan2,"friction commands stay on CAN2");
    right_command=r;
    left_command=l;
}

/*使用原始DBUS帧驱动真实解析、主控和发射代码，数据每14ms更新*/
static void drive(int16_t wheel,uint8_t s0,uint8_t s1,unsigned cycles)
{
    uint8_t frame[18]={0}; /*本轮拨轮和档位的原始接收帧*/
    uint64_t bits=(uint64_t)1024|((uint64_t)1024<<11)|((uint64_t)1024<<22)|
                  ((uint64_t)1024<<33)|((uint64_t)s0<<44)|((uint64_t)s1<<46); /*居中摇杆及档位位域*/
    uint16_t raw=(uint16_t)(wheel+1024); /*减中值前的拨轮值*/

    for(unsigned i=0;i<6;i++) /*摇杆和档位字节下标*/
        frame[i]=(uint8_t)(bits>>(8u*i));
    frame[16]=(uint8_t)raw;
    frame[17]=(uint8_t)(raw>>8);
    for(unsigned i=0;i<cycles;i++) /*本次控制周期序号*/
    {
        loader_home_state_e previous_home=loader_home.state; /*本周期执行前的回零状态*/

        if(i==0u || tick%14u==0u)
            app_DBUS_rx_callback(frame,sizeof(frame));
        if(tick%10u==0u)
            rc_ctrl.heart_beat(&rc_ctrl);
        update_control();
        Shooter_Step();
        if(previous_home!=LOADER_HOME_MOVE && loader_home.state==LOADER_HOME_MOVE)
            home_starts++;
        tick+=2u;
    }
}

int main(void)
{
    float start; /*原始DBUS触发前的拨弹位置，rad*/
    float goal; /*本次单发的一齿终点，rad*/

    shooter_test=1u;
    Shooter_Init();
    drive(0,RC_SW_UP,RC_SW_MID,1000);
    CHECK(MainControl_IsOnline() && Shooter_Control.loader_home_done,"DBUS-only bench initializes and homes");
    CHECK(home_starts==1u,"startup triggers exactly one homing movement");
    shooter_motor[1].speed_rpm=-6500;
    shooter_motor[2].speed_rpm=6500;

    start=Shooter_Control.loader_position_rad;
    goal=start+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    drive(700,RC_SW_UP,RC_SW_MID,1);
    CHECK(Main_Control.Shoot_mode==Shoot_One && Shooter_Control.loader_busy,"raw short dial press starts one shot");
    CHECK(fabsf(Shooter_Control.loader_target_rad-goal)<0.001f,"raw short press sends a fixed one-tooth target");
    drive(0,RC_SW_UP,RC_SW_MID,10);
    CHECK(Shooter_Control.loader_busy,"released dial lets the accepted position shot finish");
    shooter_motor[1].speed_rpm=-6200;
    drive(0,RC_SW_UP,RC_SW_MID,1);
    CHECK(Shooter_Control.loader_busy,"friction speed drop cannot end a position shot early");
    drive(0,RC_SW_UP,RC_SW_MID,500);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.001f,
          "short dial produces exactly one tooth and then holds");
    CHECK(home_starts==1u && Shooter_Control.loader_home_done,"single completion does not home again");
    shooter_motor[1].speed_rpm=-6500;

    start=Shooter_Control.loader_position_rad;
    drive(700,RC_SW_UP,RC_SW_MID,RC_FIRE_HOLD_COUNT-1u);
    CHECK(Main_Control.Shoot_mode==Shoot_Fric_On,"dial held below the existing threshold does not enter continuous mode");
    CHECK(fabsf(Shooter_Control.loader_position_rad-start-SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD)<0.001f,
          "initial phase of a long hold still moves just one tooth");
    drive(700,RC_SW_UP,RC_SW_MID,1);
    CHECK(Main_Control.Shoot_mode==Shoot_Keep,"raw dial hold switches at the unchanged configured threshold");
    drive(700,RC_SW_UP,RC_SW_MID,RC_FIRE_HOLD_COUNT);
    CHECK(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION>0.0f,"held dial continues normal feeding");
    drive(0,RC_SW_UP,RC_SW_MID,1);
    CHECK(Main_Control.Shoot_mode==Shoot_Fric_On && shooter_state.reverse_ticks==0u,
          "release completes the current tooth while keeping friction enabled");
    start=Shooter_Control.loader_target_rad;
    drive(0,RC_SW_UP,RC_SW_MID,500);
    CHECK(home_starts==1u && fabsf(Shooter_Control.loader_position_rad-start)<0.001f,
          "continuous release neither drifts nor starts delayed homing");
    drive(-700,RC_SW_UP,RC_SW_MID,20);
    CHECK(MainControl_IsOnline() && Main_Control.Control_type==Control_Mode,"opposite dial endpoint remains a valid DBUS frame");
    CHECK(Shooter_Control.right_fric_pid.set==-6500.0f && Shooter_Control.left_fric_pid.set==6500.0f,
          "both dial directions preserve friction speed targets");

    drive(0,RC_SW_MID,RC_SW_MID,80);
    drive(0,RC_SW_UP,RC_SW_DOWN,80);
    drive(0,RC_SW_UP,RC_SW_MID,1000);
    CHECK(home_starts==2u && Shooter_Control.loader_home_done,"each safety recovery homes exactly once");
    CHECK(shooter_motor[0].ERR==1u,"safety recovery enables loader and completes alignment");
    drive(700,RC_SW_UP,RC_SW_MID,RC_FIRE_HOLD_COUNT);
    drive(700,RC_SW_UP,RC_SW_DOWN,80);
    CHECK(!Shooter_Control.loader_busy && right_command==0 && left_command==0,"safety interrupts continuous feeding");
    drive(0,RC_SW_UP,RC_SW_MID,500);
    CHECK(home_starts==3u && !Shooter_Control.loader_busy && Shooter_Control.loader_home_done,"next safety recovery also completes one alignment");

    /*真实DBUS拨轮保持开火跨过安全档，退出安全也必须保持静止*/
    drive(700,RC_SW_UP,RC_SW_MID,RC_FIRE_HOLD_COUNT+100u);
    drive(700,RC_SW_UP,RC_SW_DOWN,1);
    start=roundf(Shooter_Control.loader_position_rad/SHOOTER_LOADER_SLOT_RAD)*SHOOTER_LOADER_SLOT_RAD;
    drive(700,RC_SW_UP,RC_SW_MID,RC_FIRE_HOLD_COUNT+500u);
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s==0.0f &&
          fabsf(Shooter_Control.loader_position_rad-start)<0.001f,
          "raw DBUS dial held across safety only aligns once and does not resume feeding");
    drive(0,RC_SW_UP,RC_SW_MID,10);
    drive(700,RC_SW_UP,RC_SW_MID,1);
    goal=start+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    CHECK(Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_target_rad-goal)<0.001f,
          "release and a fresh raw dial press restart exactly one tooth");
    drive(0,RC_SW_UP,RC_SW_MID,500);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.001f,
          "fresh single after safety completes and remains still");

    /*真实DBUS快拨三次，前一齿没完成也应累计下一齿*/
    start=Shooter_Control.loader_target_rad;
    for(unsigned i=0u;i<3u;i++) /*快速短拨序号*/
    {
        drive(700,RC_SW_UP,RC_SW_MID,7);
        drive(0,RC_SW_UP,RC_SW_MID,7);
    }
    goal=start+3.0f*SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    drive(0,RC_SW_UP,RC_SW_MID,500);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.001f,
          "three rapid raw DBUS presses execute all three teeth without busy-time loss");

    shooter_motor[0].init_flag=1u;
    loader_feedback_available=0u;
    drive(700,RC_SW_UP,RC_SW_MID,10);
    CHECK(Shooter_Control.fault==3u && Shooter_Control.loader_velocity_rad_s==0.0f,"loader feedback loss stops feeding");
    CHECK(Shooter_Control.right_fric_pid.set==-6500.0f && Shooter_Control.left_fric_pid.set==6500.0f,
          "loader loss leaves online friction targets unchanged");
    drive(0,RC_SW_UP,RC_SW_DOWN,1);
    CHECK(right_command==0 && left_command==0,"DBUS safety switch still sends zero friction current");
    printf("fire chain: %u failure(s)\n",failures);
    return failures!=0;
}
