#include <stdio.h>
#include <string.h>
#include "../Task/ShooterTask.c"
#include "../APP/app_PID.c"
static unsigned failures;
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
static uint32_t tick;
static int16_t left_command, right_command;
static float loader_target, loader_speed_limit;
static unsigned loader_enable, loader_disable;
static uint8_t remote_online=1, referee_online=1, auto_ready=1;
motor_measure_t shooter_motor[3];
Main_Control_t Main_Control;
BTB_Message_struct BTB_Message;
PC_Data_t PC_data;
FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan2={FDCAN2};
TickType_t xTaskGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
void vTaskDelayUntil(TickType_t *t,TickType_t n) { (void)t; (void)n; }
uint8_t BTB_RefereeIsValid(void) { return referee_online; }
uint8_t MainControl_IsOnline(void) { return remote_online; }
uint8_t Gimbal_AutoFireReady(void) { return auto_ready; }
motor_measure_t *get_Shooter_loader_motor_measure_point(void) { return &shooter_motor[0]; }
motor_measure_t *get_Shooter_right_motor_measure_point(void) { return &shooter_motor[1]; }
motor_measure_t *get_Shooter_left_motor_measure_point(void) { return &shooter_motor[2]; }
void CAN_cmd_dm_pos_speed(FDCAN_HandleTypeDef *h,uint32_t id,float p,float v)
{
    (void)h;
    if (id != CAN1_DM_LOADER_TX_ID) { printf("FAIL: loader frame id %u\n",(unsigned)id); failures++; }
    loader_target=p; loader_speed_limit=v;
}
void CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id)
{ (void)h; if (id != CAN1_DM_LOADER_ID) { printf("FAIL: enable id %u\n",(unsigned)id); failures++; } loader_enable++; }
void CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id)
{ (void)h; if (id != CAN1_DM_LOADER_ID) { printf("FAIL: disable id %u\n",(unsigned)id); failures++; } loader_disable++; }
void CAN_cmd_friction(FDCAN_HandleTypeDef *h,int16_t r,int16_t l)
{ (void)h; right_command=r; left_command=l; }
static void step_n(unsigned n)
{
    for (unsigned i=0;i<n;i++) { tick += 2u; Shooter_Step(); }
}

int main(void)
{
    Main_Control.Control_type=Control_Mode; Main_Control.Shoot_mode=Shoot_Fric_On;
    BTB_Message.Shoot_Heat_flag=1; BTB_Message.HP_state=1;
    BTB_Message.shoot_heat_limit=120; BTB_Message.cooling_value=30;
    Shooter_Init();
    shooter_motor[0].init_flag=0;

    /* 上电必须等 1 s、使能、正转到齿位并保持 300 ms 后才放行正常拨弹。 */
    step_n(600);
    CHECK(Shooter_Control.loader_home_done==0,"normal firing stays inhibited while homing");
    CHECK(loader_enable>0,"homing enables the DM4310 loader");
    step_n(400);
    CHECK(Shooter_Control.loader_home_done==1,"12-tooth homing finishes before normal firing");
    CHECK(Shooter_Control.loader_home_active==0 && Shooter_Control.fault==0,"homing leaves no active or latched fault");
    CHECK(fabsf(loader_target)<1e-3f,"homing holds the tooth zero when the loader already sits on it");

    /* 单发：固定输出轴角速度，位置目标随速度推进。 */
    Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
    CHECK(Shooter_Control.loader_busy,"single shot starts immediately");
    CHECK(fabsf(Shooter_Control.loader_velocity_rad_s-5.8f)<0.01f,
          "single shot uses the output-shaft loader speed");
    float target_before=Shooter_Control.loader_target_rad;
    step_n(5);
    CHECK(Shooter_Control.loader_target_rad>target_before,
          "position target advances at the requested loader speed");
    CHECK(loader_speed_limit>=5.7f,"loader frame carries a positive speed limit");

    shooter_motor[1].speed_rpm=-6500; shooter_motor[2].speed_rpm=6500;
    step_n(3);
    shooter_motor[1].speed_rpm=-6400;
    step_n(12);
    CHECK(!Shooter_Control.loader_busy,"friction drop completes the single shot");
    CHECK(Shooter_Control.heat>8 && Shooter_Control.heat<11,
          "a completed single shot contributes heat exactly once");

    /* 连发：摩擦轮连续达速后按热量限速拨弹。 */
    Main_Control.Shoot_mode=Shoot_Keep;
    shooter_motor[1].speed_rpm=-6500; shooter_motor[2].speed_rpm=6500;
    step_n(12);
    CHECK(Shooter_Control.fric_ready,"sustained friction speed arms continuous fire");
    step_n(2);
    CHECK(Shooter_Control.loader_velocity_rad_s>7.0f &&
          Shooter_Control.loader_velocity_rad_s<=SHOOTER_LOADER_KEEP_RAD_S+0.01f,
          "continuous fire requests the heat-limited loader speed");

    /* 卡弹：供弹方向低速 500 ms 后反转 500 ms 退让。 */
    unsigned reverses=0;
    for (unsigned i=0;i<420;i++)
    {
        step_n(1);
        if (Shooter_Control.loader_velocity_rad_s<-10.0f) reverses++;
    }
    CHECK(reverses>0,"sustained low speed triggers a reverse jam relief");
    CHECK(shooter_state.jam_retries>0,"a jam relief consumes a retry slot");

    /* 反复卡弹超过重试上限后锁存故障并停止拨弹。 */
    step_n(4000);
    CHECK(Shooter_Control.fault==2,"repeated jams latch a fault instead of reversing forever");
    CHECK(fabsf(Shooter_Control.loader_velocity_rad_s)<1e-3f,"latched fault stops the loader");

    /* 安全模式失能拨弹电机。 */
    Main_Control.Control_type=Security_Mode;
    step_n(3);
    CHECK(loader_disable>0,"security mode disables the DM4310 loader");
    CHECK(Shooter_Control.fault==0,"security mode clears the latched jam fault");

    /* 独立台架没有裁判反馈：开关仅放行热量限制，保留回零和掉线停机。 */
    CHECK(shooter_test==0u,"bench switch is off at boot");
    referee_online=0;
    memset(&BTB_Message,0,sizeof(BTB_Message));
    Main_Control.Control_type=Control_Mode;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    Shooter_Init();
    shooter_test=1;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    CHECK(!Shooter_Control.loader_home_done && !Shooter_Control.loader_busy,
          "bench mode still waits for loader homing");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1000);
    CHECK(Shooter_Control.loader_home_done,"bench loader homing completes without referee");
    shooter_test=0;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s==0.0f,
          "default mode blocks loader fire without referee");
    shooter_test=1;
    Main_Control.single_shot_seq++;
    step_n(1);
    CHECK(Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s>0.0f,
          "bench mode permits an actual single-shot loader command without referee");
    Main_Control.Shoot_mode=Shoot_Keep;
    step_n(12);
    CHECK(Shooter_Control.fric_ready && Shooter_Control.loader_velocity_rad_s>0.0f &&
          Shooter_Control.loader_velocity_rad_s<=SHOOTER_KEEP_MAX_FREQ*SHOOTER_LOADER_RAD_S_PER_HZ+0.01f,
          "bench continuous fire has a nonzero locally limited speed without cooling data");
    shooter_test=0;
    step_n(1);
    CHECK(Shooter_Control.loader_velocity_rad_s==0.0f,
          "clearing bench mode immediately restores referee gating");
    shooter_test=1;
    shooter_motor[0].init_flag=1;
    step_n(1);
    CHECK(Shooter_Control.loader_velocity_rad_s==0.0f && right_command==0 && left_command==0,
          "bench mode cannot override motor feedback loss");
    shooter_motor[0].init_flag=0;
    Main_Control.Control_type=Security_Mode;
    step_n(1);
    CHECK(right_command==0 && left_command==0 && Shooter_Control.loader_velocity_rad_s==0.0f,
          "bench mode cannot override security mode");
    Main_Control.Control_type=Control_Mode;
    remote_online=0;
    step_n(1);
    CHECK(right_command==0 && left_command==0 && Shooter_Control.loader_velocity_rad_s==0.0f,
          "bench mode cannot override remote loss");

    printf("shooter: %u failure(s)\n",failures); return failures != 0;
}
