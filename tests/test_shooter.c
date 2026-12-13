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
static uint8_t follow_target=1u; /*模拟电机能否跟随位置目标*/
static uint8_t command_valid; /*已收到位置指令*/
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
    CHECK(h==&hfdcan1 && v>0.0f,"position command stays on CAN1 with a positive speed limit");
    loader_target=p; loader_speed_limit=v; command_valid=1u;
}
void CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id)
{ (void)h; if(id != CAN1_DM_LOADER_TX_ID) { printf("FAIL: position-speed enable id 0x%lX\n",(unsigned long)id); failures++; } loader_enable++; shooter_motor[0].ERR=1u; }
void CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id)
{ (void)h; if(id != CAN1_DM_LOADER_TX_ID) { printf("FAIL: position-speed disable id 0x%lX\n",(unsigned long)id); failures++; } loader_disable++; shooter_motor[0].ERR=0u; command_valid=0u; }
void CAN_cmd_friction(FDCAN_HandleTypeDef *h,int16_t r,int16_t l)
{ (void)h; right_command=r; left_command=l; }
void Vofa_Send4Float(float a,float b,float c,float d) {}
/*按发送的速度上限模拟输出轴，堵转时位置保持不动*/
static void step_n(unsigned n)
{
    for(unsigned i=0u;i<n;i++) /*模拟控制周期序号*/
    {
        float delta=0.0f; /*本周期实际输出轴位移，rad*/
        if(follow_target && command_valid && shooter_motor[0].ERR==1u)
            delta=fmaxf(-loader_speed_limit*0.002f,
                        fminf(loader_speed_limit*0.002f,loader_target-shooter_motor[0].DM_ecd));
        shooter_motor[0].DM_ecd+=delta;
        shooter_motor[0].DM_speed_rad_s=delta/0.002f;
        tick+=2u;
        Shooter_Step();
    }
}

/*只准备已完成上电回零的拨弹环境，专门验证运行切换*/
static void prepare_loader_run(void)
{
    memset(&Main_Control,0,sizeof(Main_Control));
    memset(&BTB_Message,0,sizeof(BTB_Message));
    memset(shooter_motor,0,sizeof(shooter_motor));
    remote_online=1u;
    referee_online=0u;
    shooter_test=1u;
    follow_target=0u;
    command_valid=0u;
    Main_Control.Control_type=Control_Mode;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    Shooter_Init();
    loader_home.state=LOADER_HOME_RUN;
    loader_home.enabled=1u;
    Shooter_Control.loader_home_done=1u;
    shooter_motor[0].ERR=1u;
}

/*运行到卡弹判定刚完成的那个周期，保留尚未执行的退让*/
static void reach_jam_edge(void)
{
    Main_Control.Shoot_mode=Shoot_Keep;
    for(unsigned i=0u;i<400u && shooter_state.reverse_ticks==0u;i++) /*卡弹等待周期序号*/
        step_n(1);
    CHECK(shooter_state.reverse_ticks!=0u,"test reaches the actual jam transition");
}

/*复现卡弹边沿松手、退让结束松手以及安全恢复后的旧动作残留*/
static void test_loader_stop_edges(void)
{
    float stopped; /*停止边沿应锁定的位置，rad*/
    float goal; /*重新单发的一齿终点，rad*/

    prepare_loader_run();
    reach_jam_edge();
    stopped=Shooter_Control.loader_position_rad;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    CHECK(fabsf(loader_target-stopped)<0.0001f,
          "release on the jam-detected tick discards the old continuous target");
    follow_target=1u;
    step_n(500);
    CHECK(fabsf(Shooter_Control.loader_position_rad-stopped)<0.0001f,
          "idle cannot creep toward an abandoned continuous target");

    prepare_loader_run();
    reach_jam_edge();
    while(shooter_state.reverse_ticks!=0u)
        step_n(1);
    stopped=Shooter_Control.loader_position_rad;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    CHECK(fabsf(loader_target-stopped)<0.0001f,
          "release on the final reverse tick discards the old reverse target");
    follow_target=1u;
    step_n(500);
    CHECK(fabsf(Shooter_Control.loader_position_rad-stopped)<0.0001f,
          "idle after reverse completion has no slow residual travel");

    prepare_loader_run();
    reach_jam_edge();
    step_n(30);
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    goal=Shooter_Control.loader_position_rad+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    step_n(1);
    CHECK(shooter_state.reverse_ticks==0u && fabsf(loader_target-goal)<0.0001f,
          "switch from reverse to single clears relief and sends the new one-tooth endpoint");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    follow_target=1u;
    step_n(600);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.0001f,
          "single after continuous reverse completes once and stays still");

    prepare_loader_run();
    reach_jam_edge();
    step_n(30);
    Main_Control.Control_type=Security_Mode;
    step_n(1);
    CHECK(!shooter_state.one_active && shooter_state.reverse_ticks==0u,
          "security clears both single and reverse actions");
    shooter_motor[0].DM_ecd=0.7f; /*失能期间人为移动机构的位置*/
    stopped=0.7f;
    Main_Control.Control_type=Control_Mode;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One; /*模拟未松拨轮时主控恢复产生的首周期单发*/
    step_n(1);
    CHECK(!Shooter_Control.loader_busy && fabsf(loader_target-stopped)<0.0001f,
          "re-enable consumes the stale first request and synchronizes current position");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(199);
    Main_Control.Shoot_mode=Shoot_Keep;
    follow_target=1u;
    step_n(600);
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s==0.0f &&
          fabsf(Shooter_Control.loader_position_rad-stopped)<0.0001f,
          "holding the dial through safety cannot resume old continuous feeding");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    goal=Shooter_Control.loader_position_rad+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    step_n(1);
    CHECK(Shooter_Control.loader_busy,"a fresh dial operation can start a new single after safety");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(600);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.0001f,
          "fresh single after safety still travels exactly one tooth");

    stopped=Shooter_Control.loader_target_rad;
    Main_Control.Shoot_mode=Shoot_Stop;
    follow_target=0u;
    for(unsigned i=0u;i<100u;i++) /*模拟静止时反馈微小抖动的周期序号*/
    {
        shooter_motor[0].DM_ecd=stopped+((i&1u)?0.001f:-0.001f);
        step_n(1);
    }
    CHECK(fabsf(Shooter_Control.loader_target_rad-stopped)<0.0001f,
          "idle captures the target once instead of chasing feedback noise each tick");
}

int main(void)
{
    float start; /*本轮拨弹起点，rad*/
    float tooth_target; /*单发一齿的固定终点，rad*/
    unsigned enables_before; /*切换安全档前的使能次数*/
    unsigned reverse_periods; /*一次卡弹退让持续的周期数*/
    unsigned reversals=0u; /*连续卡弹时观察到的退让次数*/
    uint8_t was_reversing=0u; /*上周期是否正在退让*/

    shooter_test=1u;
    referee_online=0u;
    Main_Control.Control_type=Control_Mode;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    shooter_motor[0].DM_ecd=0.12f;
    Shooter_Init();
    step_n(499);
    CHECK(loader_enable==0u,"reference boot waits one second before enabling");
    step_n(500);
    CHECK(loader_enable>0u && Shooter_Control.loader_home_done,"boot homing finishes");
    CHECK(fabsf(Shooter_Control.loader_target_rad-SHOOTER_LOADER_SLOT_RAD)<0.001f,
          "reference homing chooses the next positive tooth, not the nearest tooth");

    /*单发固定一齿，摩擦轮掉速和经过500ms都不能提前结束*/
    start=Shooter_Control.loader_position_rad;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    follow_target=0u;
    step_n(1);
    tooth_target=start+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    CHECK(fabsf(loader_target-tooth_target)<0.001f,"one press immediately sends exactly one fixed tooth target");
    CHECK(Shooter_Control.loader_busy,"single shot is active");
    shooter_motor[1].speed_rpm=-6200;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(260);
    CHECK(Shooter_Control.loader_busy && fabsf(loader_target-tooth_target)<0.001f,
          "neither friction drop nor the old 500ms timeout cancels a position shot");
    follow_target=1u;
    step_n(100);
    CHECK(!Shooter_Control.loader_busy,"single finishes at its tooth position");
    CHECK(fabsf(Shooter_Control.loader_position_rad-tooth_target)<0.001f,"single actual travel is one tooth");
    CHECK(fabsf(Shooter_Control.heat-10.0f)<0.01f,"single contributes heat only once");
    step_n(400);
    CHECK(Shooter_Control.loader_home_done && !Shooter_Control.loader_home_active,
          "single completion never starts another homing cycle");

    /*模式脉冲重复停留不应重复发弹；忙时到来的请求不排队*/
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    start=Shooter_Control.loader_position_rad;
    step_n(1);
    Main_Control.single_shot_seq++;
    step_n(400);
    CHECK(fabsf(Shooter_Control.loader_position_rad-start-SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD)<0.001f,
          "held Shoot_One and a busy-time request do not create extra teeth");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);

    /*连发按参考位置积分，松手停止，不安排停发回零*/
    Main_Control.Shoot_mode=Shoot_Keep;
    step_n(100);
    CHECK(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION>0.0f,"continuous fire feeds normally");
    start=Shooter_Control.loader_position_rad;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    tooth_target=Shooter_Control.loader_target_rad;
    step_n(500);
    CHECK(Shooter_Control.loader_velocity_rad_s==0.0f && !Shooter_Control.loader_home_active,
          "continuous release stops without delayed homing");
    CHECK(fabsf(Shooter_Control.loader_position_rad-tooth_target)<0.001f,
          "idle does not drift toward an abandoned continuous target");

    /*卡弹采用参考200ms宽限、500ms低速、500ms退让，反复卡弹不额外锁三次*/
    follow_target=0u;
    Main_Control.Shoot_mode=Shoot_Keep;
    step_n(340);
    CHECK(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION>0.0f,
          "a stall cannot trigger relief before grace plus confirmation");
    step_n(20);
    CHECK(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION<0.0f,
          "persistent low speed triggers reverse relief");
    reverse_periods=0u;
    while(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION<0.0f && reverse_periods<300u)
    {
        CHECK(fabsf(fabsf(Shooter_Control.loader_velocity_rad_s)-5.23598775f)<0.001f,
              "reference relief uses 500 motor rpm through the 10:1 gearbox");
        reverse_periods++;
        step_n(1);
    }
    CHECK(reverse_periods>=235u && reverse_periods<=250u,"reverse phase lasts 500ms including already elapsed ticks");
    for(unsigned i=0u;i<2600u;i++) /*持续堵转的控制周期序号*/
    {
        uint8_t reversing; /*当前周期是否反转*/
        step_n(1);
        reversing=(uint8_t)(Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION<0.0f);
        if(reversing && !was_reversing)
            reversals++;
        was_reversing=reversing;
    }
    CHECK(reversals>=4u && Shooter_Control.fault==0u,"reference jam recovery keeps retrying without a new three-retry lock");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s==0.0f,"release cancels reverse recovery");

    /*单发卡弹退让后仍回到同一个一齿终点*/
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    start=Shooter_Control.loader_position_rad;
    step_n(1);
    tooth_target=start+SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(360);
    CHECK(Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s*SHOOTER_LOADER_DIRECTION<0.0f,
          "single position stall uses reference jam relief");
    follow_target=1u;
    step_n(700);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-tooth_target)<0.001f,
          "single relief resumes the original tooth instead of adding another tooth");

    /*现有裁判许可、掉线和摩擦轮输出不因拨弹重写失效*/
    shooter_test=0u;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    CHECK(!Shooter_Control.loader_busy,"normal mode still requires referee permission");
    shooter_test=1u;
    Main_Control.Shoot_mode=Shoot_Keep;
    step_n(1);
    shooter_motor[0].init_flag=1u;
    step_n(1);
    CHECK(Shooter_Control.loader_velocity_rad_s==0.0f && Shooter_Control.fault==3u,"loader feedback loss stops loader");
    CHECK(Shooter_Control.right_fric_pid.set==-6500.0f && Shooter_Control.left_fric_pid.set==6500.0f,
          "loader loss leaves friction speed targets unchanged");
    shooter_motor[0].init_flag=0u;
    Main_Control.Control_type=Security_Mode;
    enables_before=loader_enable;
    step_n(1);
    CHECK(right_command==0 && left_command==0 && loader_disable>0u,"security still disables motors");
    Main_Control.Control_type=Control_Mode;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(500);
    CHECK(loader_enable>enables_before && Shooter_Control.loader_home_done && !Shooter_Control.loader_home_active,
          "security recovery re-enables without homing again");
    Main_Control.Shoot_mode=Shoot_Stop;
    shooter_motor[1].speed_rpm=-6500;
    shooter_motor[2].speed_rpm=6500;
    step_n(1);
    CHECK(right_command>0 && left_command<0,"leaving fire mode still brakes both friction wheels");

    /*参考回零失败只停拨弹，不拖住摩擦轮任务*/
    follow_target=0u;
    shooter_motor[0].DM_ecd=0.12f;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    Shooter_Init();
    step_n(4000);
    CHECK(Shooter_Control.fault==4u && !Shooter_Control.loader_home_done,"unreachable homing locks loader fault");
    enables_before=loader_enable;
    Main_Control.Control_type=Security_Mode;
    step_n(1);
    Main_Control.Control_type=Control_Mode;
    step_n(500);
    CHECK(loader_enable==enables_before && Shooter_Control.fault==4u,"mode changes do not restart failed homing");
    test_loader_stop_edges();
    printf("shooter: %u failure(s)\n",failures);
    return failures!=0u;
}
