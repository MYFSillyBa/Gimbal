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
static unsigned loader_positions_sent; /*实际发送的位置速度报文数*/
static uint8_t remote_online=1, referee_online=1, auto_ready=1;
static uint8_t follow_target=1u; /*模拟电机能否跟随位置目标*/
static uint8_t wrapped_feedback; /*模拟电机保留完整位置，但普通反馈按25rad回绕*/
static fp32 real_position; /*电机内部完整位置，STM32复位时仍保留，rad*/
static fp32 read_position; /*电机寄存器查询返回的位置，rad*/
static unsigned position_reads; /*完整位置查询次数*/
static unsigned dropped_reads; /*模拟完整位置应答丢失次数*/
static uint8_t read_ready; /*完整位置应答已经到达*/
static uint8_t command_valid; /*已收到位置指令*/
volatile uint32_t loader_feedback_sequence;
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
    CHECK(h==&hfdcan1 && v>=0.0f,"position command uses CAN1 and a nonnegative speed limit");
    loader_positions_sent++;
    loader_target=p; loader_speed_limit=v; command_valid=1u;
}
static uint8_t reject_enable_request;
static uint8_t withhold_enable_feedback;

HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id)
{
    (void)h;
    if(id != CAN1_DM_LOADER_TX_ID) { printf("FAIL: position-speed enable id 0x%lX\n",(unsigned long)id); failures++; }
    loader_enable++;
    if(reject_enable_request)
        return HAL_ERROR;
    if(!withhold_enable_feedback)
    {
        shooter_motor[0].ERR=1u;
        shooter_motor[0].init_flag=0u;
        loader_feedback_sequence++;
    }
    return HAL_OK;
}
HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id)
{ (void)h; if(id != CAN1_DM_LOADER_TX_ID) { printf("FAIL: position-speed disable id 0x%lX\n",(unsigned long)id); failures++; } loader_disable++; shooter_motor[0].ERR=0u; command_valid=0u;
    return HAL_OK;
}
void CAN_cmd_friction(FDCAN_HandleTypeDef *h,int16_t r,int16_t l)
{ (void)h; right_command=r; left_command=l; }
void Vofa_Send4Float(float a,float b,float c,float d) {}
void CAN_read_loader_position(void)
{
    read_ready=0u;
    CAN_retry_loader_position();
}
void CAN_retry_loader_position(void)
{
    position_reads++;
    CAN_cmd_dm_disable(&hfdcan1,CAN1_DM_LOADER_TX_ID); /*模拟新查询同时请求一次普通反馈*/
    shooter_motor[0].init_flag=0u;
    read_position=wrapped_feedback?real_position:shooter_motor[0].DM_ecd;
    read_ready=dropped_reads==0u;
    if(dropped_reads!=0u) dropped_reads--;
}
uint8_t CAN_get_loader_position(fp32 *position)
{
    if(!read_ready)
        return 0u;
    *position=read_position;
    return 1u;
}
/*按发送的速度上限模拟输出轴，堵转时位置保持不动*/
static void step_n(unsigned n)
{
    for(unsigned i=0u;i<n;i++) /*模拟控制周期序号*/
    {
        float delta=0.0f; /*本周期实际输出轴位移，rad*/
        if(follow_target && command_valid && shooter_motor[0].ERR==1u)
            delta=fmaxf(-loader_speed_limit*0.002f,
                        fminf(loader_speed_limit*0.002f,loader_target-
                              (wrapped_feedback?real_position:shooter_motor[0].DM_ecd)));
        if(wrapped_feedback)
        {
            real_position+=delta;
            shooter_motor[0].DM_ecd=real_position-floorf((real_position+12.5f)/25.0f)*25.0f;
        }
        else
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
    wrapped_feedback=0u;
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
    loader_position_valid=1u; /*已完成完整位置同步的运行环境*/
    loader_last_raw_rad=0.0f;
    loader_last_pos_tick=tick;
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
    stopped=SHOOTER_LOADER_SLOT_RAD;
    Main_Control.Control_type=Control_Mode;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One; /*模拟未松拨轮时主控恢复产生的首周期单发*/
    step_n(4); /*完整位置与普通反馈同步后，再使能并回正*/
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_home_active && fabsf(loader_target-stopped)<0.0001f,
          "safety recovery consumes the stale request and starts tooth alignment");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(199);
    Main_Control.Shoot_mode=Shoot_Keep;
    follow_target=1u;
    step_n(600);
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.loader_velocity_rad_s==0.0f &&
          fabsf(Shooter_Control.loader_position_rad-stopped)<0.0001f,
          "holding the dial through safety cannot feed after its alignment");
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

/*只覆盖本次关闭发射、空闲零速、单发实际位置进展的修复*/
static void test_loader_off_and_single(void)
{
    unsigned positions_before; /*关闭发射前的位置报文数量*/
    unsigned enables_before; /*关闭发射前的使能报文数量*/
    unsigned disables_before; /*关闭发射前的失能报文数量*/
    unsigned reverses; /*单发移动或到位期间发生的错误退让次数*/
    float goal; /*单发固定的一齿终点，rad*/
    float stopped; /*停止后用于核对慢退的位置，rad*/

    /*复现用户截图：软件已停发、连续位置56.596、原始6.597、旧目标48.403*/
    prepare_loader_run();
    shooter_motor[0].DM_ecd=6.597f;
    step_n(1);
    Shooter_Control.loader_position_rad=56.596f;
    Shooter_Control.loader_target_rad=48.403f;
    Main_Control.Shoot_mode=Shoot_Stop;
    positions_before=loader_positions_sent;
    enables_before=loader_enable;
    disables_before=loader_disable;
    step_n(1000);
    CHECK(loader_disable>disables_before && !loader_home.enabled,
          "Shoot_Stop actively disables the loader even if software velocity was already zero");
    CHECK(loader_positions_sent==positions_before && loader_enable==enables_before,
          "closed firing mode never sends another position target or auto-enables");

    /*开着摩擦轮但没有拨弹动作时，发送的速度上限应为零*/
    prepare_loader_run();
    Shooter_Control.loader_target_rad=-2.0f;
    stopped=shooter_motor[0].DM_ecd;
    step_n(1);
    CHECK(loader_speed_limit==0.0f,"idle does not replace zero with a 0.2rad/s speed limit");
    follow_target=1u;
    step_n(1000);
    CHECK(fabsf(Shooter_Control.loader_position_rad-stopped)<0.0001f,
          "idle cannot slowly chase a distant leftover target");

    /*到位后即便速度反馈有0.23rad/s的量化或噪声，也不能反复退让*/
    prepare_loader_run();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    goal=Shooter_Control.loader_target_rad;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    shooter_motor[0].DM_ecd=goal;
    shooter_motor[0].DM_speed_rad_s=0.23004f;
    reverses=0u;
    for(unsigned i=0u;i<700u;i++) /*覆盖单发确认及原700ms卡弹触发时刻*/
    {
        tick+=2u;
        Shooter_Step();
        if(shooter_state.reverse_ticks!=0u)
            reverses++;
    }
    CHECK(!shooter_state.one_active && !Shooter_Control.loader_busy && reverses==0u,
          "position arrival finishes single without a false five-tooth retreat");
    CHECK(loader_speed_limit==0.0f,"completed single sends zero speed limit while idle");

    /*单发只要持续向终点移动，即使低于连发速度阈值也不属于卡弹*/
    prepare_loader_run();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    Main_Control.Shoot_mode=Shoot_Fric_On;
    reverses=0u;
    for(unsigned i=0u;i<1000u;i++) /*以0.1rad/s缓慢但持续移动2s*/
    {
        shooter_motor[0].DM_ecd-=0.0002f;
        shooter_motor[0].DM_speed_rad_s=-0.1f;
        tick+=2u;
        Shooter_Step();
        if(shooter_state.reverse_ticks!=0u)
            reverses++;
    }
    CHECK(shooter_state.one_active && reverses==0u,
          "a slowly progressing single is not treated as a stationary jam");
    /*停止进展后，原卡弹退让功能仍然存在*/
    shooter_motor[0].DM_speed_rad_s=0.0f;
    step_n(260);
    CHECK(shooter_state.reverse_ticks!=0u,
          "a single with no position progress for500ms still triggers jam relief");

    /*关闭发射时，上电回零也不应偷偷使能；打开后继续原回零流程*/
    prepare_loader_run();
    Main_Control.Shoot_mode=Shoot_Stop;
    Shooter_Init();
    enables_before=loader_enable;
    step_n(1000);
    CHECK(loader_enable==enables_before && Shooter_Control.loader_home_done==0u,
          "startup with firing closed cannot enable or move the loader");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    follow_target=1u;
    step_n(1000);
    CHECK(Shooter_Control.loader_home_done && Shooter_Control.fault==0u,
          "opening fire mode allows the existing startup homing to finish");
}

/*本次仅验证单发齿距、连发补齿和每次退安全回正*/
static void test_tooth_and_rehome(void)
{
    float goal; /*本次整齿目标，rad*/
    float previous; /*上一齿的目标，rad*/
    unsigned enables_before; /*回正完成后的使能次数*/

    prepare_loader_run();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    goal=Shooter_Control.loader_target_rad;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    shooter_motor[0].DM_ecd=goal+0.04f; /*还差约2.3度，不能提前结束*/
    step_n(40);
    CHECK(shooter_state.one_active && loader_speed_limit>0.0f,
          "single still drives when it is 0.04rad short of one tooth");
    shooter_motor[0].DM_ecd=goal+0.002f;
    step_n(30);
    CHECK(!shooter_state.one_active,"single finishes within the tightened position tolerance");
    previous=goal;
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    CHECK(fabsf(loader_target-previous-SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD)<0.0001f,
          "next tooth accumulates from the previous target without losing the residual angle");

    prepare_loader_run();
    shooter_motor[0].DM_ecd=1.26f;
    Main_Control.Shoot_mode=Shoot_Keep;
    step_n(1);
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    goal=2.0f*SHOOTER_LOADER_SLOT_RAD;
    CHECK(shooter_state.one_active && fabsf(loader_target-goal)<0.0001f && shooter_state.reverse_ticks==0u,
          "continuous release completes the current tooth in the feeding direction");
    follow_target=1u;
    step_n(400);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<=SHOOTER_ONE_TOL_RAD &&
          !Shooter_Control.loader_home_active && loader_speed_limit==0.0f,
          "completion stops within tooth tolerance without a separate rehome");

    prepare_loader_run();
    Main_Control.Control_type=Security_Mode;
    Main_Control.Shoot_mode=Shoot_Stop;
    shooter_motor[0].DM_ecd=0.21f;
    step_n(1);
    Main_Control.Control_type=Control_Mode;
    step_n(4); /*本次位置同步及使能反馈确认后，再下发回正位置*/
    CHECK(Shooter_Control.loader_home_active && !Shooter_Control.loader_home_done &&
          fabsf(loader_target)<0.0001f,
          "exiting safety aligns to the nearest tooth even when firing remains closed");
    follow_target=1u;
    step_n(300);
    CHECK(Shooter_Control.loader_home_done && !Shooter_Control.loader_home_active && !loader_home.enabled,
          "alignment finishes and disables again when firing is closed");
    enables_before=loader_enable;
    step_n(500);
    CHECK(loader_enable==enables_before,"staying out of safety does not repeatedly rehome");
    Main_Control.Control_type=Security_Mode;
    step_n(1);
    shooter_motor[0].DM_ecd=0.7f;
    step_n(1);
    Main_Control.Control_type=Control_Mode;
    step_n(4); /*本次位置同步及使能反馈确认后，再下发回正位置*/
    CHECK(Shooter_Control.loader_home_active && fabsf(loader_target-SHOOTER_LOADER_SLOT_RAD)<0.0001f,
          "the next safety exit also chooses the nearest tooth");
    step_n(300);
    CHECK(Shooter_Control.loader_home_done && !loader_home.enabled,"second alignment also completes and stops");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(50);
    CHECK(!Shooter_Control.loader_home_active && Shooter_Control.loader_home_done,
          "ordinary firing-mode changes do not request another alignment");
}

/*快速短拨应累计目标，每个齿到位后直接结束，不额外等待50ms*/
static void test_rapid_single(void)
{
    float goal; /*累计后的目标位置，rad*/
    float heat_before; /*本轮快速单发前的热量*/

    prepare_loader_run();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(1);
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    goal=3.0f*SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    CHECK(fabsf(loader_target-goal)<0.0001f && shooter_state.one_active,
          "three rapid presses accumulate exactly three teeth while the loader is still busy");
    Main_Control.Shoot_mode=Shoot_Fric_On;
    heat_before=Shooter_Control.heat;
    follow_target=1u;
    step_n(400);
    CHECK(!Shooter_Control.loader_busy && fabsf(Shooter_Control.loader_position_rad-goal)<0.0001f,
          "rapid presses complete their full accumulated travel");
    CHECK(fabsf(Shooter_Control.heat-heat_before-30.0f)<0.01f,
          "three accepted teeth contribute heat exactly three times");

    prepare_loader_run();
    Main_Control.single_shot_seq+=3u;
    Main_Control.Shoot_mode=Shoot_Fric_On; /*三个触发序号在一次发射任务快照中收到*/
    step_n(1);
    CHECK(fabsf(loader_target-goal)<0.0001f,"multiple recorded triggers between steps are all preserved");
    follow_target=1u;
    step_n(400);
    CHECK(fabsf(Shooter_Control.heat-30.0f)<0.01f,"batched trigger history has matching heat accounting");

    prepare_loader_run();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    goal=loader_target;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    shooter_motor[0].DM_ecd=goal;
    step_n(1);
    CHECK(!shooter_state.one_active && loader_speed_limit==0.0f,
          "single finishes in the first arrived cycle without the old50ms delay");
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    step_n(1);
    CHECK(fabsf(loader_target-goal-SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD)<0.0001f,
          "the very next press can immediately request another full tooth");
    Main_Control.Shoot_mode=Shoot_Stop;
    step_n(1);
    CHECK(!Shooter_Control.loader_busy && !loader_home.enabled,
          "closing firing still cancels accumulated singles immediately");
}

/*模拟只烧录STM32，电机未断电并保留多圈位置和旧目标*/
static void test_warm_restart(void)
{
    const fp32 start=56.596f; /*电机内部保留的位置，普通反馈只有6.596rad*/
    fp32 maximum_travel=0.0f; /*软件重启至回正结束的最大偏移，rad*/
    fp32 goal; /*最近齿位的完整坐标，rad*/

    prepare_loader_run();
    wrapped_feedback=1u;
    real_position=start;
    shooter_motor[0].DM_ecd=start-50.0f;
    shooter_motor[0].ERR=1u;
    loader_target=start+10.0f; /*复位前驱动器还记着的旧位置指令*/
    loader_speed_limit=10.0f;
    command_valid=1u;
    follow_target=1u;
    Main_Control.Control_type=Security_Mode;
    Main_Control.Shoot_mode=Shoot_Stop;
    Shooter_Init();
    step_n(100);
    CHECK(fabsf(real_position-start)<0.001f && !command_valid,
          "MCU restart cancels the motor retained target before alignment");
    Main_Control.Control_type=Control_Mode;
    for(unsigned i=0u;i<1500u;i++) /*等待启动位置同步和回正完成*/
    {
        step_n(1);
        maximum_travel=fmaxf(maximum_travel,fabsf(real_position-start));
    }
    goal=roundf(start/SHOOTER_LOADER_SLOT_RAD)*SHOOTER_LOADER_SLOT_RAD;
    CHECK(Shooter_Control.loader_home_done && Shooter_Control.fault==0u,
          "warm restart can finish alignment without cycling motor power");
    CHECK(maximum_travel<=SHOOTER_LOADER_SLOT_RAD*0.5f+0.001f,
          "warm alignment never returns through several retained turns");
    CHECK(fabsf(real_position-goal)<0.001f && fabsf(Shooter_Control.loader_position_rad-real_position)<0.001f,
          "motor and software use the same complete position after restart");
    CHECK(!loader_home.enabled,"closed fire mode disables again after warm alignment");
    wrapped_feedback=0u;
}

/*安全档停留超过反馈超时后，完整位置必须在每次退出时重新建立*/
static void test_safety_offline_sync(void)
{
    unsigned queries_before; /*退出安全前的完整位置查询次数*/
    fp32 start; /*本次退出安全时的实际位置，rad*/
    fp32 travel; /*回正期间实际偏移的最大值，rad*/
    fp32 goal; /*实际坐标中的最近齿位，rad*/

    prepare_loader_run();
    wrapped_feedback=1u;
    real_position=56.596f;
    shooter_motor[0].DM_ecd=6.596f;
    Shooter_Control.loader_position_rad=real_position;
    loader_last_raw_rad=shooter_motor[0].DM_ecd;
    loader_last_pos_tick=tick;
    loader_position_valid=1u;
    follow_target=1u;
    Main_Control.Shoot_mode=Shoot_Stop;
    Main_Control.Control_type=Security_Mode;
    step_n(1);
    for(unsigned attempt=0u;attempt<2u;attempt++) /*连续两次安全档长时间失去普通反馈*/
    {
        shooter_motor[0].init_flag=1u;
        step_n(300);
        CHECK(loader_position_valid==0u,"test reproduces the offline invalid position shown in debugger");
        real_position+=0.13f; /*失能期间机构位置发生变化*/
        start=real_position;
        queries_before=position_reads;
        travel=0.0f;
        Main_Control.Control_type=Control_Mode;
        for(unsigned i=0u;i<1000u;i++) /*覆盖同步、回正及结束后的空闲期*/
        {
            step_n(1);
            travel=fmaxf(travel,fabsf(real_position-start));
        }
        goal=roundf(start/SHOOTER_LOADER_SLOT_RAD)*SHOOTER_LOADER_SLOT_RAD;
        CHECK(position_reads>queries_before,"every safety exit requests a fresh complete position");
        CHECK(Shooter_Control.loader_home_done && Shooter_Control.fault==0u,
              "offline recovery can complete alignment without a latched failure");
        CHECK(travel<=SHOOTER_LOADER_SLOT_RAD*0.5f+0.001f && fabsf(real_position-goal)<0.001f,
              "safety exit after feedback timeout still moves at most half a tooth");
        CHECK(fabsf(Shooter_Control.loader_position_rad-real_position)<0.001f,
              "complete position is not overwritten by the wrapped feedback after recovery");
        Main_Control.Control_type=Security_Mode;
        step_n(1);
    }
    wrapped_feedback=0u;

    /*完整位置应答先到而普通反馈仍离线时，不能先建立马上又失效的基准*/
    prepare_loader_run();
    loader_home.state=LOADER_HOME_SYNC;
    loader_home.enabled=0u;
    shooter_motor[0].init_flag=1u;
    read_position=56.596f;
    read_ready=1u;
    step_n(1);
    CHECK(loader_home.state==LOADER_HOME_SYNC && !loader_position_valid,
          "position sync waits until ordinary feedback is refreshed too");
    shooter_motor[0].init_flag=0u;
    shooter_motor[0].DM_ecd=6.596f;
    step_n(1);
    CHECK(loader_home.state==LOADER_HOME_START && fabsf(Shooter_Control.loader_position_rad-56.596f)<0.001f,
          "fresh normal feedback and complete position establish one coherent origin");
    {
        shooter_frame_t stale_frame={0}; /*本周期稍早读取、此时已经过时的普通反馈快照*/

        prepare_loader_run();
        loader_home.state=LOADER_HOME_SYNC;
        loader_home.enabled=0u;
        read_position=56.596f;
        read_ready=1u;
        shooter_motor[0].DM_ecd=6.596f;
        stale_frame.control=Main_Control;
        stale_frame.loader.DM_ecd=1.0f;
        shooter_loader_home(&stale_frame);
        CHECK(fabsf(loader_last_raw_rad-6.596f)<0.001f,
              "sync anchors from the latest live feedback rather than an earlier frame snapshot");
        step_n(1);
        CHECK(fabsf(Shooter_Control.loader_position_rad-56.596f)<0.001f,
              "the following normal feedback cannot inject a second stale-position jump");
    }
}

/*复现查询丢帧、失败后切安全恢复，以及到齿位但还未停稳*/
static void test_query_retry_and_settle(void)
{
    unsigned reads_before; /*本轮位置查询起始次数*/
    shooter_frame_t frame={0}; /*直接验证完成判定的反馈快照*/

    prepare_loader_run();
    Main_Control.Control_type=Security_Mode;
    Main_Control.Shoot_mode=Shoot_Stop;
    step_n(1u);
    dropped_reads=1u;
    reads_before=position_reads;
    Main_Control.Control_type=Control_Mode;
    follow_target=1u;
    step_n(400u);
    CHECK(position_reads>=reads_before+2u && Shooter_Control.loader_home_done && Shooter_Control.fault==0u,
          "a lost first position reply is retried within the existing synchronization window");

    prepare_loader_run();
    Main_Control.Control_type=Security_Mode;
    Main_Control.Shoot_mode=Shoot_Stop;
    step_n(1u);
    dropped_reads=20u;
    Main_Control.Control_type=Control_Mode;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    step_n(SHOOTER_ENABLE_WAIT_TICKS+3u);
    CHECK(loader_home.state==LOADER_HOME_FAIL && Shooter_Control.fault==4u,
          "unanswered queries still terminate the synchronization attempt");
    shooter_motor[0].init_flag=1u;
    step_n(2u);
    CHECK(Shooter_Control.fault==4u,
          "offline detection does not overwrite the original alignment failure");
    Main_Control.Control_type=Security_Mode;
    step_n(1u);
    dropped_reads=0u;
    follow_target=1u;
    Main_Control.Control_type=Control_Mode;
    step_n(400u);
    CHECK(loader_home.state==LOADER_HOME_RUN && Shooter_Control.loader_home_done && Shooter_Control.fault==0u,
          "the next safety exit can synchronize and align after a failed attempt");

    prepare_loader_run();
    wrapped_feedback=1u;
    real_position=56.596f;
    shooter_motor[0].DM_ecd=6.596f;
    Shooter_Control.loader_position_rad=real_position;
    Shooter_Control.loader_target_rad=real_position;
    loader_last_raw_rad=shooter_motor[0].DM_ecd;
    loader_last_pos_tick=tick;
    loader_position_valid=1u;
    Main_Control.Shoot_mode=Shoot_Fric_On;
    shooter_motor[0].init_flag=1u;
    reads_before=position_reads;
    step_n(1u);
    follow_target=1u;
    step_n(400u);
    CHECK(position_reads>reads_before && Shooter_Control.loader_home_done &&
          fabsf(real_position-56.596f)<=SHOOTER_LOADER_SLOT_RAD*0.5f+0.001f &&
          fabsf(Shooter_Control.loader_position_rad-real_position)<0.001f,
          "runtime feedback loss reestablishes complete position before enabling a wrapped-coordinate target");
    wrapped_feedback=0u;

    prepare_loader_run();
    shooter_state.last_mode=Shoot_Keep;
    frame.control=Main_Control;
    frame.loader_position_rad=SHOOTER_LOADER_SLOT_RAD;
    frame.loader.DM_speed_rad_s=2.0f;
    shooter_accept_request(&frame);
    shooter_update_single(&frame);
    CHECK(shooter_state.one_active,"tooth completion waits while the disk is still moving");
    frame.loader.DM_speed_rad_s=0.0f;
    shooter_update_single(&frame);
    CHECK(!shooter_state.one_active,"tooth completion ends immediately once arrived and stopped");
}

/*重复安全切换、失能手拨和查询丢帧，回正目标仍须在最近半齿内*/
static void test_repeated_safety_alignment(void)
{
    fp32 start; /*本轮手拨完成后的完整位置，rad*/
    fp32 travel; /*本轮回正的最大位移，rad*/
    fp32 goal; /*本轮最近齿位的完整坐标，rad*/

    prepare_loader_run();
    wrapped_feedback=1u;
    real_position=-145.566f;
    shooter_motor[0].DM_ecd=4.434f;
    Shooter_Control.loader_position_rad=real_position;
    Shooter_Control.loader_target_rad=real_position;
    loader_last_raw_rad=shooter_motor[0].DM_ecd;
    follow_target=1u;
    Main_Control.Shoot_mode=Shoot_Stop;
    for(unsigned attempt=0u;attempt<12u;attempt++) /*重复切换次数*/
    {
        Main_Control.Control_type=Security_Mode;
        step_n(1u);
        shooter_motor[0].init_flag=1u;
        step_n(110u);
        real_position+=(attempt&1u)?-0.37f:0.83f;
        start=real_position;
        travel=0.0f;
        dropped_reads=(attempt%3u)==0u?1u:0u;
        Main_Control.Control_type=Control_Mode;
        for(unsigned i=0u;i<600u;i++) /*覆盖查询重发、回正和保持结束*/
        {
            step_n(1u);
            travel=fmaxf(travel,fabsf(real_position-start));
        }
        goal=roundf(start/SHOOTER_LOADER_SLOT_RAD)*SHOOTER_LOADER_SLOT_RAD;
        CHECK(loader_home.state==LOADER_HOME_RUN && Shooter_Control.loader_home_done &&
              Shooter_Control.fault==0u && !loader_home.enabled,
              "repeated safety exits remain recoverable after manual displacement and dropped replies");
        CHECK(travel<=SHOOTER_LOADER_SLOT_RAD*0.5f+0.001f && fabsf(real_position-goal)<0.001f,
              "each repeated exit aligns within half a tooth instead of chasing a wrapped coordinate");
    }
    wrapped_feedback=0u;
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
    CHECK(fabsf(Shooter_Control.loader_target_rad)<0.001f,
          "startup alignment chooses the nearest tooth");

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

    /*模式重复停留不重复发弹，忙时新触发累计下一齿*/
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode=Shoot_One;
    start=Shooter_Control.loader_position_rad;
    step_n(1);
    Main_Control.single_shot_seq++;
    step_n(400);
    CHECK(fabsf(Shooter_Control.loader_position_rad-start-2.0f*SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD)<0.001f,
          "a busy-time new trigger adds one tooth while a held mode adds none");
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
    CHECK(shooter_state.reverse_ticks==0u,"release cancels reverse before finishing the current tooth");
    follow_target=1u;
    step_n(300);
    follow_target=0u;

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
          "security recovery completes one tooth alignment");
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
    CHECK(loader_enable>enables_before && loader_home.state!=LOADER_HOME_FAIL && Shooter_Control.fault==0u,
          "a fresh safety exit restarts failed alignment instead of permanently latching it");
    test_loader_stop_edges();
    test_loader_off_and_single();
    test_tooth_and_rehome();
    test_rapid_single();
    test_warm_restart();
    test_safety_offline_sync();
    test_query_retry_and_settle();
    test_repeated_safety_alignment();
    printf("shooter: %u failure(s)\n",failures);
    return failures!=0u;
}
