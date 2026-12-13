/*复用拨弹台架和服务桩，只验证单发掉速补齿这一项改动。*/
#define main legacy_shooter_main
#include "test_shooter.c"
#undef main

static void set_friction_ready(void)
{
    shooter_motor[1].speed_rpm = -(int16_t)Shooter_Control.fric_target_rpm;
    shooter_motor[2].speed_rpm = (int16_t)Shooter_Control.fric_target_rpm;
}

static void start_single(uint8_t ready)
{
    prepare_loader_run();
    follow_target = 1u;
    if(ready)
        set_friction_ready();
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode = Shoot_One;
    step_n(1u);
    Main_Control.Shoot_mode = Shoot_Fric_On;
}

static void test_loaded_tooth(void)
{
    fp32 goal; /*本轮单发的一齿终点，rad*/

    start_single(1u);
    CHECK(fabsf(loader_speed_limit-SHOOTER_LOADER_ONE_RAD_S)<0.0001f,
          "normal single retains its original speed limit");
    goal = loader_target;
    step_n(5u);
    shooter_motor[1].speed_rpm = -SHOOTER_DROP_DETECT_RPM;
    shooter_motor[2].speed_rpm = SHOOTER_DROP_DETECT_RPM;
    step_n(1u);
    CHECK(!shooter_state.one_drop_seen,"exactly6120rpm is not a drop");
    shooter_motor[1].speed_rpm = -(SHOOTER_DROP_DETECT_RPM-1);
    step_n(1u);
    CHECK(shooter_state.one_drop_seen && shooter_state.one_active,
          "right wheel drop is latched while the current tooth continues");
    set_friction_ready();
    step_n(60u);
    CHECK(!shooter_state.one_active && fabsf(loader_target-goal)<0.0001f &&
          fabsf(Shooter_Control.loader_position_rad-goal)<=SHOOTER_ONE_TOL_RAD,
          "a loaded single completes exactly one tooth after speed recovery");
    CHECK(!shooter_state.one_ready_seen && !shooter_state.one_drop_seen,
          "finishing a single clears its drop history");
    step_n(100u);
    CHECK(fabsf(Shooter_Control.loader_position_rad-goal)<=SHOOTER_ONE_TOL_RAD &&
          loader_speed_limit==0.0f,
          "idle does not resume feeding after friction recovers");
}

static void test_empty_teeth_then_drop(void)
{
    fp32 previous; /*上一齿目标，rad*/
    fp32 goal; /*检测到掉速时应完成的齿位，rad*/
    fp32 empty_velocity = SHOOTER_LOADER_KEEP_RAD_S*0.5f; /*连续空转的输出轴角速度绝对值，rad/s*/

    start_single(1u);
    for(unsigned i = 0u; i < 80u && !shooter_state.one_search; i++) /*等待第一齿到位*/
        step_n(1u);
    CHECK(shooter_state.one_search && shooter_state.one_active &&
          fabsf(loader_speed_limit-empty_velocity)<0.0001f,
          "an empty first tooth switches to half continuous speed");
    previous = loader_target;
    for(unsigned i = 0u; i < 100u; i++) /*跨越多个齿位，连续目标不能按齿停顿*/
    {
        step_n(1u);
        CHECK(fabsf(loader_target-previous-
                    SHOOTER_LOADER_DIRECTION*empty_velocity*0.002f)<0.0001f,
              "empty search advances its position target each cycle without tooth stops");
        CHECK(fabsf(loader_speed_limit-empty_velocity)<0.0001f && shooter_state.reverse_ticks==0u,
              "empty search stays at half speed across tooth boundaries");
        previous = loader_target;
    }
    CHECK(shooter_state.one_search && shooter_state.one_active && !shooter_state.one_drop_seen,
          "one short request keeps searching without a new trigger");
    shooter_motor[2].speed_rpm = SHOOTER_DROP_DETECT_RPM-1;
    step_n(1u);
    goal = shooter_next_tooth(Shooter_Control.loader_position_rad, SHOOTER_LOADER_DIRECTION);
    CHECK(!shooter_state.one_search && shooter_state.one_drop_seen &&
          fabsf(loader_target-goal)<0.0001f,
          "drop leaves continuous search and targets the forward tooth boundary");
    set_friction_ready();
    step_n(80u);
    CHECK(!shooter_state.one_active && fabsf(loader_target-goal)<0.0001f,
          "left wheel drop completes the current tooth and stops searching");
    Main_Control.single_shot_seq++;
    Main_Control.Shoot_mode = Shoot_One;
    step_n(1u);
    Main_Control.Shoot_mode = Shoot_Fric_On;
    step_n(60u);
    CHECK(shooter_state.one_active && shooter_state.one_search && !shooter_state.one_drop_seen &&
          fabsf(loader_target-goal)>SHOOTER_LOADER_SLOT_RAD*1.5f,
          "the next empty single cannot reuse the previous shot's drop");
}

static void test_startup_and_offline(void)
{
    fp32 goal; /*恢复达速后检测到掉速时的齿位，rad*/

    start_single(0u);
    step_n(70u);
    CHECK(shooter_state.one_active && !shooter_state.one_ready_seen && !shooter_state.one_drop_seen,
          "startup below target speed is not treated as a shot");
    set_friction_ready();
    step_n(1u);
    shooter_motor[2].init_flag = 1u;
    shooter_motor[2].speed_rpm = 0;
    step_n(1u);
    CHECK(!shooter_state.one_drop_seen,"offline friction feedback is not a valid drop");
    shooter_motor[2].init_flag = 0u;
    set_friction_ready();
    step_n(1u);
    shooter_motor[2].speed_rpm = SHOOTER_DROP_DETECT_RPM-1;
    step_n(1u);
    goal = shooter_next_tooth(Shooter_Control.loader_position_rad, SHOOTER_LOADER_DIRECTION);
    step_n(80u);
    CHECK(!shooter_state.one_active && fabsf(loader_target-goal)<0.0001f,
          "a later valid ready-to-drop transition completes startup feeding");
}

static void test_cancel_and_continuous(void)
{
    start_single(1u);
    step_n(60u);
    Main_Control.Shoot_mode = Shoot_Stop;
    step_n(1u);
    CHECK(!shooter_state.one_active && !shooter_state.one_search && !shooter_state.one_ready_seen &&
          !shooter_state.one_drop_seen && !loader_home.enabled,
          "closing firing cancels empty search and its drop history");

    start_single(1u);
    step_n(60u);
    Main_Control.Control_type = Security_Mode;
    step_n(1u);
    CHECK(!shooter_state.one_active && !shooter_state.one_search && !shooter_state.one_drop_seen && !loader_home.enabled,
          "security also clears an ongoing empty search");

    start_single(1u);
    shooter_motor[1].speed_rpm = -(SHOOTER_DROP_DETECT_RPM-1);
    step_n(1u);
    Main_Control.Shoot_mode = Shoot_Keep;
    step_n(35u);
    CHECK(!shooter_state.one_ready_seen && !shooter_state.one_drop_seen,
          "switching to continuous clears the prior single drop");
    Main_Control.Shoot_mode = Shoot_Fric_On;
    step_n(150u);
    CHECK(!shooter_state.one_active && loader_speed_limit==0.0f,
          "continuous release finishes its tooth without searching for a drop");
}

static void test_accumulated_requests(void)
{
    fp32 goal; /*三次快速触发原有的累计终点，rad*/

    start_single(1u);
    Main_Control.single_shot_seq += 2u;
    step_n(1u);
    goal = 3.0f*SHOOTER_LOADER_DIRECTION*SHOOTER_LOADER_SLOT_RAD;
    CHECK(fabsf(loader_target-goal)<0.0001f,"rapid single requests retain their accumulated target");
    shooter_motor[1].speed_rpm = -(SHOOTER_DROP_DETECT_RPM-1);
    step_n(1u);
    set_friction_ready();
    step_n(130u);
    CHECK(!shooter_state.one_active && fabsf(loader_target-goal)<0.0001f,
          "detected drop preserves the travel already requested by rapid presses");
}

int main(void)
{
    test_loaded_tooth();
    test_empty_teeth_then_drop();
    test_startup_and_offline();
    test_cancel_and_continuous();
    test_accumulated_requests();
    printf("single_drop: %u failure(s)\n", failures);
    return failures!=0u;
}
