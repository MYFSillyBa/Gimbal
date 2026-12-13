/*复用主控与板间发布台架，只验证遥控组合复位。*/
#define main legacy_control_main
#include "test_control.c"
#undef main

int main(void)
{
    vt03_ctrl.rc.init_flag = 1u;
    rc_ctrl.init_flag = 0u;
    rc_ctrl.s[0] = RC_SW_DOWN;
    rc_ctrl.s[1] = RC_SW_DOWN;
    rc_ctrl.ch[4] = 0;
    step();
    CHECK(!BTB_Message.reset_state,"security alone does not request a reset");
    rc_ctrl.ch[4] = RC_RESET_CH4_UP_THRESHOLD + 1;
    step();
    CHECK(!BTB_Message.reset_state,"a dial just above the reset threshold does not trigger");
    rc_ctrl.s[0] = RC_SW_MID;
    rc_ctrl.ch[4] = RC_RESET_CH4_UP_THRESHOLD;
    step();
    CHECK(!BTB_Message.reset_state,"both switches must be down");
    rc_ctrl.s[0] = RC_SW_DOWN;
    rc_ctrl.s[1] = RC_SW_MID;
    step();
    CHECK(!BTB_Message.reset_state,"the second switch must also be down");

    rc_ctrl.s[1] = RC_SW_DOWN;
    step();
    CHECK(BTB_Message.reset_state && Main_Control.Control_type == Security_Mode,
          "the exact threshold triggers even through the security early return");
    chassis_step();
    CHECK(chassis_sent.reset_state && !chassis_sent.safe_mode &&
          !chassis_sent.Chassis_Vx && !chassis_sent.Chassis_Vy && !chassis_sent.Chassis_Vz,
          "the real chassis command publisher carries reset while motion is stopped");
    for(unsigned i = 1u; i < MANUAL_RESET_HOLD_TICKS; i++) /*复位窗口内剩余主控周期*/
    {
        step();
        CHECK(BTB_Message.reset_state,"reset is held for the full reference window");
    }
    step();
    CHECK(!BTB_Message.reset_state,"the reset request expires after fifty control cycles");
    chassis_step();
    CHECK(!chassis_sent.reset_state,"later CAN publications clear the reset request");
    for(unsigned i = 0u; i < 100u; i++) /*持续保持组合，不能再次触发*/
    {
        step();
        CHECK(!BTB_Message.reset_state,"holding the combination cannot retrigger reset");
    }

    rc_ctrl.ch[4] = 0;
    step();
    rc_ctrl.ch[4] = RC_RESET_CH4_UP_THRESHOLD;
    step();
    CHECK(BTB_Message.reset_state,"release and press rearms the same reset combination");
    rc_ctrl.ch[4] = 0;
    step();
    CHECK(BTB_Message.reset_state,"a short gesture still preserves the transmission window");
    rc_ctrl.init_flag = 1u;
    step();
    CHECK(!BTB_Message.reset_state && reset_hold_ticks == 0u,
          "DBUS loss clears the pending reset window");
    rc_ctrl.ch[4] = RC_RESET_CH4_UP_THRESHOLD;
    step();
    CHECK(!BTB_Message.reset_state,"offline stale switch and dial values cannot request reset");

    printf("reset: %u failure(s)\n", failures);
    return failures != 0u;
}
