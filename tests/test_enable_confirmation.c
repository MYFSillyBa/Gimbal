/* 验证请求入队与设备反馈确认之间的状态，未确认时不能发送运动目标。 */
#define main shooter_existing_main
#include "test_shooter.c"
#undef main

static void prepare_unconfirmed(void)
{
    reject_enable_request = 0u;
    withhold_enable_feedback = 0u;
    prepare_loader_run();
    loader_home.state = LOADER_HOME_START;
    loader_home.enabled = 0u;
    loader_home.enable_pending = 0u;
    Shooter_Control.loader_home_done = 0u;
    shooter_motor[0].ERR = 0u;
}

int main(void)
{
    unsigned before;

    prepare_unconfirmed();
    reject_enable_request = 1u;
    before = loader_positions_sent;
    step_n(1u);
    CHECK(!loader_home.enabled && !loader_home.enable_pending &&
          loader_home.state == LOADER_HOME_FAIL && loader_positions_sent == before,
          "rejected enqueue is not treated as a confirmed enable");

    prepare_unconfirmed();
    withhold_enable_feedback = 1u;
    before = loader_positions_sent;
    step_n(1u);
    CHECK(loader_home.enable_pending && !loader_home.enabled &&
          loader_positions_sent == before,
          "queued command alone cannot permit position output");
    shooter_motor[0].ERR = 1u; /* 状态值变化但反馈序号仍是旧值。 */
    step_n(1u);
    CHECK(!loader_home.enabled && loader_positions_sent == before,
          "stale enabled feedback cannot finish confirmation");
    step_n(SHOOTER_ENABLE_WAIT_TICKS);
    CHECK(loader_home.state == LOADER_HOME_FAIL && !loader_home.enabled &&
          loader_positions_sent == before,
          "missing confirmation times out without position output");

    prepare_unconfirmed();
    withhold_enable_feedback = 1u;
    before = loader_positions_sent;
    step_n(1u);
    CHECK(!loader_home.enabled && loader_positions_sent == before,
          "position output remains blocked before a new reply");
    shooter_motor[0].ERR = 1u;
    loader_feedback_sequence++;
    step_n(1u);
    CHECK(loader_home.enabled && !loader_home.enable_pending,
          "fresh device feedback completes the confirmation");

    prepare_loader_run();
    before = loader_positions_sent;
    shooter_motor[0].ERR = 0u; /* 设备在主控仍处于运行状态时被复位。 */
    loader_feedback_sequence++;
    step_n(1u);
    CHECK(!loader_home.enabled && loader_home.state == LOADER_HOME_FAIL &&
          loader_positions_sent == before,
          "a reset device invalidates the old confirmed state");

    printf("enable confirmation: %u failure(s)\n", failures);
    return failures != 0u;
}
