#include "ShooterTask.h"
#include "MainControlTask.h"
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include "app_PC.h"
#include "GimbalTask.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

Shooter_Control_t Shooter_Control; // 发射机构控制数据

static const fp32 Fire_PID[5] = {15.0f, 0.0f, 20.0f, 16000.0f,
                                 2000.0f}; // 摩擦轮    Kp、Ki、Kd、输出限幅、积分限幅
static const fp32 Loader_PID[5] = {15.0f, 0.0f, 20.0f, 10000.0f,
                                   2000.0f}; // 拨弹盘  Kp、Ki、Kd、输出限幅、积分限幅

static struct
{
    uint32_t sequence;
    uint8_t pending, one_active, one_heat_counted, one_fric_ready_seen, jam_retries, heat_session_active;
    uint16_t ready_ticks, one_ticks, jam_ticks, reverse_ticks;
    int64_t heat_high_water, heat_progress;
} shooter_state;
static uint16_t heat_correct_up_cnt;
static const fp32 shooter_control_dt = 0.002f;

typedef struct
{
    TickType_t tick; // 本次射击的系统节拍
    uint8_t valid;   // 记录有效、尚未匹配反馈
} shooter_speed_history_t;

static shooter_speed_history_t shooter_speed_history[SHOOTER_SPEED_HISTORY_LEN]; // 待匹配弹速反馈的射击记录
static uint8_t shooter_speed_history_head;                                       // 下一条射击记录写入位置
static fp32 shooter_speed_model_k = SHOOTER_SPEED_MODEL_K_INIT; // 弹速模型斜率：转速 = k × 弹速 + b
static fp32 shooter_speed_model_b;                              // 弹速模型转速偏置（rpm）

/* 绑定发射电机并初始化速度环和转速初值。 */
static void shooter_init_motors(Shooter_Control_t *ctrl)
{
    ctrl->loader_motor = get_Shooter_loader_motor_measure_point();
    ctrl->right_fric_motor = get_Shooter_right_motor_measure_point();
    ctrl->left_fric_motor = get_Shooter_left_motor_measure_point();

    PID_init(&ctrl->loader_pid, PID_POSITION, Loader_PID, Loader_PID[3], Loader_PID[4], 0, 0, 0);
    PID_init(&ctrl->right_fric_pid, PID_POSITION, Fire_PID, Fire_PID[3], Fire_PID[4], 0, 0, 0);
    PID_init(&ctrl->left_fric_pid, PID_POSITION, Fire_PID, Fire_PID[3], Fire_PID[4], 0, 0, 0);

    ctrl->heat = 0.0f;
    ctrl->heat_limited_loader_rpm = SHOOTER_LOADER_RPM;
    ctrl->fric_target_rpm = SHOOTER_FRIC_RPM;
}

/* 将发射参数限制在指定上下限内。 */
static fp32 ShooterLimit(fp32 value, fp32 min, fp32 max)
{
    if (value < min)
        return min;
    if (value > max)
        return max;
    return value;
}

/* 同时检查裁判系统许可和本地、裁判热量余量。 */
static uint8_t shooter_heat_can_fire(void)
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; // 裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories);

    if (BTB_RefereeIsValid() == 0u || BTB_Message.Shoot_Heat_flag == 0u)
    {
        return 0u;
    }
    if (heat_limit <= SHOOTER_HEAT_RESERVED)
    {
        return 0u;
    }

    return (uint8_t)(heat < heat_limit - SHOOTER_HEAT_RESERVED);
}

/* 记录射击时刻，供后续弹速反馈匹配。 */
static void shooter_fric_speed_record_shot(void)
{
    shooter_speed_history[shooter_speed_history_head].tick = xTaskGetTickCount();
    shooter_speed_history[shooter_speed_history_head].valid = 1u;
    shooter_speed_history_head = (uint8_t)((shooter_speed_history_head + 1u) % SHOOTER_SPEED_HISTORY_LEN);
}

/* 清除超过弹速反馈匹配窗口的射击记录。 */
static void shooter_expire_speed_history(TickType_t now)
{
    const TickType_t maximum_age =
        pdMS_TO_TICKS(SHOOTER_SPEED_FEEDBACK_DELAY_MS + SHOOTER_SPEED_FEEDBACK_WINDOW_MS);
    for (uint8_t i = 0u; i < SHOOTER_SPEED_HISTORY_LEN; i++)
    {
        if (shooter_speed_history[i].valid && (TickType_t)(now - shooter_speed_history[i].tick) > maximum_age)
        {
            shooter_speed_history[i].valid = 0u;
        }
    }
}

/* 按反馈延时选择时间最接近的一条射击记录。 */
static uint8_t shooter_match_speed_feedback(TickType_t now, uint8_t *index)
{
    const TickType_t delay = pdMS_TO_TICKS(SHOOTER_SPEED_FEEDBACK_DELAY_MS);
    const TickType_t window = pdMS_TO_TICKS(SHOOTER_SPEED_FEEDBACK_WINDOW_MS);
    TickType_t best_error = 0u;
    uint8_t found = 0u;
    for (uint8_t i = 0u; i < SHOOTER_SPEED_HISTORY_LEN; i++)
    {
        if (shooter_speed_history[i].valid == 0u)
            continue;
        TickType_t elapsed = (TickType_t)(now - shooter_speed_history[i].tick);
        TickType_t error = elapsed > delay ? elapsed - delay : delay - elapsed;
        if (error <= window && (found == 0u || error < best_error))
        {
            *index = i;
            best_error = error;
            found = 1u;
        }
    }
    return found;
}

/* 用匹配成功的裁判弹速反馈修正转速模型。 */
static void shooter_learn_speed_feedback(TickType_t now)
{
    if (BTB_Message.bullet_speed_updated == false)
        return;
    fp32 measured_speed = BTB_Message.BulletSpeed;
    uint8_t index;
    BTB_Message.bullet_speed_updated = false;
    if (shooter_match_speed_feedback(now, &index) == 0u)
        return;
    shooter_speed_history[index].valid = 0u;
    fp32 error = SHOOTER_TARGET_BULLET_SPEED_MPS - measured_speed;
    if (fabsf(error) >= SHOOTER_SPEED_ERROR_DEADBAND_MPS)
    {
        shooter_speed_model_k += SHOOTER_SPEED_MODEL_K_LEARNING_RATE * error;
        shooter_speed_model_b += SHOOTER_SPEED_MODEL_B_LEARNING_RATE * error;
    }
}

/* 限制弹速模型参数并计算摩擦轮目标转速。 */
static void shooter_update_friction_target(void)
{
    shooter_speed_model_k =
        ShooterLimit(shooter_speed_model_k, SHOOTER_SPEED_MODEL_K_MIN, SHOOTER_SPEED_MODEL_K_MAX);
    shooter_speed_model_b =
        ShooterLimit(shooter_speed_model_b, SHOOTER_SPEED_MODEL_B_MIN, SHOOTER_SPEED_MODEL_B_MAX);
    Shooter_Control.fric_target_rpm =
        ShooterLimit(shooter_speed_model_k * SHOOTER_TARGET_BULLET_SPEED_MPS + shooter_speed_model_b,
                     SHOOTER_FRIC_RPM_MIN, SHOOTER_FRIC_RPM_MAX);
}

/* 推进一次弹速反馈匹配和摩擦轮目标更新。 */
static void shooter_fric_speed_update(void)
{
    TickType_t now = xTaskGetTickCount();
    shooter_expire_speed_history(now);
    shooter_learn_speed_feedback(now);
    shooter_update_friction_target();
}

/* 按有效正向拨弹行程估算热量，并用裁判数据校正。 */
static void shooter_heat_update(int64_t position, uint8_t online)
{
    int64_t forward_position = position * SHOOTER_LOADER_DIRECTION;
    uint8_t requested =
        (uint8_t)(Main_Control.Shoot_mode == Shoot_Keep || shooter_state.one_active ||
                  shooter_state.pending || Main_Control.single_shot_seq != shooter_state.sequence);
    if (online == 0u || requested == 0u || shooter_state.heat_session_active == 0u)
    {
        shooter_state.heat_high_water = forward_position;
        shooter_state.heat_progress = 0;
        shooter_state.heat_session_active = (uint8_t)(online != 0u && requested != 0u);
    }
    else if (forward_position > shooter_state.heat_high_water)
    {
        /* 只累计超过历史最远位置的正向行程，倒转后重走旧行程不重复计弹。 */
        shooter_state.heat_progress += forward_position - shooter_state.heat_high_water;
        shooter_state.heat_high_water = forward_position;
        const int64_t slot = (int64_t)(SHOOTER_LOADER_COUNTS_PER_SLOT + 0.5f);
        while (shooter_state.heat_progress >= slot)
        {
            shooter_state.heat_progress -= slot;
            Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
            shooter_fric_speed_record_shot();
            if (shooter_state.one_active)
                shooter_state.one_heat_counted = 1u;
        }
    }
    if (BTB_RefereeIsValid() != 0u && BTB_Message.Shoot_Heat_flag != 0u)
    {
        Shooter_Control.heat =
            fmaxf(0, Shooter_Control.heat - BTB_Message.cooling_value * shooter_control_dt);
        if (Shooter_Control.heat < (fp32)BTB_Message.calories)
            Shooter_Control.heat = (fp32)BTB_Message.calories;
        if (Shooter_Control.heat - BTB_Message.calories >= 5.0f)
            heat_correct_up_cnt++;
        else
            heat_correct_up_cnt = 0u;
        if (heat_correct_up_cnt >= 250u)
        {
            heat_correct_up_cnt = 0u;
            Shooter_Control.heat = fmaxf((fp32)BTB_Message.calories, Shooter_Control.heat - 5.0f);
        }
    }
}

/* 根据剩余热量和冷却速率计算连发拨弹转速。 */
static void shooter_keep_heat_limit_update(void)
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; // 裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories);
    fp32 omega_min;   // 冷却允许的持续射频（发/s）
    fp32 omega_time;  // 射频衰减时间参数
    fp32 shoot_k;     // 射频衰减系数
    fp32 shoot_delta; // 射频计算判别式
    fp32 omega;       // 热量限制后的射频（发/s）

    if (BTB_RefereeIsValid() == 0u || heat_limit <= SHOOTER_HEAT_RESERVED ||
        BTB_Message.Shoot_Heat_flag == 0u || BTB_Message.cooling_value <= 2.0f)
    {
        Shooter_Control.heat_limited_loader_rpm = 0.0f;
        return;
    }

    omega_min = ((fp32)BTB_Message.cooling_value - 1.5f) / 10.0f;
    omega_min = ShooterLimit(omega_min, 0.0f, SHOOTER_KEEP_MAX_FREQ - 0.1f);
    omega_time = (heat_limit - SHOOTER_HEAT_RESERVED) / (5.0f * (SHOOTER_KEEP_MAX_FREQ - omega_min));
    shoot_k = (omega_min - SHOOTER_KEEP_MAX_FREQ) / omega_time;
    shoot_delta = 25.0f * (SHOOTER_KEEP_MAX_FREQ - omega_min) * (SHOOTER_KEEP_MAX_FREQ - omega_min) +
                  5.0f * shoot_k * heat;

    if (shoot_delta < 0.0f)
    {
        omega = omega_min;
    }
    else
    {
        omega = omega_min + sqrtf(shoot_delta) / 5.0f;
    }

    Shooter_Control.heat_limited_loader_rpm =
        ShooterLimit(omega * SHOOTER_LOADER_RPM_PER_HZ, 0.0f, SHOOTER_LOADER_RPM);
}

/* 初始化发射控制及本轮请求、卡弹和热量状态。 */
void Shooter_Init(void)
{
    shooter_init_motors(&Shooter_Control);
    memset(&shooter_state, 0, sizeof(shooter_state));
    shooter_state.sequence = Main_Control.single_shot_seq;
    Shooter_Control.fault = 0u;
    Shooter_Control.loader_busy = 0u;
    Shooter_Control.fric_ready = 0u;
    heat_correct_up_cnt = 0u;
}

/* 取消待发、单发和倒转动作，并清空拨弹 PID。 */
static void shooter_cancel_motion(uint32_t sequence)
{
    shooter_state.sequence = sequence;
    shooter_state.pending = 0u;
    shooter_state.one_active = 0u;
    shooter_state.one_fric_ready_seen = 0u;
    shooter_state.one_ticks = 0u;
    shooter_state.jam_ticks = 0u;
    shooter_state.reverse_ticks = 0u;
    shooter_state.heat_session_active = 0u;
    shooter_state.heat_progress = 0;
    Shooter_Control.loader_busy = 0u;
    PID_clear(&Shooter_Control.loader_pid);
}

typedef struct
{
    motor_measure_t loader, right, left;
    Main_Control_t control;
    uint8_t online, enabled, heat_can_fire, auto_permitted, one_fric_ready;
    fp32 fric_target, loader_target;
} shooter_frame_t;

enum
{
    SHOOTER_JAM_TICKS = 25,
    SHOOTER_REVERSE_TICKS = 60
};
static const fp32 shooter_jam_target_min_rpm = 500.0f;

/* 读取发射电机和主控请求快照，并检查电机在线状态。 */
static void shooter_read_feedback(shooter_frame_t *frame)
{
    taskENTER_CRITICAL();
    frame->loader = *Shooter_Control.loader_motor;
    frame->right = *Shooter_Control.right_fric_motor;
    frame->left = *Shooter_Control.left_fric_motor;
    frame->control = Main_Control;
    taskEXIT_CRITICAL();
    frame->loader_target = 0.0f;
    frame->online = (uint8_t)(frame->loader.init_flag == 0u && frame->right.init_flag == 0u &&
                              frame->left.init_flag == 0u);
}

/* 根据遥控、掉线故障、热量和自瞄状态计算发射许可。 */
static void shooter_update_permission(shooter_frame_t *frame)
{
    const Main_Control_t *control = &frame->control;
    if (frame->online == 0u && control->Control_type == Control_Mode && control->Shoot_mode != Shoot_Stop)
    {
        Shooter_Control.fault = 3u;
    }
    frame->enabled =
        (uint8_t)(control->Control_type == Control_Mode && MainControl_IsOnline() && frame->online &&
                  control->Shoot_mode != Shoot_Stop && Shooter_Control.fault != 3u);
    if (BTB_RefereeIsValid() && BTB_Message.HP_state == 0u)
        frame->enabled = 0u;
    frame->heat_can_fire = shooter_heat_can_fire();
    frame->auto_permitted = (uint8_t)(control->Gimbal_mode != Gimbal_AI ||
                                      BTB_Message.AI_Fire_Control == 0u || Gimbal_AutoFireReady());
    frame->fric_target = frame->enabled ? Shooter_Control.fric_target_rpm : 0.0f;
}

/* 分别更新单发瞬时达速判定和连发持续达速判定。 */
static void shooter_update_friction_ready(shooter_frame_t *frame)
{
    int16_t threshold = (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm);
    uint8_t signed_ready =
        (uint8_t)(frame->right.speed_rpm <= -threshold && frame->left.speed_rpm >= threshold);
    /* 单发沿用瞬时转速绝对值判定；连发要求方向正确且连续达速 20 ms。 */
    frame->one_fric_ready =
        (uint8_t)(abs(frame->right.speed_rpm) >= threshold && abs(frame->left.speed_rpm) >= threshold);
    if (frame->enabled && signed_ready)
    {
        if (shooter_state.ready_ticks < SHOOTER_FRIC_READY_TICKS)
            shooter_state.ready_ticks++;
    }
    else
    {
        shooter_state.ready_ticks = 0u;
    }
    Shooter_Control.fric_ready = shooter_state.ready_ticks >= SHOOTER_FRIC_READY_TICKS;
}

/* 停止发射动作；明确停机后才清除掉线故障。 */
static void shooter_stop(const Main_Control_t *control)
{
    shooter_cancel_motion(control->single_shot_seq);
    shooter_state.ready_ticks = 0u;
    shooter_state.jam_retries = 0u;
    /* 掉线故障必须先关摩擦轮或回安全模式，防止重连后直接恢复拨弹。 */
    if (control->Shoot_mode == Shoot_Stop || control->Control_type == Security_Mode)
        Shooter_Control.fault = 0u;
    PID_clear(&Shooter_Control.right_fric_pid);
    PID_clear(&Shooter_Control.left_fric_pid);
}

/* 接收新的单发序号并处理单发、连发之间的切换。 */
static void shooter_accept_single_request(const shooter_frame_t *frame)
{
    const Main_Control_t *control = &frame->control;
    if (control->single_shot_seq != shooter_state.sequence)
    {
        shooter_state.sequence = control->single_shot_seq;
        shooter_state.pending = 1u;
    }
    if (control->Shoot_mode == Shoot_Fric_On && !shooter_state.one_active && !shooter_state.pending)
    {
        shooter_state.reverse_ticks = 0u;
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_retries = 0u;
    }
    if (control->Shoot_mode == Shoot_Keep)
    {
        shooter_state.pending = 0u;
        shooter_state.one_active = 0u;
    }
    else if (shooter_state.pending && !shooter_state.one_active)
    {
        shooter_state.pending = 0u;
        shooter_state.one_active = 1u;
        shooter_state.one_heat_counted = 0u;
        shooter_state.one_fric_ready_seen = frame->one_fric_ready;
        shooter_state.one_ticks = 0u;
    }
}

/* 结束单发动作，按需补计热量并复位拨弹状态。 */
static void shooter_finish_single(uint8_t shot_detected)
{
    if (shot_detected && !shooter_state.one_heat_counted)
    {
        Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
        shooter_fric_speed_record_shot();
    }
    shooter_state.heat_session_active = 0u;
    shooter_state.heat_progress = 0;
    shooter_state.one_active = 0u;
    shooter_state.one_fric_ready_seen = 0u;
    shooter_state.reverse_ticks = 0u;
    shooter_state.jam_ticks = 0u;
    shooter_state.one_ticks = 0u;
    shooter_state.jam_retries = 0u;
    PID_clear(&Shooter_Control.loader_pid);
}

/* 按原单发逻辑检查达速后掉速或 500 ms 超时。 */
static void shooter_update_single(uint8_t one_fric_ready)
{
    if (shooter_state.one_active == 0u)
        return;
    /* 从开始拨弹计时，倒转也计入 500 ms；曾达速后掉速才视为出弹。 */
    if (one_fric_ready)
        shooter_state.one_fric_ready_seen = 1u;
    shooter_state.one_ticks++;
    uint8_t shot_detected = (uint8_t)(shooter_state.one_fric_ready_seen &&
                                      shooter_state.one_ticks >= SHOOTER_ONE_MIN_TICKS && !one_fric_ready);
    if (shot_detected || shooter_state.one_ticks >= SHOOTER_ONE_TIMEOUT_TICKS)
    {
        shooter_finish_single(shot_detected);
    }
}

/* 按倒转、单发、连发优先级选择拨弹目标转速。 */
static fp32 shooter_select_loader_target(ShootMode_e mode)
{
    if (shooter_state.reverse_ticks > 0u)
    {
        shooter_state.reverse_ticks--;
        return SHOOTER_REVERSE_RPM * SHOOTER_LOADER_DIRECTION;
    }
    if (shooter_state.one_active)
        return SHOOTER_LOADER_ONE_RPM * SHOOTER_LOADER_DIRECTION;
    if (mode == Shoot_Keep && Shooter_Control.fric_ready)
    {
        return Shooter_Control.heat_limited_loader_rpm * SHOOTER_LOADER_DIRECTION;
    }
    return 0.0f;
}

/* 检查持续堵转并执行有限次数倒转，超限锁定故障。 */
static void shooter_update_jam(shooter_frame_t *frame)
{
    if (fabsf(frame->loader_target) <= shooter_jam_target_min_rpm ||
        abs(frame->loader.speed_rpm) >= SHOOTER_JAM_SPEED_RPM || shooter_state.reverse_ticks != 0u)
    {
        shooter_state.jam_ticks = 0u;
        return;
    }
    if (++shooter_state.jam_ticks <= SHOOTER_JAM_TICKS)
        return;
    shooter_state.jam_ticks = 0u;
    if (shooter_state.jam_retries >= SHOOTER_MAX_JAM_RETRIES)
    {
        Shooter_Control.fault = 2u;
        shooter_cancel_motion(frame->control.single_shot_seq);
        frame->loader_target = 0.0f;
    }
    else
    {
        shooter_state.jam_retries++;
        shooter_state.reverse_ticks = SHOOTER_REVERSE_TICKS;
        frame->loader_target = SHOOTER_REVERSE_RPM * SHOOTER_LOADER_DIRECTION;
    }
}

/* 根据当前许可推进拨弹请求和卡弹状态。 */
static void shooter_update_loader(shooter_frame_t *frame)
{
    if (frame->enabled == 0u)
    {
        shooter_stop(&frame->control);
        return;
    }
    if (!frame->heat_can_fire || !frame->auto_permitted)
    {
        shooter_cancel_motion(frame->control.single_shot_seq);
        return;
    }
    if (Shooter_Control.fault != 0u)
        return;
    shooter_accept_single_request(frame);
    shooter_update_single(frame->one_fric_ready);
    frame->loader_target = shooter_select_loader_target(frame->control.Shoot_mode);
    shooter_update_jam(frame);
}

/* 计算两侧摩擦轮和拨弹电机的限幅电流指令。 */
static void shooter_calculate_current(const shooter_frame_t *frame)
{
    Shooter_Control.right_current = frame->enabled ? PID_calc(&Shooter_Control.right_fric_pid,
                                                              frame->right.speed_rpm, -frame->fric_target)
                                                   : 0.0f;
    Shooter_Control.left_current =
        frame->enabled ? PID_calc(&Shooter_Control.left_fric_pid, frame->left.speed_rpm, frame->fric_target)
                       : 0.0f;
    Shooter_Control.loader_current =
        frame->enabled && frame->heat_can_fire && frame->auto_permitted && Shooter_Control.fault == 0u
            ? PID_calc(&Shooter_Control.loader_pid, frame->loader.speed_rpm, frame->loader_target)
            : 0.0f;
    Shooter_Control.loader_current = ShooterLimit(Shooter_Control.loader_current, -10000.0f, 10000.0f);
}

/* 更新发射状态并发送电机电流指令。 */
static void shooter_publish_output(const shooter_frame_t *frame)
{
    Shooter_Control.loader_busy =
        shooter_state.one_active || shooter_state.pending || shooter_state.reverse_ticks > 0u;
    BTB_Message.fric_state = frame->fric_target > 0.0f;
    BTB_Message.Fire_Control = frame->loader_target * SHOOTER_LOADER_DIRECTION > 0.0f;
    CAN_cmd_loader(&hfdcan1, (int16_t)Shooter_Control.loader_current);
    CAN_cmd_friction(&hfdcan2, (int16_t)Shooter_Control.right_current, (int16_t)Shooter_Control.left_current);
}

/* 每 2 ms 调度一次发射控制。按反馈、热量、许可、拨弹和输出顺序执行一次发射控制。 */
void Shooter_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    Shooter_Init();
    for (;;)
    {
        shooter_frame_t frame;
        shooter_read_feedback(&frame);
        shooter_heat_update(frame.loader.total_ecd, frame.online);
        shooter_fric_speed_update();
        shooter_keep_heat_limit_update();
        shooter_update_permission(&frame);
        shooter_update_friction_ready(&frame);
        shooter_update_loader(&frame);
        shooter_calculate_current(&frame);
        shooter_publish_output(&frame);
        vTaskDelayUntil(&last_wake, period);
    }
}
