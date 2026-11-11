#include "ShooterTask.h"
#include "MainControlTask.h"
#include "GimbalTask.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* 主机回归测试据此启用完整发射状态机检查。 */
#define SHOOTER_CONTROL_IMPLEMENTED 1

/* 2 ms 控制周期下的计时次数及拨弹机构整数参数。 */
enum
{
    speed_record_count = 50u,         // 射击历史记录容量
    speed_delay_ms = 500u,  // 预计弹速反馈延时（ms）
    speed_window_ms = 200u, // 反馈时间匹配容差（ms）
    SHOOTER_PERIOD_MS = 2u,                 // 发射任务周期（ms）
    SHOOTER_JAM_TICKS = 25u,                // 堵转持续判定次数
    SHOOTER_REVERSE_TICKS = 60u,            // 卡弹倒转持续次数
    SHOOTER_LOADER_SLOT_COUNT = 12u,        // 拨弹盘槽数
    SHOOTER_ONE_MIN_TICKS = 5u,             // 单发最少执行次数（每次 2 ms）
    SHOOTER_ONE_TIMEOUT_TICKS = 250u,       // 单发超时次数（每次 2 ms）
    SHOOTER_LOADER_DIRECTION = 1,           // 拨弹正向符号
    SHOOTER_FRIC_READY_TICKS = 10u,         // 两侧方向正确且连续达速 20 ms
    SHOOTER_MAX_JAM_RETRIES = 3u,           // 卡弹最多重试次数
};

/* 摩擦轮 M3508 已拆减速箱，下列转速均为电机轴 rpm。 */
static const fp32 SHOOTER_FRIC_RPM = 6500.0f;              // 摩擦轮转速（rpm）
static const fp32 SHOOTER_FRIC_RPM_MIN = 5900.0f;          // 摩擦轮目标转速下限（rpm）
static const fp32 SHOOTER_FRIC_RPM_MAX = 6650.0f;          // 摩擦轮目标转速上限（rpm）
static const fp32 bullet_speed = 23.0f; // 目标弹速（m/s）
static const fp32 speed_k_init =
    (SHOOTER_FRIC_RPM / bullet_speed);      // 弹速模型斜率初值
static const fp32 speed_k_min = 250.0f;          // 弹速模型斜率下限
static const fp32 speed_k_max = 340.0f;          // 弹速模型斜率上限
static const fp32 speed_b_min = -400.0f;         // 弹速模型转速偏置下限（rpm）
static const fp32 speed_b_max = 400.0f;          // 弹速模型转速偏置上限（rpm）
static const fp32 speed_k_gain = 0.18f; // 模型斜率学习系数
static const fp32 speed_b_gain = 0.25f; // 模型偏置学习系数
static const fp32 speed_deadband = 0.15f;    // 弹速误差死区（m/s）
/* 拨弹盘 12 槽，M2006 保留 36:1 减速箱；电机轴转速 = 射频 × 60 × 36 / 12。 */
static const fp32 SHOOTER_LOADER_GEAR_RATIO = 36.0f; // 拨弹电机减速比
static const fp32 SHOOTER_LOADER_RPM_PER_HZ =
    (60.0f * SHOOTER_LOADER_GEAR_RATIO / (fp32)SHOOTER_LOADER_SLOT_COUNT); // 每发/s 对应的电机轴 rpm
static const fp32 SHOOTER_LOADER_RPM = 4800.0f;        // 连发拨弹转速上限（电机轴 rpm）
static const fp32 SHOOTER_LOADER_ONE_RPM = 2000.0f;    // 单发拨弹转速（rpm）
static const fp32 SHOOTER_JAM_SPEED_RPM = 100.0f;      // 堵转判定转速阈值（rpm）
static const fp32 SHOOTER_REVERSE_RPM = -4000.0f;      // 卡弹反转转速（rpm）
static const fp32 SHOOTER_DROP_DETECT_GAIN = 0.99375f; // 摩擦轮达速判定比例
static const fp32 SHOOTER_HEAT_PER_BULLET = 10.0f;     // 每发增加的热量
static const fp32 SHOOTER_HEAT_RESERVED = 23.0f;       // 预留热量余量
static const fp32 SHOOTER_KEEP_MAX_FREQ = 16.0f;       // 连发频率上限（发/s）
static const fp32 slot_counts =
    (8192.0f * SHOOTER_LOADER_GEAR_RATIO / (fp32)SHOOTER_LOADER_SLOT_COUNT); // 每槽对应的编码器计数

static const fp32 shooter_control_dt = 0.002f;       // 每周期热量冷却计算时长（s）
static const fp32 jam_target_min = 500.0f; // 启用堵转检查的最低目标转速（rpm）

/* 参数顺序为 Kp、Ki、Kd、输出限幅、积分限幅。 */
static const fp32 Fire_PID[5] = {15.0f, 0.0f, 20.0f, 16000.0f, 2000.0f};   // 摩擦轮速度环
static const fp32 Loader_PID[5] = {15.0f, 0.0f, 20.0f, 10000.0f, 2000.0f}; // 拨弹盘速度环

typedef struct
{
    TickType_t tick; // 本次射击的系统节拍
    uint8_t valid;   // 记录有效、尚未匹配反馈
} shot_record_t;

typedef struct
{
    motor_measure_t loader; // 拨弹电机反馈快照
    motor_measure_t right; // 右摩擦轮反馈快照
    motor_measure_t left; // 左摩擦轮反馈快照
    Main_Control_t control; // 主控模式与单发请求快照
    uint8_t online; // 三个发射电机均在线
    uint8_t enabled; // 遥控、主控模式和故障状态允许启动摩擦轮
    uint8_t heat_can_fire; // 当前热量允许拨弹
    uint8_t auto_permitted; // 自瞄状态允许拨弹
    uint8_t one_fric_ready; // 单发使用的瞬时摩擦轮达速标志
    fp32 fric_target; // 本周期摩擦轮目标转速绝对值（rpm）
    fp32 loader_target; // 本周期拨弹电机目标转速（rpm）
} shooter_frame_t;

static struct
{
    uint32_t sequence; // 已接收的单发序号
    uint8_t pending; // 已接收但尚未启动的单发请求
    uint8_t one_active; // 单发动作正在执行
    uint8_t one_heat_counted; // 本次单发已由编码器行程计热
    uint8_t one_fric_ready_seen; // 本次单发曾观测到摩擦轮达速
    uint8_t jam_retries; // 本轮射击已执行的卡弹倒转次数
    uint8_t heat_session_active; // 已建立当前射击行程的计热基准
    uint16_t ready_ticks; // 摩擦轮连续正确达速次数（每次 2 ms）
    uint16_t one_ticks; // 本次单发已执行次数，含倒转（每次 2 ms）
    uint16_t jam_ticks; // 拨弹持续低速堵转次数（每次 2 ms）
    uint16_t reverse_ticks; // 卡弹倒转剩余次数（每次 2 ms）
    int64_t heat_high_water; // 本轮射击到达过的最远正向编码器位置
    int64_t heat_progress; // 不足一槽的有效正向累计编码器计数
} shooter_state; // 单发、达速、卡弹和计热的内部状态
static uint16_t heat_correct_up_cnt; // 本地热量持续高于裁判值的次数
static shot_record_t shot_records[speed_record_count]; // 待匹配的射击记录
static uint8_t shot_record_head; // 下一条射击记录写入位置
static fp32 speed_k = speed_k_init; // 模型斜率：转速 = k × 弹速 + b
static fp32 speed_b; // 模型转速偏置（rpm）

extern FDCAN_HandleTypeDef hfdcan1; // 拨弹电机 CAN 总线句柄
extern FDCAN_HandleTypeDef hfdcan2; // 两侧摩擦轮 CAN 总线句柄

Shooter_Control_t Shooter_Control; // 发射机构控制数据

static void shooter_bind_motors(Shooter_Control_t *ctrl /* 待绑定电机和初始化 PID 的发射控制结构 */);
static fp32 ShooterLimit(fp32 value /* 待限制的数值 */, fp32 min /* 允许的最小值 */, fp32 max /* 允许的最大值 */);
static uint8_t shooter_heat_can_fire(void);
static void shooter_record_shot(void);
static void shooter_expire_history(TickType_t now /* 当前系统节拍 */);
static uint8_t shooter_match_feedback(TickType_t now /* 当前系统节拍 */, uint8_t *index /* 输出匹配到的射击记录下标 */);
static void shooter_learn_feedback(TickType_t now /* 当前系统节拍 */);
static void shooter_update_target(void);
static void shooter_update_speed(void);
static void shooter_heat_update(int64_t position /* 拨弹电机累计编码器位置 */, uint8_t online /* 发射电机是否均在线 */);
static void shooter_keep_heat_limit_update(void);
static void shooter_cancel_motion(uint32_t sequence /* 取消动作时同步的单发请求序号 */);
static void shooter_read_feedback(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_update_permission(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_check_ready(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_stop(const Main_Control_t *control /* 当前主控模式和单发请求 */);
static void shooter_accept_request(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_finish_single(uint8_t shot_detected /* 是否通过摩擦轮掉速检测到出弹 */);
static void shooter_update_single(uint8_t one_fric_ready /* 单发的瞬时摩擦轮达速标志 */);
static fp32 shooter_loader_target(ShootMode_e mode /* 当前发射模式 */);
static void shooter_update_jam(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_update_loader(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_calc_current(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);
static void shooter_send_output(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */);

/* 按固定 2 ms 周期调度发射控制。 */
void Shooter_Task(void *argument /* RTOS 保留参数，本任务未使用 */)
{
    const TickType_t period = pdMS_TO_TICKS(SHOOTER_PERIOD_MS); // 任务周期对应的系统节拍数
    TickType_t last_wake = xTaskGetTickCount(); // 上次周期唤醒的系统节拍
    (void)argument;
    Shooter_Init();
    for (;;)
    {
        Shooter_Step();
        vTaskDelayUntil(&last_wake, period);
    }
}

/* 初始化发射控制及本轮请求、卡弹和热量状态。 */
void Shooter_Init(void)
{
    shooter_bind_motors(&Shooter_Control);
    memset(&shooter_state, 0, sizeof(shooter_state));
    shooter_state.sequence = Main_Control.single_shot_seq;
    Shooter_Control.fault = 0u;
    Shooter_Control.loader_busy = 0u;
    Shooter_Control.fric_ready = 0u;
    heat_correct_up_cnt = 0u;
}

/* 按反馈、热量、许可、拨弹和输出顺序执行一次发射控制。 */
void Shooter_Step(void)
{
    shooter_frame_t frame; // 本周期电机与主控快照及计算结果
    shooter_read_feedback(&frame);
    shooter_heat_update(frame.loader.total_ecd, frame.online);
    shooter_update_speed();
    shooter_keep_heat_limit_update();
    shooter_update_permission(&frame);
    shooter_check_ready(&frame);
    shooter_update_loader(&frame);
    shooter_calc_current(&frame);
    shooter_send_output(&frame);
}

/* 绑定发射电机并初始化速度环和转速初值。 */
static void shooter_bind_motors(Shooter_Control_t *ctrl /* 待绑定电机和初始化 PID 的发射控制结构 */)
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
static fp32 ShooterLimit(fp32 value /* 待限制的数值 */, fp32 min /* 允许的最小值 */, fp32 max /* 允许的最大值 */)
{
    if(value < min)
        return min;
    if(value > max)
        return max;
    return value;
}

/* 同时检查裁判系统许可和本地、裁判热量余量。 */
static uint8_t shooter_heat_can_fire(void)
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; // 裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories); // 本地与裁判估算中的较高热量

    if(BTB_RefereeIsValid() == 0u || BTB_Message.Shoot_Heat_flag == 0u)
    {
        return 0u;
    }
    if(heat_limit <= SHOOTER_HEAT_RESERVED)
    {
        return 0u;
    }

    return (uint8_t)(heat < heat_limit - SHOOTER_HEAT_RESERVED);
}

/* 记录射击时刻，供后续弹速反馈匹配。 */
static void shooter_record_shot(void)
{
    shot_records[shot_record_head].tick = xTaskGetTickCount();
    shot_records[shot_record_head].valid = 1u;
    shot_record_head = (uint8_t)((shot_record_head + 1u) % speed_record_count);
}

/* 清除超过弹速反馈匹配窗口的射击记录。 */
static void shooter_expire_history(TickType_t now /* 当前系统节拍 */)
{
    /* 射击记录允许保留的最长节拍数。 */
    const TickType_t maximum_age =
        pdMS_TO_TICKS(speed_delay_ms + speed_window_ms);
    for (uint8_t i = 0u; i < speed_record_count; i++) // 遍历射击记录的下标
    {
        if(shot_records[i].valid && (TickType_t)(now - shot_records[i].tick) > maximum_age)
        {
            shot_records[i].valid = 0u;
        }
    }
}

/* 按反馈延时选择时间最接近的一条射击记录。 */
static uint8_t shooter_match_feedback(TickType_t now /* 当前系统节拍 */, uint8_t *index /* 输出匹配到的射击记录下标 */)
{
    const TickType_t delay = pdMS_TO_TICKS(speed_delay_ms); // 预计出弹至弹速反馈的节拍延时
    const TickType_t window = pdMS_TO_TICKS(speed_window_ms); // 反馈匹配允许的节拍误差
    TickType_t best_error = 0u; // 已找到记录中的最小延时误差
    uint8_t found = 0u; // 是否已找到匹配射击记录
    for (uint8_t i = 0u; i < speed_record_count; i++) // 遍历射击记录的下标
    {
        if(shot_records[i].valid == 0u)
            continue;
        TickType_t elapsed = (TickType_t)(now - shot_records[i].tick); // 该次射击至今经过的节拍数
        TickType_t error = elapsed > delay ? elapsed - delay : delay - elapsed; // 记录延时相对预计反馈延时的绝对误差
        if(error <= window && (found == 0u || error < best_error))
        {
            *index = i;
            best_error = error;
            found = 1u;
        }
    }
    return found;
}

/* 用匹配成功的裁判弹速反馈修正转速模型。 */
static void shooter_learn_feedback(TickType_t now /* 当前系统节拍 */)
{
    if(BTB_Message.bullet_speed_updated == false)
        return;
    fp32 measured_speed = BTB_Message.BulletSpeed; // 裁判系统最新弹速测量值（m/s）
    uint8_t index; // 本次弹速反馈匹配的射击记录下标
    BTB_Message.bullet_speed_updated = false;
    if(shooter_match_feedback(now, &index) == 0u)
        return;
    shot_records[index].valid = 0u;
    fp32 error = bullet_speed - measured_speed; // 目标弹速与实测弹速之差（m/s）
    if(fabsf(error) >= speed_deadband)
    {
        speed_k += speed_k_gain * error;
        speed_b += speed_b_gain * error;
    }
}

/* 限制弹速模型参数并计算摩擦轮目标转速。 */
static void shooter_update_target(void)
{
    speed_k =
        ShooterLimit(speed_k, speed_k_min, speed_k_max);
    speed_b =
        ShooterLimit(speed_b, speed_b_min, speed_b_max);
    Shooter_Control.fric_target_rpm =
        ShooterLimit(speed_k * bullet_speed + speed_b,
                     SHOOTER_FRIC_RPM_MIN, SHOOTER_FRIC_RPM_MAX);
}

/* 推进一次弹速反馈匹配和摩擦轮目标更新。 */
static void shooter_update_speed(void)
{
    TickType_t now = xTaskGetTickCount(); // 本轮弹速学习使用的当前系统节拍
    shooter_expire_history(now);
    shooter_learn_feedback(now);
    shooter_update_target();
}

/* 按有效正向拨弹行程估算热量，并用裁判数据校正。 */
static void shooter_heat_update(int64_t position /* 拨弹电机累计编码器位置 */, uint8_t online /* 发射电机是否均在线 */)
{
    int64_t forward_position = position * SHOOTER_LOADER_DIRECTION; // 统一正向后的拨弹电机累计编码器位置
    /* 当前是否存在单发或连发请求。 */
    uint8_t requested =
        (uint8_t)(Main_Control.Shoot_mode == Shoot_Keep || shooter_state.one_active ||
                  shooter_state.pending || Main_Control.single_shot_seq != shooter_state.sequence);
    if(online == 0u || requested == 0u || shooter_state.heat_session_active == 0u)
    {
        shooter_state.heat_high_water = forward_position;
        shooter_state.heat_progress = 0;
        shooter_state.heat_session_active = (uint8_t)(online != 0u && requested != 0u);
    }
    else if(forward_position > shooter_state.heat_high_water)
    {
        /* 只累计超过历史最远位置的正向行程，倒转后重走旧行程不重复计弹。 */
        shooter_state.heat_progress += forward_position - shooter_state.heat_high_water;
        shooter_state.heat_high_water = forward_position;
        const int64_t slot = (int64_t)(slot_counts + 0.5f); // 拨弹一槽对应的整数编码器计数
        while (shooter_state.heat_progress >= slot)
        {
            shooter_state.heat_progress -= slot;
            Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
            shooter_record_shot();
            if(shooter_state.one_active)
                shooter_state.one_heat_counted = 1u;
        }
    }
    if(BTB_RefereeIsValid() != 0u && BTB_Message.Shoot_Heat_flag != 0u)
    {
        Shooter_Control.heat =
            fmaxf(0, Shooter_Control.heat - BTB_Message.cooling_value * shooter_control_dt);
        if(Shooter_Control.heat < (fp32)BTB_Message.calories)
            Shooter_Control.heat = (fp32)BTB_Message.calories;
        if(Shooter_Control.heat - BTB_Message.calories >= 5.0f)
            heat_correct_up_cnt++;
        else
            heat_correct_up_cnt = 0u;
        if(heat_correct_up_cnt >= 250u)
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
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories); // 本地与裁判估算中的较高热量
    fp32 omega_min;   // 冷却允许的持续射频（发/s）
    fp32 omega_time;  // 射频衰减时间参数
    fp32 shoot_k;     // 射频衰减系数
    fp32 shoot_delta; // 射频计算判别式
    fp32 omega;       // 热量限制后的射频（发/s）

    if(BTB_RefereeIsValid() == 0u || heat_limit <= SHOOTER_HEAT_RESERVED ||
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

    if(shoot_delta < 0.0f)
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

/* 取消待发、单发和倒转动作，并清空拨弹 PID。 */
static void shooter_cancel_motion(uint32_t sequence /* 取消动作时同步的单发请求序号 */)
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

/* 读取发射电机和主控请求快照，并检查电机在线状态。 */
static void shooter_read_feedback(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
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
static void shooter_update_permission(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    const Main_Control_t *control = &frame->control; // 本周期主控请求快照
    if(frame->online == 0u && control->Control_type == Control_Mode && control->Shoot_mode != Shoot_Stop)
    {
        Shooter_Control.fault = 3u;
    }
    frame->enabled =
        (uint8_t)(control->Control_type == Control_Mode && MainControl_IsOnline() && frame->online &&
                  control->Shoot_mode != Shoot_Stop && Shooter_Control.fault != 3u);
    if(BTB_RefereeIsValid() && BTB_Message.HP_state == 0u)
        frame->enabled = 0u;
    frame->heat_can_fire = shooter_heat_can_fire();
    frame->auto_permitted = (uint8_t)(control->Gimbal_mode != Gimbal_AI ||
                                      BTB_Message.AI_Fire_Control == 0u || Gimbal_AutoFireReady());
    frame->fric_target = frame->enabled ? Shooter_Control.fric_target_rpm : 0.0f;
}

/* 分别更新单发瞬时达速判定和连发持续达速判定。 */
static void shooter_check_ready(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    int16_t threshold = (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm); // 摩擦轮达速判定阈值（rpm）
    /* 两侧摩擦轮方向正确且均达到阈值。 */
    uint8_t signed_ready =
        (uint8_t)(frame->right.speed_rpm <= -threshold && frame->left.speed_rpm >= threshold);
    /* 单发沿用瞬时转速绝对值判定；连发要求方向正确且连续达速 20 ms。 */
    frame->one_fric_ready =
        (uint8_t)(abs(frame->right.speed_rpm) >= threshold && abs(frame->left.speed_rpm) >= threshold);
    if(frame->enabled && signed_ready)
    {
        if(shooter_state.ready_ticks < SHOOTER_FRIC_READY_TICKS)
            shooter_state.ready_ticks++;
    }
    else
    {
        shooter_state.ready_ticks = 0u;
    }
    Shooter_Control.fric_ready = shooter_state.ready_ticks >= SHOOTER_FRIC_READY_TICKS;
}

/* 停止发射动作；明确停机后才清除掉线故障。 */
static void shooter_stop(const Main_Control_t *control /* 当前主控模式和单发请求 */)
{
    shooter_cancel_motion(control->single_shot_seq);
    shooter_state.ready_ticks = 0u;
    shooter_state.jam_retries = 0u;
    /* 掉线故障必须先关摩擦轮或回安全模式，防止重连后直接恢复拨弹。 */
    if(control->Shoot_mode == Shoot_Stop || control->Control_type == Security_Mode)
        Shooter_Control.fault = 0u;
    PID_clear(&Shooter_Control.right_fric_pid);
    PID_clear(&Shooter_Control.left_fric_pid);
}

/* 接收新的单发序号并处理单发、连发之间的切换。 */
static void shooter_accept_request(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    const Main_Control_t *control = &frame->control; // 本周期主控请求快照
    if(control->single_shot_seq != shooter_state.sequence)
    {
        shooter_state.sequence = control->single_shot_seq;
        shooter_state.pending = 1u;
    }
    if(control->Shoot_mode == Shoot_Fric_On && !shooter_state.one_active && !shooter_state.pending)
    {
        shooter_state.reverse_ticks = 0u;
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_retries = 0u;
    }
    if(control->Shoot_mode == Shoot_Keep)
    {
        shooter_state.pending = 0u;
        shooter_state.one_active = 0u;
    }
    else if(shooter_state.pending && !shooter_state.one_active)
    {
        shooter_state.pending = 0u;
        shooter_state.one_active = 1u;
        shooter_state.one_heat_counted = 0u;
        shooter_state.one_fric_ready_seen = frame->one_fric_ready;
        shooter_state.one_ticks = 0u;
    }
}

/* 结束单发动作，按需补计热量并复位拨弹状态。 */
static void shooter_finish_single(uint8_t shot_detected /* 是否通过摩擦轮掉速检测到出弹 */)
{
    if(shot_detected && !shooter_state.one_heat_counted)
    {
        Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
        shooter_record_shot();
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
static void shooter_update_single(uint8_t one_fric_ready /* 单发的瞬时摩擦轮达速标志 */)
{
    if(shooter_state.one_active == 0u)
        return;
    /* 从开始拨弹计时，倒转也计入 500 ms；曾达速后掉速才视为出弹。 */
    if(one_fric_ready)
        shooter_state.one_fric_ready_seen = 1u;
    shooter_state.one_ticks++;
    /* 曾达速且超过最短单发时间后出现掉速。 */
    uint8_t shot_detected = (uint8_t)(shooter_state.one_fric_ready_seen &&
                                      shooter_state.one_ticks >= SHOOTER_ONE_MIN_TICKS && !one_fric_ready);
    if(shot_detected || shooter_state.one_ticks >= SHOOTER_ONE_TIMEOUT_TICKS)
    {
        shooter_finish_single(shot_detected);
    }
}

/* 按倒转、单发、连发优先级选择拨弹目标转速。 */
static fp32 shooter_loader_target(ShootMode_e mode /* 当前发射模式 */)
{
    if(shooter_state.reverse_ticks > 0u)
    {
        shooter_state.reverse_ticks--;
        return SHOOTER_REVERSE_RPM * SHOOTER_LOADER_DIRECTION;
    }
    if(shooter_state.one_active)
        return SHOOTER_LOADER_ONE_RPM * SHOOTER_LOADER_DIRECTION;
    if(mode == Shoot_Keep && Shooter_Control.fric_ready)
    {
        return Shooter_Control.heat_limited_loader_rpm * SHOOTER_LOADER_DIRECTION;
    }
    return 0.0f;
}

/* 检查持续堵转并执行有限次数倒转，超限锁定故障。 */
static void shooter_update_jam(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    if(fabsf(frame->loader_target) <= jam_target_min ||
        abs(frame->loader.speed_rpm) >= SHOOTER_JAM_SPEED_RPM || shooter_state.reverse_ticks != 0u)
    {
        shooter_state.jam_ticks = 0u;
        return;
    }
    if(++shooter_state.jam_ticks <= SHOOTER_JAM_TICKS)
        return;
    shooter_state.jam_ticks = 0u;
    if(shooter_state.jam_retries >= SHOOTER_MAX_JAM_RETRIES)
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
static void shooter_update_loader(shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    if(frame->enabled == 0u)
    {
        shooter_stop(&frame->control);
        return;
    }
    if(!frame->heat_can_fire || !frame->auto_permitted)
    {
        shooter_cancel_motion(frame->control.single_shot_seq);
        return;
    }
    if(Shooter_Control.fault != 0u)
        return;
    shooter_accept_request(frame);
    shooter_update_single(frame->one_fric_ready);
    frame->loader_target = shooter_loader_target(frame->control.Shoot_mode);
    shooter_update_jam(frame);
}

/* 计算两侧摩擦轮和拨弹电机的限幅电流指令。 */
static void shooter_calc_current(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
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
static void shooter_send_output(const shooter_frame_t *frame /* 本周期反馈、许可及目标快照 */)
{
    Shooter_Control.loader_busy =
        shooter_state.one_active || shooter_state.pending || shooter_state.reverse_ticks > 0u;
    BTB_Message.fric_state = frame->fric_target > 0.0f;
    BTB_Message.Fire_Control = frame->loader_target * SHOOTER_LOADER_DIRECTION > 0.0f;
    CAN_cmd_loader(&hfdcan1, (int16_t)Shooter_Control.loader_current);
    CAN_cmd_friction(&hfdcan2, (int16_t)Shooter_Control.right_current, (int16_t)Shooter_Control.left_current);
}
