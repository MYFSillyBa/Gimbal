#include "ShooterTask.h"
#include "MainControlTask.h"
#include "GimbalTask.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "Vofa.h"

volatile uint8_t shooter_test = 1u; /*台架测试开关：1跳过裁判热量限制，0恢复正常*/
/* 诊断快照：调试器 Watch 输入 g_shooter_diag 查看最近一周期状态。
 * [8] 是固件版本号，烧录后应等于 2026121310；对不上说明板子里不是这版固件。 */
enum { SHOOTER_BUILD_ID = 2026121310 }; // 本次拨弹控制版本号
volatile int32_t g_shooter_diag[12] = {0};

/*仍需标定的参数*/
enum
{
    speed_delay_ms = 500u,                 // 预计弹速反馈延时，ms
    speed_window_ms = 200u,                // 弹速反馈时间匹配容差，ms
    SHOOTER_LOADER_DIRECTION = -1,         // 参考工程的正常供弹方向
    SHOOTER_REVERSE_TICKS = 250u,          // 参考卡弹退让时间，500 ms
    SHOOTER_JAM_GRACE_TICKS = 100u,        // 参考供弹启动宽限，200 ms
    SHOOTER_JAM_CONFIRM_TICKS = 250u,      // 参考低速卡弹确认时间，500 ms
    SHOOTER_HOME_WAIT_TICKS = 500u,        // 参考上电等待时间，1 s
    SHOOTER_ENABLE_WAIT_TICKS = 150u,      // 参考使能反馈等待上限，300 ms
    SHOOTER_HOME_CONFIRM_TICKS = 20u,      // 到位且停稳连续确认 40ms，适配2 ms任务
    SHOOTER_HOME_TIMEOUT_TICKS = 3000u,    // 参考回零超时，6 s
    SHOOTER_HOME_HOLD_TICKS = 150u,        // 参考回零后保持时间，300 ms
    SHOOTER_HOME_TOOTH_COUNT = 12u,        // 拨弹盘一圈12齿
};
static const fp32 SHOOTER_FRIC_RPM = 6400.0f;              // 摩擦轮转速（rpm）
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
static const fp32 SHOOTER_DROP_DETECT_GAIN = 0.99375f; // 摩擦轮达速判定比例
static const int16_t SHOOTER_DROP_DETECT_RPM = 6120; // 单发掉速阈值，任一摩擦轮转速绝对值低于此值即判定掉速，rpm
static const fp32 SHOOTER_HEAT_RESERVED = 23.0f;       // 预留热量余量
static const fp32 SHOOTER_KEEP_MAX_FREQ = 24.0f;       // 连发频率上限（发/s）
static const fp32 Fire_PID[5] = {8.0f, 0.0f, 0.0f, 16000.0f, 2000.0f};   // 摩擦轮速度环

/*4310kadan参考速度：电机轴rpm ÷ 10 × 2π/60，转换为输出轴rad/s*/
static const fp32 SHOOTER_LOADER_SLOT_RAD = 0.5235987756f;    // 一齿转角，2π/12
static const fp32 SHOOTER_LOADER_RAD_S_PER_HZ = 0.5235987756f; // 一发/s对应的输出轴角速度
static const fp32 SHOOTER_LOADER_ONE_RAD_S = 10.4719755f;     // 单发位置指令速度上限，参考1000 rpm
static const fp32 SHOOTER_LOADER_KEEP_RAD_S = 12.5663706f;    // 连发速度上限，参考1000 rpm
static const fp32 SHOOTER_LOADER_REVERSE_RAD_S = -5.23598775f; // 相对供弹方向的退让速度，参考500 rpm
static const fp32 SHOOTER_HOME_SPEED_RAD_S = 13.6135682f;     // 回零速度上限，参考1300 rpm
static const fp32 SHOOTER_HOME_TOL_RAD = 0.05f;               // 参考回零允许误差，rad
static const fp32 SHOOTER_ONE_TOL_RAD = 0.005f;               // 单发整齿到位容差，约0.29度
static const fp32 SHOOTER_HOME_STOP_RAD_S = 0.20f;            // 参考到位停稳速度，rad/s
static const fp32 SHOOTER_HOME_TRAVEL_RAD = 6.6331853f;       // 参考回零行程上限，rad
static const fp32 SHOOTER_JAM_SPEED_RAD_S = 1.04719755f;      // 参考卡弹低速阈值，100 rpm/10

/*固定参数与运行状态*/

/* 主机回归测试据此启用完整发射状态机检查。 */
#define SHOOTER_CONTROL_IMPLEMENTED 1

/* 2 ms 控制周期下的计时次数及拨弹机构整数参数。 */
enum
{
    speed_record_count = 50u,         // 射击历史记录容量
    SHOOTER_PERIOD_MS = 2u,                 // 发射任务周期（ms）
};

static const fp32 SHOOTER_HEAT_PER_BULLET = 10.0f;     // 每发增加的热量

static const fp32 shooter_control_dt = 0.002f;       // 每周期热量冷却计算时长（s）

/* 拨弹回零状态机。 */
typedef enum
{
    LOADER_HOME_WAIT = 0, // 首次上电等待，结束后申请一次回零
    LOADER_HOME_START,    // 上电或退安全时等待使能反馈，再开始齿位回正
    LOADER_HOME_MOVE,     // 转到最近的齿位软零位
    LOADER_HOME_HOLD,     // 到位后保持
    LOADER_HOME_RUN,      // 回零完成，进入正常拨弹
    LOADER_HOME_FAIL,     // 回零失败，已失能并锁存故障
    LOADER_HOME_SYNC,     // 回正前读取电机完整位置，恢复软件丢失的圈数
} loader_home_state_e;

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
    uint32_t loader_feedback_sequence; // 与本周期电机反馈同时采样的序号
    uint8_t fric_online; // 两个摩擦轮均在线，独立于拨弹反馈
    uint8_t loader_online; // 拨弹电机在线
    uint8_t online; // 三个发射电机均在线
    uint8_t fric_control; // 允许摩擦轮速度闭环，退出发射档时以零转速制动
    uint8_t enabled; // 遥控、回路在线和故障状态允许拨弹
    uint8_t heat_can_fire; // 当前热量允许拨弹
    uint8_t auto_permitted; // 自瞄状态允许拨弹
    uint8_t one_fric_ready; // 摩擦轮瞬时达速标志，用于反馈显示
    fp32 loader_position_rad; // 解卷绕后的拨弹输出轴连续位置，rad
    fp32 fric_target; // 本周期摩擦轮目标转速绝对值（rpm）
} shooter_frame_t;

static struct
{
    uint32_t sequence; // 已接收的单发序号，用于累计快速短拨次数
    ShootMode_e last_mode; // 上周期发射模式，识别单发脉冲
    uint8_t one_active; // 累计单发或连发补齿正在执行
    uint8_t keep_finish; // 连发松手补齿，到位且停稳后结束
    uint8_t one_ready_seen; // 本轮单发期间两个摩擦轮已经达速
    uint8_t one_drop_seen; // 本轮单发达速后已经检测到摩擦轮掉速
    uint8_t one_search; // 单发一齿未检测到掉速，正在半速连续空转
    uint32_t one_left; // 累计单发尚未按实际行程计热的齿数
    uint8_t heat_session_active; // 当前射击计热基准有效
    uint16_t jam_ticks; // 连续低速次数，每次2 ms
    uint16_t jam_grace_ticks; // 供弹启动宽限次数，每次2 ms
    uint16_t reverse_ticks; // 卡弹退让剩余次数，每次2 ms
    uint8_t motion_valid; // 连发或退让的位置积分锚点有效
    uint8_t moving; // 拨弹动作尚未停止，独立于卡弹切换的积分锚点
    uint8_t wait_trigger; // 安全或掉线恢复后，等待新的单发触发再允许拨弹
    uint32_t motion_tick; // 积分锚点时刻，ms
    fp32 motion_anchor_rad; // 积分锚点位置，rad
    fp32 motion_velocity; // 当前积分使用的输出轴速度，rad/s
    fp32 one_target_rad; // 累计单发的目标终点，退让后继续走向该目标，rad
    fp32 jam_position; // 单发卡弹检测的位置进展基准，rad
    fp32 heat_high_water; // 当前计热行程的最远正向位置，rad
    fp32 heat_progress; // 尚不足一齿的有效正向累计行程，rad
} shooter_state; // 拨弹请求、参考卡弹退让及原有计热状态

static struct
{
    loader_home_state_e state; // 上电回零阶段
    uint16_t ticks; // 当前阶段次数，每次2 ms
    uint16_t enable_ticks; // 使能反馈等待次数，每次2 ms
    uint8_t settle; // 回零到位停稳的连续次数
    uint8_t enabled; // 已收到设备使能确认
    uint8_t enable_pending; // 请求已进入发送队列，等待新反馈
    uint8_t disable_pending; // 失能指令未能入队
    uint32_t enable_feedback_sequence; // 发送请求前的反馈序号
    uint8_t was_safe; // 上周期是否处于安全档，用于识别退出边沿
    uint8_t rehome; // 本次退安全需要回正，完成后恢复普通停发行为
    fp32 start_rad; // 上电回零起点，rad
    fp32 target_rad; // 上电回零固定终点，rad
} loader_home; // 上电及每次退安全回正，连发结束只补完当前齿

static fp32 loader_last_raw_rad; // 上一帧 DM 位置反馈，rad
static uint32_t loader_last_pos_tick; // 上一帧位置反馈时刻，ms
static uint8_t loader_position_valid; // 连续位置已经建立
static uint16_t heat_correct_up_cnt; // 本地热量持续高于裁判值的次数
static shot_record_t shot_records[speed_record_count]; // 待匹配的射击记录
static uint8_t shot_record_head; // 下一条射击记录写入位置
static fp32 speed_k = speed_k_init; // 模型斜率：转速 = k × 弹速 + b
static fp32 speed_b; // 模型转速偏置（rpm）

extern FDCAN_HandleTypeDef hfdcan1; // 拨弹 DM4310 CAN 总线句柄
extern FDCAN_HandleTypeDef hfdcan2; // 两侧摩擦轮 CAN 总线句柄

Shooter_Control_t Shooter_Control; // 发射机构控制数据

static void shooter_bind_motors(Shooter_Control_t *ctrl);
static fp32 ShooterLimit(fp32 value, fp32 min, fp32 max);
static uint8_t shooter_heat_can_fire(void);
static void shooter_record_shot(void);
static void shooter_expire_history(TickType_t now);
static uint8_t shooter_match_feedback(TickType_t now, uint8_t *index);
static void shooter_learn_feedback(TickType_t now);
static void shooter_update_target(void);
static void shooter_update_speed(void);
static void shooter_heat_update(fp32 position_rad, uint8_t online);
static void shooter_keep_heat_limit_update(void);
static void shooter_cancel_motion(uint32_t sequence);
static void shooter_read_feedback(shooter_frame_t *frame);
static fp32 loader_position_update(const motor_measure_t *motor);
static fp32 shooter_next_tooth(fp32 position_rad, int8_t direction);
static void shooter_request_disable(void);
static void shooter_home_fail(void);
static void shooter_loader_enable(const shooter_frame_t *frame);
static void shooter_loader_home(const shooter_frame_t *frame);
static void shooter_update_permission(shooter_frame_t *frame);
static void shooter_check_ready(shooter_frame_t *frame);
static void shooter_stop(const shooter_frame_t *frame);
static void shooter_accept_request(const shooter_frame_t *frame);
static void shooter_finish_single(uint8_t shot_detected);
static void shooter_update_single(const shooter_frame_t *frame);
static fp32 shooter_loader_velocity(ShootMode_e mode);
static void shooter_loader_motion(const shooter_frame_t *frame, fp32 velocity_rad_s);
static void shooter_update_jam(shooter_frame_t *frame);
static void shooter_update_loader(shooter_frame_t *frame);
static void shooter_calc_current(const shooter_frame_t *frame);
static void shooter_send_output(const shooter_frame_t *frame);

/* 按固定 2 ms 周期调度发射控制。 */
void Shooter_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(SHOOTER_PERIOD_MS); // 任务周期对应的系统节拍数
    TickType_t last_wake = xTaskGetTickCount(); // 上次周期唤醒的系统节拍
    (void)argument;
    Shooter_Init();
    for (;;)
    {
        Shooter_Step();
        Vofa_Send4Float(shooter_motor[1].speed_rpm,
                        shooter_motor[2].speed_rpm,
                        shooter_motor[0].DM_speed_rad_s * 60.0f / 6.283185307f,
                        Shooter_Control.loader_velocity_rad_s * 60.0f / 6.283185307f);
        vTaskDelayUntil(&last_wake, period);
    }
}

/* 初始化发射控制及本轮请求、卡弹、回零和热量状态。 */
void Shooter_Init(void)
{
    shooter_bind_motors(&Shooter_Control);
    memset(&shooter_state, 0, sizeof(shooter_state));
    memset(&loader_home, 0, sizeof(loader_home));
    shooter_state.sequence = Main_Control.single_shot_seq;
    shooter_state.last_mode = Main_Control.Shoot_mode;
    loader_home.state = LOADER_HOME_WAIT;
    loader_home.was_safe = (uint8_t)(Main_Control.Control_type == Security_Mode);
    loader_position_valid = 0u;
    Shooter_Control.loader_position_rad = 0.0f;
    Shooter_Control.loader_target_rad = 0.0f;
    Shooter_Control.loader_velocity_rad_s = 0.0f;
    Shooter_Control.loader_home_done = 0u;
    Shooter_Control.loader_home_active = 0u;
    Shooter_Control.fault = 0u;
    Shooter_Control.loader_busy = 0u;
    Shooter_Control.fric_ready = 0u;
    heat_correct_up_cnt = 0u;
    /*只复位主控时电机可能仍执行旧目标，先结束该指令再同步位置*/
    shooter_request_disable();
}

/* 按反馈、回零、热量、许可、拨弹和输出顺序执行一次发射控制。 */
void Shooter_Step(void)
{
    shooter_frame_t frame; // 本周期电机、遥控和许可快照

    shooter_read_feedback(&frame);
    shooter_heat_update(frame.loader_position_rad, frame.online);
    shooter_update_speed();
    shooter_keep_heat_limit_update();
    shooter_update_permission(&frame);
    shooter_check_ready(&frame);
    /*退安全或运行中丢失连续位置时，先重建完整坐标，再使能回正*/
    if(frame.control.Control_type == Control_Mode &&
       (loader_home.was_safe || (loader_home.state == LOADER_HOME_RUN && !loader_position_valid &&
                                frame.control.Shoot_mode != Shoot_Stop)))
    {
        if(loader_home.state != LOADER_HOME_WAIT)
        {
            loader_home.enabled = 0u;
            loader_home.enable_pending = 0u;
            loader_home.enable_ticks = 0u;
            CAN_read_loader_position();
            loader_home.state = LOADER_HOME_SYNC;
            loader_home.ticks = 0u;
        }
        loader_home.rehome = 1u;
        Shooter_Control.loader_home_done = 0u;
        Shooter_Control.loader_home_active = 1u;
        shooter_state.wait_trigger = 1u;
    }
    loader_home.was_safe = (uint8_t)(frame.control.Control_type == Security_Mode);
    shooter_loader_enable(&frame);
    if(loader_home.state == LOADER_HOME_RUN)
    {
        if(!loader_home.enabled)
            frame.enabled = 0u;
        shooter_update_loader(&frame);
    }
    else
    {
        shooter_cancel_motion(frame.control.single_shot_seq);
        shooter_state.last_mode = frame.control.Shoot_mode;
        shooter_loader_home(&frame);
    }
    shooter_calc_current(&frame);
    shooter_send_output(&frame);

    g_shooter_diag[0] = (int32_t)Shooter_Control.fault;
    g_shooter_diag[1] = (int32_t)frame.loader_online;
    g_shooter_diag[2] = (int32_t)loader_home.state;
    g_shooter_diag[3] = (int32_t)frame.enabled;
    g_shooter_diag[4] = (int32_t)frame.heat_can_fire;
    g_shooter_diag[5] = (int32_t)frame.control.Shoot_mode;
    g_shooter_diag[6] = (int32_t)(Shooter_Control.loader_velocity_rad_s * 1000.0f);
    g_shooter_diag[7] = (int32_t)(frame.loader_position_rad * 1000.0f);
    g_shooter_diag[8] = SHOOTER_BUILD_ID;
    g_shooter_diag[9] = (int32_t)(frame.loader.DM_ecd * 1000.0f);
    g_shooter_diag[10] = (int32_t)(frame.loader.DM_speed_rad_s * 1000.0f);
    g_shooter_diag[11] = (int32_t)(Shooter_Control.loader_target_rad * 1000.0f);
}

/* 绑定发射电机并初始化速度环和转速初值。 */
static void shooter_bind_motors(Shooter_Control_t *ctrl)
{
    ctrl->loader_motor = get_Shooter_loader_motor_measure_point();
    ctrl->right_fric_motor = get_Shooter_right_motor_measure_point();
    ctrl->left_fric_motor = get_Shooter_left_motor_measure_point();

    PID_init(&ctrl->right_fric_pid, PID_POSITION, Fire_PID, Fire_PID[3], Fire_PID[4], 0, 0, 0);
    PID_init(&ctrl->left_fric_pid, PID_POSITION, Fire_PID, Fire_PID[3], Fire_PID[4], 0, 0, 0);

    ctrl->heat = 0.0f;
    ctrl->heat_limited_loader_rad_s = SHOOTER_LOADER_KEEP_RAD_S;
    ctrl->fric_target_rpm = SHOOTER_FRIC_RPM;
}

/* 将发射参数限制在指定上下限内。 */
static fp32 ShooterLimit(fp32 value, fp32 min, fp32 max)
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

    if(shooter_test != 0u)
        return 1u;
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
static void shooter_expire_history(TickType_t now)
{
    /* 射击记录允许保留的最长节拍数。 */
    const TickType_t maximum_age =
        pdMS_TO_TICKS(speed_delay_ms + speed_window_ms);
    for (uint8_t i = 0u; i < speed_record_count; i++) /*射击历史记录下标*/
    {
        if(shot_records[i].valid && (TickType_t)(now - shot_records[i].tick) > maximum_age)
        {
            shot_records[i].valid = 0u;
        }
    }
}

/* 按反馈延时选择时间最接近的一条射击记录。 */
static uint8_t shooter_match_feedback(TickType_t now, uint8_t *index)
{
    const TickType_t delay = pdMS_TO_TICKS(speed_delay_ms); // 预计出弹至弹速反馈的节拍延时
    const TickType_t window = pdMS_TO_TICKS(speed_window_ms); // 反馈匹配允许的节拍误差
    TickType_t best_error = 0u; // 已找到记录中的最小延时误差
    uint8_t found = 0u; // 是否已找到匹配射击记录
    for (uint8_t i = 0u; i < speed_record_count; i++) /*射击历史记录下标*/
    {
        TickType_t elapsed; // 该次射击至今经过的节拍数
        TickType_t error; // 记录延时相对预计反馈延时的绝对误差

        if(shot_records[i].valid == 0u)
            continue;
        elapsed = (TickType_t)(now - shot_records[i].tick);
        error = elapsed > delay ? elapsed - delay : delay - elapsed;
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
static void shooter_learn_feedback(TickType_t now)
{
    fp32 measured_speed; // 裁判系统最新弹速测量值（m/s）
    uint8_t index; // 本次弹速反馈匹配的射击记录下标
    fp32 error; // 目标弹速与实测弹速之差（m/s）

    if(BTB_Message.bullet_speed_updated == false)
        return;
    measured_speed = BTB_Message.BulletSpeed;

    BTB_Message.bullet_speed_updated = false;
    if(shooter_match_feedback(now, &index) == 0u)
        return;
    shot_records[index].valid = 0u;
    error = bullet_speed - measured_speed;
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
static void shooter_heat_update(fp32 position_rad, uint8_t online)
{
    fp32 forward_position = position_rad * (fp32)SHOOTER_LOADER_DIRECTION; // 统一正向后的拨弹输出轴连续位置，rad
    /* 当前是否存在单发或连发请求。 */
    uint8_t requested =
        (uint8_t)(loader_home.state == LOADER_HOME_RUN &&
                  (Main_Control.Shoot_mode == Shoot_Keep || Main_Control.Shoot_mode == Shoot_One ||
                   shooter_state.one_active || Main_Control.single_shot_seq != shooter_state.sequence));
    if(online == 0u || requested == 0u || shooter_state.heat_session_active == 0u)
    {
        shooter_state.heat_high_water = forward_position;
        shooter_state.heat_progress = 0.0f;
        shooter_state.heat_session_active = (uint8_t)(online != 0u && requested != 0u);
    }
    else if(forward_position > shooter_state.heat_high_water)
    {
        /* 只累计超过历史最远位置的正向行程，倒转后重走旧行程不重复计弹。 */
        shooter_state.heat_progress += forward_position - shooter_state.heat_high_water;
        shooter_state.heat_high_water = forward_position;
        while(shooter_state.heat_progress >= SHOOTER_LOADER_SLOT_RAD)
        {
            shooter_state.heat_progress -= SHOOTER_LOADER_SLOT_RAD;
            Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
            shooter_record_shot();
            if(shooter_state.one_active && shooter_state.one_left > 0u)
                shooter_state.one_left--;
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

/* 根据剩余热量和冷却速率计算连发拨弹速度。 */
static void shooter_keep_heat_limit_update(void)
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; // 裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories); // 本地与裁判估算中的较高热量
    fp32 omega_min;   // 冷却允许的持续射频（发/s）
    fp32 omega_time;  // 射频衰减时间参数
    fp32 shoot_k;     // 射频衰减系数
    fp32 shoot_delta; // 射频计算判别式
    fp32 omega;       // 热量限制后的射频（发/s）

    if(shooter_test != 0u)
    {
        Shooter_Control.heat_limited_loader_rad_s =
            ShooterLimit(SHOOTER_KEEP_MAX_FREQ * SHOOTER_LOADER_RAD_S_PER_HZ, 0.0f, SHOOTER_LOADER_KEEP_RAD_S);
        return;
    }
    if(BTB_RefereeIsValid() == 0u || heat_limit <= SHOOTER_HEAT_RESERVED ||
        BTB_Message.Shoot_Heat_flag == 0u || BTB_Message.cooling_value <= 2.0f)
    {
        Shooter_Control.heat_limited_loader_rad_s = 0.0f;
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

    Shooter_Control.heat_limited_loader_rad_s =
        ShooterLimit(omega * SHOOTER_LOADER_RAD_S_PER_HZ, 0.0f,
                     SHOOTER_LOADER_KEEP_RAD_S);
}

/* 取消待发、单发和退让动作，并清空拨弹动作状态。 */
static void shooter_cancel_motion(uint32_t sequence)
{
    shooter_state.sequence = sequence;
    shooter_state.one_active = 0u;
    shooter_state.keep_finish = 0u;
    shooter_state.one_left = 0u;
    shooter_state.one_ready_seen = 0u;
    shooter_state.one_drop_seen = 0u;
    shooter_state.one_search = 0u;
    shooter_state.jam_ticks = 0u;
    shooter_state.jam_grace_ticks = 0u;
    shooter_state.reverse_ticks = 0u;
    shooter_state.motion_valid = 0u;
    shooter_state.moving = 0u;
    shooter_state.heat_session_active = 0u;
    shooter_state.heat_progress = 0.0f;
    Shooter_Control.loader_velocity_rad_s = 0.0f;
    Shooter_Control.loader_busy = 0u;
}

/* 读取发射电机和主控请求快照，并检查电机在线状态。 */
static void shooter_read_feedback(shooter_frame_t *frame)
{
    taskENTER_CRITICAL();
    frame->loader = *Shooter_Control.loader_motor;
    frame->loader_feedback_sequence = loader_feedback_sequence;
    frame->right = *Shooter_Control.right_fric_motor;
    frame->left = *Shooter_Control.left_fric_motor;
    frame->control = Main_Control;
    taskEXIT_CRITICAL();
    frame->loader_position_rad = loader_position_update(&frame->loader);
    frame->loader_online = (uint8_t)(frame->loader.init_flag == 0u);
    frame->fric_online = (uint8_t)(frame->right.init_flag == 0u && frame->left.init_flag == 0u);
    frame->online = (uint8_t)(frame->loader_online != 0u && frame->fric_online != 0u);
}

/* 用反馈速度挑选 DM 位置回绕分支，保持输出轴位置连续。 */
static fp32 loader_position_update(const motor_measure_t *motor)
{
    const uint32_t now = HAL_GetTick(); // 本帧反馈时刻，ms
    const fp32 raw = motor->DM_ecd; // DM 反馈的输出轴位置，rad，按电机位置范围回绕
    /* 与参考工程 4310kadan 一致：回绕候选为 0、±2π、±2×P_MAX。 */
    const fp32 wrap[5] = {0.0f, 6.283185307f, -6.283185307f,
                          LOADER_P_MAX * 2.0f, -LOADER_P_MAX * 2.0f}; // 回绕候选位移
    fp32 change; // 相对上一帧的原始位置差，rad
    fp32 expected; // 按反馈速度预测的位移，rad
    fp32 best; // 与预测最接近的回绕位移，rad
    fp32 best_error; // 当前最优候选与预测的偏差

    if(!isfinite(raw) || motor->init_flag != 0u)
    {
        loader_position_valid = 0u;
        return Shooter_Control.loader_position_rad;
    }
    if(loader_position_valid == 0u)
    {
        /*运行中掉线后不能用回绕值覆盖多圈坐标，交由完整位置同步恢复*/
        if(loader_home.state == LOADER_HOME_RUN)
            return Shooter_Control.loader_position_rad;
        Shooter_Control.loader_position_rad = raw;
        loader_last_raw_rad = raw;
        loader_last_pos_tick = now;
        loader_position_valid = 1u;
        return Shooter_Control.loader_position_rad;
    }

    change = raw - loader_last_raw_rad;
    /* DM_speed_rad_s 是输出轴角速度，rad/s；乘以秒后得到输出轴弧度。 */
    expected = motor->DM_speed_rad_s * (fp32)(now - loader_last_pos_tick) * 0.001f;
    best = change;
    best_error = fabsf(best - expected);
    for(uint8_t i = 1u; i < 5u; i++) /*回绕候选下标*/
    {
        const fp32 candidate = change + wrap[i]; // 本轮回绕候选位移
        const fp32 error = fabsf(candidate - expected); // 候选位移与预测的偏差

        if(error < best_error)
        {
            best = candidate;
            best_error = error;
        }
    }
    Shooter_Control.loader_position_rad += best;
    loader_last_raw_rad = raw;
    loader_last_pos_tick = now;
    return Shooter_Control.loader_position_rad;
}

/*计算指定方向上的下一个齿位，已在齿位时不多走一齿*/
static fp32 shooter_next_tooth(fp32 position_rad, int8_t direction)
{
    const fp32 pitch = 6.283185307f / (fp32)SHOOTER_HOME_TOOTH_COUNT; // 一齿输出轴转角，rad
    const fp32 index = position_rad / pitch; // 当前所在齿位序号

    if(fabsf(position_rad - roundf(index) * pitch) <= 0.001f)
        return position_rad;
    return (direction > 0 ? ceilf(index) : floorf(index)) * pitch;
}

/* 失能发送失败时保留待处理状态，禁止继续发送位置目标。 */
static void shooter_request_disable(void)
{
    loader_home.disable_pending = (uint8_t)(CAN_cmd_dm_disable(&hfdcan1, CAN1_DM_LOADER_TX_ID) != HAL_OK);
    loader_home.enabled = 0u;
    loader_home.enable_pending = 0u;
    loader_home.enable_ticks = 0u;
}

/*回正失败后停止本次动作，下次退安全重新查询位置并回正*/
static void shooter_home_fail(void)
{
    shooter_request_disable();
    Shooter_Control.fault = 4u;
    Shooter_Control.loader_home_active = 0u;
    Shooter_Control.loader_home_done = 0u;
    Shooter_Control.loader_velocity_rad_s = 0.0f;
    loader_home.state = LOADER_HOME_FAIL;
}

/*从失能状态恢复时只重新使能并同步位置，不重置回零状态*/
static void shooter_loader_enable(const shooter_frame_t *frame)
{
    if(loader_home.state == LOADER_HOME_WAIT || loader_home.state == LOADER_HOME_SYNC ||
       loader_home.state == LOADER_HOME_FAIL || frame->control.Control_type != Control_Mode ||
       (frame->control.Shoot_mode == Shoot_Stop && !loader_home.rehome) || !MainControl_IsOnline())
        return;
    if(loader_home.enabled)
    {
        /* 设备复位或异常失能后，本地已确认状态也失效。 */
        if(frame->loader_online && frame->loader.ERR != 1u)
            shooter_home_fail();
        return;
    }
    if(loader_home.disable_pending)
    {
        shooter_request_disable();
        return;
    }
    if(!loader_home.enable_pending)
    {
        if(CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_LOADER_TX_ID) != HAL_OK)
        {
            shooter_home_fail();
            return;
        }
        loader_home.enable_feedback_sequence = frame->loader_feedback_sequence;
        loader_home.enable_pending = 1u;
        loader_home.enable_ticks = 0u;
        return;
    }
    if(!frame->loader_online || frame->loader.ERR != 1u ||
       frame->loader_feedback_sequence == loader_home.enable_feedback_sequence)
    {
        if(frame->loader.ERR >= 8u || ++loader_home.enable_ticks >= SHOOTER_ENABLE_WAIT_TICKS)
            shooter_home_fail();
        return;
    }
    loader_home.enable_pending = 0u;
    loader_home.enabled = 1u;
    loader_home.enable_ticks = 0u;
    Shooter_Control.loader_target_rad = frame->loader_position_rad;
    Shooter_Control.loader_velocity_rad_s = 0.0f;
    if(loader_home.state == LOADER_HOME_RUN)
    {
        /*恢复时消费旧请求，按新位置保持，不能接着执行安全前的拨弹*/
        shooter_cancel_motion(frame->control.single_shot_seq);
        shooter_state.last_mode = frame->control.Shoot_mode;
        shooter_state.wait_trigger = 1u;
    }
}

/*上电及每次退安全回正一次，复用原有2 ms非阻塞回零流程*/
static void shooter_loader_home(const shooter_frame_t *frame)
{
    if(frame->control.Control_type != Control_Mode ||
       (frame->control.Shoot_mode == Shoot_Stop && !loader_home.rehome) || !MainControl_IsOnline() ||
       loader_home.state == LOADER_HOME_FAIL)
        return;
    if(loader_home.state == LOADER_HOME_WAIT)
    {
        Shooter_Control.loader_target_rad = frame->loader_position_rad;
        if(++loader_home.ticks >= SHOOTER_HOME_WAIT_TICKS)
        {
            CAN_read_loader_position();
            loader_home.state = LOADER_HOME_SYNC;
            loader_home.ticks = 0u;
        }
        return;
    }
    if(loader_home.state == LOADER_HOME_SYNC)
    {
        fp32 position; // 电机仍保留的完整位置坐标，rad
        uint8_t ready; // 本次完整位置和普通反馈已同时更新

        /*使用同一时刻的查询结果和最新普通反馈，不使用本周期早先的旧快照*/
        taskENTER_CRITICAL();
        ready = (uint8_t)(Shooter_Control.loader_motor->init_flag == 0u &&
                          CAN_get_loader_position(&position));
        if(ready)
        {
            Shooter_Control.loader_position_rad = position;
            Shooter_Control.loader_target_rad = position;
            loader_last_raw_rad = Shooter_Control.loader_motor->DM_ecd;
            loader_last_pos_tick = HAL_GetTick();
            loader_position_valid = 1u;
        }
        taskEXIT_CRITICAL();
        if(!ready)
        {
            if(++loader_home.ticks >= SHOOTER_ENABLE_WAIT_TICKS)
                shooter_home_fail();
            else if(loader_home.ticks % (SHOOTER_ENABLE_WAIT_TICKS / 3u) == 0u)
                CAN_retry_loader_position(); // 沿用300 ms窗口，每100 ms重发一次
            return;
        }
        loader_home.disable_pending = 0u;
        if(Shooter_Control.fault == 4u)
            Shooter_Control.fault = 0u;
        loader_home.state = LOADER_HOME_START;
        loader_home.ticks = 0u;
        return;
    }
    if(!loader_home.enabled)
        return;
    if(frame->loader_online == 0u || frame->loader.ERR != 1u)
    {
        if(frame->loader.ERR >= 8u || ++loader_home.enable_ticks >= SHOOTER_ENABLE_WAIT_TICKS)
            shooter_home_fail();
        return;
    }
    loader_home.enable_ticks = 0u;
    if(!isfinite(frame->loader_position_rad) || !isfinite(frame->loader.DM_ecd) ||
       !isfinite(frame->loader.DM_speed_rad_s))
    {
        shooter_home_fail();
        return;
    }
    switch(loader_home.state)
    {
    case LOADER_HOME_START:
        loader_home.start_rad = frame->loader_position_rad;
        loader_home.target_rad = roundf(frame->loader_position_rad / SHOOTER_LOADER_SLOT_RAD) *
            SHOOTER_LOADER_SLOT_RAD; // 就近回到齿位，最多半齿，不指定固定转向
        loader_home.ticks = 0u;
        loader_home.settle = 0u;
        loader_home.state = LOADER_HOME_MOVE;
        Shooter_Control.loader_home_active = 1u;
        /* fall through */
    case LOADER_HOME_MOVE:
        Shooter_Control.loader_target_rad = loader_home.target_rad;
        Shooter_Control.loader_velocity_rad_s = SHOOTER_HOME_SPEED_RAD_S;
        if(fabsf(frame->loader_position_rad - loader_home.start_rad) > SHOOTER_HOME_TRAVEL_RAD ||
           ++loader_home.ticks >= SHOOTER_HOME_TIMEOUT_TICKS)
        {
            shooter_home_fail();
            return;
        }
        if(fabsf(frame->loader_position_rad - loader_home.target_rad) <= SHOOTER_HOME_TOL_RAD &&
           fabsf(frame->loader.DM_speed_rad_s) <= SHOOTER_HOME_STOP_RAD_S)
        {
            if(++loader_home.settle >= SHOOTER_HOME_CONFIRM_TICKS)
            {
                loader_home.ticks = 0u;
                loader_home.state = LOADER_HOME_HOLD;
            }
        }
        else
            loader_home.settle = 0u;
        break;
    case LOADER_HOME_HOLD:
        Shooter_Control.loader_target_rad = loader_home.target_rad;
        Shooter_Control.loader_velocity_rad_s = SHOOTER_HOME_SPEED_RAD_S;
        if(++loader_home.ticks >= SHOOTER_HOME_HOLD_TICKS)
        {
            loader_home.state = LOADER_HOME_RUN;
            Shooter_Control.loader_home_active = 0u;
            Shooter_Control.loader_home_done = 1u;
            Shooter_Control.loader_velocity_rad_s = 0.0f;
            loader_home.rehome = 0u;
        }
        break;
    default:
        break;
    }
}

/* 根据遥控、掉线故障、热量和自瞄状态计算发射许可。 */
static void shooter_update_permission(shooter_frame_t *frame)
{
    const Main_Control_t *control = &frame->control; // 本周期主控请求快照
    /* 台架模式只需要拨弹电机在线；正常模式仍要求三个发射电机都在线。 */
    const uint8_t motion_online = (shooter_test != 0u) ? frame->loader_online : frame->online;

    if(motion_online == 0u && control->Control_type == Control_Mode && control->Shoot_mode != Shoot_Stop &&
       Shooter_Control.fault != 4u)
    {
        Shooter_Control.fault = 3u;
    }
    else if(Shooter_Control.fault == 3u && motion_online != 0u)
    {
        /* 反馈恢复后立即清除掉线锁存，保证使能与反馈不再互相等待。 */
        Shooter_Control.fault = 0u;
    }
    frame->fric_control =
        (uint8_t)(control->Control_type == Control_Mode && MainControl_IsOnline() && frame->fric_online);
    if(BTB_RefereeIsValid() && BTB_Message.HP_state == 0u)
        frame->fric_control = 0u;
    if(shooter_test != 0u)
    {
        /* 台架模式不因摩擦轮反馈抖动中断连发。 */
        frame->enabled = (uint8_t)(control->Control_type == Control_Mode && MainControl_IsOnline() &&
                                  frame->loader_online != 0u && control->Shoot_mode != Shoot_Stop &&
                                  Shooter_Control.fault != 3u);
    }
    else
    {
        frame->enabled = (uint8_t)(frame->fric_control != 0u && frame->online != 0u &&
                                  control->Shoot_mode != Shoot_Stop && Shooter_Control.fault != 3u);
    }
    if(BTB_RefereeIsValid() && BTB_Message.HP_state == 0u)
        frame->enabled = 0u;
    frame->heat_can_fire = shooter_heat_can_fire();
    frame->auto_permitted = (uint8_t)(control->Gimbal_mode != Gimbal_AI ||
                                      BTB_Message.AI_Fire_Control == 0u || Gimbal_AutoFireReady());
    frame->fric_target = frame->fric_control && control->Shoot_mode != Shoot_Stop ? Shooter_Control.fric_target_rpm : 0.0f;
}

/*更新摩擦轮瞬时达速状态，供反馈显示使用*/
static void shooter_check_ready(shooter_frame_t *frame)
{
    int16_t threshold = (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm); // 摩擦轮达速判定阈值（rpm）
    frame->one_fric_ready =
        (uint8_t)(abs(frame->right.speed_rpm) >= threshold && abs(frame->left.speed_rpm) >= threshold);
    Shooter_Control.fric_ready = (uint8_t)(frame->fric_target > 0.0f && frame->one_fric_ready != 0u);
}

/* 停止发射动作；明确停机后才清除掉线故障。 */
static void shooter_stop(const shooter_frame_t *frame)
{
    /*只在停止边沿锁定一次位置，空闲时不追随反馈噪声改写目标*/
    if(shooter_state.moving)
        Shooter_Control.loader_target_rad = frame->loader_position_rad;
    shooter_cancel_motion(frame->control.single_shot_seq);
    if(frame->control.Shoot_mode == Shoot_Stop || frame->control.Control_type == Security_Mode)
    {
        if(Shooter_Control.fault != 4u)
            Shooter_Control.fault = 0u;
    }
    if(frame->fric_target == 0.0f)
    {
        PID_clear(&Shooter_Control.right_fric_pid);
        PID_clear(&Shooter_Control.left_fric_pid);
    }
}

/*短拨次数累计为整齿目标，连发及松手补齿沿用原逻辑*/
static void shooter_accept_request(const shooter_frame_t *frame)
{
    const Main_Control_t *control = &frame->control; // 本周期主控请求
    uint32_t one_count = control->single_shot_seq - shooter_state.sequence; // 本次快照中新增加的短拨次数
    const uint8_t keep_end = (uint8_t)(control->Shoot_mode == Shoot_Fric_On &&
        shooter_state.last_mode == Shoot_Keep); // 连发松手，补完当前齿

    if(one_count == 0u && control->Shoot_mode == Shoot_One && shooter_state.last_mode != Shoot_One)
        one_count = 1u;
    shooter_state.sequence = control->single_shot_seq;
    shooter_state.last_mode = control->Shoot_mode;
    if(shooter_state.wait_trigger)
    {
        if(one_count == 0u)
            return;
        shooter_state.wait_trigger = 0u;
    }
    if(control->Shoot_mode == Shoot_Keep)
    {
        shooter_state.one_active = 0u;
        shooter_state.keep_finish = 0u;
        shooter_state.one_ready_seen = 0u;
        shooter_state.one_drop_seen = 0u;
        shooter_state.one_search = 0u;
    }
    else if(one_count != 0u && shooter_state.one_active)
    {
        shooter_state.keep_finish = 0u;
        shooter_state.one_target_rad +=
            (fp32)SHOOTER_LOADER_DIRECTION * SHOOTER_LOADER_SLOT_RAD * (fp32)one_count;
        shooter_state.one_left += one_count;
    }
    else if(one_count != 0u || keep_end)
    {
        const fp32 origin = shooter_state.moving ? frame->loader_position_rad :
            Shooter_Control.loader_target_rad; // 静止时从上一目标累加，运动切入时从反馈起步

        shooter_state.keep_finish = (uint8_t)(one_count == 0u && keep_end);
        shooter_state.one_ready_seen = 0u;
        shooter_state.one_drop_seen = 0u;
        shooter_state.one_search = 0u;
        shooter_state.one_target_rad = one_count != 0u ?
            origin + (fp32)SHOOTER_LOADER_DIRECTION * SHOOTER_LOADER_SLOT_RAD * (fp32)one_count :
            shooter_next_tooth(frame->loader_position_rad, SHOOTER_LOADER_DIRECTION);
        shooter_state.one_active = (uint8_t)(shooter_state.keep_finish ||
            fabsf(shooter_state.one_target_rad - frame->loader_position_rad) > SHOOTER_ONE_TOL_RAD);
        shooter_state.one_left = one_count != 0u ? one_count : 1u;
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_grace_ticks = 0u;
        shooter_state.reverse_ticks = 0u;
        shooter_state.motion_valid = 0u;
        shooter_state.jam_position = frame->loader_position_rad;
    }
}

/* 结束单发动作，按需补计热量并复位拨弹状态。 */
static void shooter_finish_single(uint8_t shot_detected)
{
    if(shot_detected && shooter_state.one_left != 0u)
    {
        Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET * (fp32)shooter_state.one_left;
        shooter_record_shot();
    }
    shooter_cancel_motion(shooter_state.sequence);
    Shooter_Control.loader_target_rad = shooter_state.one_target_rad;
}

/*单发一齿未掉速则半速连续空转，掉速后补完当前齿，连发补齿到位停稳结束*/
static void shooter_update_single(const shooter_frame_t *frame)
{
    if(!shooter_state.one_active || shooter_state.reverse_ticks != 0u)
        return;
    if(!shooter_state.keep_finish && frame->fric_online && frame->fric_target > 0.0f)
    {
        if(abs(frame->right.speed_rpm) >= SHOOTER_DROP_DETECT_RPM &&
           abs(frame->left.speed_rpm) >= SHOOTER_DROP_DETECT_RPM)
            shooter_state.one_ready_seen = 1u;
        else if(shooter_state.one_ready_seen)
        {
            shooter_state.one_drop_seen = 1u;
            if(shooter_state.one_search)
            {
                fp32 goal = shooter_next_tooth(frame->loader_position_rad, SHOOTER_LOADER_DIRECTION); // 掉速时前方齿位，rad

                if((goal - shooter_state.one_target_rad) * (fp32)SHOOTER_LOADER_DIRECTION > 0.0f)
                    shooter_state.one_target_rad = goal;
                shooter_state.one_search = 0u;
                shooter_state.one_left = 1u;
                shooter_state.motion_valid = 0u;
            }
        }
    }
    if(shooter_state.one_search)
        return;
    if(fabsf(shooter_state.one_target_rad - frame->loader_position_rad) <= SHOOTER_ONE_TOL_RAD &&
       (!shooter_state.keep_finish || fabsf(frame->loader.DM_speed_rad_s) <= SHOOTER_HOME_STOP_RAD_S))
    {
        if(!shooter_state.keep_finish && !shooter_state.one_drop_seen)
        {
            shooter_state.one_search = 1u;
            shooter_state.motion_valid = 0u;
            shooter_state.jam_ticks = 0u;
            shooter_state.jam_grace_ticks = 0u;
            shooter_state.jam_position = frame->loader_position_rad;
            return;
        }
        shooter_finish_single(1u);
    }
}

/* 按退让、单发、连发优先级选择拨弹目标速度，输出轴 rad/s。 */
static fp32 shooter_loader_velocity(ShootMode_e mode)
{
    if(mode != Shoot_Keep && !shooter_state.one_active)
    {
        shooter_state.reverse_ticks = 0u;
        return 0.0f;
    }
    if(shooter_state.reverse_ticks != 0u)
        return SHOOTER_LOADER_REVERSE_RAD_S * (fp32)SHOOTER_LOADER_DIRECTION;
    if(shooter_state.one_search)
        return SHOOTER_LOADER_KEEP_RAD_S * 0.5f * (fp32)SHOOTER_LOADER_DIRECTION;
    if(shooter_state.one_active)
        return SHOOTER_LOADER_ONE_RAD_S * (fp32)SHOOTER_LOADER_DIRECTION;
    return Shooter_Control.heat_limited_loader_rad_s * (fp32)SHOOTER_LOADER_DIRECTION;
}

/*普通单发发固定终点；空转、连发及退让按起点加速度乘时间连续推进*/
static void shooter_loader_motion(const shooter_frame_t *frame, fp32 velocity_rad_s)
{
    const uint32_t now = HAL_GetTick(); // 本周期位置积分时刻，ms

    Shooter_Control.loader_velocity_rad_s = velocity_rad_s;
    if(velocity_rad_s == 0.0f)
    {
        if(shooter_state.moving)
            Shooter_Control.loader_target_rad = frame->loader_position_rad;
        shooter_state.moving = 0u;
        shooter_state.motion_valid = 0u;
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_grace_ticks = 0u;
        return;
    }
    shooter_state.moving = 1u;
    if(shooter_state.one_active && !shooter_state.one_search && shooter_state.reverse_ticks == 0u)
    {
        Shooter_Control.loader_target_rad = shooter_state.one_target_rad;
        shooter_state.motion_valid = 0u;
        return;
    }
    if(!shooter_state.motion_valid)
    {
        shooter_state.motion_anchor_rad = frame->loader_position_rad;
        shooter_state.motion_tick = now;
        shooter_state.motion_velocity = velocity_rad_s;
        shooter_state.motion_valid = 1u;
    }
    else if(velocity_rad_s != shooter_state.motion_velocity)
    {
        /*热量限制改变速度时，从上一目标衔接，避免整段历史被新速度重算*/
        shooter_state.motion_anchor_rad = Shooter_Control.loader_target_rad;
        shooter_state.motion_tick = now;
        shooter_state.motion_velocity = velocity_rad_s;
    }
    Shooter_Control.loader_target_rad = shooter_state.motion_anchor_rad +
        velocity_rad_s * (fp32)(now - shooter_state.motion_tick) * 0.001f;
}

/*卡弹沿用200 ms宽限和500 ms退让；单发看位置进展，连发保留低速判定*/
static void shooter_update_jam(shooter_frame_t *frame)
{
    if(shooter_state.reverse_ticks != 0u)
    {
        if(--shooter_state.reverse_ticks == 0u)
        {
            shooter_state.motion_valid = 0u;
            shooter_state.jam_grace_ticks = 0u;
            shooter_state.jam_ticks = 0u;
            shooter_state.jam_position = frame->loader_position_rad;
        }
        return;
    }
    if(Shooter_Control.loader_velocity_rad_s * (fp32)SHOOTER_LOADER_DIRECTION <= 0.0f)
        return;
    /*单发到位确认期间不计卡弹，避免已经到齿位却再退让五齿*/
    if(shooter_state.one_active && !shooter_state.one_search &&
       fabsf(shooter_state.one_target_rad - frame->loader_position_rad) <= SHOOTER_ONE_TOL_RAD)
    {
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_position = frame->loader_position_rad;
        return;
    }
    if(shooter_state.jam_grace_ticks < SHOOTER_JAM_GRACE_TICKS)
    {
        shooter_state.jam_grace_ticks++;
        return;
    }
    /*单发看实际位置是否前进；0.005rad取原到位容差的十分之一，不新增标定量*/
    if(shooter_state.one_active ?
       fabsf(frame->loader_position_rad - shooter_state.jam_position) >= SHOOTER_HOME_TOL_RAD * 0.1f :
       fabsf(frame->loader.DM_speed_rad_s) >= SHOOTER_JAM_SPEED_RAD_S)
    {
        shooter_state.jam_ticks = 0u;
        shooter_state.jam_position = frame->loader_position_rad;
        return;
    }
    if(++shooter_state.jam_ticks >= SHOOTER_JAM_CONFIRM_TICKS)
    {
        shooter_state.reverse_ticks = SHOOTER_REVERSE_TICKS;
        shooter_state.jam_ticks = 0u;
        shooter_state.motion_valid = 0u;
    }
}

/* 根据当前许可推进拨弹请求和卡弹状态。 */
static void shooter_update_loader(shooter_frame_t *frame)
{
    if(frame->loader.ERR >= 8u || !isfinite(frame->loader.DM_ecd) ||
       !isfinite(frame->loader.DM_speed_rad_s))
        shooter_home_fail();
    if(!frame->enabled || !frame->heat_can_fire || !frame->auto_permitted || Shooter_Control.fault != 0u)
    {
        shooter_stop(frame);
        shooter_state.last_mode = frame->control.Shoot_mode;
        return;
    }
    shooter_accept_request(frame);
    if(shooter_state.wait_trigger)
    {
        shooter_loader_motion(frame, 0.0f);
        return;
    }
    shooter_update_single(frame);
    shooter_loader_motion(frame, shooter_loader_velocity(frame->control.Shoot_mode));
    shooter_update_jam(frame);
}

/*计算摩擦轮限幅电流，退出发射档后以零转速闭环制动*/
static void shooter_calc_current(const shooter_frame_t *frame)
{
    Shooter_Control.right_current = frame->fric_control ? PID_calc(&Shooter_Control.right_fric_pid,
                                                              frame->right.speed_rpm, -frame->fric_target)
                                                   : 0.0f;
    Shooter_Control.left_current =
        frame->fric_control ? PID_calc(&Shooter_Control.left_fric_pid, frame->left.speed_rpm, frame->fric_target)
                       : 0.0f;
}

/* 更新发射状态并发送摩擦轮电流和拨弹位置速度指令。 */
static void shooter_send_output(const shooter_frame_t *frame)
{
    Shooter_Control.loader_busy =
        shooter_state.one_active || shooter_state.reverse_ticks > 0u;
    BTB_Message.fric_state = frame->fric_target > 0.0f;
    BTB_Message.Fire_Control =
        loader_home.state == LOADER_HOME_RUN &&
        Shooter_Control.loader_velocity_rad_s * (fp32)SHOOTER_LOADER_DIRECTION > 0.0f;
    /*正常停发时发送制动电流，安全档或反馈失效时直接清零*/
    if(frame->fric_control == 0u)
        CAN_cmd_friction(&hfdcan2, 0, 0);
    else
        CAN_cmd_friction(&hfdcan2, (int16_t)Shooter_Control.right_current, (int16_t)Shooter_Control.left_current);

    if(frame->control.Control_type != Control_Mode ||
       (frame->control.Shoot_mode == Shoot_Stop && !loader_home.rehome) || !MainControl_IsOnline() ||
       (BTB_RefereeIsValid() && BTB_Message.HP_state == 0u))
    {
        if(loader_home.enabled || loader_home.enable_pending || loader_home.disable_pending ||
           (frame->loader_online && frame->loader.ERR == 1u))
            shooter_request_disable();
        return;
    }
    if(loader_home.state == LOADER_HOME_FAIL &&
       (loader_home.disable_pending || (frame->loader_online && frame->loader.ERR == 1u)))
        shooter_request_disable();
    if(loader_home.state == LOADER_HOME_WAIT || loader_home.state == LOADER_HOME_SYNC ||
       loader_home.state == LOADER_HOME_START ||
       loader_home.state == LOADER_HOME_FAIL || !loader_home.enabled)
        return;
    if(!frame->loader_online)
    {
        shooter_request_disable();
        return;
    }
    CAN_cmd_dm_pos_speed(&hfdcan1, CAN1_DM_LOADER_TX_ID, Shooter_Control.loader_target_rad,
                         fabsf(Shooter_Control.loader_velocity_rad_s));
}
