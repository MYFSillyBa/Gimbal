#ifndef __SHOOTTASK_H__
#define __SHOOTTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"
#define SHOOTER_CONTROL_IMPLEMENTED 1

/* 2 ms 控制周期下的计时次数及拨弹机构整数参数。 */
enum
{
    SHOOTER_SPEED_HISTORY_LEN = 50u,         // 射击历史记录容量
    SHOOTER_SPEED_FEEDBACK_DELAY_MS = 500u,  // 预计弹速反馈延时（ms）
    SHOOTER_SPEED_FEEDBACK_WINDOW_MS = 200u, // 反馈时间匹配容差（ms）
    SHOOTER_LOADER_SLOT_COUNT = 12u,
    SHOOTER_ONE_MIN_TICKS = 5u,       // 单发最少执行次数（每次 2 ms）
    SHOOTER_ONE_TIMEOUT_TICKS = 250u, // 单发超时次数（每次 2 ms）
    SHOOTER_LOADER_DIRECTION = 1,
    SHOOTER_FRIC_READY_TICKS = 10u, /* 两侧方向正确且连续达速 20 ms。 */
    SHOOTER_MAX_JAM_RETRIES = 3u,
};

/* 摩擦轮 M3508 已拆减速箱，下列转速均为电机轴 rpm。 */
static const fp32 SHOOTER_FRIC_RPM = 6500.0f;              // 摩擦轮转速（rpm）
static const fp32 SHOOTER_FRIC_RPM_MIN = 5900.0f;          // 摩擦轮目标转速下限（rpm）
static const fp32 SHOOTER_FRIC_RPM_MAX = 6650.0f;          // 摩擦轮目标转速上限（rpm）
static const fp32 SHOOTER_TARGET_BULLET_SPEED_MPS = 23.0f; // 目标弹速（m/s）
static const fp32 SHOOTER_SPEED_MODEL_K_INIT =
    (SHOOTER_FRIC_RPM / SHOOTER_TARGET_BULLET_SPEED_MPS);      // 弹速模型斜率初值
static const fp32 SHOOTER_SPEED_MODEL_K_MIN = 250.0f;          // 弹速模型斜率下限
static const fp32 SHOOTER_SPEED_MODEL_K_MAX = 340.0f;          // 弹速模型斜率上限
static const fp32 SHOOTER_SPEED_MODEL_B_MIN = -400.0f;         // 弹速模型转速偏置下限（rpm）
static const fp32 SHOOTER_SPEED_MODEL_B_MAX = 400.0f;          // 弹速模型转速偏置上限（rpm）
static const fp32 SHOOTER_SPEED_MODEL_K_LEARNING_RATE = 0.18f; // 模型斜率学习系数
static const fp32 SHOOTER_SPEED_MODEL_B_LEARNING_RATE = 0.25f; // 模型偏置学习系数
static const fp32 SHOOTER_SPEED_ERROR_DEADBAND_MPS = 0.15f;    // 弹速误差死区（m/s）
/* 拨弹盘 12 槽，M2006 保留 36:1 减速箱；电机轴转速 = 射频 × 60 × 36 / 12。 */
static const fp32 SHOOTER_LOADER_GEAR_RATIO = 36.0f;
static const fp32 SHOOTER_LOADER_RPM_PER_HZ =
    (60.0f * SHOOTER_LOADER_GEAR_RATIO / (fp32)SHOOTER_LOADER_SLOT_COUNT);
static const fp32 SHOOTER_LOADER_RPM = 4800.0f;        // 连发拨弹转速上限（电机轴 rpm）
static const fp32 SHOOTER_LOADER_ONE_RPM = 2000.0f;    // 单发拨弹转速（rpm）
static const fp32 SHOOTER_JAM_SPEED_RPM = 100.0f;      // 堵转判定转速阈值（rpm）
static const fp32 SHOOTER_REVERSE_RPM = -4000.0f;      // 卡弹反转转速（rpm）
static const fp32 SHOOTER_DROP_DETECT_GAIN = 0.99375f; // 摩擦轮达速判定比例
static const fp32 SHOOTER_HEAT_PER_BULLET = 10.0f;     // 每发增加的热量
static const fp32 SHOOTER_HEAT_RESERVED = 23.0f;       // 预留热量余量
static const fp32 SHOOTER_KEEP_MAX_FREQ = 16.0f;       // 连发频率上限（发/s）
static const fp32 SHOOTER_LOADER_COUNTS_PER_SLOT =
    (8192.0f * SHOOTER_LOADER_GEAR_RATIO / (fp32)SHOOTER_LOADER_SLOT_COUNT);

typedef struct
{
    motor_measure_t *loader_motor;     // 拨弹电机反馈
    motor_measure_t *right_fric_motor; // 右摩擦轮电机反馈
    motor_measure_t *left_fric_motor;  // 左摩擦轮电机反馈
    pid_type_def loader_pid;           // 拨弹电机速度环 PID
    pid_type_def right_fric_pid;       // 右摩擦轮速度环 PID
    pid_type_def left_fric_pid;        // 左摩擦轮速度环 PID
    fp32 loader_current;               // 拨弹电机电流指令
    fp32 right_current;                // 右摩擦轮电流指令
    fp32 left_current;                 // 左摩擦轮电流指令
    fp32 heat;                         // 当前估算热量
    fp32 heat_limited_loader_rpm;      // 热量限制后的连发拨弹转速（rpm）
    fp32 fric_target_rpm;              // 弹速模型给出的摩擦轮目标转速（rpm）
    uint8_t loader_busy, fric_ready;
    uint8_t fault; /* 0=正常，2=卡弹次数超限，3=掉线；关闭摩擦轮清除。 */
} Shooter_Control_t;

extern Shooter_Control_t Shooter_Control;

/* 每 2 ms 调度一次发射控制。 */
void Shooter_Task(void *argument);
/* 初始化发射控制及本轮请求、卡弹和热量状态。 */
void Shooter_Init(void);

#endif /* __SHOOTTASK_H__ */
