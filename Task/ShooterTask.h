#ifndef __SHOOTTASK_H__
#define __SHOOTTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

typedef struct
{
    motor_measure_t *loader_motor;     // 拨弹 DM4310 反馈
    motor_measure_t *right_fric_motor; // 右摩擦轮电机反馈
    motor_measure_t *left_fric_motor;  // 左摩擦轮电机反馈
    pid_type_def right_fric_pid;       // 右摩擦轮速度环 PID
    pid_type_def left_fric_pid;        // 左摩擦轮速度环 PID
    fp32 loader_position_rad;          // 拨弹输出轴连续位置，跨圈解卷绕后累加，rad
    fp32 loader_target_rad;            // 位置速度模式的位置目标，rad
    fp32 loader_velocity_rad_s;        // 本周期拨弹目标速度，rad/s
    uint8_t loader_home_done;          // 12 齿位回零完成，1 允许正常拨弹
    uint8_t loader_home_active;        // 回零流程进行中
    fp32 right_current;                // 右摩擦轮电流指令
    fp32 left_current;                 // 左摩擦轮电流指令
    fp32 heat;                         // 当前估算热量
    fp32 heat_limited_loader_rad_s;    // 热量限制后的连发拨弹速度（rad/s，输出轴）
    fp32 fric_target_rpm;              // 弹速模型给出的摩擦轮目标转速（rpm）
    uint8_t loader_busy; // 存在单发待发、执行或卡弹退让动作
    uint8_t fric_ready; // 摩擦轮方向正确且连续达速 20 ms
    uint8_t fault; /* 0=正常，2=卡弹次数超限，3=掉线，4=回零失败；关闭摩擦轮清除。 */
} Shooter_Control_t;

extern Shooter_Control_t Shooter_Control; // 发射机构共享状态与电流输出
extern volatile uint8_t shooter_test; /*台架测试开关：1跳过裁判热量限制，0正常运行*/

/* 每 2 ms 调度一次发射控制。 */
void Shooter_Task(void *argument);
/* 初始化发射控制及本轮请求、卡弹和热量状态。 */
void Shooter_Init(void);
/* 推进一次发射控制，由 2 ms 调度周期调用。 */
void Shooter_Step(void);

#endif /* __SHOOTTASK_H__ */
