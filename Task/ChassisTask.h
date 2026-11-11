#ifndef __CHASSISTASK_H__
#define __CHASSISTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

typedef struct
{
    motor_measure_t *yaw_motor; /* Yaw 电机反馈，任务初始化时绑定。 */
    pid_type_def follow_pid; /* 由云台相对中位偏差计算底盘旋转指令的 PID。 */
    fp32 vx_set; /* 底盘坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。 */
    fp32 vy_set; /* 底盘坐标系 Y 轴平移指令，车头前方为正，单位沿用板间协议。 */
    fp32 vz_set; /* 底盘旋转指令，单位沿用板间协议。 */
    fp32 yaw_error_ecd; /* Yaw 相对当前跟随中位的偏差，单位为等效编码器计数。 */
    fp32 yaw_relative_ecd; /* Yaw 相对车头前向的角度，单位为等效编码器计数。 */
} Chassis_Control_t;

extern Chassis_Control_t Chassis_Control; /* 底盘任务的共享反馈和运动指令。 */

/* 每 4 ms 调度一次底盘控制。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void Chassis_Task(void *argument);

#endif /* __CHASSISTASK_H__ */
