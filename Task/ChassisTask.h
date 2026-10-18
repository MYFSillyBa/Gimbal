#ifndef __CHASSISTASK_H__
#define __CHASSISTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

static const fp32 CHASSIS_STICK_TO_SPEED = 7.0f;
static const fp32 CHASSIS_PI = 3.1415926535897932f;
static const fp32 CHASSIS_GYRO_VZ = 7000.0f;
static const fp32 CHASSIS_GYRO_VZ_AMPLITUDE = 500.0f;
static const fp32 CHASSIS_GYRO_PHASE_STEP = 0.0251327412f;

static const fp32 CHASSIS_KEY_STEP = 8.0f;
static const fp32 CHASSIS_KEY_MAX = 1142.0f;
static const fp32 CHASSIS_KEY_DECAY = 32.0f;
static const fp32 CHASSIS_YAW_RAD_TO_ECD = (HALF_ECD_RANGE / CHASSIS_PI);

typedef struct
{
    motor_measure_t *yaw_motor;
    pid_type_def follow_pid;
    fp32 vx_set;
    fp32 vy_set;
    fp32 vz_set;
    fp32 yaw_error_ecd;
    fp32 yaw_relative_ecd;
} Chassis_Control_t;

extern Chassis_Control_t Chassis_Control;

/* 每 4 ms 调度一次底盘控制。 */
void Chassis_Task(void *argument);

#endif /* __CHASSISTASK_H__ */
