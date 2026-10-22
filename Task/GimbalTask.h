#ifndef __GIMBALTASK_H__
#define __GIMBALTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

#define GIMBAL_CONTROL_IMPLEMENTED 1
#define PITCH_MIT_MODE /*沿用参考工程，注释后使用Pitch位置、速度双环力矩控制*/

static const fp32 ROBOT_YAW_MAX_TORQUE = 1.0f; /* Yaw 力矩上限，单位 Nm。 */

typedef struct {
    uint8_t ready;
    fp32 yaw_forward_rad;
    fp32 pitch_level_rad;
    fp32 pitch_min_deg, pitch_max_deg;
    fp32 pitch_encoder_sign;
    fp32 imu_pitch_sign, imu_pitch_zero_deg;
} Gimbal_Calibration_t;

typedef struct {
    motor_measure_t *yaw_motor, *pitch_motor, *fold_motor;
    pid_type_def yaw_angle_pid, yaw_speed_pid;
    pid_type_def yaw_ai_angle_pid, yaw_ai_speed_pid;
    pid_type_def pitch_ai_angle_pid,pitch_ai_speed_pid;
    pid_type_def pitch_angle_pid, pitch_speed_pid;
    pid_type_def fold_angle_pid,fold_speed_pid;
    fp32 yaw_set, pitch_set; /* IMU/world angles, degrees. */
    fp32 yaw_angle_error, pitch_angle_error;
    fp32 aim_yaw_error, aim_pitch_error; /* Original visual target, before mechanical clipping. */
    fp32 pitch_motor_set; /* DM output-shaft radians. */
    fp32 fold_motor_set; /*折叠电机MIT目标位置，rad*/
    uint8_t fold_active; /*折叠电机已使能并完成等待*/
    fp32 yaw_torque; /* Physical MIT torque, never raw DJI current units. */
    uint8_t active, ai_active;
    uint8_t aim_target_reachable;
    uint32_t vision_seq;
} Gimbal_Control_t;

extern Gimbal_Control_t Gimbal_Control;
extern volatile Gimbal_Calibration_t Gimbal_Calibration;
/* Debugger command: 1=level/front, 2=lower stop, 3=upper stop, 4=apply, 5=clear.
 * Commands are accepted only in Security_Mode with fresh feedback. */
extern volatile uint8_t Gimbal_calibration_command;
extern volatile uint8_t Gimbal_calibration_result; /* 1=OK, 2=offline, 3=not safe, 4=order, 5=range. */

extern volatile fp32 YAW_ANGLE_PID[5];
extern volatile fp32 YAW_SPEED_PID[5];
extern volatile fp32 PITCH_ANGLE_PID[5];
extern volatile fp32 PITCH_SPEED_PID[5];

extern volatile fp32 YAW_AI_ANGLE_PID[5];
extern volatile fp32 YAW_AI_SPEED_PID[5];
extern volatile fp32 PITCH_AI_ANGLE_PID[5];
extern volatile fp32 PITCH_AI_SPEED_PID[5];

extern volatile fp32 PITCH_MIT_PARAM[3];
extern volatile fp32 PITCH_MIT_ANGLE_PID[5];
extern volatile fp32 PITCH_MIT_AI_ANGLE_PID[5];

extern volatile uint8_t Gimbal_turnaround_active;  
extern volatile uint8_t Gimbal_reverse_flag;
extern volatile uint8_t Gimbal_left_90_active;

void GimbalTask(void *argument);
void Gimbal_RequestLeft90Toggle(void);
void Gimbal_Init(void);
void Pitch_Fold_cal(void);
void Fold_control(void);
uint8_t Gimbal_AutoFireReady(void);
uint8_t Gimbal_IsCalibrated(void);
fp32 Gimbal_GetYawForwardRad(void);

#endif /* __GIMBALTASK_H__ */
