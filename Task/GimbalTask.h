#ifndef __GIMBALTASK_H__
#define __GIMBALTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

typedef struct {
    uint8_t ready; /*标定是否完成；为0时禁止两轴正常输出*/
    fp32 yaw_forward_rad; /*枪口朝底盘正前方时的Yaw电机反馈，rad*/
    fp32 pitch_level_rad; /*枪口水平时的Pitch电机反馈，rad*/
    fp32 pitch_min_deg; /*Pitch机械下限，度*/
    fp32 pitch_max_deg; /*Pitch机械上限，度*/
    fp32 pitch_encoder_sign; /*Pitch编码器到机械角的正反系数，取1或-1*/
    fp32 imu_pitch_sign; /*IMU Pitch角到控制坐标系的正反系数*/
    fp32 imu_pitch_zero_deg; /*枪口水平时的IMU Pitch角，度*/
} Gimbal_Calibration_t;

typedef struct {
    motor_measure_t *yaw_motor; /*Yaw电机反馈对象*/
    motor_measure_t *pitch_motor; /*Pitch电机反馈对象*/
    motor_measure_t *fold_motor; /*折叠电机反馈对象*/
    pid_type_def yaw_angle_pid; /*Yaw手动角度环*/
    pid_type_def yaw_speed_pid; /*Yaw手动速度环*/
    pid_type_def yaw_ai_angle_pid; /*Yaw自瞄角度环*/
    pid_type_def yaw_ai_speed_pid; /*Yaw自瞄速度环*/
    pid_type_def pitch_ai_angle_pid; /*Pitch自瞄角度环*/
    pid_type_def pitch_ai_speed_pid; /*Pitch自瞄速度环*/
    pid_type_def pitch_angle_pid; /*Pitch手动角度环*/
    pid_type_def pitch_speed_pid; /*Pitch手动速度环*/
    pid_type_def fold_angle_pid; /*预留的折叠位置环*/
    pid_type_def fold_speed_pid; /*预留的折叠速度环*/
    fp32 yaw_set; /*IMU坐标系Yaw目标角，度*/
    fp32 pitch_set; /*IMU坐标系Pitch目标角，度*/
    fp32 yaw_angle_error; /*限幅后Yaw控制误差，度*/
    fp32 pitch_angle_error; /*限幅后Pitch控制误差，度*/
    fp32 aim_yaw_error; /*机械限幅前Yaw自瞄误差，度*/
    fp32 aim_pitch_error; /*机械限幅前Pitch自瞄误差，度*/
    fp32 pitch_motor_set; /*DM电机输出轴目标角，rad*/
    fp32 fold_motor_set; /*折叠电机MIT目标位置，rad*/
    uint8_t fold_active; /*折叠电机已使能并完成等待*/
    uint8_t fold_pose; /*折叠目标姿态：0未选择、1伸展、2折叠；供视觉对接读取*/
    uint8_t fold_ready; /*所选折叠姿态连续到位，1表示可使用该姿态的标定*/
    fp32 yaw_voltage; /*GM6020的电压指令，范围±25000*/
    uint8_t active; /*两轴是否已使能且完成恢复等待*/
    uint8_t ai_active; /*本周期是否处于有效自瞄控制*/
    uint8_t aim_target_reachable; /*原始自瞄Pitch目标是否位于机械限位内*/
    uint32_t vision_seq; /*本周期控制采用的视觉帧序号*/
} Gimbal_Control_t;

extern Gimbal_Control_t Gimbal_Control; /*云台电机、PID、目标和本周期运行状态*/
extern volatile Gimbal_Calibration_t Gimbal_Calibration; /*可在线调试和采点更新的机械标定参数*/
/*安全模式标定命令：1采水平位，2采下限，3采上限，4应用，5清除*/
extern volatile uint8_t Gimbal_calibration_command; /*调试器提交的采点或应用标定命令，1至5*/
extern volatile uint8_t Gimbal_calibration_result; /*1成功，2掉线，3非安全模式，4顺序错误，5范围错误*/

extern volatile fp32 YAW_ANGLE_PID[5]; /*Yaw手动角度环，参数依次为Kp、Ki、Kd、输出和积分限幅*/
extern volatile fp32 YAW_SPEED_PID[5]; /*Yaw手动速度环，输出GM6020电压指令*/
extern volatile fp32 PITCH_ANGLE_PID[5]; /*Pitch力矩模式手动角度环，输出为度/s*/
extern volatile fp32 PITCH_SPEED_PID[5]; /*Pitch力矩模式手动速度环，输出经力矩限幅*/

extern volatile fp32 YAW_AI_ANGLE_PID[5]; /*Yaw自瞄角度环，输出为度/s*/
extern volatile fp32 YAW_AI_SPEED_PID[5]; /*Yaw自瞄速度环，输出GM6020电压指令*/
extern volatile fp32 PITCH_AI_ANGLE_PID[5]; /*Pitch力矩模式自瞄角度环，输出为度/s*/
extern volatile fp32 PITCH_AI_SPEED_PID[5]; /*Pitch力矩模式自瞄速度环，输出经力矩限幅*/

extern volatile fp32 PITCH_MIT_PARAM[3]; /*Pitch的MIT刚度kp、阻尼kd、视觉力矩前馈倍率*/
extern volatile fp32 PITCH_MIT_ANGLE_PID[5]; /*Pitch MIT位置模式的手动外环，输出为rad偏移*/
extern volatile fp32 PITCH_MIT_AI_ANGLE_PID[5]; /*Pitch MIT位置模式的自瞄外环，输出为rad偏移*/

extern volatile uint8_t Gimbal_turnaround_active;   /*掉头或左转动作是否正在执行*/
extern volatile uint8_t Gimbal_reverse_flag; /*Yaw是否处于180度反向状态，供底盘跟随使用*/
extern volatile uint8_t Gimbal_left_90_active; /*Yaw是否处于左转90度状态，供底盘跟随使用*/

/*每2ms调度云台任务；argument为任务创建参数，当前未使用*/
void GimbalTask(void *argument);
/*执行一次云台控制，调用前先完成初始化*/
void Gimbal_Step(void);
/*提交左转90度或回正请求*/
void Gimbal_RequestLeft90Toggle(void);
/*初始化电机、PID和云台动作状态*/
void Gimbal_Init(void);
/*检测E按下沿并切换两个折叠预设姿态*/
void Pitch_Fold_cal(void);
/*限位和限速后发送折叠目标位置*/
void Fold_control(void);
/*检查实际瞄准状态是否允许自动开火*/
uint8_t Gimbal_AutoFireReady(void);
/*检查云台标定是否有效*/
uint8_t Gimbal_IsCalibrated(void);
/*读取Yaw正前方标定角，rad*/
fp32 Gimbal_GetYawForwardRad(void);

#endif /* __GIMBALTASK_H__ */
