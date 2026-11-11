#include "GimbalTask.h"
#include "MainControlTask.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/*控制实现标记，供宿主测试启用完整云台用例*/
#define GIMBAL_CONTROL_IMPLEMENTED 1
/*Pitch默认MIT位置控制；注释后使用角度、速度双环力矩控制*/
#define PITCH_MIT_MODE

static const fp32 ROBOT_YAW_MAX_TORQUE = 1.0f; /* Yaw 力矩上限，单位 Nm。 */

typedef enum
{
    mid = 0,   /*保持不变*/
    down = 1,  /*下降*/
    up = 2     /*上升*/
} Pitch_fold_t;  /*折叠云台状态*/

fp32 pitch_fold_length = 0.0f;    /*折叠云台上下高度改变系数*/
Pitch_fold_t pitch_fold_flag = mid; /*当前折叠动作：mid保持、down下降、up上升*/

fp32 fold_lower_limit = 0.0f;  /*折叠最小位置，有符号刻度，1圈8192，需实测*/
fp32 fold_high_limit = 0.0f;   /*折叠最大位置，与下限使用同一坐标，需实测*/
fp32 fold_ecd_scale = 20.0f;   /*每单位长度系数对应的刻度，方向相反时改为负数*/
fp32 fold_speed_limit = 1000.0f; /*目标位置每秒最多变化的刻度*/
volatile fp32 PITCH_FOLD_MIT_PARAM[3] = {5.0f,0.5f,0.0f}; /*MIT的kp、kd、前馈力矩，初调参数*/

static const fp32 fold_ecd_to_rad = 6.28318530718f/8192.0f; /*每圈8192刻度到输出轴rad的换算系数*/
static fp32 fold_start_ecd; /*本次使能时的折叠反馈起点，刻度*/
static fp32 fold_target_ecd; /*限速后的折叠目标，刻度*/
static uint8_t fold_enable_sent; /*折叠电机是否已发送使能*/
static uint8_t fold_last_flag; /*上一周期的QE动作，用于检测松键*/
static uint16_t fold_rearm_ticks; /*折叠恢复使能等待计数，每次2ms*/

fp32 pitch_prefold_limit[2] = {0.0f,0.0f};   /*pitch折叠前上、下限位*/
fp32 pitch_afterfold_limit[2] = {0.0f,0.0f}; /*pitch折叠后上、下限位*/

static const fp32 RAD_TO_DEG = 57.2957795f; /*弧度转角度的换算系数，度/rad*/
enum
{
    REARM_TICKS = 100, /*使能后等待200ms，每次2ms*/
    TURN_TIMEOUT_TICKS = 2500 /*转向动作最长5s，每次2ms*/
};
static const fp32 TURN_DONE_DEG = 5.0f; /*转向动作完成的允许误差，度*/

/* 控制周期和初始输出限制；新车 PID 仍需实测整定。 */
static const fp32 yaw_max_speed_dps = 120.0f; /*Yaw目标角速度上限，度/s*/
static const fp32 pitch_max_speed_dps = 45.0f; /*Pitch目标角速度上限，度/s*/
static const fp32 pitch_max_ff_torque = 1.0f; /*Pitch视觉前馈力矩上限，Nm*/
#ifndef PITCH_MIT_MODE
static const fp32 pitch_max_torque = 1.0f; /*Pitch力矩双环的实际输出限幅，Nm*/
#endif
static const fp32 control_period_s = 0.002f; /*单次云台控制间隔，s*/
static const fp32 imu_yaw_sign = 1.0f; /*IMU Yaw正方向到控制坐标系的正反系数*/
static const fp32 yaw_output_sign = 1.0f; /*Yaw电机力矩输出方向，取1或-1*/

/*PID数组依次为Kp、Ki、Kd、输出限幅、积分限幅；MIT位置环输出rad偏移，力矩双环输出deg/s和Nm*/
volatile fp32 YAW_ANGLE_PID[5] = {4.0f, 0, 0.1f, yaw_max_speed_dps, 0}; /*Yaw手动角度环，参数依次为Kp、Ki、Kd、输出和积分限幅*/
volatile fp32 YAW_SPEED_PID[5] = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f}; /*Yaw手动速度环，输出为Nm*/
volatile fp32 PITCH_ANGLE_PID[5] = {600.0f,0.2f,2.0f,6000.0f,1500.0f}; /*Pitch力矩模式手动角度环，输出为度/s*/
volatile fp32 PITCH_SPEED_PID[5] = {-0.001f,-0.0001f,0.0f,16000.0f,0.0f}; /*Pitch力矩模式手动速度环，输出经力矩限幅*/

volatile fp32 YAW_AI_ANGLE_PID[5] = {4.0f, 0, 0.1f, yaw_max_speed_dps, 0}; /*Yaw自瞄角度环，输出为度/s*/
volatile fp32 YAW_AI_SPEED_PID[5] = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f}; /*Yaw自瞄速度环，输出为Nm*/
volatile fp32 PITCH_AI_ANGLE_PID[5] = {   600.0f,  0.2f,   2.0f,  6000.0f,     1500.0f }; /*Pitch力矩模式自瞄角度环，输出为度/s*/
volatile fp32 PITCH_AI_SPEED_PID[5] = {  -0.001f,  -0.0001f,  0.0f, 16000.0f,     0.0f }; /*Pitch力矩模式自瞄速度环，输出经力矩限幅*/

volatile fp32 PITCH_MIT_PARAM[3] = {20.0f, 0.5f, 0.0f}; /*Pitch的MIT刚度kp、阻尼kd、视觉力矩前馈倍率*/
volatile fp32 PITCH_MIT_ANGLE_PID[5] = {0.006f, 0, 0, 0.03f, 0}; /*Pitch MIT位置模式的手动外环，输出为rad偏移*/
volatile fp32 PITCH_MIT_AI_ANGLE_PID[5] = {0.006f, 0, 0, 0.03f, 0}; /*Pitch MIT位置模式的自瞄外环，输出为rad偏移*/

volatile fp32 PITCH_FOLD_ANGLE_PID[5] = {0.0f,0.0f,0.0f,0.0f,0.0f}; /*折叠位置环预留参数，当前折叠由电机MIT位置环控制*/
volatile fp32 PITCH_FOLD_SPEED_PID[5] = {0.0f,0.0f,0.0f,0.0f,0.0f}; /*折叠速度环预留参数，当前折叠由电机MIT位置环控制*/

volatile uint8_t Gimbal_turnaround_active; /*掉头或左转动作是否正在执行*/
volatile uint8_t Gimbal_reverse_flag; /*Yaw是否处于180度反向状态，供底盘跟随使用*/
volatile uint8_t Gimbal_left_90_active; /*Yaw是否处于左转90度状态，供底盘跟随使用*/
volatile uint8_t Gimbal_calibration_command; /*调试器提交的采点或应用标定命令，1至5*/
volatile uint8_t Gimbal_calibration_result; /*标定结果：1成功、2掉线、3模式错误、4顺序错误、5范围错误*/
/* 新车未标定；采点成功后把实测值填回这里，最后将 ready 改为 1。 */
volatile Gimbal_Calibration_t Gimbal_Calibration = {
    .ready = 0u,
    .yaw_forward_rad = 0.0f, /*枪口朝左上全向轮（驱动ID1）时的Yaw反馈，待上车实测*/
    .pitch_level_rad = 0.0f,
    .pitch_min_deg = -10.0f,
    .pitch_max_deg = 10.0f,
    .pitch_encoder_sign = 1.0f,
    .imu_pitch_sign = 1.0f,
    .imu_pitch_zero_deg = 0.0f,
};
Gimbal_Control_t Gimbal_Control; /*云台电机、PID、目标和本周期运行状态*/

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan3;
static uint8_t enable_sent; /*Yaw和Pitch是否已发送使能*/
static uint8_t previous_ai; /*上一周期是否自瞄，用于切换时同步目标*/
static uint8_t service_divider; /*姿态发送分频计数，5个周期发送一次*/
static uint16_t rearm_ticks; /*两轴恢复使能等待计数，每次2ms*/
static uint16_t turn_ticks; /*掉头或左转动作已执行的周期数*/
static fp32 turn_remaining; /*转向动作还未推进到目标的角度，度*/
static volatile uint8_t left90_request; /*待处理的左转90度或回正请求*/
static struct
{
    uint8_t mask; /*已采点位图：bit0水平、bit1下限、bit2上限*/
    fp32 level; /*Pitch水平位置的电机反馈，rad*/
    fp32 lower; /*Pitch下限位置的电机反馈，rad*/
    fp32 upper; /*Pitch上限位置的电机反馈，rad*/
    fp32 level_imu; /*水平采点时的IMU Pitch角，度*/
    fp32 lower_imu; /*下限采点时的IMU Pitch角，度*/
    fp32 upper_imu; /*上限采点时的IMU Pitch角，度*/
} calibration_capture; /*安全模式下采集的三点原始标定数据*/
static const fp32 yaw_ff[6] = {0.1f, 1, yaw_max_speed_dps, 0, 1, 0}; /*Yaw视觉前馈的滤波、倍率、限幅及力矩参数*/
static const fp32 pitch_ff[6] = {0.1f, 1, pitch_max_speed_dps / RAD_TO_DEG, 0, 1, 0}; /*Pitch视觉前馈的滤波、倍率、限幅及力矩参数*/

typedef struct
{
    motor_measure_t yaw; /*本周期Yaw电机反馈快照*/
    motor_measure_t pitch; /*本周期Pitch电机反馈快照*/
    IMU_Data_t imu; /*本周期IMU反馈快照*/
    PC_Data_t vision; /*本周期视觉目标和开火状态快照*/
    Gimbal_Calibration_t calibration; /*本周期标定快照*/
    fp32 yaw_feedback; /*换算到控制坐标系的IMU Yaw角，度*/
    fp32 pitch_feedback; /*去除水平偏置后的IMU Pitch角，度*/
    fp32 mechanical_pitch; /*Pitch相对机械水平位的角度，度*/
    uint8_t ai; /*本周期是否使用有效自瞄目标*/
    fp32 pitch_position; /*准备发送的Pitch输出轴位置，rad*/
    fp32 pitch_velocity; /*准备发送的Pitch输出轴速度，rad/s*/
    fp32 pitch_torque; /*准备发送的Pitch输出轴力矩，Nm*/
} Gimbal_Data_t;

/********************************函数声明********************************/
static void fold_key_read(void);
static uint8_t fold_can_run(const motor_measure_t *motor);
static void fold_stop(void);
static void fold_reset(void);
static fp32 limit(fp32 value, fp32 minimum, fp32 maximum);
static fp32 angle_wrap(fp32 value);
static fp32 rad_wrap(fp32 value);
static void pid_update(pid_type_def *pid, const volatile fp32 values[5]);
static void pid_init(pid_type_def *pid, const volatile fp32 values[5]);
static void gimbal_pid_clear(void);
static uint8_t calibration_check(const Gimbal_Calibration_t *calibration);
static void gimbal_calibrate(const motor_measure_t *yaw, const motor_measure_t *pitch,
                                const IMU_Data_t *imu);
static void gimbal_target_reset(fp32 yaw, fp32 pitch);
static void gimbal_read(Gimbal_Data_t *frame);
static void gimbal_send_pose(void);
static uint8_t gimbal_can_run(const Gimbal_Data_t *frame);
static void gimbal_stop(const Gimbal_Data_t *frame);
static uint8_t gimbal_rearm(const Gimbal_Data_t *frame);
static void gimbal_aim_mode(Gimbal_Data_t *frame);
static void gimbal_target_cal(const Gimbal_Data_t *frame);
static uint8_t gimbal_turn_cal(const Gimbal_Data_t *frame);
static void gimbal_target_limit(Gimbal_Data_t *frame);
static void gimbal_pid_update(void);
static PC_Feedforward_t gimbal_feedforward(const Gimbal_Data_t *frame);
static void yaw_pid_cal(const Gimbal_Data_t *frame, const PC_Feedforward_t *ff);
static void pitch_pid_cal(Gimbal_Data_t *frame, const PC_Feedforward_t *ff);
static void gimbal_send(const Gimbal_Data_t *frame);
static fp32 pitch_limit(fp32 value,const Gimbal_Data_t *frame);

/********************************任务入口********************************/
/*每2ms调度一次云台控制参数：argument为任务创建参数，当前未使用。*/
void GimbalTask(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL); /*任务控制周期，FreeRTOS节拍*/
    TickType_t last_wake = xTaskGetTickCount(); /*上次任务唤醒时刻，用于固定周期调度*/
    (void)argument;
    Gimbal_Init();
    for(;;)
    {
        Gimbal_Step();
        vTaskDelayUntil(&last_wake,period);
    }
}

/*执行一次云台反馈、标定、折叠和两轴控制*/
void Gimbal_Step(void)
{
    Gimbal_Data_t frame; /*本周期反馈、标定及待发送输出的快照*/
    gimbal_read(&frame);
    gimbal_send_pose();
    gimbal_calibrate(&frame.yaw, &frame.pitch, &frame.imu);
    Fold_control();
    if(gimbal_can_run(&frame) == 0u)
    {
        gimbal_stop(&frame);
    }
    else if(gimbal_rearm(&frame) != 0u)
    {
        Gimbal_Control.active = 1u;
        gimbal_aim_mode(&frame);
        gimbal_target_cal(&frame);
        if(gimbal_turn_cal(&frame) != 0u)
        {
            frame.ai = 0u;
        }
        gimbal_target_limit(&frame);
        gimbal_pid_update();
        PC_Feedforward_t ff = gimbal_feedforward(&frame); /*换算到控制坐标系的视觉速度与力矩前馈*/
        yaw_pid_cal(&frame, &ff);
        pitch_pid_cal(&frame, &ff);
        gimbal_send(&frame);
    }
}

/* 绑定云台电机并初始化控制环和动作状态。 */
void Gimbal_Init(void)
{
    memset(&Gimbal_Control, 0, sizeof(Gimbal_Control));
    Gimbal_Control.yaw_motor = get_Gimbal_yaw_motor_measure_point();
    Gimbal_Control.pitch_motor = get_Gimbal_pitch_motor_measure_point();
    Gimbal_Control.fold_motor = get_Gimbal_fold_motor_measure_point();

    pid_init(&Gimbal_Control.fold_angle_pid,PITCH_FOLD_ANGLE_PID);
    pid_init(&Gimbal_Control.fold_speed_pid,PITCH_FOLD_SPEED_PID);

    pid_init(&Gimbal_Control.yaw_angle_pid, YAW_ANGLE_PID);
    pid_init(&Gimbal_Control.yaw_speed_pid, YAW_SPEED_PID);

    pid_init(&Gimbal_Control.yaw_ai_angle_pid, YAW_AI_ANGLE_PID);
    pid_init(&Gimbal_Control.yaw_ai_speed_pid, YAW_AI_SPEED_PID);

#ifdef PITCH_MIT_MODE
    pid_init(&Gimbal_Control.pitch_angle_pid,PITCH_MIT_ANGLE_PID);
    pid_init(&Gimbal_Control.pitch_ai_angle_pid,PITCH_MIT_AI_ANGLE_PID);
#else
    pid_init(&Gimbal_Control.pitch_angle_pid,PITCH_ANGLE_PID);
    pid_init(&Gimbal_Control.pitch_ai_angle_pid,PITCH_AI_ANGLE_PID);
#endif
    pid_init(&Gimbal_Control.pitch_speed_pid,PITCH_SPEED_PID);
    pid_init(&Gimbal_Control.pitch_ai_speed_pid,PITCH_AI_SPEED_PID);
    enable_sent = 0u;
    previous_ai = 0u;
    service_divider = 0u;
    rearm_ticks = 0u;
    turn_remaining = 0;
    Gimbal_turnaround_active = 0u;
    Gimbal_reverse_flag = 0u;
    Gimbal_left_90_active = 0u;
    left90_request = 0u;
    fold_reset();
}

/*按QE更新折叠位置，限位和限速后通过CAN3发送MIT位置指令*/
void Fold_control(void)
{
    const motor_measure_t *fold_motor = get_Gimbal_fold_motor_measure_point(); /*固定折叠电机反馈对象的地址*/
    motor_measure_t motor; /*在临界区内复制的折叠电机反馈快照*/
    taskENTER_CRITICAL();
    motor = *fold_motor;
    taskEXIT_CRITICAL();
    if(fold_can_run(&motor) == 0u)
    {
        fold_stop();
        return;
    }

    fp32 ecd = motor.DM_ecd/fold_ecd_to_rad; /*当前折叠电机位置，按每圈8192换算的有符号刻度*/
    if(fold_enable_sent == 0u)
    {
        /*上电或恢复时已越界，禁止直接拉向限位*/
        if(motor.DM_ecd < fold_lower_limit*fold_ecd_to_rad ||
           motor.DM_ecd > fold_high_limit*fold_ecd_to_rad)
        {
            fold_stop();
            return;
        }
        fold_start_ecd = ecd;
        fold_target_ecd = limit(ecd,fold_lower_limit,fold_high_limit);
        pitch_fold_length = (fold_target_ecd-fold_start_ecd)/fold_ecd_scale;
        pitch_fold_flag = mid;
        fold_last_flag = mid;
        fold_rearm_ticks = 0u;
        CAN_cmd_dm_enable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
        fold_enable_sent = 1u;
    }

    if(fold_rearm_ticks < REARM_TICKS)
    {
        if((fold_rearm_ticks%25u) == 0u)
        {
            CAN_cmd_dm_enable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
        }
        fold_rearm_ticks++;
    }
    else
    {
        Pitch_Fold_cal();
        if(pitch_fold_flag == mid && fold_last_flag != mid)
        {
            fold_target_ecd = limit(ecd,fold_lower_limit,fold_high_limit);
        }
        else
        {
            fp32 target = fold_start_ecd + pitch_fold_length*fold_ecd_scale; /*由折叠长度系数计算的目标刻度*/
            target = limit(target,fold_lower_limit,fold_high_limit);
            fp32 step = fold_speed_limit*control_period_s; /*本周期允许推进的折叠刻度或转向角度*/
            fold_target_ecd += limit(target-fold_target_ecd,-step,step);
            fold_target_ecd = limit(fold_target_ecd,fold_lower_limit,fold_high_limit);
        }
        /*按已限幅的目标回写系数，避免到限位后仍持续累积*/
        pitch_fold_length = (fold_target_ecd-fold_start_ecd)/fold_ecd_scale;
        fold_last_flag = pitch_fold_flag;
        Gimbal_Control.fold_active = 1u;
    }

    Gimbal_Control.fold_motor_set = fold_target_ecd*fold_ecd_to_rad;
    CAN_cmd_dm_mit(&hfdcan3,CAN3_DM_FOLD_TX_ID,Gimbal_Control.fold_motor_set,0.0f,
                   PITCH_FOLD_MIT_PARAM[0],PITCH_FOLD_MIT_PARAM[1],
                   limit(PITCH_FOLD_MIT_PARAM[2],T_MIN,T_MAX));
}

/*计算Pitch折叠长度系数并更新*/
void Pitch_Fold_cal(void)
{
    fold_key_read();
    switch(pitch_fold_flag)
    {
        case up:
            pitch_fold_length += 5.0f;
        break;

        case down:
            pitch_fold_length -= 5.0f;
        break;

        case mid:
        default:
        break;
    }
}

/* 确认当前视觉帧可达且实际瞄准误差满足自动开火条件。 */
uint8_t Gimbal_AutoFireReady(void)
{
    return (uint8_t)(Gimbal_Control.active && Gimbal_Control.ai_active &&
                     Gimbal_Control.aim_target_reachable && Main_Control.Gimbal_mode == Gimbal_AI &&
                     MainControl_IsOnline() && mpu_data.init_flag == 0u && gimbal_motor[0].init_flag == 0u &&
                     gimbal_motor[1].init_flag == 0u && gimbal_motor[0].ERR < 8u &&
                     gimbal_motor[1].ERR < 8u && BTB_Message.init_flag == 0u && BTB_Message.HP_state != 0u &&
                     PC_target_available() && PC_data.fire_ready &&
                     PC_data.frame_seq == Gimbal_Control.vision_seq &&
                     fabsf(Gimbal_Control.aim_yaw_error) <= 1.5f &&
                     fabsf(Gimbal_Control.aim_pitch_error) <= 1.5f);
}

/* 读取标定快照并检查是否可用于控制。 */
uint8_t Gimbal_IsCalibrated(void)
{
    Gimbal_Calibration_t calibration; /*本周期标定快照*/
    taskENTER_CRITICAL();
    calibration = Gimbal_Calibration;
    taskEXIT_CRITICAL();
    return calibration_check(&calibration);
}

/* 读取 Yaw 正前方中位，单位 rad。 */
fp32 Gimbal_GetYawForwardRad(void)
{
    return Gimbal_Calibration.yaw_forward_rad;
}

/* 提交一次左转 90 度或回正请求。 */
void Gimbal_RequestLeft90Toggle(void)
{
    left90_request ^= 1u;
}

/********************************功能函数********************************/
/*检测Pitch折叠按键是否按下，并更新对应状态*/
static void fold_key_read(void)
{
    pitch_fold_flag = mid;
    if(MainControl_KeyCheck(KEY_E)) /*E优先，包括QE同时按下*/
    {
        pitch_fold_flag = down;
    }
    else if(MainControl_KeyCheck(KEY_Q))
    {
        pitch_fold_flag = up;
    }
}

/*检查折叠电机反馈、操作许可和位置参数是否有效参数：motor为本周期折叠反馈快照。*/
static uint8_t fold_can_run(const motor_measure_t *motor)
{
    return (uint8_t)(Main_Control.Control_type == Control_Mode && MainControl_IsOnline() &&
                     BTB_Message.init_flag == 0u && BTB_Message.HP_state != 0u &&
                     motor->init_flag == 0u && motor->ERR < 8u &&
                     isfinite(motor->DM_ecd) && isfinite(motor->DM_speed_rpm) &&
                     isfinite(fold_lower_limit) && isfinite(fold_high_limit) &&
                     fold_lower_limit < fold_high_limit &&
                     fold_lower_limit*fold_ecd_to_rad >= P_MIN &&
                     fold_high_limit*fold_ecd_to_rad <= P_MAX &&
                     isfinite(fold_ecd_scale) && fabsf(fold_ecd_scale)>0.000001f &&
                     isfinite(fold_speed_limit) && fold_speed_limit>0.0f &&
                     isfinite(pitch_fold_length) &&
                     isfinite(PITCH_FOLD_MIT_PARAM[0]) && PITCH_FOLD_MIT_PARAM[0]>0.0f &&
                     PITCH_FOLD_MIT_PARAM[0]<=KP_MAX &&
                     isfinite(PITCH_FOLD_MIT_PARAM[1]) && PITCH_FOLD_MIT_PARAM[1]>0.0f &&
                     PITCH_FOLD_MIT_PARAM[1]<=KD_MAX && isfinite(PITCH_FOLD_MIT_PARAM[2]));
}

/*失能折叠电机，清除旧目标和按键状态*/
static void fold_stop(void)
{
    CAN_cmd_dm_disable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    fold_reset();
}

/*清除折叠控制的目标、使能等待和按键状态*/
static void fold_reset(void)
{
    fold_enable_sent = 0u;
    fold_rearm_ticks = 0u;
    fold_last_flag = mid;
    fold_start_ecd = 0.0f;
    fold_target_ecd = 0.0f;
    pitch_fold_length = 0.0f;
    pitch_fold_flag = mid;
    Gimbal_Control.fold_motor_set = 0.0f;
    Gimbal_Control.fold_active = 0u;
}

/* 限制有限数值范围，非有限输入返回零。 参数：value为待限幅数值，minimum和maximum为下限、上限。*/
static fp32 limit(fp32 value, fp32 minimum, fp32 maximum)
{
    if(!isfinite(value))
        return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

/* 把角度误差归一化到正负 180 度。 参数：value为待归一化角度，度。*/
static fp32 angle_wrap(fp32 value)
{
    return remainderf(value, 360.0f);
}

/* 把弧度误差归一化到正负 π。 参数：value为待归一化角度，rad。*/
static fp32 rad_wrap(fp32 value)
{
    return remainderf(value, 6.283185307f);
}

/* 把调试参数同步到正在运行的 PID。 参数：pid为运行中的控制器，values依次为Kp、Ki、Kd、输出限幅、积分限幅。*/
static void pid_update(pid_type_def *pid, const volatile fp32 values[5])
{
    pid->Kp = values[0];
    pid->Ki = values[1];
    pid->Kd = values[2];
    pid->max_out = fabsf(values[3]);
    pid->max_iout = fabsf(values[4]);
}

/* 根据可调参数初始化一个 PID。 参数：pid为待初始化控制器，values依次为Kp、Ki、Kd、输出限幅、积分限幅。*/
static void pid_init(pid_type_def *pid, const volatile fp32 values[5])
{
    fp32 gain[3] = {values[0], values[1], values[2]}; /*初始化PID使用的Kp、Ki、Kd副本*/
    PID_init(pid, PID_POSITION, gain, fabsf(values[3]), fabsf(values[4]), 0, 0, 0);
}

/* 清空云台各控制环的历史误差和积分。 */
static void gimbal_pid_clear(void)
{
    PID_clear(&Gimbal_Control.yaw_angle_pid);
    PID_clear(&Gimbal_Control.yaw_speed_pid);
    PID_clear(&Gimbal_Control.yaw_ai_angle_pid);
    PID_clear(&Gimbal_Control.yaw_ai_speed_pid);
    PID_clear(&Gimbal_Control.pitch_angle_pid);
    PID_clear(&Gimbal_Control.pitch_speed_pid);
    PID_clear(&Gimbal_Control.pitch_ai_angle_pid);
    PID_clear(&Gimbal_Control.pitch_ai_speed_pid);
}

/* 检查机械标定的范围、方向和有限性。 参数：calibration为待检查的机械标定数据。*/
static uint8_t calibration_check(const Gimbal_Calibration_t *calibration)
{
    return (uint8_t)(calibration->ready != 0u && isfinite(calibration->yaw_forward_rad) && isfinite(calibration->pitch_level_rad) &&
                     isfinite(calibration->imu_pitch_zero_deg) && isfinite(calibration->pitch_min_deg) &&
                     isfinite(calibration->pitch_max_deg) && calibration->pitch_min_deg < 0 && calibration->pitch_max_deg > 0 &&
                     calibration->pitch_min_deg > -170 && calibration->pitch_max_deg < 170 &&
                     fabsf(calibration->pitch_encoder_sign) == 1.0f && fabsf(calibration->imu_pitch_sign) == 1.0f);
}

/* 仅在安全模式处理水平位、限位采点及标定应用命令。 参数：yaw、pitch为两轴电机快照，imu为IMU快照。*/
static void gimbal_calibrate(const motor_measure_t *yaw, const motor_measure_t *pitch,
                                const IMU_Data_t *imu)
{
    uint8_t command = Gimbal_calibration_command; /*本周期取出的标定命令*/
    if(command == 0u)
        return;
    Gimbal_calibration_command = 0u;
    Gimbal_calibration_result = 1u;
    if(Main_Control.Control_type != Security_Mode)
    {
        Gimbal_calibration_result = 3u;
        return;
    }
    if(command == 5u)
    {
        Gimbal_Calibration.ready = 0u;
        calibration_capture.mask = 0u;
        return;
    }
    if(yaw->init_flag || pitch->init_flag || imu->init_flag || !isfinite(yaw->DM_ecd) ||
        !isfinite(pitch->DM_ecd) || !isfinite(imu->INS_angle[1]))
    {
        Gimbal_calibration_result = 2u;
        return;
    }
    if(command == 1u)
    {
        /*采点时将枪口摆平，Yaw对准全向轮1方向。*/
        Gimbal_Calibration.ready = 0u;
        Gimbal_Calibration.yaw_forward_rad = yaw->DM_ecd;
        calibration_capture.level = pitch->DM_ecd;
        calibration_capture.level_imu = imu->INS_angle[1];
        calibration_capture.mask = 1u;
    }
    else if((command == 2u || command == 3u) && (calibration_capture.mask & 1u))
    {
        if(command == 2u)
        {
            calibration_capture.lower = pitch->DM_ecd;
            calibration_capture.lower_imu = imu->INS_angle[1];
            calibration_capture.mask |= 2u;
        }
        else
        {
            calibration_capture.upper = pitch->DM_ecd;
            calibration_capture.upper_imu = imu->INS_angle[1];
            calibration_capture.mask |= 4u;
        }
    }
    else if(command == 4u && calibration_capture.mask == 7u)
    {
        fp32 low = rad_wrap(calibration_capture.lower - calibration_capture.level) * RAD_TO_DEG; /*下限采点相对水平位的原始角度，度*/
        fp32 high = rad_wrap(calibration_capture.upper - calibration_capture.level) * RAD_TO_DEG; /*上限采点相对水平位的原始角度，度*/
        fp32 sign = high > low ? 1.0f : -1.0f; /*按上下限采点确定的电机编码器正向系数*/
        /*准备应用的水平位、限位和方向标定*/
        Gimbal_Calibration_t calibration = {1u,
                                  Gimbal_Calibration.yaw_forward_rad,
                                  calibration_capture.level,
                                  low * sign + 1.0f,
                                  high * sign - 1.0f,
                                  sign,
                                  calibration_capture.upper_imu > calibration_capture.lower_imu ? 1.0f
                                                                                                : -1.0f,
                                  calibration_capture.level_imu};
        if(!calibration_check(&calibration) ||
            fabsf(calibration_capture.upper_imu - calibration_capture.lower_imu) < 2.0f)
        {
            Gimbal_calibration_result = 5u;
            return;
        }
        Gimbal_Calibration = calibration;
    }
    else
    {
        Gimbal_calibration_result = 4u;
    }
}

/* 将云台目标同步到当前姿态，并清空 PID 历史。 参数：yaw和pitch为当前IMU姿态，单位度。*/
static void gimbal_target_reset(fp32 yaw, fp32 pitch)
{
    Gimbal_Control.yaw_set = yaw;
    Gimbal_Control.pitch_set = pitch;
    gimbal_pid_clear();
}

/* 读取同一时刻的电机、IMU、视觉及标定快照并换算反馈。 参数：frame接收本周期电机、IMU、视觉和标定快照。*/
static void gimbal_read(Gimbal_Data_t *frame)
{
    taskENTER_CRITICAL();
    frame->yaw = *Gimbal_Control.yaw_motor;
    frame->pitch = *Gimbal_Control.pitch_motor;
    frame->imu = mpu_data;
    frame->vision = PC_data;
    frame->calibration = Gimbal_Calibration;
    taskEXIT_CRITICAL();
    frame->yaw_feedback = frame->imu.USE_GYRO_YAW * imu_yaw_sign;
    frame->pitch_feedback =
        (frame->imu.INS_angle[1] - frame->calibration.imu_pitch_zero_deg) * frame->calibration.imu_pitch_sign;
}

/* 每 10 ms 发送云台姿态，失能期间也保留遥测。 */
static void gimbal_send_pose(void)
{
    if(service_divider++ >= 4u)
    {
        service_divider = 0u;
        SendData_PC();
    }
}

/* 检查遥控、反馈、标定、故障和血量是否允许云台输出。 参数：frame为本周期反馈与标定快照。*/
static uint8_t gimbal_can_run(const Gimbal_Data_t *frame)
{
    return (uint8_t)(Main_Control.Control_type == Control_Mode && MainControl_IsOnline() &&
                     frame->imu.init_flag == 0u && frame->yaw.init_flag == 0u &&
                     frame->pitch.init_flag == 0u && frame->yaw.ERR < 8u && frame->pitch.ERR < 8u &&
                     calibration_check(&frame->calibration) && BTB_Message.init_flag == 0u &&
                     BTB_Message.HP_state != 0u && isfinite(frame->yaw_feedback) &&
                     isfinite(frame->pitch_feedback) && isfinite(frame->imu.INS_gyro[0]) &&
                     isfinite(frame->imu.INS_gyro[1]) &&
                     isfinite(frame->yaw.DM_ecd) && isfinite(frame->pitch.DM_ecd));
}

/* 失能两轴并清除自动动作，目标跟随当前姿态。 参数：frame提供停车时同步目标所需的当前姿态。*/
static void gimbal_stop(const Gimbal_Data_t *frame)
{
    CAN_cmd_dm_disable(&hfdcan1, CAN1_DM_YAW_TX_ID);
    CAN_cmd_dm_disable(&hfdcan3, CAN3_DM_PITCH_TX_ID);
    enable_sent = 0u;
    previous_ai = 0u;
    rearm_ticks = 0u;
    Gimbal_Control.active = 0u;
    Gimbal_Control.ai_active = 0u;
    Gimbal_Control.yaw_torque = 0;
    Gimbal_turnaround_active = 0u;
    Gimbal_reverse_flag = 0u;
    Gimbal_left_90_active = 0u;
    left90_request = 0u;
    turn_remaining = 0;
    (void)Allow_TurnAround();
    gimbal_target_reset(isfinite(frame->yaw_feedback) ? frame->yaw_feedback : 0,
                isfinite(frame->pitch_feedback) ? frame->pitch_feedback : 0);
}

/* 重发使能并保持零力矩 200 ms，返回是否已完成等待。 参数：frame提供恢复使能时的当前姿态。*/
static uint8_t gimbal_rearm(const Gimbal_Data_t *frame)
{
    if(enable_sent == 0u)
    {
        gimbal_target_reset(frame->yaw_feedback, frame->pitch_feedback);
        CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_YAW_TX_ID);
        CAN_cmd_dm_enable(&hfdcan3, CAN3_DM_PITCH_TX_ID);
        enable_sent = 1u;
        rearm_ticks = 0u;
    }
    if(rearm_ticks < REARM_TICKS)
    {
        /* 上电等待期间持续跟随当前姿态，避免恢复旧目标时突然转动。 */
        gimbal_target_reset(frame->yaw_feedback, frame->pitch_feedback);
        if((rearm_ticks % 25u) == 0u)
        {
            CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_YAW_TX_ID);
            CAN_cmd_dm_enable(&hfdcan3, CAN3_DM_PITCH_TX_ID);
        }
        CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_YAW_TX_ID, 0);
        CAN_cmd_dm_mit_current(&hfdcan3, CAN3_DM_PITCH_TX_ID, 0);
        rearm_ticks++;
        return 0u;
    }
    return 1u;
}

/* 选择有效的自瞄目标，切换控制模式时同步目标。 参数：frame保存视觉目标和本周期自瞄选择结果。*/
static void gimbal_aim_mode(Gimbal_Data_t *frame)
{
    frame->ai = (uint8_t)(Main_Control.Gimbal_mode == Gimbal_AI && frame->vision.init_flag == 0u &&
                          frame->vision.target_valid &&
                          (frame->vision.raw_mode == 1u || frame->vision.raw_mode == 2u) &&
                          isfinite(frame->vision.yaw_target) && isfinite(frame->vision.pitch_target));
    if(frame->ai != previous_ai)
        gimbal_target_reset(frame->yaw_feedback, frame->pitch_feedback);
    previous_ai = frame->ai;
}

/* 从视觉、鼠标或摇杆更新云台目标角度。 参数：frame提供姿态和视觉目标，手动输入由主控读取。*/
static void gimbal_target_cal(const Gimbal_Data_t *frame)
{
    if(frame->ai && Gimbal_turnaround_active == 0u)
    {
        Gimbal_Control.yaw_set =
            frame->yaw_feedback + angle_wrap(frame->vision.yaw_target * imu_yaw_sign - frame->yaw_feedback);
        Gimbal_Control.pitch_set = (frame->vision.pitch_target - frame->calibration.imu_pitch_zero_deg) *
                                   frame->calibration.imu_pitch_sign;
    }
    else if(Gimbal_turnaround_active == 0u)
    {
        const RC_ctrl_t *rc = MainControl_GetNowInput(); /*当前键鼠输入中的鼠标增量*/
        if(MainControl_IsKMOnline())
        {
            Gimbal_Control.yaw_set -= (fp32)rc->x * 0.0025f;
            Gimbal_Control.pitch_set -= (fp32)rc->y * 0.0020f;
        }
        else
        {
            MainControl_StickInput_t sticks = MainControl_GetStickInput(); /*映射后的遥控器Yaw和Pitch摇杆输入*/
            Gimbal_Control.yaw_set -= (fp32)sticks.yaw * 0.0006f;
            Gimbal_Control.pitch_set -= (fp32)sticks.pitch * 0.0001f;
        }
    }
}

/* 推进掉头或左转动作，返回本周期是否由转向动作接管。 参数：frame提供转向动作完成判断所需的实际姿态。*/
static uint8_t gimbal_turn_cal(const Gimbal_Data_t *frame)
{
    if(Allow_TurnAround())
    {
        turn_remaining = 180.0f;
        Gimbal_reverse_flag ^= 1u;
        Gimbal_turnaround_active = 1u;
        turn_ticks = 0u;
    }
    if(left90_request != 0u && Gimbal_turnaround_active == 0u)
    {
        left90_request = 0u;
        turn_remaining = Gimbal_left_90_active ? -90.0f : 90.0f;
        Gimbal_left_90_active ^= 1u;
        Gimbal_turnaround_active = 1u;
        turn_ticks = 0u;
    }
    if(Gimbal_turnaround_active != 0u)
    {
        /*本周期允许推进的折叠刻度或转向角度*/
        fp32 step = limit(turn_remaining, -yaw_max_speed_dps * control_period_s,
                          yaw_max_speed_dps * control_period_s);
        Gimbal_Control.yaw_set += step;
        turn_remaining -= step;
        if((fabsf(turn_remaining) < 0.01f &&
             fabsf(angle_wrap(Gimbal_Control.yaw_set - frame->yaw_feedback)) < TURN_DONE_DEG) ||
            ++turn_ticks >= TURN_TIMEOUT_TICKS)
            Gimbal_turnaround_active = 0u;
        return 1u;
    }
    return 0u;
}

/* 检查原始自瞄目标可达性，并按机械范围限制控制目标。 参数：frame保存机械角度、标定和限幅后的待发送数据。*/
static void gimbal_target_limit(Gimbal_Data_t *frame)
{
    frame->mechanical_pitch = rad_wrap(frame->pitch.DM_ecd - frame->calibration.pitch_level_rad) *
                              RAD_TO_DEG * frame->calibration.pitch_encoder_sign;
    Gimbal_Control.aim_yaw_error = angle_wrap(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.aim_pitch_error = Gimbal_Control.pitch_set - frame->pitch_feedback;
    fp32 relative_target = frame->mechanical_pitch + Gimbal_Control.pitch_set - frame->pitch_feedback; /*Pitch目标相对机械水平位的角度，度*/
    Gimbal_Control.aim_target_reachable =
        (uint8_t)(frame->ai && relative_target >= frame->calibration.pitch_min_deg &&
                  relative_target <= frame->calibration.pitch_max_deg);
    relative_target =
        limit(relative_target, frame->calibration.pitch_min_deg, frame->calibration.pitch_max_deg);
    Gimbal_Control.pitch_set = frame->pitch_feedback + relative_target - frame->mechanical_pitch;
    Gimbal_Control.yaw_set = frame->yaw_feedback + angle_wrap(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.yaw_angle_error = angle_wrap(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.pitch_angle_error = Gimbal_Control.pitch_set - frame->pitch_feedback;
    Gimbal_Control.ai_active = frame->ai;
    Gimbal_Control.vision_seq = frame->vision.frame_seq;
}

/* 同步手动和自瞄控制环的在线调试参数。 */
static void gimbal_pid_update(void)
{
    pid_update(&Gimbal_Control.yaw_angle_pid, YAW_ANGLE_PID);
    pid_update(&Gimbal_Control.yaw_speed_pid, YAW_SPEED_PID);
    pid_update(&Gimbal_Control.yaw_ai_angle_pid, YAW_AI_ANGLE_PID);
    pid_update(&Gimbal_Control.yaw_ai_speed_pid, YAW_AI_SPEED_PID);
#ifdef PITCH_MIT_MODE
    pid_update(&Gimbal_Control.pitch_angle_pid,PITCH_MIT_ANGLE_PID);
    pid_update(&Gimbal_Control.pitch_ai_angle_pid,PITCH_MIT_AI_ANGLE_PID);
#else
    pid_update(&Gimbal_Control.pitch_angle_pid,PITCH_ANGLE_PID);
    pid_update(&Gimbal_Control.pitch_ai_angle_pid,PITCH_AI_ANGLE_PID);
#endif
    pid_update(&Gimbal_Control.pitch_speed_pid,PITCH_SPEED_PID);
    pid_update(&Gimbal_Control.pitch_ai_speed_pid,PITCH_AI_SPEED_PID);
}

/* 计算视觉速度和力矩前馈并转换到控制轴方向。 参数：frame提供本周期视觉、控制模式和轴方向。*/
static PC_Feedforward_t gimbal_feedforward(const Gimbal_Data_t *frame)
{
    PC_Feedforward_t ff; /*换算到控制坐标系的视觉速度与力矩前馈*/

    PC_calculate_feedforward(&frame->vision, frame->ai, yaw_ff, pitch_ff, &ff);
    ff.yaw_velocity *= imu_yaw_sign;
    ff.yaw_torque *= imu_yaw_sign;
    ff.pitch_velocity *= frame->calibration.imu_pitch_sign;
    ff.pitch_torque *= frame->calibration.imu_pitch_sign;
    return ff;
}

/* 通过角度、速度串级 PID 计算限幅后的 Yaw 力矩。 参数：frame提供Yaw反馈，ff提供视觉速度和力矩前馈。*/
static void yaw_pid_cal(const Gimbal_Data_t *frame, const PC_Feedforward_t *ff)
{
    pid_type_def *yaw_angle = frame->ai ? &Gimbal_Control.yaw_ai_angle_pid : &Gimbal_Control.yaw_angle_pid; /*本周期使用的Yaw手动或自瞄角度环*/
    pid_type_def *yaw_speed = frame->ai ? &Gimbal_Control.yaw_ai_speed_pid : &Gimbal_Control.yaw_speed_pid; /*本周期使用的Yaw手动或自瞄速度环*/
    fp32 yaw_speed_set = PID_calc(yaw_angle, 0, Gimbal_Control.yaw_angle_error) + ff->yaw_velocity; /*叠加视觉前馈后的Yaw目标角速度，度/s*/
    yaw_speed_set = limit(yaw_speed_set, -yaw_max_speed_dps, yaw_max_speed_dps);
    fp32 torque = PID_calc(yaw_speed, frame->imu.INS_gyro[0] * RAD_TO_DEG * imu_yaw_sign, yaw_speed_set); /*PID及前馈合成后的目标力矩，Nm*/
    torque = limit((torque + ff->yaw_torque) * yaw_output_sign, -ROBOT_YAW_MAX_TORQUE, ROBOT_YAW_MAX_TORQUE);
    Gimbal_Control.yaw_torque = torque;
}

/*计算Pitch MIT位置或位置、速度双环力矩，并限制机械边界外的输出参数：frame提供Pitch反馈并接收输出，ff提供视觉前馈。*/
static void pitch_pid_cal(Gimbal_Data_t *frame, const PC_Feedforward_t *ff)
{
    /*本周期使用的Pitch手动或自瞄角度环*/
    pid_type_def *pitch_angle =
        frame->ai ? &Gimbal_Control.pitch_ai_angle_pid : &Gimbal_Control.pitch_angle_pid;
#ifdef PITCH_MIT_MODE
    fp32 offset_rad = PID_calc(pitch_angle, 0, Gimbal_Control.pitch_angle_error); /*Pitch外环给出的MIT位置偏移，rad*/
    offset_rad = limit(offset_rad, -0.03f, 0.03f);
    /*限幅后的Pitch相对机械水平位目标，度*/
    fp32 command_relative = limit(frame->mechanical_pitch + offset_rad * RAD_TO_DEG,
                                  frame->calibration.pitch_min_deg, frame->calibration.pitch_max_deg);
    /*换算到DM电机输出轴的Pitch目标位置，rad*/
    fp32 position = frame->pitch.DM_ecd + (command_relative - frame->mechanical_pitch) / RAD_TO_DEG *
                                              frame->calibration.pitch_encoder_sign;
    position = limit(position, P_MIN, P_MAX);
    Gimbal_Control.pitch_motor_set = position;
    /*Pitch MIT位置模式的视觉速度前馈，rad/s*/
    fp32 velocity = limit(ff->pitch_velocity * frame->calibration.pitch_encoder_sign,
                          -pitch_max_speed_dps / RAD_TO_DEG, pitch_max_speed_dps / RAD_TO_DEG);
    /*Pitch位置模式的视觉力矩前馈，Nm*/
    fp32 pitch_ff_torque =
        limit(ff->pitch_torque * PITCH_MIT_PARAM[2], -pitch_max_ff_torque, pitch_max_ff_torque);
    velocity = pitch_limit(velocity * frame->calibration.pitch_encoder_sign,frame) *
               frame->calibration.pitch_encoder_sign;
    pitch_ff_torque = pitch_limit(pitch_ff_torque,frame);
    frame->pitch_position = position;
    frame->pitch_velocity = velocity;
    frame->pitch_torque = pitch_ff_torque * frame->calibration.pitch_encoder_sign;
#else
    /*本周期使用的Pitch手动或自瞄速度环*/
    pid_type_def *pitch_speed =
        frame->ai ? &Gimbal_Control.pitch_ai_speed_pid : &Gimbal_Control.pitch_speed_pid;
    fp32 pitch_speed_set = PID_calc(pitch_angle,0,Gimbal_Control.pitch_angle_error) + ff->pitch_velocity*RAD_TO_DEG; /*力矩双环的Pitch目标角速度，度/s*/
    pitch_speed_set = limit(pitch_speed_set,-pitch_max_speed_dps,pitch_max_speed_dps);
    pitch_speed_set = pitch_limit(pitch_speed_set,frame);

    /*PID及前馈合成后的目标力矩，Nm*/
    fp32 torque = PID_calc(pitch_speed,frame->imu.INS_gyro[1]*RAD_TO_DEG*frame->calibration.imu_pitch_sign,
                           pitch_speed_set) + ff->pitch_torque;
    torque = limit(torque,-pitch_max_torque,pitch_max_torque);
    torque = pitch_limit(torque,frame);

    Gimbal_Control.pitch_motor_set = frame->pitch.DM_ecd;
    frame->pitch_position = frame->pitch.DM_ecd;
    frame->pitch_velocity = pitch_speed_set/RAD_TO_DEG*frame->calibration.pitch_encoder_sign;
    frame->pitch_torque = torque*frame->calibration.pitch_encoder_sign;
#endif
}

/* 发送 Yaw 力矩和 Pitch MIT 指令。 参数：frame保存本周期的Pitch位置、速度和力矩指令。*/
static void gimbal_send(const Gimbal_Data_t *frame)
{
    CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_YAW_TX_ID, Gimbal_Control.yaw_torque);
#ifdef PITCH_MIT_MODE
    CAN_cmd_dm_mit(&hfdcan3, CAN3_DM_PITCH_TX_ID, frame->pitch_position, frame->pitch_velocity,
                   limit(PITCH_MIT_PARAM[0], 0, 500), limit(PITCH_MIT_PARAM[1], 0.05f, 5),
                   frame->pitch_torque);
#else
    CAN_cmd_dm_mit_current(&hfdcan3,CAN3_DM_PITCH_TX_ID,frame->pitch_torque);
#endif
}

/*到达Pitch机械边界时，只保留朝范围内的速度或力矩参数：value为限位坐标系中的速度或力矩，frame提供机械角和上下限。*/
static fp32 pitch_limit(fp32 value,const Gimbal_Data_t *frame)
{
    if(frame->mechanical_pitch >= frame->calibration.pitch_max_deg - 0.5f)
    {
        return fminf(value,0.0f);
    }
    if(frame->mechanical_pitch <= frame->calibration.pitch_min_deg + 0.5f)
    {
        return fmaxf(value,0.0f);
    }
    return value;
}
