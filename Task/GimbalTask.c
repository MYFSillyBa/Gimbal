#include "GimbalTask.h"
#include "MainControlTask.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/*仍需标定的参数*/

/*控制实现标记，供宿主测试启用完整云台用例*/
#define GIMBAL_CONTROL_IMPLEMENTED 1
/*Pitch默认MIT位置控制；注释后使用角度、速度双环力矩控制*/
#define PITCH_MIT_MODE
static const fp32 RAD_TO_DEG = 57.2957795f; /*弧度转角度的换算系数，度/rad*/

enum
{
    TURN_TIMEOUT_TICKS = 2500, /*转向动作最长5s，每次2ms*/
};
static const fp32 ROBOT_YAW_MAX_TORQUE = 1.0f; /* Yaw 力矩上限，单位 Nm。 */
static const fp32 yaw_max_speed_dps = 120.0f; /*Yaw目标角速度上限，度/s*/
static const fp32 pitch_max_speed_dps = 45.0f; /*Pitch目标角速度上限，度/s*/
#ifdef PITCH_MIT_MODE
static const fp32 pitch_max_ff_torque = 1.0f; /*Pitch视觉前馈力矩上限，Nm*/
#else
static const fp32 pitch_max_torque = 1.0f; /*Pitch力矩双环的实际输出限幅，Nm*/
#endif
static const fp32 imu_yaw_sign = 1.0f; /*IMU Yaw正方向到控制坐标系的正反系数*/
static const fp32 yaw_output_sign = 1.0f; /*Yaw电机力矩输出方向，取1或-1*/
volatile Gimbal_Calibration_t Gimbal_Calibration = { /*新车标定值，采点后填写，完成后将ready设为1*/
    .ready = 0u, /*标定完成标志，1允许正常控制*/
    .yaw_forward_rad = 0.0f, /*枪口朝左上被动全向轮时的Yaw反馈，待上车实测*/
    .pitch_level_rad = 0.0f, /*Pitch水平位电机角，rad*/
    .pitch_min_deg = -10.0f, /*Pitch机械下限，度*/
    .pitch_max_deg = 10.0f, /*Pitch机械上限，度*/
    .pitch_encoder_sign = 1.0f, /*Pitch编码器方向，1或-1*/
    .imu_pitch_sign = 1.0f, /*IMU Pitch方向，1或-1*/
    .imu_pitch_zero_deg = 0.0f, /*水平位IMU Pitch读数，度*/
};
fp32 fold_lower_limit = 0.0f; /*折叠最小位置，有符号刻度，每圈8192，需实测*/
fp32 fold_high_limit = 0.0f; /*折叠最大位置，与下限使用同一坐标，需实测*/
fp32 fold_extend_ecd = 0.0f; /*伸展姿态的绝对目标刻度，DM反馈rad乘8192/(2π)，需实测*/
fp32 fold_close_ecd = 0.0f; /*折叠姿态的绝对目标刻度，坐标同伸展位置，需实测*/
fp32 fold_speed_limit = 1000.0f; /*折叠目标每秒最多变化的刻度*/
volatile fp32 PITCH_FOLD_MIT_PARAM[3] = {5.0f,0.5f,0.0f}; /*MIT的kp、kd、前馈力矩，初调参数*/
fp32 pitch_prefold_limit[2] = {0.0f,0.0f}; /*伸展姿态Pitch上、下限，机械水平位为0，单位度*/
fp32 pitch_afterfold_limit[2] = {0.0f,0.0f}; /*折叠姿态Pitch上、下限，单位度；两范围交集须在整个折叠行程内安全*/
static const fp32 fold_done_error = 20.0f; /*姿态到位允许的位置误差，刻度*/
static const fp32 fold_done_speed = 0.1f; /*姿态到位允许的折叠角速度，rad/s*/
static const uint16_t fold_hold_ticks = 50u; /*连续稳定100ms后确认到位，每周期2ms*/
static const fp32 TURN_DONE_DEG = 5.0f; /*转向动作完成的允许误差，度*/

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
static const fp32 yaw_ff[6] = {0.1f, 1, yaw_max_speed_dps, 0, 1, 0}; /*Yaw视觉前馈的滤波、倍率、限幅及力矩参数*/

static const fp32 pitch_ff[6] = {0.1f, 1, pitch_max_speed_dps / RAD_TO_DEG, 0, 1, 0}; /*Pitch视觉前馈的滤波、倍率、限幅及力矩参数*/

/*固定参数与运行状态*/

static const fp32 fold_ecd_to_rad = 6.28318530718f/8192.0f; /*每圈8192刻度到输出轴rad的换算系数*/
static fp32 fold_target_ecd; /*限速后的折叠目标刻度*/
static uint8_t fold_enable_sent; /*折叠电机是否已发送使能*/
static uint8_t fold_last_key; /*上次E键状态，用于检测按下沿*/
static uint16_t fold_rearm_ticks; /*折叠使能等待计数，每周期2ms*/
static uint16_t fold_done_ticks; /*当前姿态连续到位计数*/
static uint32_t fold_vision_seq; /*姿态到位时的视觉帧号，自动开火须等待后续新帧*/

enum
{
    REARM_TICKS = 100, /*使能后等待200ms，每次2ms*/
};

static const fp32 control_period_s = 0.002f; /*单次云台控制间隔，s*/

volatile uint8_t Gimbal_turnaround_active; /*掉头或左转动作是否正在执行*/
volatile uint8_t Gimbal_reverse_flag; /*Yaw是否处于180度反向状态，供底盘跟随使用*/
volatile uint8_t Gimbal_left_90_active; /*Yaw是否处于左转90度状态，供底盘跟随使用*/
volatile uint8_t Gimbal_calibration_command; /*调试器提交的采点或应用标定命令，1至5*/
volatile uint8_t Gimbal_calibration_result; /*标定结果：1成功、2掉线、3模式错误、4顺序错误、5范围错误*/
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
static uint8_t fold_key_read(void);
static uint8_t fold_can_run(const motor_measure_t *motor);
static void fold_start(fp32 ecd);
static void fold_move(fp32 ecd);
static void fold_check(const motor_measure_t *motor,fp32 ecd);
static uint8_t fold_pitch_range(uint8_t pose,fp32 *lower,fp32 *upper);
static uint8_t fold_pitch_safe(void);
static uint8_t fold_pitch_limit(Gimbal_Data_t *frame);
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
/*每2ms调度一次云台控制*/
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
    if(gimbal_can_run(&frame) == 0u || fold_pitch_limit(&frame) == 0u)
    {
        gimbal_stop(&frame);
    }
    else if(gimbal_rearm(&frame) != 0u)
    {
        PC_Feedforward_t ff; /*换算到控制坐标系的视觉速度与力矩前馈*/

        Gimbal_Control.active = 1u;
        gimbal_aim_mode(&frame);
        gimbal_target_cal(&frame);
        if(gimbal_turn_cal(&frame) != 0u)
        {
            frame.ai = 0u;
        }
        gimbal_target_limit(&frame);
        gimbal_pid_update();
        ff = gimbal_feedforward(&frame);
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
    fold_last_key = MainControl_KeyCheck(KEY_E);
    fold_reset();
}

/*按预设姿态限速运行，通过CAN3发送折叠电机MIT位置指令*/
void Fold_control(void)
{
    fp32 ecd; /*当前折叠电机位置，按每圈8192换算的有符号刻度*/

    const motor_measure_t *fold_motor = get_Gimbal_fold_motor_measure_point(); /*固定折叠电机反馈对象的地址*/
    motor_measure_t motor; /*在临界区内复制的折叠电机反馈快照*/
    taskENTER_CRITICAL();
    motor = *fold_motor;
    taskEXIT_CRITICAL();
    Pitch_Fold_cal();
    if(fold_can_run(&motor) == 0u)
    {
        fold_stop();
        return;
    }

    ecd = motor.DM_ecd/fold_ecd_to_rad;
    if(fold_enable_sent == 0u)
    {
        fold_start(ecd);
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
        Gimbal_Control.fold_active = 1u;
        fold_move(ecd);
        fold_check(&motor,ecd);
    }

    Gimbal_Control.fold_motor_set = fold_target_ecd*fold_ecd_to_rad;
    CAN_cmd_dm_mit(&hfdcan3,CAN3_DM_FOLD_TX_ID,Gimbal_Control.fold_motor_set,0.0f,
                   PITCH_FOLD_MIT_PARAM[0],PITCH_FOLD_MIT_PARAM[1],
                   limit(PITCH_FOLD_MIT_PARAM[2],T_MIN,T_MAX));
}

/*E按下一次切换伸展或折叠，长按及松键都不改变已选目标*/
void Pitch_Fold_cal(void)
{
    uint8_t pressed; /*本周期是否检测到E键按下沿*/

    pressed = fold_key_read();
    if(pressed != 0u && Gimbal_Control.fold_active != 0u)
    {
        Gimbal_Control.fold_pose = Gimbal_Control.fold_pose == 1u ? 2u : 1u;
        Gimbal_Control.fold_ready = 0u;
        fold_done_ticks = 0u;
    }
}

/* 确认当前视觉帧可达且实际瞄准误差满足自动开火条件。 */
uint8_t Gimbal_AutoFireReady(void)
{
    return (uint8_t)(Gimbal_Control.active && Gimbal_Control.ai_active &&
                     Gimbal_Control.fold_active && Gimbal_Control.fold_ready &&
                     gimbal_motor[2].init_flag == 0u && gimbal_motor[2].ERR < 8u &&
                     isfinite(gimbal_motor[2].DM_ecd) &&
                     fabsf(gimbal_motor[2].DM_ecd/fold_ecd_to_rad -
                           (Gimbal_Control.fold_pose == 1u ? fold_extend_ecd : fold_close_ecd)) <= fold_done_error &&
                     fabsf(gimbal_motor[2].DM_speed_rpm) <= fold_done_speed &&
                     PC_data.frame_seq != fold_vision_seq &&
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
/*只检测E键按下沿，失能和恢复等待期间也消费按键，防止重放旧指令*/
static uint8_t fold_key_read(void)
{
    uint8_t key; /*当前E键是否按下*/
    uint8_t pressed; /*由松开变为按下时为1*/

    key = MainControl_KeyCheck(KEY_E);
    pressed = (uint8_t)(key != 0u && fold_last_key == 0u);
    fold_last_key = key;
    return pressed;
}

/*检查折叠电机反馈、操作许可和位置参数是否有效*/
static uint8_t fold_can_run(const motor_measure_t *motor)
{
    return (uint8_t)(Main_Control.Control_type == Control_Mode && MainControl_IsOnline() &&
                     BTB_Message.init_flag == 0u && BTB_Message.HP_state != 0u &&
                     motor->init_flag == 0u && motor->ERR < 8u &&
                     isfinite(motor->DM_ecd) && isfinite(motor->DM_speed_rpm) &&
                     fold_lower_limit < fold_high_limit &&
                     fold_lower_limit*fold_ecd_to_rad >= P_MIN &&
                     fold_high_limit*fold_ecd_to_rad <= P_MAX &&
                     isfinite(fold_extend_ecd) && isfinite(fold_close_ecd) &&
                     fabsf(fold_extend_ecd-fold_close_ecd) > 2.0f*fold_done_error &&
                     fold_extend_ecd >= fold_lower_limit && fold_extend_ecd <= fold_high_limit &&
                     fold_close_ecd >= fold_lower_limit && fold_close_ecd <= fold_high_limit &&
                     motor->DM_ecd >= fold_lower_limit*fold_ecd_to_rad &&
                     motor->DM_ecd <= fold_high_limit*fold_ecd_to_rad &&
                     isfinite(fold_speed_limit) && fold_speed_limit>0.0f &&
                     PITCH_FOLD_MIT_PARAM[0]>0.0f &&
                     PITCH_FOLD_MIT_PARAM[0]<=KP_MAX &&
                     PITCH_FOLD_MIT_PARAM[1]>0.0f &&
                     PITCH_FOLD_MIT_PARAM[1]<=KD_MAX && isfinite(PITCH_FOLD_MIT_PARAM[2]));
}

/*从实际位置恢复保持，识别已处于哪个姿态，不主动跳向预设位置*/
static void fold_start(fp32 ecd)
{
    fold_target_ecd = ecd;
    Gimbal_Control.fold_pose = 0u;
    if(fabsf(ecd-fold_extend_ecd) <= fold_done_error)
    {
        Gimbal_Control.fold_pose = 1u;
    }
    else if(fabsf(ecd-fold_close_ecd) <= fold_done_error)
    {
        Gimbal_Control.fold_pose = 2u;
    }
    fold_rearm_ticks = 0u;
    CAN_cmd_dm_enable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    fold_enable_sent = 1u;
}

/*按已选姿态推进目标；Pitch未进入公共安全范围时保持当前位置*/
static void fold_move(fp32 ecd)
{
    fp32 target; /*本次选择的绝对预设位置，刻度*/
    fp32 step; /*本周期目标允许变化的最大刻度*/

    if(Gimbal_Control.fold_pose == 0u)
    {
        return;
    }
    target = Gimbal_Control.fold_pose == 1u ? fold_extend_ecd : fold_close_ecd;
    if(Gimbal_Control.fold_ready == 0u && fold_pitch_safe() == 0u)
    {
        fold_target_ecd = ecd;
        return;
    }
    step = fold_speed_limit*control_period_s;
    fold_target_ecd += limit(target-fold_target_ecd,-step,step);
    fold_target_ecd = limit(fold_target_ecd,fold_lower_limit,fold_high_limit);
}

/*目标推进结束且实际位置、转速连续稳定后，确认当前姿态到位*/
static void fold_check(const motor_measure_t *motor,fp32 ecd)
{
    fp32 target; /*所选姿态的绝对目标刻度*/

    target = Gimbal_Control.fold_pose == 1u ? fold_extend_ecd : fold_close_ecd;
    if(Gimbal_Control.fold_pose == 0u || fabsf(target-fold_target_ecd) > 0.01f ||
       fabsf(target-ecd) > fold_done_error || fabsf(motor->DM_speed_rpm) > fold_done_speed)
    {
        fold_done_ticks = 0u;
        Gimbal_Control.fold_ready = 0u;
        return;
    }
    if(fold_done_ticks < fold_hold_ticks)
    {
        fold_done_ticks++;
    }
    if(fold_done_ticks >= fold_hold_ticks && Gimbal_Control.fold_ready == 0u)
    {
        fold_vision_seq = PC_data.frame_seq;
        Gimbal_Control.fold_ready = 1u;
    }
}

/*读取伸展、折叠或过渡阶段的Pitch范围，过渡采用两姿态公共范围*/
static uint8_t fold_pitch_range(uint8_t pose,fp32 *lower,fp32 *upper)
{
    if(!isfinite(pitch_prefold_limit[0]) || !isfinite(pitch_prefold_limit[1]) ||
       !isfinite(pitch_afterfold_limit[0]) || !isfinite(pitch_afterfold_limit[1]) ||
       pitch_prefold_limit[0] <= pitch_prefold_limit[1] ||
       pitch_afterfold_limit[0] <= pitch_afterfold_limit[1])
    {
        return 0u;
    }
    *lower = fmaxf(pitch_prefold_limit[1],pitch_afterfold_limit[1]);
    *upper = fminf(pitch_prefold_limit[0],pitch_afterfold_limit[0]);
    if(pose == 1u)
    {
        *lower = pitch_prefold_limit[1];
        *upper = pitch_prefold_limit[0];
    }
    else if(pose == 2u)
    {
        *lower = pitch_afterfold_limit[1];
        *upper = pitch_afterfold_limit[0];
    }
    *lower = fmaxf(*lower,Gimbal_Calibration.pitch_min_deg);
    *upper = fminf(*upper,Gimbal_Calibration.pitch_max_deg);
    return (uint8_t)(*lower < *upper);
}

/*折叠前确认Pitch反馈有效并处于公共安全范围，失去反馈时暂停推进*/
static uint8_t fold_pitch_safe(void)
{
    fp32 lower; /*公共Pitch机械下限，度*/
    fp32 upper; /*公共Pitch机械上限，度*/
    fp32 pitch; /*当前Pitch机械角，度*/
    const motor_measure_t *motor = get_Gimbal_pitch_motor_measure_point(); /*Pitch实时反馈*/

    if(Gimbal_Control.active == 0u || !Gimbal_IsCalibrated() || motor->init_flag != 0u ||
       motor->ERR >= 8u || mpu_data.init_flag != 0u || !isfinite(motor->DM_ecd) ||
       !fold_pitch_range(0u,&lower,&upper))
    {
        return 0u;
    }
    pitch = rad_wrap(motor->DM_ecd-Gimbal_Calibration.pitch_level_rad)*RAD_TO_DEG*
            Gimbal_Calibration.pitch_encoder_sign;
    return (uint8_t)(pitch >= lower && pitch <= upper);
}

/*将当前姿态的Pitch范围交给原有目标、速度和力矩限位流程*/
static uint8_t fold_pitch_limit(Gimbal_Data_t *frame)
{
    uint8_t pose; /*稳定到位时采用该姿态范围，否则采用过渡范围*/

    pose = Gimbal_Control.fold_ready ? Gimbal_Control.fold_pose : 0u;
    return fold_pitch_range(pose,&frame->calibration.pitch_min_deg,&frame->calibration.pitch_max_deg);
}

/*失能折叠电机并清除旧姿态，按键沿保留以避免恢复时重触发*/
static void fold_stop(void)
{
    CAN_cmd_dm_disable(&hfdcan3,CAN3_DM_FOLD_TX_ID);
    fold_reset();
}

/*清除折叠目标、使能等待及到位状态*/
static void fold_reset(void)
{
    fold_enable_sent = 0u;
    fold_rearm_ticks = 0u;
    fold_done_ticks = 0u;
    fold_target_ecd = 0.0f;
    fold_vision_seq = PC_data.frame_seq;
    Gimbal_Control.fold_motor_set = 0.0f;
    Gimbal_Control.fold_active = 0u;
    Gimbal_Control.fold_pose = 0u;
    Gimbal_Control.fold_ready = 0u;
}

/*限制有限数值范围，非有限输入返回零。*/
static fp32 limit(fp32 value, fp32 minimum, fp32 maximum)
{
    if(!isfinite(value))
        return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

/*把角度误差归一化到正负 180 度。*/
static fp32 angle_wrap(fp32 value)
{
    return remainderf(value, 360.0f);
}

/*把弧度误差归一化到正负 π。*/
static fp32 rad_wrap(fp32 value)
{
    return remainderf(value, 6.283185307f);
}

/*把调试参数同步到正在运行的 PID。*/
static void pid_update(pid_type_def *pid, const volatile fp32 values[5])
{
    pid->Kp = values[0];
    pid->Ki = values[1];
    pid->Kd = values[2];
    pid->max_out = fabsf(values[3]);
    pid->max_iout = fabsf(values[4]);
}

/*根据可调参数初始化一个 PID。*/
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

/*检查机械标定的范围、方向和有限性。*/
static uint8_t calibration_check(const Gimbal_Calibration_t *calibration)
{
    return (uint8_t)(calibration->ready != 0u && isfinite(calibration->yaw_forward_rad) && isfinite(calibration->pitch_level_rad) &&
                     isfinite(calibration->imu_pitch_zero_deg) && calibration->pitch_min_deg < 0 && calibration->pitch_max_deg > 0 &&
                     calibration->pitch_min_deg > -170 && calibration->pitch_max_deg < 170 &&
                     fabsf(calibration->pitch_encoder_sign) == 1.0f && fabsf(calibration->imu_pitch_sign) == 1.0f);
}

/*仅在安全模式处理水平位、限位采点及标定应用命令。*/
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
        fp32 low; /*下限采点相对水平位的原始角度，度*/
        fp32 high; /*上限采点相对水平位的原始角度，度*/
        fp32 sign; /*按上下限采点确定的电机编码器正向系数*/
        Gimbal_Calibration_t calibration; /*准备应用的水平位、限位和方向标定*/

        low = rad_wrap(calibration_capture.lower - calibration_capture.level) * RAD_TO_DEG;
        high = rad_wrap(calibration_capture.upper - calibration_capture.level) * RAD_TO_DEG;
        sign = high > low ? 1.0f : -1.0f;

        calibration = (Gimbal_Calibration_t){1u,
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

/*将云台目标同步到当前姿态，并清空 PID 历史。*/
static void gimbal_target_reset(fp32 yaw, fp32 pitch)
{
    Gimbal_Control.yaw_set = yaw;
    Gimbal_Control.pitch_set = pitch;
    gimbal_pid_clear();
}

/*读取同一时刻的电机、IMU、视觉及标定快照并换算反馈。*/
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

/*检查遥控、反馈、标定、故障和血量是否允许云台输出。*/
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

/*失能两轴并清除自动动作，目标跟随当前姿态。*/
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

/*重发使能并保持零力矩 200 ms，返回是否已完成等待。*/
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

/*选择有效的自瞄目标，切换控制模式时同步目标。*/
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

/*从视觉、鼠标或摇杆更新云台目标角度。*/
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
        const RC_ctrl_t *rc; /*当前键鼠输入中的鼠标增量*/

        rc = MainControl_GetNowInput();
        if(MainControl_IsKMOnline())
        {
            Gimbal_Control.yaw_set -= (fp32)rc->x * 0.0025f;
            Gimbal_Control.pitch_set -= (fp32)rc->y * 0.0020f;
        }
        else
        {
            MainControl_StickInput_t sticks; /*映射后的遥控器Yaw和Pitch摇杆输入*/

            sticks = MainControl_GetStickInput();
            Gimbal_Control.yaw_set -= (fp32)sticks.yaw * 0.0006f;
            Gimbal_Control.pitch_set -= (fp32)sticks.pitch * 0.0001f;
        }
    }
}

/*推进掉头或左转动作，返回本周期是否由转向动作接管。*/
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
        fp32 step; /*本周期允许推进的折叠刻度或转向角度*/

        step = limit(turn_remaining, -yaw_max_speed_dps * control_period_s,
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

/*检查原始自瞄目标可达性，并按机械范围限制控制目标。*/
static void gimbal_target_limit(Gimbal_Data_t *frame)
{
    fp32 relative_target; /*Pitch目标相对机械水平位的角度，度*/

    frame->mechanical_pitch = rad_wrap(frame->pitch.DM_ecd - frame->calibration.pitch_level_rad) *
                              RAD_TO_DEG * frame->calibration.pitch_encoder_sign;
    Gimbal_Control.aim_yaw_error = angle_wrap(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.aim_pitch_error = Gimbal_Control.pitch_set - frame->pitch_feedback;
    relative_target = frame->mechanical_pitch + Gimbal_Control.pitch_set - frame->pitch_feedback;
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

/*计算视觉速度和力矩前馈并转换到控制轴方向。*/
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

/*通过角度、速度串级 PID 计算限幅后的 Yaw 力矩。*/
static void yaw_pid_cal(const Gimbal_Data_t *frame, const PC_Feedforward_t *ff)
{
    fp32 torque; /*PID及前馈合成后的目标力矩，Nm*/

    pid_type_def *yaw_angle = frame->ai ? &Gimbal_Control.yaw_ai_angle_pid : &Gimbal_Control.yaw_angle_pid; /*本周期使用的Yaw手动或自瞄角度环*/
    pid_type_def *yaw_speed = frame->ai ? &Gimbal_Control.yaw_ai_speed_pid : &Gimbal_Control.yaw_speed_pid; /*本周期使用的Yaw手动或自瞄速度环*/
    fp32 yaw_speed_set = PID_calc(yaw_angle, 0, Gimbal_Control.yaw_angle_error) + ff->yaw_velocity; /*叠加视觉前馈后的Yaw目标角速度，度/s*/
    yaw_speed_set = limit(yaw_speed_set, -yaw_max_speed_dps, yaw_max_speed_dps);
    torque = PID_calc(yaw_speed, frame->imu.INS_gyro[0] * RAD_TO_DEG * imu_yaw_sign, yaw_speed_set);
    torque = limit((torque + ff->yaw_torque) * yaw_output_sign, -ROBOT_YAW_MAX_TORQUE, ROBOT_YAW_MAX_TORQUE);
    Gimbal_Control.yaw_torque = torque;
}

/*计算Pitch MIT位置或位置、速度双环力矩，并限制机械边界外的输出*/
static void pitch_pid_cal(Gimbal_Data_t *frame, const PC_Feedforward_t *ff)
{
#ifdef PITCH_MIT_MODE
    fp32 offset_rad; /*Pitch外环给出的MIT位置偏移，rad*/
    fp32 command_relative; /*限幅后的Pitch相对机械水平位目标，度*/
    fp32 position; /*换算到DM电机输出轴的Pitch目标位置，rad*/
    fp32 velocity; /*Pitch MIT位置模式的视觉速度前馈，rad/s*/
    fp32 pitch_ff_torque; /*Pitch位置模式的视觉力矩前馈，Nm*/
#endif
#ifndef PITCH_MIT_MODE
    pid_type_def *pitch_speed; /*本周期使用的Pitch手动或自瞄速度环*/
    fp32 pitch_speed_set; /*力矩双环的Pitch目标角速度，度/s*/
    fp32 torque; /*PID及前馈合成后的目标力矩，Nm*/
#endif

    /*本周期使用的Pitch手动或自瞄角度环*/
    pid_type_def *pitch_angle =
        frame->ai ? &Gimbal_Control.pitch_ai_angle_pid : &Gimbal_Control.pitch_angle_pid;
#ifdef PITCH_MIT_MODE
    offset_rad = PID_calc(pitch_angle, 0, Gimbal_Control.pitch_angle_error);
    offset_rad = limit(offset_rad, -0.03f, 0.03f);

    command_relative = limit(frame->mechanical_pitch + offset_rad * RAD_TO_DEG,
                                  frame->calibration.pitch_min_deg, frame->calibration.pitch_max_deg);

    position = frame->pitch.DM_ecd + (command_relative - frame->mechanical_pitch) / RAD_TO_DEG *
                                              frame->calibration.pitch_encoder_sign;
    position = limit(position, P_MIN, P_MAX);
    Gimbal_Control.pitch_motor_set = position;

    velocity = limit(ff->pitch_velocity * frame->calibration.pitch_encoder_sign,
                          -pitch_max_speed_dps / RAD_TO_DEG, pitch_max_speed_dps / RAD_TO_DEG);

    pitch_ff_torque = limit(ff->pitch_torque * PITCH_MIT_PARAM[2], -pitch_max_ff_torque, pitch_max_ff_torque);
    velocity = pitch_limit(velocity * frame->calibration.pitch_encoder_sign,frame) *
               frame->calibration.pitch_encoder_sign;
    pitch_ff_torque = pitch_limit(pitch_ff_torque,frame);
    frame->pitch_position = position;
    frame->pitch_velocity = velocity;
    frame->pitch_torque = pitch_ff_torque * frame->calibration.pitch_encoder_sign;
#else

    pitch_speed = frame->ai ? &Gimbal_Control.pitch_ai_speed_pid : &Gimbal_Control.pitch_speed_pid;
    pitch_speed_set = PID_calc(pitch_angle,0,Gimbal_Control.pitch_angle_error) + ff->pitch_velocity*RAD_TO_DEG;
    pitch_speed_set = limit(pitch_speed_set,-pitch_max_speed_dps,pitch_max_speed_dps);
    pitch_speed_set = pitch_limit(pitch_speed_set,frame);

    torque = PID_calc(pitch_speed,frame->imu.INS_gyro[1]*RAD_TO_DEG*frame->calibration.imu_pitch_sign,
                           pitch_speed_set) + ff->pitch_torque;
    torque = limit(torque,-pitch_max_torque,pitch_max_torque);
    torque = pitch_limit(torque,frame);

    Gimbal_Control.pitch_motor_set = frame->pitch.DM_ecd;
    frame->pitch_position = frame->pitch.DM_ecd;
    frame->pitch_velocity = pitch_speed_set/RAD_TO_DEG*frame->calibration.pitch_encoder_sign;
    frame->pitch_torque = torque*frame->calibration.pitch_encoder_sign;
#endif
}

/*发送 Yaw 力矩和 Pitch MIT 指令。*/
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

/*到达Pitch机械边界时，只保留朝范围内的速度或力矩*/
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
