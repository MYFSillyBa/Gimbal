#include "GimbalTask.h"
#include "MainControlTask.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

typedef enum
{
    mid = 0,   /*保持不变*/
    down = 1,  /*下降*/
    up = 2     /*上升*/
} Pitch_fold_t;  /*折叠云台状态*/

fp32 pitch_fold_length = 0.0f;    /*折叠云台上下高度*/
Pitch_fold_t pitch_fold_flag = mid;

fp32 fold_lower_limit = 0.0f;  /*折叠云台下限位*/
fp32 fold_high_limit = 0.0f;   /*折叠云台上限位*/

fp32 pitch_prefold_limit[2] = {0.0f,0.0f};   /*pitch折叠前上、下限位*/
fp32 pitch_afterfold_limit[2] = {0.0f,0.0f}; /*pitch折叠后上、下限位*/

static const fp32 RAD_TO_DEG = 57.2957795f;
enum
{
    REARM_TICKS = 100,
    TURN_TIMEOUT_TICKS = 2500
};
static const fp32 TURN_DONE_DEG = 5.0f;

/* 控制周期和初始输出限制；新车 PID 仍需实测整定。 */
static const fp32 yaw_max_speed_dps = 120.0f;
static const fp32 pitch_max_speed_dps = 45.0f;
static const fp32 pitch_max_ff_torque = 1.0f;
static const fp32 control_period_s = 0.002f;
static const fp32 imu_yaw_sign = 1.0f;
static const fp32 yaw_output_sign = 1.0f;

/* PID 数组依次为 Kp、Ki、Kd、输出限幅、积分限幅。Yaw 输出 Nm，Pitch 外环输出 rad 偏移。 */
volatile fp32 YAW_ANGLE_PID[5] = {4.0f, 0, 0.1f, yaw_max_speed_dps, 0};
volatile fp32 YAW_SPEED_PID[5] = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f};

volatile fp32 YAW_AI_ANGLE_PID[5] = {4.0f, 0, 0.1f, yaw_max_speed_dps, 0};
volatile fp32 YAW_AI_SPEED_PID[5] = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f};

volatile fp32 PITCH_MIT_PARAM[3] = {20.0f, 0.5f, 0.0f};
volatile fp32 PITCH_MIT_ANGLE_PID[5] = {0.006f, 0, 0, 0.03f, 0};
volatile fp32 PITCH_MIT_AI_ANGLE_PID[5] = {0.006f, 0, 0, 0.03f, 0};

volatile uint8_t Gimbal_turnaround_active;
volatile uint8_t Gimbal_reverse_flag;
volatile uint8_t Gimbal_left_90_active;
volatile uint8_t Gimbal_calibration_command;
volatile uint8_t Gimbal_calibration_result;
/* 新车未标定；采点成功后把实测值填回这里，最后将 ready 改为 1。 */
volatile Gimbal_Calibration_t Gimbal_Calibration = {
    .ready = 0u,
    .yaw_forward_rad = 0.89411974f, /* 旧车中位，仅供采点前查看。 */
    .pitch_level_rad = 0.0f,
    .pitch_min_deg = -10.0f,
    .pitch_max_deg = 10.0f,
    .pitch_encoder_sign = 1.0f,
    .imu_pitch_sign = 1.0f,
    .imu_pitch_zero_deg = 0.0f,
};
Gimbal_Control_t Gimbal_Control;

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan3;
static uint8_t enable_sent, previous_ai, service_divider;
static uint16_t rearm_ticks, turn_ticks;
static fp32 turn_remaining;
static volatile uint8_t left90_request;
static struct
{
    uint8_t mask;
    fp32 level, lower, upper, level_imu, lower_imu, upper_imu;
} calibration_capture;
static const fp32 yaw_ff[6] = {0.1f, 1, yaw_max_speed_dps, 0, 1, 0};
static const fp32 pitch_ff[6] = {0.1f, 1, pitch_max_speed_dps / RAD_TO_DEG, 0, 1, 0};

/*检测Pitch折叠按键是否按下，并更新对应状态*/
static void Is_pitchfoldKEY_pressed(void)
{
  pitch_fold_flag = mid;
  if((!MainControl_KeyCheck(KEY_Q)&&MainControl_KeyCheck(KEY_E)) || (MainControl_KeyCheck(KEY_Q)&&MainControl_KeyCheck(KEY_E))) //Q&E或E
  {
    pitch_fold_flag = down;
  }
  else if(MainControl_KeyCheck(KEY_Q)&&!MainControl_KeyCheck(KEY_E))   //Q
  {
    pitch_fold_flag = up;
  }
  else
  {
    pitch_fold_flag = mid;
  }
}

/*计算Pitch折叠长度并更新*/
void Pitch_Fold_cal(void)
{
  Is_pitchfoldKEY_pressed();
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
    pitch_fold_length += 0.0f;
  }
}

/* 限制有限数值范围，非有限输入返回零。 */
static fp32 limit(fp32 value, fp32 minimum, fp32 maximum)
{
    if (!isfinite(value))
        return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

/* 把角度误差归一化到正负 180 度。 */
static fp32 wrap_degrees(fp32 value)
{
    return remainderf(value, 360.0f);
}

/* 把弧度误差归一化到正负 π。 */
static fp32 wrap_radians(fp32 value)
{
    return remainderf(value, 6.283185307f);
}

/* 把调试参数同步到正在运行的 PID。 */
static void pid_parameters(pid_type_def *pid, const volatile fp32 values[5])
{
    pid->Kp = values[0];
    pid->Ki = values[1];
    pid->Kd = values[2];
    pid->max_out = fabsf(values[3]);
    pid->max_iout = fabsf(values[4]);
}

/* 根据可调参数初始化一个 PID。 */
static void pid_init_runtime(pid_type_def *pid, const volatile fp32 values[5])
{
    fp32 p[3] = {values[0], values[1], values[2]};
    PID_init(pid, PID_POSITION, p, fabsf(values[3]), fabsf(values[4]), 0, 0, 0);
}

/* 清空云台各控制环的历史误差和积分。 */
static void clear_pid(void)
{
    PID_clear(&Gimbal_Control.yaw_angle_pid);
    PID_clear(&Gimbal_Control.yaw_speed_pid);
    PID_clear(&Gimbal_Control.yaw_ai_angle_pid);
    PID_clear(&Gimbal_Control.yaw_ai_speed_pid);
    PID_clear(&Gimbal_Control.pitch_angle_pid);
    PID_clear(&Gimbal_Control.pitch_ai_angle_pid);
}

/* 检查机械标定的范围、方向和有限性。 */
static uint8_t calibration_valid(const Gimbal_Calibration_t *c)
{
    return (uint8_t)(c->ready != 0u && isfinite(c->yaw_forward_rad) && isfinite(c->pitch_level_rad) &&
                     isfinite(c->imu_pitch_zero_deg) && isfinite(c->pitch_min_deg) &&
                     isfinite(c->pitch_max_deg) && c->pitch_min_deg < 0 && c->pitch_max_deg > 0 &&
                     c->pitch_min_deg > -170 && c->pitch_max_deg < 170 &&
                     fabsf(c->pitch_encoder_sign) == 1.0f && fabsf(c->imu_pitch_sign) == 1.0f);
}

/* 仅在安全模式处理水平位、限位采点及标定应用命令。 */
static void capture_calibration(const motor_measure_t *yaw, const motor_measure_t *pitch,
                                const IMU_Data_t *imu)
{
    uint8_t command = Gimbal_calibration_command;
    if (command == 0u)
        return;
    Gimbal_calibration_command = 0u;
    Gimbal_calibration_result = 1u;
    if (Main_Control.Control_type != Security_Mode)
    {
        Gimbal_calibration_result = 3u;
        return;
    }
    if (command == 5u)
    {
        Gimbal_Calibration.ready = 0u;
        calibration_capture.mask = 0u;
        return;
    }
    if (yaw->init_flag || pitch->init_flag || imu->init_flag || !isfinite(yaw->DM_ecd) ||
        !isfinite(pitch->DM_ecd) || !isfinite(imu->INS_angle[1]))
    {
        Gimbal_calibration_result = 2u;
        return;
    }
    if (command == 1u)
    {
        Gimbal_Calibration.ready = 0u;
        Gimbal_Calibration.yaw_forward_rad = yaw->DM_ecd;
        calibration_capture.level = pitch->DM_ecd;
        calibration_capture.level_imu = imu->INS_angle[1];
        calibration_capture.mask = 1u;
    }
    else if ((command == 2u || command == 3u) && (calibration_capture.mask & 1u))
    {
        if (command == 2u)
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
    else if (command == 4u && calibration_capture.mask == 7u)
    {
        fp32 low = wrap_radians(calibration_capture.lower - calibration_capture.level) * RAD_TO_DEG;
        fp32 high = wrap_radians(calibration_capture.upper - calibration_capture.level) * RAD_TO_DEG;
        fp32 sign = high > low ? 1.0f : -1.0f;
        Gimbal_Calibration_t c = {1u,
                                  Gimbal_Calibration.yaw_forward_rad,
                                  calibration_capture.level,
                                  low * sign + 1.0f,
                                  high * sign - 1.0f,
                                  sign,
                                  calibration_capture.upper_imu > calibration_capture.lower_imu ? 1.0f
                                                                                                : -1.0f,
                                  calibration_capture.level_imu};
        if (!calibration_valid(&c) ||
            fabsf(calibration_capture.upper_imu - calibration_capture.lower_imu) < 2.0f)
        {
            Gimbal_calibration_result = 5u;
            return;
        }
        Gimbal_Calibration = c;
    }
    else
    {
        Gimbal_calibration_result = 4u;
    }
}

/* 读取 Yaw 正前方中位，单位 rad。 */
fp32 Gimbal_GetYawForwardRad(void)
{
    return Gimbal_Calibration.yaw_forward_rad;
}

/* 读取标定快照并检查是否可用于控制。 */
uint8_t Gimbal_IsCalibrated(void)
{
    Gimbal_Calibration_t c;
    taskENTER_CRITICAL();
    c = Gimbal_Calibration;
    taskEXIT_CRITICAL();
    return calibration_valid(&c);
}

/* 提交一次左转 90 度或回正请求。 */
void Gimbal_RequestLeft90Toggle(void)
{
    left90_request ^= 1u;
}

/* 将云台目标同步到当前姿态，并清空 PID 历史。 */
static void sync_target(fp32 yaw, fp32 pitch)
{
    Gimbal_Control.yaw_set = yaw;
    Gimbal_Control.pitch_set = pitch;
    clear_pid();
}

/* 绑定云台电机并初始化控制环和动作状态。 */
void Gimbal_Init(void)
{
    memset(&Gimbal_Control, 0, sizeof(Gimbal_Control));
    Gimbal_Control.yaw_motor = get_Gimbal_yaw_motor_measure_point();
    Gimbal_Control.pitch_motor = get_Gimbal_pitch_motor_measure_point();
    pid_init_runtime(&Gimbal_Control.yaw_angle_pid, YAW_ANGLE_PID);
    pid_init_runtime(&Gimbal_Control.yaw_speed_pid, YAW_SPEED_PID);
    pid_init_runtime(&Gimbal_Control.yaw_ai_angle_pid, YAW_AI_ANGLE_PID);
    pid_init_runtime(&Gimbal_Control.yaw_ai_speed_pid, YAW_AI_SPEED_PID);
    pid_init_runtime(&Gimbal_Control.pitch_angle_pid, PITCH_MIT_ANGLE_PID);
    pid_init_runtime(&Gimbal_Control.pitch_ai_angle_pid, PITCH_MIT_AI_ANGLE_PID);
    enable_sent = 0u;
    previous_ai = 0u;
    service_divider = 0u;
    rearm_ticks = 0u;
    turn_remaining = 0;
    Gimbal_turnaround_active = 0u;
    Gimbal_reverse_flag = 0u;
    Gimbal_left_90_active = 0u;
    left90_request = 0u;
}

typedef struct
{
    motor_measure_t yaw, pitch;
    IMU_Data_t imu;
    PC_Data_t vision;
    Gimbal_Calibration_t calibration;
    fp32 yaw_feedback, pitch_feedback, mechanical_pitch;
    uint8_t ai;
    fp32 pitch_position, pitch_velocity, pitch_torque;
} gimbal_frame_t;

/* 读取同一时刻的电机、IMU、视觉及标定快照并换算反馈。 */
static void gimbal_read_feedback(gimbal_frame_t *frame)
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
static void gimbal_service_telemetry(void)
{
    if (service_divider++ >= 4u)
    {
        service_divider = 0u;
        SendData_PC();
    }
}

/* 检查遥控、反馈、标定、故障和血量是否允许云台输出。 */
static uint8_t gimbal_output_allowed(const gimbal_frame_t *frame)
{
    return (uint8_t)(Main_Control.Control_type == Control_Mode && MainControl_IsOnline() &&
                     frame->imu.init_flag == 0u && frame->yaw.init_flag == 0u &&
                     frame->pitch.init_flag == 0u && frame->yaw.ERR < 8u && frame->pitch.ERR < 8u &&
                     calibration_valid(&frame->calibration) && BTB_Message.init_flag == 0u &&
                     BTB_Message.HP_state != 0u && isfinite(frame->yaw_feedback) &&
                     isfinite(frame->pitch_feedback) && isfinite(frame->imu.INS_gyro[0]) &&
                     isfinite(frame->yaw.DM_ecd) && isfinite(frame->pitch.DM_ecd));
}

/* 失能两轴并清除自动动作，目标跟随当前姿态。 */
static void gimbal_stop(const gimbal_frame_t *frame)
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
    sync_target(isfinite(frame->yaw_feedback) ? frame->yaw_feedback : 0,
                isfinite(frame->pitch_feedback) ? frame->pitch_feedback : 0);
}

/* 重发使能并保持零力矩 200 ms，返回是否已完成等待。 */
static uint8_t gimbal_rearm(const gimbal_frame_t *frame)
{
    if (enable_sent == 0u)
    {
        sync_target(frame->yaw_feedback, frame->pitch_feedback);
        CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_YAW_TX_ID);
        CAN_cmd_dm_enable(&hfdcan3, CAN3_DM_PITCH_TX_ID);
        enable_sent = 1u;
        rearm_ticks = 0u;
    }
    if (rearm_ticks < REARM_TICKS)
    {
        /* 上电等待期间持续跟随当前姿态，避免恢复旧目标时突然转动。 */
        sync_target(frame->yaw_feedback, frame->pitch_feedback);
        if ((rearm_ticks % 25u) == 0u)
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

/* 选择有效的自瞄目标，切换控制模式时同步目标。 */
static void gimbal_select_aim_mode(gimbal_frame_t *frame)
{
    frame->ai = (uint8_t)(Main_Control.Gimbal_mode == Gimbal_AI && frame->vision.init_flag == 0u &&
                          frame->vision.target_valid &&
                          (frame->vision.raw_mode == 1u || frame->vision.raw_mode == 2u) &&
                          isfinite(frame->vision.yaw_target) && isfinite(frame->vision.pitch_target));
    if (frame->ai != previous_ai)
        sync_target(frame->yaw_feedback, frame->pitch_feedback);
    previous_ai = frame->ai;
}

/* 从视觉、鼠标或摇杆更新云台目标角度。 */
static void gimbal_update_target(const gimbal_frame_t *frame)
{
    if (frame->ai && Gimbal_turnaround_active == 0u)
    {
        Gimbal_Control.yaw_set =
            frame->yaw_feedback + wrap_degrees(frame->vision.yaw_target * imu_yaw_sign - frame->yaw_feedback);
        Gimbal_Control.pitch_set = (frame->vision.pitch_target - frame->calibration.imu_pitch_zero_deg) *
                                   frame->calibration.imu_pitch_sign;
    }
    else if (Gimbal_turnaround_active == 0u)
    {
        const RC_ctrl_t *rc = MainControl_GetNowInput();
        if (MainControl_IsKMOnline())
        {
            Gimbal_Control.yaw_set -= (fp32)rc->x * 0.0025f;
            Gimbal_Control.pitch_set -= (fp32)rc->y * 0.0020f;
        }
        else
        {
            MainControl_StickInput_t sticks = MainControl_GetStickInput();
            Gimbal_Control.yaw_set -= (fp32)sticks.yaw * 0.0006f;
            Gimbal_Control.pitch_set -= (fp32)sticks.pitch * 0.0001f;
        }
    }
}

/* 推进掉头或左转动作，返回本周期是否由转向动作接管。 */
static uint8_t gimbal_update_turn(const gimbal_frame_t *frame)
{
    if (Allow_TurnAround())
    {
        turn_remaining = 180.0f;
        Gimbal_reverse_flag ^= 1u;
        Gimbal_turnaround_active = 1u;
        turn_ticks = 0u;
    }
    if (left90_request != 0u && Gimbal_turnaround_active == 0u)
    {
        left90_request = 0u;
        turn_remaining = Gimbal_left_90_active ? -90.0f : 90.0f;
        Gimbal_left_90_active ^= 1u;
        Gimbal_turnaround_active = 1u;
        turn_ticks = 0u;
    }
    if (Gimbal_turnaround_active != 0u)
    {
        fp32 step = limit(turn_remaining, -yaw_max_speed_dps * control_period_s,
                          yaw_max_speed_dps * control_period_s);
        Gimbal_Control.yaw_set += step;
        turn_remaining -= step;
        if ((fabsf(turn_remaining) < 0.01f &&
             fabsf(wrap_degrees(Gimbal_Control.yaw_set - frame->yaw_feedback)) < TURN_DONE_DEG) ||
            ++turn_ticks >= TURN_TIMEOUT_TICKS)
            Gimbal_turnaround_active = 0u;
        return 1u;
    }
    return 0u;
}

/* 检查原始自瞄目标可达性，并按机械范围限制控制目标。 */
static void gimbal_limit_target(gimbal_frame_t *frame)
{
    frame->mechanical_pitch = wrap_radians(frame->pitch.DM_ecd - frame->calibration.pitch_level_rad) *
                              RAD_TO_DEG * frame->calibration.pitch_encoder_sign;
    Gimbal_Control.aim_yaw_error = wrap_degrees(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.aim_pitch_error = Gimbal_Control.pitch_set - frame->pitch_feedback;
    fp32 relative_target = frame->mechanical_pitch + Gimbal_Control.pitch_set - frame->pitch_feedback;
    Gimbal_Control.aim_target_reachable =
        (uint8_t)(frame->ai && relative_target >= frame->calibration.pitch_min_deg &&
                  relative_target <= frame->calibration.pitch_max_deg);
    relative_target =
        limit(relative_target, frame->calibration.pitch_min_deg, frame->calibration.pitch_max_deg);
    Gimbal_Control.pitch_set = frame->pitch_feedback + relative_target - frame->mechanical_pitch;
    Gimbal_Control.yaw_set = frame->yaw_feedback + wrap_degrees(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.yaw_angle_error = wrap_degrees(Gimbal_Control.yaw_set - frame->yaw_feedback);
    Gimbal_Control.pitch_angle_error = Gimbal_Control.pitch_set - frame->pitch_feedback;
    Gimbal_Control.ai_active = frame->ai;
    Gimbal_Control.vision_seq = frame->vision.frame_seq;
}

/* 同步手动和自瞄控制环的在线调试参数。 */
static void gimbal_update_pid_parameters(void)
{
    pid_parameters(&Gimbal_Control.yaw_angle_pid, YAW_ANGLE_PID);
    pid_parameters(&Gimbal_Control.yaw_speed_pid, YAW_SPEED_PID);
    pid_parameters(&Gimbal_Control.yaw_ai_angle_pid, YAW_AI_ANGLE_PID);
    pid_parameters(&Gimbal_Control.yaw_ai_speed_pid, YAW_AI_SPEED_PID);
    pid_parameters(&Gimbal_Control.pitch_angle_pid, PITCH_MIT_ANGLE_PID);
    pid_parameters(&Gimbal_Control.pitch_ai_angle_pid, PITCH_MIT_AI_ANGLE_PID);
}

/* 计算视觉速度和力矩前馈并转换到控制轴方向。 */
static PC_Feedforward_t gimbal_calculate_feedforward(const gimbal_frame_t *frame)
{
    PC_Feedforward_t ff;

    PC_calculate_feedforward(&frame->vision, frame->ai, yaw_ff, pitch_ff, &ff);
    ff.yaw_velocity *= imu_yaw_sign;
    ff.yaw_torque *= imu_yaw_sign;
    ff.pitch_velocity *= frame->calibration.imu_pitch_sign;
    ff.pitch_torque *= frame->calibration.imu_pitch_sign;
    return ff;
}

/* 通过角度、速度串级 PID 计算限幅后的 Yaw 力矩。 */
static void gimbal_calculate_yaw(const gimbal_frame_t *frame, const PC_Feedforward_t *ff)
{
    pid_type_def *yaw_angle = frame->ai ? &Gimbal_Control.yaw_ai_angle_pid : &Gimbal_Control.yaw_angle_pid;
    pid_type_def *yaw_speed = frame->ai ? &Gimbal_Control.yaw_ai_speed_pid : &Gimbal_Control.yaw_speed_pid;
    fp32 yaw_speed_set = PID_calc(yaw_angle, 0, Gimbal_Control.yaw_angle_error) + ff->yaw_velocity;
    yaw_speed_set = limit(yaw_speed_set, -yaw_max_speed_dps, yaw_max_speed_dps);
    fp32 torque = PID_calc(yaw_speed, frame->imu.INS_gyro[0] * RAD_TO_DEG * imu_yaw_sign, yaw_speed_set);
    torque = limit((torque + ff->yaw_torque) * yaw_output_sign, -ROBOT_YAW_MAX_TORQUE, ROBOT_YAW_MAX_TORQUE);
    Gimbal_Control.yaw_torque = torque;
}

/* 计算 Pitch MIT 位置及前馈，并限制机械边界外的输出。 */
static void gimbal_calculate_pitch(gimbal_frame_t *frame, const PC_Feedforward_t *ff)
{
    pid_type_def *pitch_angle =
        frame->ai ? &Gimbal_Control.pitch_ai_angle_pid : &Gimbal_Control.pitch_angle_pid;
    fp32 offset_rad = PID_calc(pitch_angle, 0, Gimbal_Control.pitch_angle_error);
    offset_rad = limit(offset_rad, -0.03f, 0.03f);
    fp32 command_relative = limit(frame->mechanical_pitch + offset_rad * RAD_TO_DEG,
                                  frame->calibration.pitch_min_deg, frame->calibration.pitch_max_deg);
    fp32 position = frame->pitch.DM_ecd + (command_relative - frame->mechanical_pitch) / RAD_TO_DEG *
                                              frame->calibration.pitch_encoder_sign;
    position = limit(position, P_MIN, P_MAX);
    Gimbal_Control.pitch_motor_set = position;
    fp32 velocity = limit(ff->pitch_velocity * frame->calibration.pitch_encoder_sign,
                          -pitch_max_speed_dps / RAD_TO_DEG, pitch_max_speed_dps / RAD_TO_DEG);
    fp32 pitch_ff_torque =
        limit(ff->pitch_torque * PITCH_MIT_PARAM[2], -pitch_max_ff_torque, pitch_max_ff_torque);
    if (frame->mechanical_pitch >= frame->calibration.pitch_max_deg - 0.5f)
    {
        velocity = fminf(velocity * frame->calibration.pitch_encoder_sign, 0) *
                   frame->calibration.pitch_encoder_sign;
        pitch_ff_torque = fminf(pitch_ff_torque, 0);
    }
    else if (frame->mechanical_pitch <= frame->calibration.pitch_min_deg + 0.5f)
    {
        velocity = fmaxf(velocity * frame->calibration.pitch_encoder_sign, 0) *
                   frame->calibration.pitch_encoder_sign;
        pitch_ff_torque = fmaxf(pitch_ff_torque, 0);
    }
    frame->pitch_position = position;
    frame->pitch_velocity = velocity;
    frame->pitch_torque = pitch_ff_torque * frame->calibration.pitch_encoder_sign;
}

/* 发送 Yaw 力矩和 Pitch MIT 指令。 */
static void gimbal_send_motor_commands(const gimbal_frame_t *frame)
{
    CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_YAW_TX_ID, Gimbal_Control.yaw_torque);
    CAN_cmd_dm_mit(&hfdcan3, CAN3_DM_PITCH_TX_ID, frame->pitch_position, frame->pitch_velocity,
                   limit(PITCH_MIT_PARAM[0], 0, 500), limit(PITCH_MIT_PARAM[1], 0.05f, 5),
                   frame->pitch_torque);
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

/* 每 2 ms 调度一次云台控制。按反馈、许可、目标和输出的顺序执行一次云台控制。 */
void GimbalTask(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    Gimbal_Init();
    for (;;)
    {
        gimbal_frame_t frame;
        gimbal_read_feedback(&frame);
        gimbal_service_telemetry();
        capture_calibration(&frame.yaw, &frame.pitch, &frame.imu);
        if (gimbal_output_allowed(&frame) == 0u)
        {
            gimbal_stop(&frame);
            return;
        }
        if (gimbal_rearm(&frame) == 0u)
            return;

        Gimbal_Control.active = 1u;
        gimbal_select_aim_mode(&frame);
        gimbal_update_target(&frame);
        if (gimbal_update_turn(&frame) != 0u)
        {
            frame.ai = 0u;
        }
        gimbal_limit_target(&frame);
        gimbal_update_pid_parameters();
        PC_Feedforward_t ff = gimbal_calculate_feedforward(&frame);
        gimbal_calculate_yaw(&frame, &ff);
        gimbal_calculate_pitch(&frame, &ff);
        gimbal_send_motor_commands(&frame);
        vTaskDelayUntil(&last_wake, period);
    }
}
