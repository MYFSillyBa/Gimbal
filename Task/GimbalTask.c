#include "GimbalTask.h"
#include "MainControlTask.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

#define RAD_TO_DEG 57.2957795f
#define REARM_TICKS 100u
#define TURN_DONE_DEG 5.0f

/* Angle loops: deg -> deg/s (yaw), deg -> rad offset (pitch MIT).
 * Yaw speed loop: deg/s -> N.m. Re-tune these initial gains on the new car. */
volatile fp32 YAW_ANGLE_PID[5]          = {4.0f, 0, 0.1f, ROBOT_YAW_MAX_SPEED_DPS, 0};
volatile fp32 YAW_SPEED_PID[5]          = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f};
volatile fp32 YAW_AI_ANGLE_PID[5]       = {4.0f, 0, 0.1f, ROBOT_YAW_MAX_SPEED_DPS, 0};
volatile fp32 YAW_AI_SPEED_PID[5]       = {0.012f, 0.0001f, 0, ROBOT_YAW_MAX_TORQUE, 0.2f};
volatile fp32 PITCH_ANGLE_PID[5]        = {4.0f, 0, 0, ROBOT_PITCH_MAX_SPEED_DPS, 0};
volatile fp32 PITCH_SPEED_PID[5]        = {0.012f, 0, 0, ROBOT_PITCH_MAX_TORQUE, 0};
volatile fp32 PITCH_AI_ANGLE_PID[5]     = {4.0f, 0, 0, ROBOT_PITCH_MAX_SPEED_DPS, 0};
volatile fp32 PITCH_AI_SPEED_PID[5]     = {0.012f, 0, 0, ROBOT_PITCH_MAX_TORQUE, 0};
volatile fp32 PITCH_MIT_PARAM[3]        = {20.0f, 0.5f, 0.0f};
volatile fp32 PITCH_MIT_ANGLE_PID[5]    = {0.006f, 0, 0, 0.03f, 0};
volatile fp32 PITCH_MIT_AI_ANGLE_PID[5] = {0.006f, 0, 0, 0.03f, 0};

volatile uint8_t Gimbal_turnaround_active;
volatile uint8_t Gimbal_reverse_flag;
volatile uint8_t Gimbal_left_90_active;
volatile uint8_t Gimbal_calibration_command;
volatile uint8_t Gimbal_calibration_result;
volatile Gimbal_Calibration_t Gimbal_Calibration = {
    ROBOT_GIMBAL_CALIBRATED, ROBOT_YAW_FORWARD_RAD, ROBOT_PITCH_LEVEL_RAD,
    ROBOT_PITCH_MIN_DEG, ROBOT_PITCH_MAX_DEG, ROBOT_PITCH_ENCODER_SIGN,
    ROBOT_IMU_PITCH_SIGN, ROBOT_IMU_PITCH_ZERO_DEG
};
Gimbal_Control_t Gimbal_Control;

extern FDCAN_HandleTypeDef hfdcan1;
static uint8_t enable_sent, previous_ai, service_divider;
static uint16_t rearm_ticks, turn_ticks;
static fp32 turn_remaining;
static volatile uint8_t left90_request;
static struct {
    uint8_t mask;
    fp32 level, lower, upper, level_imu, lower_imu, upper_imu;
} calibration_capture;
static const fp32 yaw_ff[6] = {0.1f,1,ROBOT_YAW_MAX_SPEED_DPS,0,1,0};
static const fp32 pitch_ff[6] = {0.1f,1,ROBOT_PITCH_MAX_SPEED_DPS / RAD_TO_DEG,0,1,0};

static fp32 limit(fp32 value, fp32 minimum, fp32 maximum)
{
    if (!isfinite(value)) return 0.0f;
    return fminf(fmaxf(value, minimum), maximum);
}

static fp32 wrap_degrees(fp32 value)
{
    return remainderf(value, 360.0f);
}

static fp32 wrap_radians(fp32 value)
{
    return remainderf(value, 6.283185307f);
}

static void pid_parameters(pid_type_def *pid, const volatile fp32 values[5])
{
    pid->Kp = values[0]; pid->Ki = values[1]; pid->Kd = values[2];
    pid->max_out = fabsf(values[3]); pid->max_iout = fabsf(values[4]);
}

static void pid_init_runtime(pid_type_def *pid, const volatile fp32 values[5])
{
    fp32 p[3] = {values[0], values[1], values[2]};
    PID_init(pid, PID_POSITION, p, fabsf(values[3]), fabsf(values[4]), 0, 0, 0);
}

static void clear_pid(void)
{
    PID_clear(&Gimbal_Control.yaw_angle_pid);
    PID_clear(&Gimbal_Control.yaw_speed_pid);
    PID_clear(&Gimbal_Control.yaw_ai_angle_pid);
    PID_clear(&Gimbal_Control.yaw_ai_speed_pid);
    PID_clear(&Gimbal_Control.pitch_angle_pid);
    PID_clear(&Gimbal_Control.pitch_ai_angle_pid);
}

static uint8_t calibration_valid(const Gimbal_Calibration_t *c)
{
    return (uint8_t)(c->ready != 0u && isfinite(c->yaw_forward_rad) &&
                     isfinite(c->pitch_level_rad) && isfinite(c->imu_pitch_zero_deg) &&
                     isfinite(c->pitch_min_deg) && isfinite(c->pitch_max_deg) &&
                     c->pitch_min_deg < 0 && c->pitch_max_deg > 0 &&
                     c->pitch_min_deg > -170 && c->pitch_max_deg < 170 &&
                     fabsf(c->pitch_encoder_sign) == 1.0f && fabsf(c->imu_pitch_sign) == 1.0f);
}

static void capture_calibration(const motor_measure_t *yaw, const motor_measure_t *pitch, const IMU_Data_t *imu)
{
    uint8_t command = Gimbal_calibration_command;
    if (command == 0u) return;
    Gimbal_calibration_command = 0u;
    Gimbal_calibration_result = 1u;
    if (Main_Control.Control_type != Security_Mode) {
        Gimbal_calibration_result = 3u; return;
    }
    if (command == 5u) {
        Gimbal_Calibration.ready = 0u; calibration_capture.mask = 0u; return;
    }
    if (yaw->init_flag || pitch->init_flag || imu->init_flag ||
        !isfinite(yaw->DM_ecd) || !isfinite(pitch->DM_ecd) || !isfinite(imu->INS_angle[1])) {
        Gimbal_calibration_result = 2u; return;
    }
    if (command == 1u) {
        Gimbal_Calibration.ready = 0u;
        Gimbal_Calibration.yaw_forward_rad = yaw->DM_ecd;
        calibration_capture.level = pitch->DM_ecd;
        calibration_capture.level_imu = imu->INS_angle[1];
        calibration_capture.mask = 1u;
    } else if ((command == 2u || command == 3u) && (calibration_capture.mask & 1u)) {
        if (command == 2u) {
            calibration_capture.lower = pitch->DM_ecd;
            calibration_capture.lower_imu = imu->INS_angle[1];
            calibration_capture.mask |= 2u;
        } else {
            calibration_capture.upper = pitch->DM_ecd;
            calibration_capture.upper_imu = imu->INS_angle[1];
            calibration_capture.mask |= 4u;
        }
    } else if (command == 4u && calibration_capture.mask == 7u) {
        fp32 low = wrap_radians(calibration_capture.lower - calibration_capture.level) * RAD_TO_DEG;
        fp32 high = wrap_radians(calibration_capture.upper - calibration_capture.level) * RAD_TO_DEG;
        fp32 sign = high > low ? 1.0f : -1.0f;
        Gimbal_Calibration_t c = {
            1u, Gimbal_Calibration.yaw_forward_rad, calibration_capture.level,
            low * sign + 1.0f, high * sign - 1.0f, sign,
            calibration_capture.upper_imu > calibration_capture.lower_imu ? 1.0f : -1.0f,
            calibration_capture.level_imu
        };
        if (!calibration_valid(&c) ||
            fabsf(calibration_capture.upper_imu - calibration_capture.lower_imu) < 2.0f) {
            Gimbal_calibration_result = 5u; return;
        }
        Gimbal_Calibration = c;
    } else {
        Gimbal_calibration_result = 4u;
    }
}

fp32 Gimbal_GetYawForwardRad(void)
{
    return Gimbal_Calibration.yaw_forward_rad;
}

uint8_t Gimbal_IsCalibrated(void)
{
    Gimbal_Calibration_t c;
    taskENTER_CRITICAL();
    c = Gimbal_Calibration;
    taskEXIT_CRITICAL();
    return calibration_valid(&c);
}

void Gimbal_RequestLeft90Toggle(void)
{
    left90_request ^= 1u;
}

static void sync_target(fp32 yaw, fp32 pitch)
{
    Gimbal_Control.yaw_set = yaw;
    Gimbal_Control.pitch_set = pitch;
    clear_pid();
}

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
    enable_sent = previous_ai = service_divider = 0u;
    rearm_ticks = 0u; turn_remaining = 0;
    Gimbal_turnaround_active = Gimbal_reverse_flag = Gimbal_left_90_active = left90_request = 0u;
}

void Gimbal_Step(void)
{
    motor_measure_t yaw, pitch;
    IMU_Data_t imu;
    PC_Data_t vision;
    Gimbal_Calibration_t calibration;
    taskENTER_CRITICAL();
    yaw = *Gimbal_Control.yaw_motor; pitch = *Gimbal_Control.pitch_motor;
    imu = mpu_data; vision = PC_data; calibration = Gimbal_Calibration;
    taskEXIT_CRITICAL();

    /* Pose telemetry remains available during calibration/inhibit. */
    if (service_divider++ >= 4u) { service_divider = 0u; SendData_PC(); }
    capture_calibration(&yaw, &pitch, &imu);
    fp32 yaw_feedback = imu.USE_GYRO_YAW * ROBOT_IMU_YAW_SIGN;
    fp32 pitch_feedback = (imu.INS_angle[1] - calibration.imu_pitch_zero_deg) * calibration.imu_pitch_sign;
    uint8_t permitted = (uint8_t)(Main_Control.Control_type == Control_Mode &&
        MainControl_IsOnline() && imu.init_flag == 0u && yaw.init_flag == 0u && pitch.init_flag == 0u &&
        yaw.ERR < 8u && pitch.ERR < 8u && calibration_valid(&calibration) &&
        BTB_Message.init_flag == 0u && BTB_Message.HP_state != 0u &&
        isfinite(yaw_feedback) && isfinite(pitch_feedback) &&
        isfinite(imu.INS_gyro[0]) && isfinite(yaw.DM_ecd) && isfinite(pitch.DM_ecd));

    if (permitted == 0u) {
        CAN_cmd_dm_disable(&hfdcan1, CAN1_DM_YAW_TX_ID);
        CAN_cmd_dm_disable(&hfdcan1, CAN1_DM_PITCH_TX_ID);
        enable_sent = previous_ai = 0u; rearm_ticks = 0u;
        Gimbal_Control.active = Gimbal_Control.ai_active = 0u;
        Gimbal_Control.yaw_torque = 0;
        Gimbal_turnaround_active = Gimbal_reverse_flag = Gimbal_left_90_active = left90_request = 0u;
        turn_remaining = 0; (void)Allow_TurnAround();
        sync_target(isfinite(yaw_feedback) ? yaw_feedback : 0, isfinite(pitch_feedback) ? pitch_feedback : 0);
        return;
    }
    if (enable_sent == 0u) {
        sync_target(yaw_feedback, pitch_feedback);
        CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_YAW_TX_ID);
        CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_PITCH_TX_ID);
        enable_sent = 1u; rearm_ticks = 0u;
    }
    if (rearm_ticks < REARM_TICKS) {
        /* Synchronize every cycle while power returns; never restore a stale target. */
        sync_target(yaw_feedback, pitch_feedback);
        if ((rearm_ticks % 25u) == 0u) {
            CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_YAW_TX_ID);
            CAN_cmd_dm_enable(&hfdcan1, CAN1_DM_PITCH_TX_ID);
        }
        CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_YAW_TX_ID, 0);
        CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_PITCH_TX_ID, 0);
        rearm_ticks++;
        return;
    }
    Gimbal_Control.active = 1u;
    uint8_t ai = (uint8_t)(Main_Control.Gimbal_mode == Gimbal_AI && vision.init_flag == 0u &&
                            vision.target_valid && (vision.raw_mode == 1u || vision.raw_mode == 2u) &&
                            isfinite(vision.yaw_target) && isfinite(vision.pitch_target));
    if (ai != previous_ai) sync_target(yaw_feedback, pitch_feedback);
    previous_ai = ai;

    if (ai && Gimbal_turnaround_active == 0u) {
        Gimbal_Control.yaw_set = yaw_feedback + wrap_degrees(vision.yaw_target * ROBOT_IMU_YAW_SIGN - yaw_feedback);
        Gimbal_Control.pitch_set = (vision.pitch_target - calibration.imu_pitch_zero_deg) * calibration.imu_pitch_sign;
    } else if (Gimbal_turnaround_active == 0u) {
        const RC_ctrl_t *rc = MainControl_GetNowInput();
        if (MainControl_IsKMOnline()) {
            Gimbal_Control.yaw_set -= (fp32)rc->x * 0.0025f;
            Gimbal_Control.pitch_set -= (fp32)rc->y * 0.0020f;
        } else {
            MainControl_StickInput_t sticks = MainControl_GetStickInput();
            Gimbal_Control.yaw_set -= (fp32)sticks.yaw * 0.0006f;
            Gimbal_Control.pitch_set -= (fp32)sticks.pitch * 0.0001f;
        }
    }
    if (Allow_TurnAround()) {
        turn_remaining = 180.0f;
        Gimbal_reverse_flag ^= 1u;
        Gimbal_turnaround_active = 1u; turn_ticks = 0u;
    }
    if (left90_request != 0u && Gimbal_turnaround_active == 0u) {
        left90_request = 0u;
        turn_remaining = Gimbal_left_90_active ? -90.0f : 90.0f;
        Gimbal_left_90_active ^= 1u;
        Gimbal_turnaround_active = 1u; turn_ticks = 0u;
    }
    if (Gimbal_turnaround_active != 0u) {
        fp32 step = limit(turn_remaining, -ROBOT_YAW_MAX_SPEED_DPS * ROBOT_CONTROL_DT,
                          ROBOT_YAW_MAX_SPEED_DPS * ROBOT_CONTROL_DT);
        Gimbal_Control.yaw_set += step;
        turn_remaining -= step;
        if ((fabsf(turn_remaining) < 0.01f &&
             fabsf(wrap_degrees(Gimbal_Control.yaw_set - yaw_feedback)) < TURN_DONE_DEG) ||
            ++turn_ticks >= 2500u) Gimbal_turnaround_active = 0u;
        ai = 0u;
    }
    fp32 mechanical_pitch = wrap_radians(pitch.DM_ecd - calibration.pitch_level_rad) *
                            RAD_TO_DEG * calibration.pitch_encoder_sign;
    Gimbal_Control.aim_yaw_error = wrap_degrees(Gimbal_Control.yaw_set - yaw_feedback);
    Gimbal_Control.aim_pitch_error = Gimbal_Control.pitch_set - pitch_feedback;
    fp32 relative_target = mechanical_pitch + Gimbal_Control.pitch_set - pitch_feedback;
    Gimbal_Control.aim_target_reachable = (uint8_t)(ai && relative_target >= calibration.pitch_min_deg &&
                                                   relative_target <= calibration.pitch_max_deg);
    relative_target = limit(relative_target, calibration.pitch_min_deg, calibration.pitch_max_deg);
    Gimbal_Control.pitch_set = pitch_feedback + relative_target - mechanical_pitch;
    Gimbal_Control.yaw_set = yaw_feedback + wrap_degrees(Gimbal_Control.yaw_set - yaw_feedback);
    Gimbal_Control.yaw_angle_error = wrap_degrees(Gimbal_Control.yaw_set - yaw_feedback);
    Gimbal_Control.pitch_angle_error = Gimbal_Control.pitch_set - pitch_feedback;
    Gimbal_Control.ai_active = ai;
    Gimbal_Control.vision_seq = vision.frame_seq;

    pid_parameters(&Gimbal_Control.yaw_angle_pid, YAW_ANGLE_PID);
    pid_parameters(&Gimbal_Control.yaw_speed_pid, YAW_SPEED_PID);
    pid_parameters(&Gimbal_Control.yaw_ai_angle_pid, YAW_AI_ANGLE_PID);
    pid_parameters(&Gimbal_Control.yaw_ai_speed_pid, YAW_AI_SPEED_PID);
    pid_parameters(&Gimbal_Control.pitch_angle_pid, PITCH_MIT_ANGLE_PID);
    pid_parameters(&Gimbal_Control.pitch_ai_angle_pid, PITCH_MIT_AI_ANGLE_PID);
    pid_type_def *yaw_angle = ai ? &Gimbal_Control.yaw_ai_angle_pid : &Gimbal_Control.yaw_angle_pid;
    pid_type_def *yaw_speed = ai ? &Gimbal_Control.yaw_ai_speed_pid : &Gimbal_Control.yaw_speed_pid;
    pid_type_def *pitch_angle = ai ? &Gimbal_Control.pitch_ai_angle_pid : &Gimbal_Control.pitch_angle_pid;
    PC_Feedforward_t ff;
    PC_calculate_feedforward(&vision, ai, yaw_ff, pitch_ff, &ff);
    ff.yaw_velocity *= ROBOT_IMU_YAW_SIGN;
    ff.yaw_torque *= ROBOT_IMU_YAW_SIGN;
    ff.pitch_velocity *= calibration.imu_pitch_sign;
    ff.pitch_torque *= calibration.imu_pitch_sign;
    fp32 yaw_speed_set = PID_calc(yaw_angle, 0, Gimbal_Control.yaw_angle_error) + ff.yaw_velocity;
    yaw_speed_set = limit(yaw_speed_set, -ROBOT_YAW_MAX_SPEED_DPS, ROBOT_YAW_MAX_SPEED_DPS);
    fp32 torque = PID_calc(yaw_speed, imu.INS_gyro[0] * RAD_TO_DEG * ROBOT_IMU_YAW_SIGN, yaw_speed_set);
    torque = limit((torque + ff.yaw_torque) * ROBOT_YAW_OUTPUT_SIGN,
                   -ROBOT_YAW_MAX_TORQUE, ROBOT_YAW_MAX_TORQUE);
    Gimbal_Control.yaw_torque = torque;
    fp32 offset_rad = PID_calc(pitch_angle, 0, Gimbal_Control.pitch_angle_error);
    offset_rad = limit(offset_rad, -0.03f, 0.03f);
    fp32 command_relative = limit(mechanical_pitch + offset_rad * RAD_TO_DEG,
                                 calibration.pitch_min_deg, calibration.pitch_max_deg);
    fp32 position = pitch.DM_ecd + (command_relative - mechanical_pitch) / RAD_TO_DEG *
                    calibration.pitch_encoder_sign;
    position = limit(position, P_MIN, P_MAX);
    Gimbal_Control.pitch_motor_set = position;
    fp32 velocity = limit(ff.pitch_velocity * calibration.pitch_encoder_sign,
                         -ROBOT_PITCH_MAX_SPEED_DPS / RAD_TO_DEG, ROBOT_PITCH_MAX_SPEED_DPS / RAD_TO_DEG);
    fp32 pitch_ff_torque = limit(ff.pitch_torque * PITCH_MIT_PARAM[2],
                               -ROBOT_PITCH_MAX_TORQUE, ROBOT_PITCH_MAX_TORQUE);
    if (mechanical_pitch >= calibration.pitch_max_deg - 0.5f) {
        velocity = fminf(velocity * calibration.pitch_encoder_sign, 0) * calibration.pitch_encoder_sign;
        pitch_ff_torque = fminf(pitch_ff_torque, 0);
    } else if (mechanical_pitch <= calibration.pitch_min_deg + 0.5f) {
        velocity = fmaxf(velocity * calibration.pitch_encoder_sign, 0) * calibration.pitch_encoder_sign;
        pitch_ff_torque = fmaxf(pitch_ff_torque, 0);
    }
    CAN_cmd_dm_mit_current(&hfdcan1, CAN1_DM_YAW_TX_ID, torque);
    CAN_cmd_dm_mit(&hfdcan1, CAN1_DM_PITCH_TX_ID, position, velocity,
                   limit(PITCH_MIT_PARAM[0], 0, 500), limit(PITCH_MIT_PARAM[1], 0.05f, 5),
                   pitch_ff_torque * calibration.pitch_encoder_sign);
}

uint8_t Gimbal_AutoFireReady(void)
{
    return (uint8_t)(Gimbal_Control.active && Gimbal_Control.ai_active && Gimbal_Control.aim_target_reachable &&
        Main_Control.Gimbal_mode == Gimbal_AI && MainControl_IsOnline() &&
        mpu_data.init_flag == 0u && gimbal_motor[0].init_flag == 0u && gimbal_motor[1].init_flag == 0u &&
        gimbal_motor[0].ERR < 8u && gimbal_motor[1].ERR < 8u &&
        BTB_Message.init_flag == 0u && BTB_Message.HP_state != 0u &&
        PC_target_available() && PC_data.fire_ready && PC_data.frame_seq == Gimbal_Control.vision_seq &&
        fabsf(Gimbal_Control.aim_yaw_error) <= 1.5f && fabsf(Gimbal_Control.aim_pitch_error) <= 1.5f);
}

void GimbalTask(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    Gimbal_Init();
    for (;;) {
        Gimbal_Step();
        vTaskDelayUntil(&last_wake, period);
    }
}
