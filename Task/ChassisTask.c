#include "ChassisTask.h"
#include "BSP_FDCAN.h"
#include "MainControlTask.h"
#include "FreeRTOS.h"
#include "task.h"

static fp32 key_vx;
static fp32 key_vy;
static fp32 gyro_phase;

static const fp32 Chassis_Follow_PID[5] = {-18.0f, 0.0f, -70.0f, 5100.0f, 2000.0f};

Chassis_Control_t Chassis_Control;

/* 限制键盘平移指令的最大幅值。 */
static fp32 chassis_limit_speed(fp32 value, fp32 min_max)
{
    if (value < -min_max)
        return -min_max;
    if (value > min_max)
        return min_max;
    return value;
}

/* 松开按键后逐步减小单轴速度指令。 */
static fp32 decay_axis(fp32 value)
{
    if (value > CHASSIS_KEY_DECAY)
    {
        return value - CHASSIS_KEY_DECAY;
    }
    if (value < -CHASSIS_KEY_DECAY)
    {
        return value + CHASSIS_KEY_DECAY;
    }

    return 0.0f;
}

/* 根据正反向按键更新单轴速度指令。 */
static fp32 keyboard_axis(uint8_t positive_key, uint8_t negative_key, fp32 current)
{
    if (positive_key != 0u)
    {
        current += CHASSIS_KEY_STEP;
    }
    if (negative_key != 0u)
    {
        current -= CHASSIS_KEY_STEP;
    }
    if (positive_key == 0u && negative_key == 0u)
    {
        current = decay_axis(current);
    }

    return chassis_limit_speed(current, CHASSIS_KEY_MAX);
}

/* 绑定 Yaw 反馈并初始化底盘跟随 PID。 */
static void chassis_follow_init(Chassis_Control_t *ctrl)
{
    ctrl->yaw_motor = get_Gimbal_yaw_motor_measure_point();
    PID_init(&ctrl->follow_pid, PID_D_separate, Chassis_Follow_PID, Chassis_Follow_PID[3],
             Chassis_Follow_PID[4], 0.0f, 0.0f, 80.0f);
}

/* 将相对角度归一化到正负 π。 */
static fp32 wrap_pi(fp32 angle)
{
    while (angle > CHASSIS_PI)
    {
        angle -= 2.0f * CHASSIS_PI;
    }
    while (angle < -CHASSIS_PI)
    {
        angle += 2.0f * CHASSIS_PI;
    }

    return angle;
}

/* 检查 Yaw 反馈在线且机械标定有效。 */
static uint8_t chassis_yaw_online(const Chassis_Control_t *ctrl)
{
    return (uint8_t)(ctrl->yaw_motor != NULL && ctrl->yaw_motor->init_flag == 0u && Gimbal_IsCalibrated());
}

/* 根据掉头和左转状态计算当前跟随中位。 */
static fp32 chassis_follow_middle_rad(void)
{
    fp32 follow_middle_rad = Gimbal_GetYawForwardRad();

    if (Gimbal_reverse_flag != 0u)
    {
        follow_middle_rad += CHASSIS_PI;
    }
    if (Gimbal_left_90_active != 0u)
    {
        follow_middle_rad += CHASSIS_PI * 0.5f;
    }

    return follow_middle_rad;
}

/* 将 Yaw 相对跟随中位的偏差换算为等效编码器值。 */
static fp32 chassis_yaw_error_ecd(const Chassis_Control_t *ctrl)
{
    fp32 yaw_error_rad = wrap_pi(ctrl->yaw_motor->DM_ecd - chassis_follow_middle_rad());
    return yaw_error_rad * CHASSIS_YAW_RAD_TO_ECD;
}

/* 将 Yaw 相对车头的角度换算为等效编码器值。 */
static fp32 chassis_yaw_relative_ecd(const Chassis_Control_t *ctrl)
{
    fp32 yaw_error_rad = wrap_pi(ctrl->yaw_motor->DM_ecd - Gimbal_GetYawForwardRad());
    return yaw_error_rad * CHASSIS_YAW_RAD_TO_ECD;
}

/* 把云台坐标系的平移指令旋转到底盘坐标系。 */
static void chassis_velocity_to_body(Chassis_Control_t *ctrl, fp32 vx, fp32 vy)
{
    fp32 yaw_rad = ctrl->yaw_relative_ecd / 4096.0f * CHASSIS_PI;
    fp32 cos_yaw = cosf(yaw_rad);
    fp32 sin_yaw = sinf(yaw_rad);

    ctrl->vx_set = vx * cos_yaw - vy * sin_yaw;
    ctrl->vy_set = vx * sin_yaw + vy * cos_yaw;
}

/* 生成键鼠小陀螺模式的变速旋转指令。 */
static fp32 chassis_variable_gyro_vz(void)
{
    fp32 vz = CHASSIS_GYRO_VZ + CHASSIS_GYRO_VZ_AMPLITUDE * sinf(gyro_phase);

    gyro_phase += CHASSIS_GYRO_PHASE_STEP;
    if (gyro_phase > 2.0f * CHASSIS_PI)
    {
        gyro_phase -= 2.0f * CHASSIS_PI;
    }

    return vz;
}

/* 按跟随、不跟随或小陀螺模式计算旋转指令。 */
static void chassis_update_rotation(Chassis_Control_t *ctrl)
{
    if (BTB_Message.Keep_flag)
    {
        ctrl->vz_set = 0.0f;
        gyro_phase = 0.0f;
        PID_clear(&ctrl->follow_pid);
        return;
    }

    switch (Main_Control.Chassis_mode)
    {
    case Chassis_Gyro:
        ctrl->vz_set =
            MainControl_ISVT03Online() != 0u ? (fp32)Main_Control.remote_gyro_vz : chassis_variable_gyro_vz();
        PID_clear(&ctrl->follow_pid);
        break;

    case Chassis_Unfollow:
        ctrl->vz_set = 0.0f;
        gyro_phase = 0.0f;
        PID_clear(&ctrl->follow_pid);
        break;

    case Chassis_Follow:

    default:
        gyro_phase = 0.0f;
        if (chassis_yaw_online(ctrl) != 0u)
        {
            ctrl->vz_set = PID_calc(&ctrl->follow_pid, ctrl->yaw_error_ecd, 0.0f);
        }
        else
        {
            ctrl->vz_set = 0.0f;
            PID_clear(&ctrl->follow_pid);
        }
        break;
    }
}

/* 清空底盘指令和跟随状态，并撤销运动许可。 */
static void chassis_stop(void)
{
    Chassis_Control.vx_set = 0.0f;
    Chassis_Control.vy_set = 0.0f;
    Chassis_Control.vz_set = 0.0f;
    Chassis_Control.yaw_error_ecd = 0.0f;
    Chassis_Control.yaw_relative_ecd = 0.0f;
    key_vx = 0.0f;
    key_vy = 0.0f;
    gyro_phase = 0.0f;
    PID_clear(&Chassis_Control.follow_pid);
    BTB_Message.safe_mode = false;
}

/* 从键鼠或遥控摇杆计算底盘平移指令。 */
static void chassis_read_translation(fp32 *vx, fp32 *vy)
{
    if (MainControl_IsKMOnline() != 0u)
    {
        key_vy = keyboard_axis(MainControl_KeyCheck(KEY_W), MainControl_KeyCheck(KEY_S), key_vy);
        key_vx = keyboard_axis(MainControl_KeyCheck(KEY_D), MainControl_KeyCheck(KEY_A), key_vx);
        *vy = key_vy * CHASSIS_STICK_TO_SPEED;
        *vx = key_vx * CHASSIS_STICK_TO_SPEED;
    }
    else
    {
        MainControl_StickInput_t input = MainControl_GetStickInput();
        key_vx = 0.0f;
        key_vy = 0.0f;
        *vx = (fp32)input.chassis_x * CHASSIS_STICK_TO_SPEED;
        *vy = (fp32)input.chassis_y * CHASSIS_STICK_TO_SPEED;
    }
}

/* 根据 Yaw 姿态计算底盘坐标系下的三轴指令。 */
static void chassis_update_body_velocity(fp32 vx, fp32 vy)
{
    if (chassis_yaw_online(&Chassis_Control) != 0u)
    {
        Chassis_Control.yaw_error_ecd = chassis_yaw_error_ecd(&Chassis_Control);
        Chassis_Control.yaw_relative_ecd = chassis_yaw_relative_ecd(&Chassis_Control);
        chassis_velocity_to_body(&Chassis_Control, vx, vy);
    }
    else
    {
        Chassis_Control.yaw_error_ecd = 0.0f;
        Chassis_Control.yaw_relative_ecd = 0.0f;
        Chassis_Control.vx_set = vx;
        Chassis_Control.vy_set = vy;
    }
    chassis_update_rotation(&Chassis_Control);
}

/* 通过板间 CAN 发送底盘指令和 UI 刷新请求。 */
static void chassis_publish_command(void)
{
    BTB_Message.Chassis_mode = Main_Control.Chassis_mode;
    BTB_Message.Chassis_Vx = (int16_t)Chassis_Control.vx_set;
    BTB_Message.Chassis_Vy = (int16_t)Chassis_Control.vy_set;
    BTB_Message.Chassis_Vz = (int16_t)Chassis_Control.vz_set;
    CAN1_BTB_Control(&BTB_Message);
    CAN1_BTB_UIRefreshRequest(BTB_Message.V_sta, BTB_Message.AI_Fire_Control);
}

/* 每 4 ms 调度一次底盘控制。 */
void Chassis_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(4UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    chassis_follow_init(&Chassis_Control);
    for (;;)
    {
        if (Main_Control.Control_type == Security_Mode || MainControl_IsOnline() == 0u)
        {
            chassis_stop();
        }
        else
        {
            fp32 vx, vy;
            chassis_read_translation(&vx, &vy);
            BTB_Message.safe_mode = true;
            chassis_update_body_velocity(vx, vy);
        }
        chassis_publish_command();
        vTaskDelayUntil(&last_wake, period);
    }
}
