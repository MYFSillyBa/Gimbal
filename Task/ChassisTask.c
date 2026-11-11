#include "ChassisTask.h"
#include "GimbalTask.h"
#include "BSP_FDCAN.h"
#include "MainControlTask.h"
#include "FreeRTOS.h"
#include "task.h"

/* 摇杆速度倍率及编码器角度换算参数。 */
static const fp32 CHASSIS_STICK_TO_SPEED = 7.0f; /* 原始摇杆通道值到协议平移速度的倍率。 */
static const fp32 CHASSIS_PI = 3.1415926535897932f; /* 圆周率，用于弧度与编码器角度换算。 */
static const fp32 CHASSIS_YAW_RAD_TO_ECD = (HALF_ECD_RANGE / CHASSIS_PI); /* 每弧度对应的等效编码器计数。 */

/* 键鼠小陀螺基准转速、波动幅值及每周期相位增量。 */
static const fp32 CHASSIS_GYRO_VZ = 7000.0f; /* 键鼠小陀螺基准旋转指令，单位沿用板间协议。 */
static const fp32 CHASSIS_GYRO_VZ_AMPLITUDE = 500.0f; /* 小陀螺旋转指令的正弦变化幅值。 */
static const fp32 CHASSIS_GYRO_PHASE_STEP = 0.0251327412f; /* 每 4 ms 周期增加的小陀螺相位，单位 rad。 */

/* 键盘每周期加速、速度上限及松键衰减，沿用摇杆输入单位。 */
static const fp32 CHASSIS_KEY_STEP = 8.0f; /* 每周期键盘加速步长，单位为等效摇杆通道值。 */
static const fp32 CHASSIS_KEY_MAX = 1142.0f; /* 键盘单轴指令上限，单位为等效摇杆通道值。 */
static const fp32 CHASSIS_KEY_DECAY = 32.0f; /* 松键后每周期减速步长，单位为等效摇杆通道值。 */

/*底盘跟随PID*/
static const fp32 Chassis_Follow_PID[5] = {-18.0f, 0.0f, -70.0f, 5100.0f, 2000.0f}; /* 依次为 Kp、Ki、Kd、输出上限、积分上限，保持原调参值。 */

static fp32 key_vx; /* 键盘 X 轴速度累加值，单位为等效摇杆通道值，左侧为正。 */
static fp32 key_vy; /* 键盘 Y 轴速度累加值，单位为等效摇杆通道值，枪口前方为正。 */
static fp32 gyro_phase; /* 键鼠变速小陀螺的当前正弦相位，单位 rad。 */

Chassis_Control_t Chassis_Control; /* 底盘跟随反馈、PID 状态及本周期运动指令。 */

/* 参数说明：
 * value：待处理的单轴键盘速度，单位为等效摇杆通道值。
 * min_max：允许的正负幅值上限，单位为等效摇杆通道值。
 */
static fp32 limit_speed(fp32 value, fp32 min_max);
/* 参数说明：
 * value：待处理的单轴键盘速度，单位为等效摇杆通道值。
 */
static fp32 decay_axis(fp32 value);
/* 参数说明：
 * positive_key：正方向按键状态，非零表示按下。
 * negative_key：负方向按键状态，非零表示按下。
 * current：上周期单轴键盘速度，单位为等效摇杆通道值。
 */
static fp32 keyboard_axis(uint8_t positive_key, uint8_t negative_key, fp32 current);
/* 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static void follow_init(Chassis_Control_t *ctrl);
/* 参数说明：
 * angle：待归一化角度，单位 rad。
 */
static fp32 wrap_pi(fp32 angle);
/* 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static uint8_t yaw_online(const Chassis_Control_t *ctrl);
static fp32 follow_middle(void);
/* 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 * middle：计算 Yaw 偏差所依据的中位，单位 rad。
 */
static fp32 yaw_delta(const Chassis_Control_t *ctrl, fp32 middle);
/* 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 * vx：枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void to_body(Chassis_Control_t *ctrl, fp32 vx, fp32 vy);
static fp32 gyro_speed(void);
/* 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static void update_rotation(Chassis_Control_t *ctrl);
static void stop_chassis(void);
/* 参数说明：
 * vx：输出枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：输出枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void read_translation(fp32 *vx, fp32 *vy);
/* 参数说明：
 * vx：枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void update_velocity(fp32 vx, fp32 vy);
static void publish_command(void);

/* 每 4 ms 调度一次底盘控制。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void Chassis_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(4UL); /* 底盘控制周期，换算为 RTOS tick。 */
    TickType_t last_wake = xTaskGetTickCount(); /* 上一周期唤醒时刻，单位为 RTOS tick。 */
    (void)argument;
    follow_init(&Chassis_Control);
    for (;;)
    {
        if(Main_Control.Control_type == Security_Mode || MainControl_IsOnline() == 0u)
        {
            stop_chassis();
        }
        else
        {
            fp32 vx; /* 枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。 */
            fp32 vy; /* 枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。 */
            read_translation(&vx, &vy);
            BTB_Message.safe_mode = true;
            update_velocity(vx, vy);
        }
        publish_command();
        vTaskDelayUntil(&last_wake, period);
    }
}

/* 限制键盘平移指令的最大幅值。
 * 参数说明：
 * value：待处理的单轴键盘速度，单位为等效摇杆通道值。
 * min_max：允许的正负幅值上限，单位为等效摇杆通道值。
 */
static fp32 limit_speed(fp32 value, fp32 min_max)
{
    if(value < -min_max)
        return -min_max;
    if(value > min_max)
        return min_max;
    return value;
}

/* 松开按键后逐步减小单轴速度指令。
 * 参数说明：
 * value：待处理的单轴键盘速度，单位为等效摇杆通道值。
 */
static fp32 decay_axis(fp32 value)
{
    if(value > CHASSIS_KEY_DECAY)
    {
        return value - CHASSIS_KEY_DECAY;
    }
    if(value < -CHASSIS_KEY_DECAY)
    {
        return value + CHASSIS_KEY_DECAY;
    }

    return 0.0f;
}

/* 根据正反向按键更新单轴速度指令。
 * 参数说明：
 * positive_key：正方向按键状态，非零表示按下。
 * negative_key：负方向按键状态，非零表示按下。
 * current：上周期单轴键盘速度，单位为等效摇杆通道值。
 */
static fp32 keyboard_axis(uint8_t positive_key, uint8_t negative_key, fp32 current)
{
    if(positive_key != 0u)
    {
        current += CHASSIS_KEY_STEP;
    }
    if(negative_key != 0u)
    {
        current -= CHASSIS_KEY_STEP;
    }
    if(positive_key == 0u && negative_key == 0u)
    {
        current = decay_axis(current);
    }

    return limit_speed(current, CHASSIS_KEY_MAX);
}

/* 绑定 Yaw 反馈并初始化底盘跟随 PID。
 * 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static void follow_init(Chassis_Control_t *ctrl)
{
    ctrl->yaw_motor = get_Gimbal_yaw_motor_measure_point();
    PID_init(&ctrl->follow_pid, PID_D_separate, Chassis_Follow_PID, Chassis_Follow_PID[3],
             Chassis_Follow_PID[4], 0.0f, 0.0f, 80.0f);
}

/* 将相对角度归一化到正负 π。
 * 参数说明：
 * angle：待归一化角度，单位 rad。
 */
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

/* 检查 Yaw 反馈在线且机械标定有效。
 * 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static uint8_t yaw_online(const Chassis_Control_t *ctrl)
{
    return (uint8_t)(ctrl->yaw_motor->init_flag == 0u &&
                     isfinite(ctrl->yaw_motor->DM_ecd) && Gimbal_IsCalibrated());
}

/* 根据掉头和左转状态计算当前跟随中位。 */
static fp32 follow_middle(void)
{
    fp32 follow_middle_rad = Gimbal_GetYawForwardRad(); /* 叠加掉头和左转偏置后的当前跟随中位，单位 rad。 */

    if(Gimbal_reverse_flag != 0u)
    {
        follow_middle_rad += CHASSIS_PI;
    }
    if(Gimbal_left_90_active != 0u)
    {
        follow_middle_rad += CHASSIS_PI * 0.5f;
    }

    return follow_middle_rad;
}

/* 将 Yaw 相对指定中位的偏差换算为等效编码器值。
 * 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 * middle：计算 Yaw 偏差所依据的中位，单位 rad。
 */
static fp32 yaw_delta(const Chassis_Control_t *ctrl, fp32 middle)
{
    return wrap_pi(ctrl->yaw_motor->DM_ecd - middle) * CHASSIS_YAW_RAD_TO_ECD;
}

/* 把云台坐标系的平移指令旋转到底盘坐标系。
 * 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 * vx：枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void to_body(Chassis_Control_t *ctrl, fp32 vx, fp32 vy)
{
    fp32 yaw_rad = ctrl->yaw_relative_ecd / 4096.0f * CHASSIS_PI; /* 云台相对车头的偏航角，单位 rad。 */
    fp32 cos_yaw = cosf(yaw_rad); /* 坐标旋转使用的偏航角余弦。 */
    fp32 sin_yaw = sinf(yaw_rad); /* 坐标旋转使用的偏航角正弦。 */

    ctrl->vx_set = vx * cos_yaw - vy * sin_yaw;
    ctrl->vy_set = vx * sin_yaw + vy * cos_yaw;
}

/* 生成键鼠小陀螺模式的变速旋转指令。 */
static fp32 gyro_speed(void)
{
    fp32 vz = CHASSIS_GYRO_VZ + CHASSIS_GYRO_VZ_AMPLITUDE * sinf(gyro_phase); /* 本周期小陀螺旋转指令，单位沿用板间协议。 */

    gyro_phase += CHASSIS_GYRO_PHASE_STEP;
    if(gyro_phase > 2.0f * CHASSIS_PI)
    {
        gyro_phase -= 2.0f * CHASSIS_PI;
    }

    return vz;
}

/* 按跟随、不跟随或小陀螺模式计算旋转指令。
 * 参数说明：
 * ctrl：底盘控制对象，提供反馈、PID 状态或目标指令。
 */
static void update_rotation(Chassis_Control_t *ctrl)
{
    if(BTB_Message.Keep_flag)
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
            MainControl_ISVT03Online() != 0u ? (fp32)Main_Control.remote_gyro_vz : gyro_speed();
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
        if(yaw_online(ctrl) != 0u)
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
static void stop_chassis(void)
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

/*按枪口前方为+Y、左侧为+X，计算键鼠或遥控摇杆的平移指令*/
/* 参数说明：
 * vx：输出枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：输出枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void read_translation(fp32 *vx, fp32 *vy)
{
    if(MainControl_IsKMOnline() != 0u)
    {
        key_vy = keyboard_axis(MainControl_KeyCheck(KEY_W), MainControl_KeyCheck(KEY_S), key_vy);
        key_vx = keyboard_axis(MainControl_KeyCheck(KEY_A), MainControl_KeyCheck(KEY_D), key_vx);
        *vy = key_vy * CHASSIS_STICK_TO_SPEED;
        *vx = key_vx * CHASSIS_STICK_TO_SPEED;
    }
    else
    {
        MainControl_StickInput_t input = MainControl_GetStickInput(); /* 已按控制方向重排的 VT03 摇杆原始通道值。 */
        key_vx = 0.0f;
        key_vy = 0.0f;
        *vx = -(fp32)input.chassis_x * CHASSIS_STICK_TO_SPEED;
        *vy = (fp32)input.chassis_y * CHASSIS_STICK_TO_SPEED;
    }
}

/*按枪口方向生成底盘三轴指令，Yaw失效时撤销运动许可*/
/* 参数说明：
 * vx：枪口坐标系 X 轴平移指令，左侧为正，单位沿用板间协议。
 * vy：枪口坐标系 Y 轴平移指令，前方为正，单位沿用板间协议。
 */
static void update_velocity(fp32 vx, fp32 vy)
{
    if(yaw_online(&Chassis_Control) == 0u)
    {
        stop_chassis();
        return;
    }
    Chassis_Control.yaw_error_ecd = yaw_delta(&Chassis_Control, follow_middle());
    Chassis_Control.yaw_relative_ecd = yaw_delta(&Chassis_Control, Gimbal_GetYawForwardRad());
    to_body(&Chassis_Control, vx, vy);
    update_rotation(&Chassis_Control);
}

/* 通过板间 CAN 发送底盘指令和 UI 刷新请求。 */
static void publish_command(void)
{
    BTB_Message.Chassis_mode = Main_Control.Chassis_mode;
    BTB_Message.Chassis_Vx = (int16_t)Chassis_Control.vx_set;
    BTB_Message.Chassis_Vy = (int16_t)Chassis_Control.vy_set;
    BTB_Message.Chassis_Vz = (int16_t)Chassis_Control.vz_set;
    CAN1_BTB_Control(&BTB_Message);
    CAN1_BTB_UIRefreshRequest(BTB_Message.V_sta, BTB_Message.AI_Fire_Control);
}
