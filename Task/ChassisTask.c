#include "ChassisTask.h"
#include "BSP_FDCAN.h"
#include "MainControlTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

static fp32 key_vx;
static fp32 key_vy;
static fp32 gyro_phase;

static const fp32 Chassis_Follow_PID[5] = {-18.0f,0.0f,-70.0f,5100.0f,2000.0f};

Chassis_Control_t Chassis_Control;

static fp32 OutLimit(fp32 value,fp32 min_max)
{
  if(value < -min_max) return -min_max;
  if(value > min_max) return min_max;
  return value;
}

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

    return OutLimit(current,CHASSIS_KEY_MAX);
}

static void chassis_follow_init(Chassis_Control_t *ctrl)
{
    ctrl->yaw_motor = get_Gimbal_yaw_motor_measure_point();
    PID_init(&ctrl->follow_pid,
             PID_D_separate,
             Chassis_Follow_PID,
             Chassis_Follow_PID[3],
             Chassis_Follow_PID[4],
             0.0f,
             0.0f,
             80.0f);
}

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

static uint8_t chassis_yaw_online(const Chassis_Control_t *ctrl)
{
    return (uint8_t)(ctrl->yaw_motor != NULL && ctrl->yaw_motor->init_flag == 0u);
}

static fp32 chassis_follow_middle_rad(void)
{
    fp32 follow_middle_rad = CHASSIS_FOLLOW_MIDDLE_RAD;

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

static fp32 chassis_yaw_error_ecd(const Chassis_Control_t *ctrl)
{
    fp32 yaw_error_rad = wrap_pi(ctrl->yaw_motor->DM_ecd - chassis_follow_middle_rad());
    return yaw_error_rad * CHASSIS_YAW_RAD_TO_ECD;
}

static fp32 chassis_yaw_relative_ecd(const Chassis_Control_t *ctrl)
{
    fp32 yaw_error_rad = wrap_pi(ctrl->yaw_motor->DM_ecd - CHASSIS_FOLLOW_MIDDLE_RAD);
    return yaw_error_rad * CHASSIS_YAW_RAD_TO_ECD;
}

static void chassis_velocity_to_body(Chassis_Control_t *ctrl, fp32 vx, fp32 vy)
{
    fp32 yaw_rad = ctrl->yaw_relative_ecd / 4096.0f * CHASSIS_PI;
    fp32 cos_yaw = cosf(yaw_rad);
    fp32 sin_yaw = sinf(yaw_rad);

    ctrl->vx_set = vx * cos_yaw - vy * sin_yaw;
    ctrl->vy_set = vx * sin_yaw + vy * cos_yaw;
}

static fp32 chassis_variable_gyro_vz(void)
{
    fp32 vz = CHASSIS_GYRO_VZ + CHASSIS_GYRO_VZ_AMPLITUDE * sinf(gyro_phase);

    gyro_phase += CHASSIS_GYRO_PHASE_STEP;
    if(gyro_phase > 2.0f * CHASSIS_PI)
    {
        gyro_phase -= 2.0f * CHASSIS_PI;
    }

    return vz;
}

static void Chassis_Mode_vz_cal(Chassis_Control_t *ctrl)
{
  if(BTB_Message.Keep_flag)
  {
    ctrl->vz_set = 0.0f;
    gyro_phase = 0.0f;
    PID_clear(&ctrl->follow_pid);
    return;
  }

  switch(Main_Control.Chassis_mode)
  {
    case Chassis_Gyro:
        ctrl->vz_set = MainControl_ISVT03Online() != 0u ? (fp32)Main_Control.remote_gyro_vz : chassis_variable_gyro_vz();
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
        if(chassis_yaw_online(ctrl) != 0u)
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

void Chassis_Task(void *argument)
{
  /* USER CODE BEGIN Chassis_Task */
  const TickType_t delay_4ms = pdMS_TO_TICKS(4UL);
  TickType_t last_wake = xTaskGetTickCount();

  (void)argument;
  chassis_follow_init(&Chassis_Control);
  /* Infinite loop */
  for(;;)
  {
    MainControl_StickInput_t stick_input = MainControl_GetStickInput();
    fp32 vx_cmd = 0.0f;
    fp32 vy_cmd = 0.0f;

    if(Main_Control.Control_type == Security_Mode || MainControl_IsOnline() == 0u)
    {
        Chassis_Control.vx_set = 0.0f;
        Chassis_Control.vy_set = 0.0f;
        Chassis_Control.vz_set = 0.0f;
        Chassis_Control.yaw_error_ecd = 0.0f;
        Chassis_Control.yaw_relative_ecd = 0.0f;
        key_vy = 0.0f;
        key_vx = 0.0f;
        gyro_phase = 0.0f;
        PID_clear(&Chassis_Control.follow_pid);
        BTB_Message.safe_mode = (Main_Control.Control_type != Security_Mode);
    }
    else
    {
        if(MainControl_IsKMOnline() != 0u)
        {
            key_vy = keyboard_axis(MainControl_KeyCheck(KEY_W),MainControl_KeyCheck(KEY_S),Chassis_Control.vy_set);
            key_vx = keyboard_axis(MainControl_KeyCheck(KEY_D),MainControl_KeyCheck(KEY_A),Chassis_Control.vx_set);

            vy_cmd = key_vy * CHASSIS_DBUS_TO_SPEED;
            vx_cmd = key_vx * CHASSIS_DBUS_TO_SPEED;
        }
        else
        {
            key_vx = 0.0f;
            key_vy = 0.0f;
            vx_cmd = (fp32)stick_input.chassis_x * CHASSIS_DBUS_TO_SPEED;
            vy_cmd = (fp32)stick_input.chassis_y * CHASSIS_DBUS_TO_SPEED;
        }
        BTB_Message.safe_mode = true;

        if(chassis_yaw_online(&Chassis_Control) != 0u)
        {
            Chassis_Control.yaw_error_ecd = chassis_yaw_error_ecd(&Chassis_Control);
            Chassis_Control.yaw_relative_ecd = chassis_yaw_relative_ecd(&Chassis_Control);
            chassis_velocity_to_body(&Chassis_Control, vx_cmd, vy_cmd);
        }
        else
        {
            Chassis_Control.yaw_error_ecd = 0.0f;
            Chassis_Control.yaw_relative_ecd = 0.0f;
            Chassis_Control.vx_set = vx_cmd;
            Chassis_Control.vy_set = vy_cmd;
        }
        Chassis_Mode_vz_cal(&Chassis_Control);
    }
    BTB_Message.Chassis_mode = Main_Control.Chassis_mode;
    BTB_Message.Chassis_Vx = (int16_t)Chassis_Control.vx_set;
    BTB_Message.Chassis_Vy = (int16_t)Chassis_Control.vy_set;
    BTB_Message.Chassis_Vz = (int16_t)Chassis_Control.vz_set;

    CAN1_BTB_Control(&BTB_Message);
    CAN1_BTB_UIRefreshRequest(BTB_Message.V_sta, BTB_Message.AI_Fire_Control);

    vTaskDelayUntil(&last_wake, delay_4ms);
  }
  /* USER CODE END Chassis_Task */
}