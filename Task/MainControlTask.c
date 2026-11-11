#include "MainControlTask.h"
#include "GimbalTask.h"
#include "BSP_VT03.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* 遥控拨轮开火和释放的迟滞阈值。 */
static const int16_t REMOTE_FIRE_PRESS = (-330); /* 拨轮不高于此原始通道值时进入开火状态。 */
static const int16_t REMOTE_FIRE_RELEASE = (-300); /* 拨轮不低于此原始通道值时退出开火状态。 */
/* 2 ms 周期下，长按 500/150 ms 后转为连发。 */
enum
{
    REMOTE_KEEP_TICKS = 250, /* 遥控拨轮转连发的保持周期数，单周期 2 ms。 */
    KEYBOARD_KEEP_TICKS = 75 /* 键鼠开火转连发的保持周期数，单周期 2 ms。 */
};

Main_Control_t Main_Control; /* 各控制任务共享的模式和开火请求。 */
static struct
{
    uint8_t mode; /* 上一周期生效的 VT03 档位，用于检测模式切换。 */
    uint8_t friction; /* 摩擦轮使能锁存状态。 */
    uint8_t auto_fire; /* 键鼠视觉自动开火使能锁存状态。 */
    uint8_t boost; /* 键鼠底盘加速请求锁存状态。 */
    uint8_t unfollow; /* 遥控底盘不跟随使能锁存状态。 */
    uint8_t gyro; /* 遥控小陀螺使能锁存状态。 */
    uint8_t ai; /* 遥控云台自瞄使能锁存状态。 */
    uint8_t left_release; /* 遥控左自定义键已松开，允许下一次按下触发。 */
    uint8_t right_release; /* 遥控右自定义键已松开，允许下一次按下触发。 */
    uint8_t pause_release; /* 遥控暂停键已松开，允许下一次按下触发。 */
    uint8_t trigger_release; /* 遥控扳机已松开，允许下一次按下触发。 */
    uint8_t fire_release; /* 开火输入已松开，允许产生下一次单发请求。 */
    uint8_t fire_active; /* 本次持续开火输入已被接收。 */
    uint8_t dial_active; /* 拨轮开火迟滞状态，避免阈值附近抖动。 */
    uint16_t key_release; /* 已松开的键盘按键位图，用于逐键上升沿检测。 */
    uint16_t hold_ticks; /* 当前开火输入保持周期数，单周期 2 ms。 */
} control_state; /* 主控制任务私有的按键边沿与模式锁存状态。 */
static volatile uint8_t remote_turnaround_request; /* 待云台取走的一次掉头请求，0 表示无请求。 */

/* 参数说明：
 * pressed：当前输入是否按下，非零表示按下。
 * released：对应输入的已释放标志，用于判定下一次有效按下沿。
 */
static uint8_t button_pressed(uint8_t pressed, uint8_t *released);
/* 参数说明：
 * key：待查询按键的位掩码。
 */
static uint8_t key_pressed(uint16_t key);
/* 参数说明：
 * mode：切换后生效的 VT03 档位。
 */
static void reset_modes(uint8_t mode);
/* 参数说明：
 * pressed：当前输入是否按下，非零表示按下。
 * keep_ticks：转为连发所需的保持周期数，单周期 2 ms。
 */
static ShootMode_e fire_mode(uint8_t pressed, uint16_t keep_ticks);
static void stop_fire(void);
static void remote_buttons(void);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_modes(const RC_ctrl_t *rc);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_fire(const RC_ctrl_t *rc);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_control(const RC_ctrl_t *rc);
static void keyboard_buttons(void);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_modes(const RC_ctrl_t *rc);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_fire(const RC_ctrl_t *rc);
/* 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_control(const RC_ctrl_t *rc);
static void update_control(void);

/* 每 2 ms 调度一次主控制。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void MainControl_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL); /* 主控制周期，换算为 RTOS tick。 */
    TickType_t last_wake = xTaskGetTickCount(); /* 上一周期唤醒时刻，单位为 RTOS tick。 */
    (void)argument;
    for (;;)
    {
        update_control();
        vTaskDelayUntil(&last_wake, period);
    }
}

/* 取得当前 VT03 遥控输入。 */
RC_ctrl_t *MainControl_GetNowInput(void)
{
    return VT03_GetRemoteControlPoint();
}

/* 检查 VT03 在线且当前处于允许控制的档位。 */
uint8_t MainControl_IsOnline(void)
{
    return (uint8_t)(Main_Control.Control_input == Control_Input_VT03 && VT03_Is_Online() != 0u &&
                     (vt03_ctrl.rc.s[0] == VT03_MODE_N || vt03_ctrl.rc.s[0] == VT03_MODE_S));
}

/* 检查当前是否为有效键鼠控制。 */
uint8_t MainControl_IsKMOnline(void)
{
    return (uint8_t)(MainControl_IsOnline() != 0u && VT03_Is_KM_Mode() != 0u);
}

/* 读取有效键鼠模式下指定按键的状态。
 * 参数说明：
 * key：待查询按键的位掩码。
 */
uint8_t MainControl_KeyCheck(uint16_t key)
{
    return (uint8_t)(MainControl_IsKMOnline() != 0u && VT03_Key_Check(key) != 0u);
}

/* 检查当前是否为 VT03 摇杆控制档。 */
uint8_t MainControl_ISVT03Online(void)
{
    return (uint8_t)(MainControl_IsOnline() != 0u && vt03_ctrl.rc.s[0] == VT03_MODE_N);
}

/* 将 VT03 通道转换为底盘和云台使用的摇杆方向。 */
MainControl_StickInput_t MainControl_GetStickInput(void)
{
    const RC_ctrl_t *rc = MainControl_GetNowInput(); /* 本次读取的 VT03 原始遥控数据。 */
    MainControl_StickInput_t input = {rc->ch[3], rc->ch[2], rc->ch[0], (int16_t)-rc->ch[1]}; /* 按控制方向重排的摇杆原始通道值。 */
    return input;
}

/* 取走一次掉头请求，并检查当前模式是否允许执行。 */
uint8_t Allow_TurnAround(void)
{
    uint8_t request; /* 在临界区取出的掉头请求快照。 */
    taskENTER_CRITICAL();
    request = remote_turnaround_request;
    remote_turnaround_request = 0u;
    taskEXIT_CRITICAL();
    return (uint8_t)(request != 0u && Main_Control.Control_type == Control_Mode &&
                     MainControl_IsOnline() != 0u && control_state.unfollow == 0u &&
                     Gimbal_turnaround_active == 0u);
}

/* 检测必须先松开再按下的按钮上升沿。
 * 参数说明：
 * pressed：当前输入是否按下，非零表示按下。
 * released：对应输入的已释放标志，用于判定下一次有效按下沿。
 */
static uint8_t button_pressed(uint8_t pressed, uint8_t *released)
{
    if(pressed == 0u)
    {
        *released = 1u;
        return 0u;
    }
    uint8_t edge = *released; /* 此次按下是否经过有效释放，1 表示按下沿。 */
    *released = 0u;
    return edge;
}

/* 检测指定键盘按键的上升沿。
 * 参数说明：
 * key：待查询按键的位掩码。
 */
static uint8_t key_pressed(uint16_t key)
{
    uint8_t edge = (uint8_t)(MainControl_KeyCheck(key) != 0u && (control_state.key_release & key) != 0u); /* 指定按键本周期的有效按下沿。 */
    if(MainControl_KeyCheck(key) == 0u)
        control_state.key_release |= key;
    else
        control_state.key_release &= (uint16_t)~key;
    return edge;
}

/* 切换档位时清除开火、加速和自动动作状态。
 * 参数说明：
 * mode：切换后生效的 VT03 档位。
 */
static void reset_modes(uint8_t mode)
{
    memset(&control_state, 0, sizeof(control_state));
    control_state.mode = mode;
    remote_turnaround_request = 0u;
    Main_Control.Chassis_mode = Chassis_Follow;
    Main_Control.Gimbal_mode = Gimbal_Normal;
    Main_Control.Shoot_mode = Shoot_Stop;
    Main_Control.remote_gyro_vz = 0;
    BTB_Message.drift = false;
    BTB_Message.AI_Fire_Control = false;
    BTB_Message.Keep_flag = false;
    BTB_Message.WirelessCharge = false;
    BTB_Message.AImode = 0;
}

/* 根据按下边沿和持续时间产生单发请求或连发模式。
 * 参数说明：
 * pressed：当前输入是否按下，非零表示按下。
 * keep_ticks：转为连发所需的保持周期数，单周期 2 ms。
 */
static ShootMode_e fire_mode(uint8_t pressed, uint16_t keep_ticks)
{
    if(pressed == 0u)
    {
        control_state.fire_release = 1u;
        control_state.fire_active = 0u;
        control_state.hold_ticks = 0u;
        return Shoot_Fric_On;
    }
    if(control_state.fire_active == 0u)
    {
        if(control_state.fire_release == 0u)
            return Shoot_Fric_On;
        control_state.fire_release = 0u;
        control_state.fire_active = 1u;
    }
    if(control_state.hold_ticks < keep_ticks)
        control_state.hold_ticks++;
    if(control_state.hold_ticks == 1u)
    {
        Main_Control.single_shot_seq++;
        return Shoot_One;
    }
    return control_state.hold_ticks >= keep_ticks ? Shoot_Keep : Shoot_Fric_On;
}

/* 关闭摩擦轮请求并清除开火按键状态。 */
static void stop_fire(void)
{
    Main_Control.Shoot_mode = Shoot_Stop;
    control_state.fire_release = 0u;
    control_state.fire_active = 0u;
    control_state.hold_ticks = 0u;
}

/* 处理遥控自定义键、暂停键和扳机的模式切换。 */
static void remote_buttons(void)
{
    if(button_pressed(vt03_ctrl.custom_left_button, &control_state.left_release))
        control_state.friction ^= 1u;
    if(button_pressed(vt03_ctrl.custom_right_button, &control_state.right_release))
    {
        control_state.unfollow ^= 1u;
        if(control_state.unfollow == 0u)
            control_state.gyro = 0u;
    }
    if(button_pressed(vt03_ctrl.pause_button, &control_state.pause_release))
        control_state.ai ^= 1u;
    if(button_pressed(vt03_ctrl.trigger, &control_state.trigger_release))
    {
        if(control_state.unfollow != 0u)
            control_state.gyro ^= 1u;
        else if(Gimbal_turnaround_active == 0u)
            remote_turnaround_request = 1u;
    }
}

/* 根据遥控开关状态更新底盘和云台模式。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_modes(const RC_ctrl_t *rc)
{
    Main_Control.Chassis_mode = control_state.unfollow == 0u
                                    ? Chassis_Follow
                                    : (control_state.gyro != 0u ? Chassis_Gyro : Chassis_Unfollow);
    Main_Control.remote_gyro_vz =
        control_state.unfollow != 0u && control_state.gyro != 0u ? (rc->ch[4] >= 330 ? 5000 : -5000) : 0;
    Main_Control.Gimbal_mode = control_state.ai != 0u ? Gimbal_AI : Gimbal_Normal;
}

/* 根据拨轮迟滞阈值产生遥控单发或连发请求。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_fire(const RC_ctrl_t *rc)
{
    if(rc->ch[4] <= REMOTE_FIRE_PRESS)
        control_state.dial_active = 1u;
    else if(rc->ch[4] >= REMOTE_FIRE_RELEASE)
        control_state.dial_active = 0u;
    if(control_state.friction == 0u)
    {
        stop_fire();
    }
    else
    {
        Main_Control.Shoot_mode = fire_mode(control_state.dial_active, REMOTE_KEEP_TICKS);
    }
}

/* 按按钮、模式和开火顺序处理遥控输入。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void remote_control(const RC_ctrl_t *rc)
{
    remote_buttons();
    remote_modes(rc);
    remote_fire(rc);
}

/* 处理键盘上的摩擦轮、自瞄、加速和转向切换。 */
static void keyboard_buttons(void)
{
    if(key_pressed(KEY_Z))
        control_state.friction ^= 1u;
    if(key_pressed(KEY_R)) /*QE用于折叠，自动开火移到R*/
        control_state.auto_fire ^= 1u;
    if(key_pressed(KEY_C) && BTB_Message.v_power_flag != 0u)
        control_state.boost ^= 1u;
    if(key_pressed(KEY_B))
        BTB_Message.AImode = (char)PC_next_aim_mode((uint8_t)BTB_Message.AImode);
    if(key_pressed(KEY_G))
        Gimbal_RequestLeft90Toggle();
    if(key_pressed(KEY_F) && Gimbal_turnaround_active == 0u) /*掉头移到F*/
        remote_turnaround_request = 1u;
}

/* 更新键鼠模式并依据板间状态撤销无效加速。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_modes(const RC_ctrl_t *rc)
{
    if(BTB_Message.v_power_flag == 0u || BTB_Message.init_flag != 0u)
        control_state.boost = 0u;
    BTB_Message.drift = control_state.boost != 0u;
    Main_Control.Chassis_mode = MainControl_KeyCheck(KEY_SHIFT)
                                    ? Chassis_Gyro
                                    : (MainControl_KeyCheck(KEY_X) ? Chassis_Unfollow : Chassis_Follow);
    Main_Control.Gimbal_mode = rc->press_r != 0u ? Gimbal_AI : Gimbal_Normal;
    Main_Control.remote_gyro_vz = 0;
    BTB_Message.AI_Fire_Control = control_state.auto_fire != 0u;
}

/* 根据鼠标或视觉开火请求选择单发与连发。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_fire(const RC_ctrl_t *rc)
{
    if(control_state.friction == 0u)
    {
        stop_fire();
        return;
    }
    uint8_t fire = rc->press_l != 0u; /* 本周期开火请求，默认来自鼠标左键，可由视觉结果替换。 */
    if(Main_Control.Gimbal_mode == Gimbal_AI && control_state.auto_fire != 0u)
    {
        fire = (uint8_t)(PC_target_available() != 0u && PC_data.fire_ready != 0u);
    }
    Main_Control.Shoot_mode = fire_mode(fire, KEYBOARD_KEEP_TICKS);
}

/* 按按钮、模式和开火顺序处理键鼠输入。
 * 参数说明：
 * rc：本周期 VT03 遥控或键鼠输入。
 */
static void keyboard_control(const RC_ctrl_t *rc)
{
    keyboard_buttons();
    keyboard_modes(rc);
    keyboard_fire(rc);
}

/* 处理档位切换及对应输入，并发布本周期控制状态。 */
static void update_control(void)
{
    uint8_t mode = VT03_Is_Online() != 0u ? vt03_ctrl.rc.s[0] : VT03_MODE_C; /* 本周期档位快照，遥控掉线时强制为安全档。 */
    if(mode != VT03_MODE_N && mode != VT03_MODE_S)
        mode = VT03_MODE_C;
    if(mode != control_state.mode || mode == VT03_MODE_C)
        reset_modes(mode);
    Main_Control.Control_type = mode == VT03_MODE_C ? Security_Mode : Control_Mode;
    Main_Control.Control_input = mode == VT03_MODE_C ? Control_Input_None : Control_Input_VT03;
    if(mode == VT03_MODE_N)
        remote_control(&vt03_ctrl.rc);
    else if(mode == VT03_MODE_S)
        keyboard_control(&vt03_ctrl.rc);
    if(Gimbal_turnaround_active != 0u && Main_Control.Chassis_mode != Chassis_Gyro)
        Main_Control.Chassis_mode = Chassis_Unfollow;
    BTB_Message.safe_mode = Main_Control.Control_type == Control_Mode;
    BTB_Message.Chassis_mode = Main_Control.Chassis_mode;
    BTB_Message.AI_state = Main_Control.Gimbal_mode == Gimbal_AI && PC_target_available() != 0u;
    BTB_Message.V_sta = MainControl_KeyCheck(KEY_V) != 0u;
}
