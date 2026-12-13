#include "MainControlTask.h"
#include "ShooterTask.h"
#include "GimbalTask.h"
#include "BSP_VT03.h"
#include "app_PC.h"
#include "app_DBUS.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/*仍需标定的参数*/
enum
{
    REMOTE_KEEP_TICKS = 250, /* VT03 拨轮转连发的保持周期数，单周期 2 ms。 */
    KEYBOARD_KEEP_TICKS = 75, /* 键鼠开火转连发的保持周期数，单周期 2 ms。 */
    RC_FIRE_HOLD_COUNT = 200, /* DBUS 拨轮持续 200 ms 后转连发，单周期 2 ms（用户指定值，测试已按此自适应）。 */
};
static const int16_t REMOTE_FIRE_PRESS = (-330); /* VT03 拨轮不高于此原始通道值时进入开火状态。 */
static const int16_t REMOTE_FIRE_RELEASE = (-300); /* VT03 拨轮不低于此原始通道值时退出开火状态。 */
/* 以下四个阈值沿用老工程 Vela_Gimbal 的 DBUS 映射。 */
static const int16_t CH4_UP_THRESHOLD = (-580); /* DBUS 拨轮上拨，用于切换自瞄。 */
static const int16_t CH4_DOWN_THRESHOLD = 580; /* DBUS 拨轮下拨，用于开火。 */
static const int16_t RC_RESET_CH4_UP_THRESHOLD = -650; /*上赛季底盘复位组合的拨轮上拨阈值*/

/*固定参数与运行状态*/
enum { MANUAL_RESET_HOLD_TICKS = 50 }; /*底盘复位请求保持100ms，每周期2ms*/

/* 2 ms 周期下，VT03、键鼠、DBUS分别长按500、150、200 ms后转连发。 */
Main_Control_t Main_Control; /* 各控制任务共享的模式和开火请求。 */
static struct
{
    uint8_t input; /* 上一周期生效的操作源，用于检测输入切换。 */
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
    uint8_t dial_active; /* 拨轮开火迟滞状态，避免阈值附近抖动。 */
    uint16_t key_release; /* 已松开的键盘按键位图，用于逐键上升沿检测。 */
    uint16_t hold_ticks; /* 当前开火输入保持周期数，单周期 2 ms。 */
} control_state; /* 主控制任务私有的按键边沿与模式锁存状态。 */
static volatile uint8_t remote_turnaround_request; /* 待云台取走的一次掉头请求，0 表示无请求。 */
static uint8_t protection_flag; /* DBUS 底盘档位先回中档，才允许进入不跟随或小陀螺。 */
static uint8_t gimbal_ai_flag; /* DBUS 拨轮上拨切换的自瞄状态。 */
static uint8_t ch4_up_release; /* DBUS 拨轮上拨已松开，允许下一次上升沿触发。 */
static uint8_t reset_combo_release = 1u; /*复位组合已经释放，允许下一次触发*/
static uint16_t reset_hold_ticks; /*底盘复位请求剩余保持周期数*/

static uint8_t button_pressed(uint8_t pressed, uint8_t *released);

static uint8_t key_pressed(uint16_t key);

static void reset_modes(uint8_t mode);

static ShootMode_e fire_mode(uint8_t pressed, uint16_t keep_ticks);
static void stop_fire(void);
static void remote_buttons(void);

static void remote_modes(const RC_ctrl_t *rc);

static void remote_fire(const RC_ctrl_t *rc);

static void remote_control(const RC_ctrl_t *rc);
static void keyboard_buttons(void);

static void keyboard_modes(const RC_ctrl_t *rc);

static void keyboard_fire(const RC_ctrl_t *rc);

static void keyboard_control(const RC_ctrl_t *rc);

static void select_control_input(const RC_ctrl_t *dbus);
static void update_reset_request(const RC_ctrl_t *dbus);
static uint8_t ch4_up_toggle(const RC_ctrl_t *rc);
static void rc_control(const RC_ctrl_t *rc);
static void update_control(void);

/*每 2 ms 调度一次主控制。*/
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

/* 取得当前操作源（DBUS 或 VT03）的原始遥控数据。 */
RC_ctrl_t *MainControl_GetNowInput(void)
{
    if (Main_Control.Control_input == Control_Input_RC)
    {
        return get_remote_control_point();
    }
    return VT03_GetRemoteControlPoint();
}

/* 检查当前操作源在线且处于允许控制的状态。 */
uint8_t MainControl_IsOnline(void)
{
    if (Main_Control.Control_input == Control_Input_RC)
    {
        return (uint8_t)(get_remote_control_point()->init_flag == 0u);
    }
    if (Main_Control.Control_input == Control_Input_VT03)
    {
        return (uint8_t)(VT03_Is_Online() != 0u &&
                         (vt03_ctrl.rc.s[0] == VT03_MODE_N || vt03_ctrl.rc.s[0] == VT03_MODE_S));
    }
    return 0u;
}

/* 检查当前是否为有效键鼠控制。 */
uint8_t MainControl_IsKMOnline(void)
{
    return (uint8_t)(Main_Control.Control_input == Control_Input_VT03 &&
                     VT03_Is_Online() != 0u && VT03_Is_KM_Mode() != 0u);
}

/*读取有效键鼠模式下指定按键的状态。*/
uint8_t MainControl_KeyCheck(uint16_t key)
{
    return (uint8_t)(MainControl_IsKMOnline() != 0u && VT03_Key_Check(key) != 0u);
}

/* 检查当前是否为 VT03 摇杆控制档。 */
uint8_t MainControl_ISVT03Online(void)
{
    return (uint8_t)(Main_Control.Control_input == Control_Input_VT03 &&
                     MainControl_IsOnline() != 0u && vt03_ctrl.rc.s[0] == VT03_MODE_N);
}

/* 将当前操作源的通道转换为底盘和云台使用的摇杆方向。 */
MainControl_StickInput_t MainControl_GetStickInput(void)
{
    const RC_ctrl_t *rc = MainControl_GetNowInput(); /* 本次读取的原始遥控数据。 */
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

/*检测必须先松开再按下的按钮上升沿。*/
static uint8_t button_pressed(uint8_t pressed, uint8_t *released)
{
    uint8_t edge; /* 此次按下是否经过有效释放，1 表示按下沿。 */

    if(pressed == 0u)
    {
        *released = 1u;
        return 0u;
    }
    edge = *released;
    *released = 0u;
    return edge;
}

/*检测指定键盘按键的上升沿。*/
static uint8_t key_pressed(uint16_t key)
{
    uint8_t edge = (uint8_t)(MainControl_KeyCheck(key) != 0u && (control_state.key_release & key) != 0u); /* 指定按键本周期的有效按下沿。 */
    if(MainControl_KeyCheck(key) == 0u)
        control_state.key_release |= key;
    else
        control_state.key_release &= (uint16_t)~key;
    return edge;
}

/*切换档位时清除开火、加速和自动动作状态。*/
static void reset_modes(uint8_t mode)
{
    memset(&control_state, 0, sizeof(control_state));
    control_state.mode = mode;
    remote_turnaround_request = 0u;
    protection_flag = 0u;
    gimbal_ai_flag = 0u;
    ch4_up_release = 1u;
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

/*沿用上赛季保持计数：首周期单发，持续达到阈值后连发*/
static ShootMode_e fire_mode(uint8_t pressed, uint16_t keep_ticks)
{
    if(pressed == 0u)
    {
        control_state.hold_ticks = 0u;
        return Shoot_Fric_On;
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

/*根据遥控开关状态更新底盘和云台模式。*/
static void remote_modes(const RC_ctrl_t *rc)
{
    Main_Control.Chassis_mode = control_state.unfollow == 0u
                                    ? Chassis_Follow
                                    : (control_state.gyro != 0u ? Chassis_Gyro : Chassis_Unfollow);
    Main_Control.remote_gyro_vz =
        control_state.unfollow != 0u && control_state.gyro != 0u ? (rc->ch[4] >= 330 ? 5000 : -5000) : 0;
    Main_Control.Gimbal_mode = control_state.ai != 0u ? Gimbal_AI : Gimbal_Normal;
}

/*根据拨轮迟滞阈值产生遥控单发或连发请求。*/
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

/*按按钮、模式和开火顺序处理遥控输入。*/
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

/*更新键鼠模式并依据板间状态撤销无效加速。*/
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

/*根据鼠标或视觉开火请求选择单发与连发。*/
static void keyboard_fire(const RC_ctrl_t *rc)
{
    uint8_t fire; /* 本周期开火请求，默认来自鼠标左键，可由视觉结果替换。 */

    if(control_state.friction == 0u)
    {
        stop_fire();
        return;
    }
    fire = rc->press_l != 0u;
    if(Main_Control.Gimbal_mode == Gimbal_AI && control_state.auto_fire != 0u)
    {
        fire = (uint8_t)(PC_target_available() != 0u && PC_data.fire_ready != 0u);
    }
    Main_Control.Shoot_mode = fire_mode(fire, KEYBOARD_KEEP_TICKS);
}

/*按按钮、模式和开火顺序处理键鼠输入。*/
static void keyboard_control(const RC_ctrl_t *rc)
{
    keyboard_buttons();
    keyboard_modes(rc);
    keyboard_fire(rc);
}

/* 检测 DBUS 拨轮上拨的上升沿，用于切换自瞄。 */
static uint8_t ch4_up_toggle(const RC_ctrl_t *rc)
{
    if(rc->ch[4] <= CH4_UP_THRESHOLD)
    {
        if(ch4_up_release != 0u)
        {
            ch4_up_release = 0u;
            return 1u;
        }
    }
    else
    {
        ch4_up_release = 1u;
    }
    return 0u;
}

/* DBUS 遥控映射，沿用老工程 Vela_Gimbal 的档位与拨轮定义。 */
static void rc_control(const RC_ctrl_t *rc)
{
    /* 底盘档位：中档跟随，上档不跟随，下档小陀螺；先回中才允许切换。 */
    if(switch_is_mid(rc->s[0]) || protection_flag == 0u)
        Main_Control.Chassis_mode = Chassis_Follow;
    if(switch_is_up(rc->s[0]) && protection_flag != 0u)
        Main_Control.Chassis_mode = Chassis_Unfollow;
    if(switch_is_down(rc->s[0]) && protection_flag != 0u)
        Main_Control.Chassis_mode = Chassis_Gyro;
    if(switch_is_mid(rc->s[0]))
        protection_flag = 1u;

    /* 拨轮上拨切换自瞄，只有视觉目标可用时才进入自瞄。 */
    if(ch4_up_toggle(rc) != 0u)
        gimbal_ai_flag ^= 1u;
    Main_Control.Gimbal_mode = (gimbal_ai_flag != 0u && PC_target_available() != 0u) ? Gimbal_AI
                                                                                     : Gimbal_Normal;
    Main_Control.remote_gyro_vz = 0;
    BTB_Message.drift = false;
    BTB_Message.AI_Fire_Control = false;

    /* 上档才允许摩擦轮和开火，其余档位立即停止。 */
    if(!switch_is_up(rc->s[0]))
    {
        Main_Control.Shoot_mode = Shoot_Stop;
        control_state.hold_ticks = 0u;
        return;
    }
    Main_Control.Shoot_mode = Shoot_Fric_On;
    if(BTB_Message.Shoot_Heat_flag == 0u && shooter_test == 0u)
    {
        control_state.hold_ticks = 0u;
        return;
    }
    Main_Control.Shoot_mode =
        fire_mode((uint8_t)(rc->ch[4] >= CH4_DOWN_THRESHOLD), RC_FIRE_HOLD_COUNT);
}

/*
 * 选择本周期操作源，逻辑沿用老工程 Vela_Gimbal：
 * 任一遥控的主动安全档优先；VT03 的键鼠档和摇杆档优先于 DBUS；
 * VT03 不在可用档位时，DBUS 中档接管。
 */
static void select_control_input(const RC_ctrl_t *dbus)
{
    const uint8_t dbus_online = (uint8_t)(dbus->init_flag == 0u);
    const uint8_t vt03_online = VT03_Is_Online();
    const uint8_t dbus_safe = (uint8_t)(dbus_online != 0u && switch_is_down(dbus->s[1]));
    const uint8_t vt03_safe = VT03_Is_Safe_Mode();
    const uint8_t vt03_remote = (uint8_t)(vt03_online != 0u && vt03_ctrl.rc.s[0] == VT03_MODE_N);

    Main_Control.Control_input = Control_Input_None;

    if(dbus_safe != 0u || vt03_safe != 0u || (dbus_online == 0u && vt03_online == 0u))
    {
        Main_Control.Control_type = Security_Mode;
        return;
    }

    Main_Control.Control_type = Control_Mode;

    if(VT03_Is_KM_Mode() != 0u || vt03_remote != 0u)
    {
        Main_Control.Control_input = Control_Input_VT03;
    }
    else if(dbus_online != 0u && switch_is_mid(dbus->s[1]))
    {
        Main_Control.Control_input = Control_Input_RC;
    }
    else
    {
        /* 没有任何处于有效档位的操作源时按安全处理。 */
        Main_Control.Control_type = Security_Mode;
    }
}

/*沿用上赛季组合：DBUS两开关下档、拨轮上拨，向底盘发送一次100ms复位请求*/
static void update_reset_request(const RC_ctrl_t *dbus)
{
    BTB_Message.reset_state = false;
    if(dbus->init_flag != 0u)
    {
        reset_combo_release = 1u;
        reset_hold_ticks = 0u;
        return;
    }
    if(button_pressed((uint8_t)(switch_is_down(dbus->s[0]) && switch_is_down(dbus->s[1]) &&
                                dbus->ch[4] <= RC_RESET_CH4_UP_THRESHOLD), &reset_combo_release) &&
       reset_hold_ticks == 0u)
        reset_hold_ticks = MANUAL_RESET_HOLD_TICKS;
    if(reset_hold_ticks != 0u)
    {
        BTB_Message.reset_state = true;
        reset_hold_ticks--;
    }
}

/* 处理输入源切换及对应输入，并发布本周期控制状态。 */
static void update_control(void)
{
    const RC_ctrl_t *dbus = get_remote_control_point(); /*本周期DBUS输入*/

    update_reset_request(dbus);
    select_control_input(dbus);

    if(Main_Control.Control_type != Control_Mode)
    {
        reset_modes(VT03_MODE_C);
        BTB_Message.safe_mode = false;
        BTB_Message.AI_state = false;
        BTB_Message.V_sta = 0u;
        return;
    }

    if(Main_Control.Control_input == Control_Input_RC)
    {
        if(control_state.input != (uint8_t)Control_Input_RC)
        {
            reset_modes(VT03_MODE_C);
            control_state.input = (uint8_t)Control_Input_RC;
        }
        rc_control(get_remote_control_point());
    }
    else
    {
        uint8_t mode = vt03_ctrl.rc.s[0]; /* 本周期 VT03 档位快照。 */
        if(mode != VT03_MODE_N && mode != VT03_MODE_S)
            mode = VT03_MODE_C;
        if(mode != control_state.mode || mode == VT03_MODE_C ||
           control_state.input != (uint8_t)Control_Input_VT03)
        {
            reset_modes(mode);
            control_state.input = (uint8_t)Control_Input_VT03;
        }
        if(mode == VT03_MODE_N)
            remote_control(&vt03_ctrl.rc);
        else
            keyboard_control(&vt03_ctrl.rc);
    }

    if(Gimbal_turnaround_active != 0u && Main_Control.Chassis_mode != Chassis_Gyro)
        Main_Control.Chassis_mode = Chassis_Unfollow;

    BTB_Message.safe_mode = true;
    BTB_Message.Chassis_mode = Main_Control.Chassis_mode;
    BTB_Message.AI_state = Main_Control.Gimbal_mode == Gimbal_AI && PC_target_available() != 0u;
    BTB_Message.V_sta = MainControl_KeyCheck(KEY_V) != 0u;
}
