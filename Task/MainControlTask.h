#ifndef __MAINCONTROLTASK_H__
#define __MAINCONTROLTASK_H__

#include "main.h"
#include "struct_typedef.h"
#include "app_DBUS.h"

typedef enum
{
    Chassis_Follow = 0, /* 底盘跟随云台朝向。 */
    Chassis_Gyro = 1, /* 底盘小陀螺旋转。 */
    Chassis_Unfollow = 2, /* 底盘保持当前朝向，不跟随云台。 */
} ChassisMode_e;

typedef enum
{
    Security_Mode = 0, /* 安全模式，禁止主动控制输出。 */
    Control_Mode = 1, /* 有效输入下的正常控制模式。 */
} ControlType_e;

typedef enum
{
    Control_Input_None = 0, /* 当前无有效控制输入。 */
    Control_Input_RC, /* 保留的传统 DBUS 遥控输入标识。 */
    Control_Input_VT03, /* VT03 遥控或键鼠输入。 */
} ControlInput_e;

typedef enum
{
    Gimbal_Normal = 0, /* 手动云台角度控制。 */
    Gimbal_AI = 1, /* 视觉自瞄云台控制。 */
} GimbalMode_e;

typedef enum
{
    Shoot_Stop = 0, /* 停止摩擦轮与拨弹。 */
    Shoot_Fric_On = 1, /* 摩擦轮开启，等待开火请求。 */
    Shoot_One = 2, /* 产生一次单发请求。 */
    Shoot_Keep = 3, /* 持续连发请求。 */
} ShootMode_e;

typedef struct
{
    ControlType_e Control_type; /* 当前安全或正常控制状态。 */
    ControlInput_e Control_input; /* 当前生效的控制输入来源。 */
    ChassisMode_e Chassis_mode; /* 请求的底盘跟随、小陀螺或不跟随模式。 */
    GimbalMode_e Gimbal_mode; /* 请求的手动或视觉自瞄模式。 */
    ShootMode_e Shoot_mode; /* 请求的摩擦轮与开火模式。 */
    uint32_t single_shot_seq; /* 单调递增的单发请求序号，模式复位时不清零。 */
    int16_t remote_gyro_vz;   /* VT03 N 档的小陀螺旋转指令，沿用板间协议单位，取值 ±5000。 */
} Main_Control_t;

typedef struct
{
    int16_t chassis_x; /* 底盘横向摇杆原始值，右拨为正。 */
    int16_t chassis_y; /* 底盘纵向摇杆原始值，前推为正。 */
    int16_t yaw; /* Yaw 摇杆原始值，沿用原控制算法方向。 */
    int16_t pitch; /* Pitch 摇杆原始值，转为原控制算法方向；VT03 Pitch 与 DT7 相反。 */
} MainControl_StickInput_t;

extern Main_Control_t Main_Control; /* 各任务共享的主控制状态与请求。 */

/* 取得当前 VT03 遥控输入。 */
RC_ctrl_t *MainControl_GetNowInput(void);
/* 检查 VT03 在线且当前处于允许控制的档位。 */
uint8_t MainControl_IsOnline(void);
/* 将 VT03 通道转换为底盘和云台使用的摇杆方向。 */
MainControl_StickInput_t MainControl_GetStickInput(void);
/* 检查当前是否为有效键鼠控制。 */
uint8_t MainControl_IsKMOnline(void);
/* 读取有效键鼠模式下指定按键的状态。
 * 参数说明：
 * key：待查询按键的位掩码。
 */
uint8_t MainControl_KeyCheck(uint16_t key);
/* 检查当前是否为 VT03 摇杆控制档。 */
uint8_t MainControl_ISVT03Online(void);
/* 每 2 ms 调度一次主控制。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void MainControl_Task(void *argument);
/* 取走一次掉头请求，并检查当前模式是否允许执行。 */
uint8_t Allow_TurnAround(void);

#endif /* __MAINCONTROLTASK_H__ */
