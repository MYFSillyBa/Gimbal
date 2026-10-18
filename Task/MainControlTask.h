#ifndef __MAINCONTROLTASK_H__
#define __MAINCONTROLTASK_H__

#include "main.h"
#include "struct_typedef.h"
#include "ChassisTask.h"
#include "GimbalTask.h"
#include "app_DBUS.h"

typedef enum
{
    Chassis_Follow = 0,
    Chassis_Gyro = 1,
    Chassis_Unfollow = 2,
} ChassisMode_e;

typedef enum
{
    Security_Mode = 0,
    Control_Mode = 1,
} ControlType_e;

typedef enum
{
    Control_Input_None = 0,
    Control_Input_RC,
    Control_Input_VT03,
} ControlInput_e;

typedef enum
{
    Gimbal_Normal = 0,
    Gimbal_AI = 1,
} GimbalMode_e;

typedef enum
{
    Shoot_Stop = 0,
    Shoot_Fric_On = 1,
    Shoot_One = 2,
    Shoot_Keep = 3,
} ShootMode_e;

typedef struct
{
    ControlType_e Control_type;
    ControlInput_e Control_input;
    ChassisMode_e Chassis_mode;
    GimbalMode_e Gimbal_mode;
    ShootMode_e Shoot_mode;
    uint32_t single_shot_seq; /* 单调递增的单发请求序号，模式复位时不清零。 */
    int16_t remote_gyro_vz;   /* VT03 N 档的小陀螺旋转速度，沿用原按键工程 ±5000。 */
} Main_Control_t;

typedef struct
{
    int16_t chassis_x;
    int16_t chassis_y;
    int16_t yaw;
    int16_t pitch; /* 转为原控制算法的输入方向；VT03 Pitch 与 DT7 相反。 */
} MainControl_StickInput_t;

extern Main_Control_t Main_Control;

/* 取得当前 VT03 遥控输入。 */
RC_ctrl_t *MainControl_GetNowInput(void);
/* 检查 VT03 在线且当前处于允许控制的档位。 */
uint8_t MainControl_IsOnline(void);
/* 将 VT03 通道转换为底盘和云台使用的摇杆方向。 */
MainControl_StickInput_t MainControl_GetStickInput(void);
/* 检查当前是否为有效键鼠控制。 */
uint8_t MainControl_IsKMOnline(void);
/* 读取有效键鼠模式下指定按键的状态。 */
uint8_t MainControl_KeyCheck(uint16_t key);
/* 检查当前是否为 VT03 摇杆控制档。 */
uint8_t MainControl_ISVT03Online(void);
/* 每 2 ms 调度一次主控制。 */
void MainControl_Task(void *argument);
/* 取走一次掉头请求，并检查当前模式是否允许执行。 */
uint8_t Allow_TurnAround(void);

#endif /* __MAINCONTROLTASK_H__ */
