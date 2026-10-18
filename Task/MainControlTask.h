#ifndef __MAINCONTROLTASK_H__
#define __MAINCONTROLTASK_H__

#include "main.h"
#include "struct_typedef.h"
#include "ChassisTask.h"
#include "GimbalTask.h"
#include "app_DBUS.h"

typedef enum {
    Chassis_Follow = 0,
    Chassis_Gyro = 1,
    Chassis_Unfollow = 2,
} ChassisMode_e;

typedef enum {
    Security_Mode = 0,
    Control_Mode = 1,
} ControlType_e;

typedef enum {
    Control_Input_None = 0,
    Control_Input_RC,
    Control_Input_VT03,
} ControlInput_e;

typedef enum {
    Gimbal_Normal = 0,
    Gimbal_AI = 1,
} GimbalMode_e;

typedef enum {
    Shoot_Stop = 0,
    Shoot_Fric_On = 1,
    Shoot_One = 2,
    Shoot_Keep = 3,
} ShootMode_e;

typedef struct {
    ControlType_e Control_type;
    ControlInput_e Control_input;
    ChassisMode_e Chassis_mode;
    GimbalMode_e Gimbal_mode;
    ShootMode_e Shoot_mode;
    uint32_t single_shot_seq; /* Monotonic request; survives mode resets. */
    int16_t remote_gyro_vz; /* VT03 N 档的小陀螺旋转速度，沿用原按键工程 ±5000。 */
} Main_Control_t;

typedef struct {
    int16_t chassis_x;
    int16_t chassis_y;
    int16_t yaw;
    int16_t pitch; /* 转为原控制算法的输入方向；VT03 Pitch 与 DT7 相反。 */
} MainControl_StickInput_t;

extern Main_Control_t Main_Control;

RC_ctrl_t *MainControl_GetNowInput(void);
uint8_t MainControl_IsOnline(void);
MainControl_StickInput_t MainControl_GetStickInput(void);
uint8_t MainControl_IsKMOnline(void);
uint8_t MainControl_KeyCheck(uint16_t key);
uint8_t MainControl_ISVT03Online(void);
void MainControl_Task(void *argument);
void MainControl_Step(void);
uint8_t Allow_TurnAround(void);

#endif /* __MAINCONTROLTASK_H__ */
