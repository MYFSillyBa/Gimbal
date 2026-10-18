#ifndef __MAINCONTROLTASK_H__
#define __MAINCONTROLTASK_H__

#include "main.h"
#include "struct_typedef.h"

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
    int16_t remote_gyro_vz; /* VT03 N 档的小陀螺旋转速度，沿用原按键工程 ±5000。 */
} Main_Control_t;

extern Main_Control_t Main_Control;

#endif /* __MAINCONTROLTASK_H__ */
