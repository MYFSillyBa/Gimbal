#ifndef __GIMBALTASK_H__
#define __GIMBALTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "app_PID.h"
#include "struct_typedef.h"

extern volatile fp32 YAW_ANGLE_PID[5];
extern volatile fp32 YAW_SPEED_PID[5];
extern volatile fp32 PITCH_ANGLE_PID[5];
extern volatile fp32 PITCH_SPEED_PID[5];

extern volatile fp32 YAW_AI_ANGLE_PID[5];
extern volatile fp32 YAW_AI_SPEED_PID[5];
extern volatile fp32 PITCH_AI_ANGLE_PID[5];
extern volatile fp32 PITCH_AI_SPEED_PID[5];

extern volatile fp32 PITCH_MIT_PARAM[3];
extern volatile fp32 PITCH_MIT_ANGLE_PID[5];
extern volatile fp32 PITCH_MIT_AI_ANGLE_PID[5];

extern volatile uint8_t Gimbal_turnaround_active;  
extern volatile uint8_t Gimbal_reverse_flag;
extern volatile uint8_t Gimbal_left_90_active;

void GimbalTask(void *argument);

#endif /* __GIMBALTASK_H__ */
