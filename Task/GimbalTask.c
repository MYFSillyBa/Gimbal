#include "GimbalTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

volatile fp32 YAW_ANGLE_PID[5]            = { 0.28f  , 0.0f    , 0.3f    , 5500.0f , 0.0f   };
volatile fp32 YAW_SPEED_PID[5]            = { 2.8f   , 0.03f   , 0.0f    , 22000.0f, 1800.0f};
volatile fp32 PITCH_ANGLE_PID[5]          = { 600.0f , 0.2f    , 2.0f    , 6000.0f , 1500.0f};
volatile fp32 PITCH_SPEED_PID[5]          = {-0.001f ,-0.0001f , 0.0f    , 16000.0f, 0.0f   };

volatile fp32 YAW_AI_ANGLE_PID[5]         = { 0.35f  , 0.0f    , 0.3f    , 6500.0f , 0.0f   };
volatile fp32 YAW_AI_SPEED_PID[5]         = { 3.3f   , 0.05f   , 0.0f    , 24000.0f, 2000.0f};
volatile fp32 PITCH_AI_ANGLE_PID[5]       = { 600.0f , 0.2f    , 2.0f    , 6000.0f , 1500.0f};
volatile fp32 PITCH_AI_SPEED_PID[5]       = {-0.001f ,-0.0001f , 0.0f    , 16000.0f, 0.0f   };

volatile fp32 PITCH_MIT_PARAM[3]          = { 90.5f  , 1.2f    , 1.0f};
volatile fp32 PITCH_MIT_ANGLE_PID[5]      = { 0.012f , 0.0f    , 0.0006f , 0.12f   , 0.0f   };
volatile fp32 PITCH_MIT_AI_ANGLE_PID[5]   = { 0.0082f, 0.00008f, 0.00012f, 0.10f   , 0.03f  };

volatile uint8_t Gimbal_turnaround_active;  
volatile uint8_t Gimbal_reverse_flag;
volatile uint8_t Gimbal_left_90_active;

void GimbalTask(void *argument)
{
  /* USER CODE BEGIN GimbalTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END GimbalTask */
}
