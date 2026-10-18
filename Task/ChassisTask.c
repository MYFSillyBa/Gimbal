#include "ChassisTask.h"
#include "MainControlTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

static fp32 limit(fp32 value,fp32 min_max)
{
  if(value < -min_max) return -min_max;
  if(value > min_max) return min_max;
  return value;
}

void Chassis_Task(void *argument)
{
  /* USER CODE BEGIN Chassis_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Chassis_Task */
}