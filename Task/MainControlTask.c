#include "MainControlTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

Main_Control_t Main_Control;

void MainControl_Task(void *argument)
{
  /* USER CODE BEGIN MainControl_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END MainControl_Task */
}
