#include "GimbalTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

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
