#include "PowerTask.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

void Power_Task(void *argument)
{
    const TickType_t delay_10ms = pdMS_TO_TICKS(10UL);
    TickType_t last_wake = xTaskGetTickCount();

    (void)argument;

    for (;;) {
        taskENTER_CRITICAL();
        BSP_USART_IMU_Service();
        taskEXIT_CRITICAL();
        rc_ctrl.heart_beat(&rc_ctrl);
        vt03_ctrl.rc.heart_beat(&vt03_ctrl.rc);
        mpu_data.heart_beat(&mpu_data);
        PC_data.heart_beat(&PC_data);
        BTB_Message.heart_beat(&BTB_Message);

        for(uint8_t i = 0; i < 2u; i++)
        {
            gimbal_motor[i].heart_beat(&gimbal_motor[i]);
        }
        for(uint8_t i = 0; i < 3u; i++)
        {
            shooter_motor[i].heart_beat(&shooter_motor[i]);
        }
        CAN1_BTB_EncoderFeedback();

        vTaskDelayUntil(&last_wake, delay_10ms);
    }
}
