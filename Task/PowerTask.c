#include "PowerTask.h"
#include "FreeRTOS.h"
#include "task.h"

/* 更新遥控、IMU、视觉、板间及电机的掉线计数。 */
static void power_update_device_heartbeats(void)
{
    rc_ctrl.heart_beat(&rc_ctrl);
    vt03_ctrl.rc.heart_beat(&vt03_ctrl.rc);
    mpu_data.heart_beat(&mpu_data);
    PC_data.heart_beat(&PC_data);
    BTB_Message.heart_beat(&BTB_Message);

    for (uint8_t i = 0; i < 2u; i++)
    {
        gimbal_motor[i].heart_beat(&gimbal_motor[i]);
    }
    for (uint8_t i = 0; i < 3u; i++)
    {
        shooter_motor[i].heart_beat(&shooter_motor[i]);
    }
}

/* 在临界区处理 IMU 串口的延迟重启请求。 */
static void power_service_imu_receiver(void)
{
    taskENTER_CRITICAL();
    BSP_USART_IMU_Service();
    taskEXIT_CRITICAL();
}

/* 每 10 ms 调度设备心跳和通信维护。 */
void Power_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(10UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    for (;;)
    {
        power_service_imu_receiver();
        power_update_device_heartbeats();
        CAN1_BTB_EncoderFeedback();
        vTaskDelayUntil(&last_wake, period);
    }
}
