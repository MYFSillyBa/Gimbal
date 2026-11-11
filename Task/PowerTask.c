#include "PowerTask.h"
#include "BSP_FDCAN.h"
#include "BSP_VT03.h"
#include "app_DBUS.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "bsp_uart.h"
#include "FreeRTOS.h"
#include "task.h"

static void update_heartbeats(void);
static void service_imu(void);

/* 每 10 ms 调度设备心跳和通信维护。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void Power_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(10UL); /* 设备心跳与通信维护周期，换算为 RTOS tick。 */
    TickType_t last_wake = xTaskGetTickCount(); /* 上一周期唤醒时刻，单位为 RTOS tick。 */
    (void)argument;
    for (;;)
    {
        service_imu();
        update_heartbeats();
        CAN1_BTB_EncoderFeedback();
        vTaskDelayUntil(&last_wake, period);
    }
}

/* 更新遥控、IMU、视觉、板间及电机的掉线计数。 */
static void update_heartbeats(void)
{
    rc_ctrl.heart_beat(&rc_ctrl);
    vt03_ctrl.rc.heart_beat(&vt03_ctrl.rc);
    mpu_data.heart_beat(&mpu_data);
    PC_data.heart_beat(&PC_data);
    BTB_Message.heart_beat(&BTB_Message);

    /* i 为云台电机反馈数组索引，覆盖 Pitch、Yaw 和折叠电机。 */
    for (uint8_t i = 0; i < 3u; i++)
    {
        gimbal_motor[i].heart_beat(&gimbal_motor[i]);
    }
    /* i 为发射电机反馈数组索引，覆盖两只摩擦轮和拨弹电机。 */
    for (uint8_t i = 0; i < 3u; i++)
    {
        shooter_motor[i].heart_beat(&shooter_motor[i]);
    }
}

/* 在临界区处理 IMU 串口的延迟重启请求。 */
static void service_imu(void)
{
    taskENTER_CRITICAL();
    BSP_USART_IMU_Service();
    taskEXIT_CRITICAL();
}
