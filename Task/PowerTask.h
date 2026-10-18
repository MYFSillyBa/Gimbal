#ifndef __POWERTASK_H__
#define __POWERTASK_H__

#include "main.h"
#include "BSP_FDCAN.h"
#include "BSP_VT03.h"
#include "app_DBUS.h"
#include "app_IMU.h"
#include "app_PC.h"
#include "bsp_uart.h"

/* 每 10 ms 调度设备心跳和通信维护。 */
void Power_Task(void *argument);

#endif /* __POWERTASK_H__ */
