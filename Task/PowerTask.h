#ifndef __POWERTASK_H__
#define __POWERTASK_H__

/* 每 10 ms 调度设备心跳和通信维护。
 * 参数说明：
 * argument：RTOS 保留任务参数，本任务未使用。
 */
void Power_Task(void *argument);

#endif /* __POWERTASK_H__ */
