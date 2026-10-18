#include "MainControlTask.h"
#include "BSP_FDCAN.h"
#include "Gimbaltask.h"
#include "BSP_VT03.h"
#include "app_DBUS.h"
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

#define CH4_UP_THRESHOLD        (-580)
#define CH4_DOWN_THRESHOLD      (580)
#define RC_RESET_CH4_UP_THRESHOLD (-650)

static uint8_t ch4_up_release = 1u;
static uint8_t remote_unfollow_enabled;
static volatile uint8_t remote_turnaround_request;

Main_Control_t Main_Control;

RC_ctrl_t *MainControl_GetNowInput(void)
{
    if(Main_Control.Control_input == Control_Input_VT03)
    {
        return VT03_GetRemoteControlPoint();
    }

    return get_remote_control_point();
}

uint8_t MainControl_IsOnline(void)
{
    if(Main_Control.Control_input == Control_Input_VT03)
    {
        return VT03_Is_Online();
    }

    if(Main_Control.Control_input == Control_Input_RC)
    {
        return (uint8_t)(get_remote_control_point()->init_flag == 0u);
    }

    return 0u;
}

uint8_t MainControl_IsKMOnline(void)
{
    return (uint8_t)(Main_Control.Control_input == Control_Input_VT03 && VT03_Is_KM_Mode() != 0u);
}

uint8_t MainControl_KeyCheck(uint16_t key)
{
    if(MainControl_IsKMOnline() == 0u)
    {
        return 0u;
    }

    return VT03_Key_Check(key);
}

uint8_t MainControl_ISVT03Online(void)
{
    return (uint8_t)(Main_Control.Control_input == Control_Input_VT03 && VT03_Is_Online() != 0u && vt03_ctrl.rc.s[0] == VT03_MODE_N);
}

MainControl_StickInput_t MainControl_GetStickInput(void)
{
    const RC_ctrl_t *rc = MainControl_GetNowInput();
    MainControl_StickInput_t input;
    if(MainControl_ISVT03Online() != 0u)
    {
        input.chassis_x = rc->ch[3]; /* 左摇杆左右 */
        input.chassis_y = rc->ch[2]; /* 左摇杆前后 */
        input.yaw = rc->ch[0];      /* 右摇杆左右 */
        input.pitch = -rc->ch[1];   /* 右摇杆上下，沿用之前反向映射 */
    }
    else
    {
        input.chassis_x = rc->ch[0];
        input.chassis_y = rc->ch[1];
        input.yaw = rc->ch[2];
        input.pitch = rc->ch[3];
    }
    return input;
}

uint8_t Allow_TurnAround(void)
{
    uint8_t request;
    taskENTER_CRITICAL();
    request = remote_turnaround_request;
    remote_turnaround_request = 0u;
    taskEXIT_CRITICAL();
    return (uint8_t)(request != 0u && Main_Control.Control_type == Control_Mode &&
                     MainControl_ISVT03Online() != 0u &&
                     remote_unfollow_enabled == 0u && Gimbal_turnaround_active == 0u);
}

static uint8_t button_pressed(uint8_t pressed, uint8_t *released)
{
    if(pressed == 0u)
    {
        *released = 1u;
        return 0u;
    }
    uint8_t edge = *released;
    *released = 0u;
    return edge;
}

static void vt03Mode_Select(void)
{
    uint8_t vt03_online = VT03_Is_Online();
    uint8_t vt03_safe   = VT03_Is_Safe_Mode();

    if(vt03_online == 0u || vt03_safe != 0u)
    {
        Main_Control.Control_type  = Security_Mode;
        Main_Control.Control_input = Control_Input_None;
        return;
    }

    switch(vt03_ctrl.rc.s[0])
    {
        case VT03_MODE_C:
            Main_Control.Control_type  = Security_Mode;
            Main_Control.Control_input = Control_Input_None;
        break;

        case VT03_MODE_N:
            Main_Control.Control_type  = Control_Mode;
            Main_Control.Control_input = Control_Input_RC;
        break;

        case VT03_MODE_S:
            Main_Control.Control_type  = Control_Mode;
            Main_Control.Control_input = Control_Input_VT03;
        break;
    }
}

static uint8_t key_toggle(uint16_t key, uint8_t *release_flag)
{
    if(MainControl_KeyCheck(key) != 0u)
    {
        if(*release_flag != 0u)
        {
            *release_flag = 0u;
            return 1u;
        }
    }
    else
    {
        *release_flag = 1u;
    }

    return 0u;
}

static uint8_t ch4_up_toggle(const RC_ctrl_t *rc)
{
    if(rc->ch[4] <= CH4_UP_THRESHOLD)
    {
        if(ch4_up_release != 0u)
        {
            ch4_up_release = 0u;
            return 1u;
        }
    }
    else
    {
        ch4_up_release = 1u;
    }

    return 0u;
}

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
