#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "FreeRTOS.h"
#include "../Task/MainControlTask.c"
#include "../BSP/BSP_VT03.c"
#include "../Task/ChassisTask.c"
#include "../APP/app_PID.c"

static unsigned failures;
static jmp_buf task_exit;
static uint32_t tick;
static unsigned left90_requests;
static uint8_t calibrated;
motor_measure_t gimbal_motor[3];
static BTB_Message_struct chassis_sent;
RC_ctrl_t rc_ctrl;
PC_Data_t PC_data;
BTB_Message_struct BTB_Message;
volatile uint8_t shooter_test; /*模拟台架测试开关*/
volatile uint8_t Gimbal_turnaround_active, Gimbal_reverse_flag, Gimbal_left_90_active;
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
TickType_t xTaskGetTickCount(void) { return tick; }
void vTaskDelayUntil(TickType_t *t, TickType_t n) { tick += n; longjmp(task_exit,1); }
void osDelay(unsigned n) { tick += n; longjmp(task_exit,1); }
void BSP_USART_VT03_Init(uint32_t *a,uint32_t *b,uint32_t n) {}
RC_ctrl_t *get_remote_control_point(void) { return &rc_ctrl; }
uint8_t PC_target_available(void) { return PC_data.init_flag == 0 && PC_data.target_valid; }
uint8_t PC_next_aim_mode(uint8_t m) { return m == 0 ? 2 : (m == 2 ? 3 : 0); }
void Gimbal_RequestLeft90Toggle(void) { left90_requests++; }
fp32 Gimbal_GetYawForwardRad(void) { return 0; }
uint8_t Gimbal_IsCalibrated(void) { return calibrated; }
motor_measure_t *get_Gimbal_yaw_motor_measure_point(void) { return &gimbal_motor[1]; }
void CAN1_BTB_Control(BTB_Message_struct *p) { chassis_sent=*p; }
void CAN1_BTB_UIRefreshRequest(uint8_t a,uint8_t b) {}
static void step(void) { if (setjmp(task_exit) == 0) MainControl_Task(NULL); }
static void chassis_step(void) { if (setjmp(task_exit) == 0) Chassis_Task(NULL); }

int main(void)
{
    vt03_ctrl.rc.init_flag = 0; vt03_ctrl.rc.s[0] = VT03_MODE_C; step();
    vt03_ctrl.rc.s[0] = VT03_MODE_N; step(); step();
    CHECK(Main_Control.Control_input == Control_Input_VT03 && Main_Control.Control_type == Control_Mode,
          "N selects VT03 sticks, independent of DBUS");
    vt03_ctrl.rc.ch[0]=10; vt03_ctrl.rc.ch[1]=20; vt03_ctrl.rc.ch[2]=30; vt03_ctrl.rc.ch[3]=40;
    MainControl_StickInput_t sticks = MainControl_GetStickInput();
    CHECK(sticks.yaw == 10 && sticks.pitch == -20 && sticks.chassis_x == 40 && sticks.chassis_y == 30,
          "N stick mapping matches reference");
    vt03_ctrl.custom_left_button = 1; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "remote left button toggles friction");
    for (unsigned i=0;i<8;i++) step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "held button does not retoggle friction");
    vt03_ctrl.rc.ch[4] = -400; step();
    CHECK(Main_Control.Shoot_mode == Shoot_One, "negative dial creates one single-shot request");
    step(); CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "short hold does not repeat single shots");
    for (unsigned i=0;i<250;i++) step();
    CHECK(Main_Control.Shoot_mode == Shoot_Keep, "long dial hold requests continuous firing");
    vt03_ctrl.rc.ch[4] = 0; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "dial release stops continuous firing");
    vt03_ctrl.custom_right_button=1; step();
    CHECK(Main_Control.Chassis_mode == Chassis_Unfollow, "remote right button disables following");
    vt03_ctrl.trigger=1; step();
    CHECK(Main_Control.Chassis_mode == Chassis_Gyro && Main_Control.remote_gyro_vz == -5000,
          "trigger toggles gyro while unfollowing");
    vt03_ctrl.rc.s[0] = VT03_MODE_C; step();
    CHECK(Main_Control.Control_type == Security_Mode && Main_Control.Shoot_mode == Shoot_Stop,
          "C clears fire and control state");
    vt03_ctrl.rc.s[0] = VT03_MODE_N; step(); step();
    CHECK(Main_Control.Shoot_mode == Shoot_Stop, "held button across C to N does not restart friction");
    vt03_ctrl.custom_left_button=0; vt03_ctrl.custom_right_button=0; vt03_ctrl.trigger=0; step();
    vt03_ctrl.rc.s[0] = VT03_MODE_S; vt03_ctrl.rc.v=KEY_Z; step(); step();
    CHECK(MainControl_IsKMOnline() && Main_Control.Shoot_mode == Shoot_Stop,
          "keyboard mode requires release after switching");
    vt03_ctrl.rc.v=0; step(); vt03_ctrl.rc.v=KEY_Z; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "Z toggles keyboard friction");
    vt03_ctrl.rc.v=0; step();
    vt03_ctrl.rc.v=KEY_Q|KEY_E; step();
    CHECK(!BTB_Message.AI_Fire_Control && !Allow_TurnAround(), "Q/E are reserved for folding");
    vt03_ctrl.rc.v=0; step(); vt03_ctrl.rc.v=KEY_R; step();
    CHECK(BTB_Message.AI_Fire_Control, "R toggles automatic fire control");
    vt03_ctrl.rc.v=0; step(); vt03_ctrl.rc.v=KEY_F; step();
    CHECK(Allow_TurnAround(), "F requests the existing turnaround action");
    vt03_ctrl.rc.press_r=1; vt03_ctrl.rc.press_l=1; step();
    CHECK(Main_Control.Gimbal_mode == Gimbal_AI, "right mouse selects auto aim");
    vt03_ctrl.rc.v=KEY_W; gimbal_motor[1].init_flag=0; gimbal_motor[1].DM_ecd=0;
    calibrated=1; key_vx=key_vy=0;
    chassis_step(); float first_speed=chassis_sent.Chassis_Vy;
    chassis_step(); float second_speed=chassis_sent.Chassis_Vy;
    CHECK(first_speed==56 && second_speed==112, "keyboard acceleration retains stick units before body conversion");
    const uint16_t move_keys[4]={KEY_W,KEY_S,KEY_A,KEY_D};
    const int16_t move_expected[4][2]={{0,56},{0,-56},{56,0},{-56,0}};
    for(unsigned i=0;i<4;i++)
    {
        vt03_ctrl.rc.v=move_keys[i];key_vx=key_vy=0;
        chassis_step();
        CHECK(chassis_sent.Chassis_Vx==move_expected[i][0] && chassis_sent.Chassis_Vy==move_expected[i][1],
              "W/S are +/-Y and A/D are +/-X with Y forward and X left");
    }
    vt03_ctrl.rc.v=KEY_W;key_vx=key_vy=0;gimbal_motor[1].DM_ecd=CHASSIS_PI*.5f;
    chassis_step();
    CHECK(chassis_sent.Chassis_Vx==-56 && chassis_sent.Chassis_Vy==0,
          "W remains gun-forward after a positive quarter-turn of yaw");
    vt03_ctrl.rc.s[0]=VT03_MODE_N;vt03_ctrl.rc.ch[3]=40;vt03_ctrl.rc.ch[2]=30;
    gimbal_motor[1].DM_ecd=0;chassis_step();
    CHECK(chassis_sent.Chassis_Vx==-280 && chassis_sent.Chassis_Vy==210,
          "right and forward VT03 stick produce -X and +Y");
    vt03_ctrl.rc.ch[3]=-40;vt03_ctrl.rc.ch[2]=-30;chassis_step();
    CHECK(chassis_sent.Chassis_Vx==280 && chassis_sent.Chassis_Vy==-210,
          "left and backward VT03 stick produce +X and -Y");
    vt03_ctrl.rc.s[0]=VT03_MODE_S;
    gimbal_motor[1].init_flag=0; gimbal_motor[1].DM_ecd=1;
    calibrated=0; Main_Control.Chassis_mode=Chassis_Follow; chassis_step();
    CHECK(chassis_sent.Chassis_Vz==0, "uncalibrated yaw center cannot command chassis following");
    CHECK(!chassis_sent.safe_mode && !chassis_sent.Chassis_Vx && !chassis_sent.Chassis_Vy,
          "uncalibrated yaw center revokes gun-frame movement instead of changing its coordinate frame");
    vt03_ctrl.rc.init_flag=1; step();
    CHECK(Main_Control.Control_type == Security_Mode && Main_Control.Shoot_mode == Shoot_Stop,
          "remote loss immediately clears controls");

    /* DBUS 接在云台上：VT03 离线时中档接管，VT03 在线时仍优先。 */
    rc_ctrl.init_flag=0; rc_ctrl.s[1]=RC_SW_MID; rc_ctrl.s[0]=RC_SW_MID; step();
    CHECK(Main_Control.Control_input == Control_Input_RC && Main_Control.Control_type == Control_Mode,
          "DBUS mid switch takes over when VT03 is offline");
    vt03_ctrl.rc.init_flag=0; vt03_ctrl.rc.s[0]=VT03_MODE_N; step(); step();
    CHECK(Main_Control.Control_input == Control_Input_VT03, "VT03 stick mode takes priority over DBUS");
    vt03_ctrl.rc.init_flag=1; rc_ctrl.s[1]=RC_SW_DOWN; step();
    CHECK(Main_Control.Control_type == Security_Mode, "DBUS safe switch forces security mode");

    /* DBUS 遥控映射沿用老工程：上档不跟随并开摩擦轮，拨轮下拨单发。 */
    vt03_ctrl.rc.init_flag=1; rc_ctrl.init_flag=0; rc_ctrl.s[1]=RC_SW_MID;
    BTB_Message.Shoot_Heat_flag=1;
    rc_ctrl.s[0]=RC_SW_MID; step();
    rc_ctrl.s[0]=RC_SW_UP; rc_ctrl.ch[4]=0; step();
    CHECK(Main_Control.Chassis_mode == Chassis_Unfollow && Main_Control.Shoot_mode == Shoot_Fric_On,
          "DBUS up switch selects unfollow and arms the friction wheels");
    rc_ctrl.ch[4]=700; step();
    CHECK(Main_Control.Shoot_mode == Shoot_One, "DBUS dial down creates one single-shot request");
    for(unsigned i=0;i<RC_FIRE_HOLD_COUNT-2;i++) step();
    CHECK(Main_Control.Shoot_mode != Shoot_Keep, "DBUS hold below 200 ms remains single-shot");
    step();
    CHECK(Main_Control.Shoot_mode == Shoot_Keep, "DBUS hold reaches continuous firing at 200 ms");
    rc_ctrl.ch[4]=0; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "DBUS dial release stops firing");

    /* 台架无裁判许可时，开关只放行拨轮请求，安全档仍立即停机。 */
    BTB_Message.Shoot_Heat_flag=0;
    rc_ctrl.ch[4]=700; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "default mode blocks DBUS fire without heat permission");
    shooter_test=1;
    rc_ctrl.ch[4]=0; step();
    rc_ctrl.ch[4]=700; step();
    CHECK(Main_Control.Shoot_mode == Shoot_One, "bench mode permits DBUS single fire without referee");
    for(unsigned i=0;i<RC_FIRE_HOLD_COUNT-1;i++) step();
    CHECK(Main_Control.Shoot_mode == Shoot_Keep, "bench mode keeps the 200 ms continuous-fire transition");
    rc_ctrl.ch[4]=0; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "bench dial release stops continuous fire");
    shooter_test=0;
    rc_ctrl.ch[4]=700; step();
    CHECK(Main_Control.Shoot_mode == Shoot_Fric_On, "clearing bench mode restores DBUS heat permission");
    shooter_test=1;
    rc_ctrl.s[1]=RC_SW_DOWN; step();
    CHECK(Main_Control.Control_type == Security_Mode && Main_Control.Shoot_mode == Shoot_Stop,
          "bench mode cannot override the DBUS safety switch");
    rc_ctrl.s[1]=RC_SW_MID;
    rc_ctrl.s[0]=RC_SW_UP;
    rc_ctrl.ch[4]=700;
    step();
    CHECK(Main_Control.Shoot_mode == Shoot_One,
          "reference dial logic starts a single shot on the first held-fire cycle after enabling");
    printf("control: %u failure(s)\n",failures); return failures != 0;
}
