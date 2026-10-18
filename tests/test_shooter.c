#include <stdio.h>
#include <string.h>
#include <setjmp.h>
#include "FreeRTOS.h"
#include "../Task/ShooterTask.c"
#include "../APP/app_PID.c"
static unsigned failures;
static uint32_t tick;
static jmp_buf task_exit;
static int16_t loader_command, left_command, right_command;
static uint8_t remote_online=1, referee_online=1, auto_ready=1;
motor_measure_t shooter_motor[3];
Main_Control_t Main_Control;
BTB_Message_struct BTB_Message;
PC_Data_t PC_data;
FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan2={FDCAN2};
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
TickType_t xTaskGetTickCount(void) { return tick; }
void vTaskDelayUntil(TickType_t *t,TickType_t n) { tick+=n; longjmp(task_exit,1); }
uint8_t BTB_RefereeIsValid(void) { return referee_online; }
uint8_t MainControl_IsOnline(void) { return remote_online; }
uint8_t Gimbal_AutoFireReady(void) { return auto_ready; }
motor_measure_t *get_Shooter_loader_motor_measure_point(void) { return &shooter_motor[0]; }
motor_measure_t *get_Shooter_right_motor_measure_point(void) { return &shooter_motor[1]; }
motor_measure_t *get_Shooter_left_motor_measure_point(void) { return &shooter_motor[2]; }
void CAN_cmd_loader(FDCAN_HandleTypeDef *h,int16_t c) { loader_command=c; }
void CAN_cmd_friction(FDCAN_HandleTypeDef *h,int16_t r,int16_t l) { right_command=r; left_command=l; }
static void one_task_cycle(void) { if(setjmp(task_exit)==0) Shooter_Task(NULL); }

int main(void)
{
    Main_Control.Control_type=Control_Mode; Main_Control.Shoot_mode=Shoot_Keep;
    BTB_Message.Shoot_Heat_flag=1; BTB_Message.HP_state=1;
    BTB_Message.shoot_heat_limit=120; BTB_Message.cooling_value=30;
    one_task_cycle();
    CHECK(loader_command==0, "unspun friction wheels must inhibit loader");
    shooter_motor[1].init_flag=1;
    one_task_cycle();
    CHECK(loader_command==0 && left_command==0 && right_command==0, "motor offline zeros all shooter outputs");
    shooter_motor[1].init_flag=0; remote_online=0; one_task_cycle();
    CHECK(loader_command==0 && left_command==0 && right_command==0, "live remote loss zeros shooter without waiting for mode task");
#ifdef SHOOTER_CONTROL_IMPLEMENTED
    remote_online=1; Main_Control.Shoot_mode=Shoot_Fric_On; Shooter_Init();
    Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
    CHECK(Shooter_Control.loader_busy && Shooter_Control.loader_pid.set==2000,
          "legacy single shot starts immediately at fixed RPM before friction spinup");
    shooter_motor[0].total_ecd=24576; shooter_motor[0].speed_rpm=2000; Shooter_Step();
    CHECK(Shooter_Control.loader_busy && Shooter_Control.loader_pid.set==2000,
          "one encoder slot alone cannot end a legacy single shot");
    shooter_motor[1].speed_rpm=-6500; shooter_motor[2].speed_rpm=6500;
    for(unsigned i=0;i<5;i++) Shooter_Step();
    shooter_motor[1].speed_rpm=-6400; shooter_motor[0].speed_rpm=0; Shooter_Step();
    CHECK(!Shooter_Control.loader_busy && loader_command==0,
          "a previously ready friction wheel dropping speed completes the shot");
    CHECK(Shooter_Control.heat>9 && Shooter_Control.heat<10.1f,
          "encoder heat estimate and drop completion cannot double-count one round");
    for(unsigned i=0;i<20;i++) Shooter_Step();
    CHECK(!Shooter_Control.loader_busy && loader_command==0, "held Shoot_One cannot repeat the same request");
    Main_Control.Shoot_mode=Shoot_Fric_On; Shooter_Init();
    shooter_motor[1].speed_rpm=-6500; shooter_motor[2].speed_rpm=6500;
    Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
    shooter_motor[1].speed_rpm=-6400;
    for(unsigned i=0;i<SHOOTER_ONE_MIN_TICKS-2;i++) Shooter_Step();
    CHECK(Shooter_Control.loader_busy, "friction drop cannot complete a shot before 10 ms");
    Shooter_Step(); CHECK(!Shooter_Control.loader_busy, "drop can complete after the 10 ms minimum");
    Main_Control.Shoot_mode=Shoot_Fric_On; Shooter_Init();
    shooter_motor[1].speed_rpm=-6400; shooter_motor[0].speed_rpm=2000;
    Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
    for(unsigned i=0;i<SHOOTER_ONE_TIMEOUT_TICKS-2;i++) Shooter_Step();
    CHECK(Shooter_Control.loader_busy, "single shot without any ready observation waits until timeout");
    Shooter_Step();
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.fault==0,
          "500 ms single-shot timeout exits normally without fault latch");
    Main_Control.Shoot_mode=Shoot_Fric_On; Shooter_Init();
    shooter_motor[1].speed_rpm=-6500; shooter_motor[0].speed_rpm=0;
    Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
    for(unsigned i=0;i<SHOOTER_ONE_TIMEOUT_TICKS-1;i++) Shooter_Step();
    CHECK(!Shooter_Control.loader_busy && Shooter_Control.fault==0 && shooter_state.reverse_ticks==0,
          "legacy single-shot timeout includes jam reversal time");
    shooter_motor[0].speed_rpm=0; shooter_motor[1].speed_rpm=-6500;
    Main_Control.Shoot_mode=Shoot_Keep; referee_online=0; Shooter_Step();
    CHECK(loader_command==0, "referee data loss cancels firing");
    referee_online=1; Main_Control.Gimbal_mode=Gimbal_AI; BTB_Message.AI_Fire_Control=1; auto_ready=0;
    for(unsigned i=0;i<15;i++) Shooter_Step();
    CHECK(loader_command==0, "automatic fire waits for actual aim alignment");
    Main_Control.Gimbal_mode=Gimbal_Normal; BTB_Message.AI_Fire_Control=0;
    for(unsigned i=0;i<45;i++) Shooter_Step();
    CHECK(loader_command<0, "sustained stall enters bounded reverse recovery");
    Main_Control.Shoot_mode=Shoot_Stop; Shooter_Step();
    CHECK(loader_command==0 && left_command==0 && right_command==0, "stop cancels reversal in the same cycle");
    Main_Control.Shoot_mode=Shoot_Keep;
    for(unsigned i=0;i<700;i++) Shooter_Step();
    CHECK(Shooter_Control.fault!=0 && loader_command==0, "repeated jams latch a fault rather than reverse forever");
    Main_Control.Shoot_mode=Shoot_Stop; Shooter_Step(); Main_Control.Shoot_mode=Shoot_Keep;
    shooter_motor[1].init_flag=1; Shooter_Step(); shooter_motor[1].init_flag=0;
    for(unsigned i=0;i<15;i++) Shooter_Step();
    CHECK(Shooter_Control.fault==3 && loader_command==0 && left_command==0 && right_command==0,
          "motor reconnection cannot restart an old held firing command");
    Main_Control.Shoot_mode=Shoot_Stop; Shooter_Step();
    CHECK(Shooter_Control.fault==0, "explicit friction stop rearms after feedback loss");
    Main_Control.Shoot_mode=Shoot_Keep; shooter_motor[0].total_ecd=0; Shooter_Init();
    for(unsigned i=0;i<12;i++) Shooter_Step();
    shooter_motor[0].total_ecd=10000; shooter_motor[0].speed_rpm=1000; Shooter_Step();
    shooter_motor[0].speed_rpm=0;
    for(unsigned i=0;i<27;i++) Shooter_Step();
    for(unsigned i=0;i<60;i++) {
        shooter_motor[0].total_ecd-=1000; shooter_motor[0].speed_rpm=-1000; Shooter_Step();
    }
    for(unsigned i=0;i<60;i++) {
        shooter_motor[0].total_ecd+=1000; shooter_motor[0].speed_rpm=1000; Shooter_Step();
    }
    CHECK(shooter_state.jam_retries==1, "returning to the same jam point cannot reset retry budget");
    CHECK(Shooter_Control.heat<.01f, "repeated travel below one net slot cannot count as fired rounds");
    Main_Control.Shoot_mode=Shoot_Stop; Shooter_Step(); Shooter_Init();
    Main_Control.Shoot_mode=Shoot_Fric_On;
    for(unsigned i=0;i<12;i++) Shooter_Step();
    for(unsigned shot=0;shot<3;shot++) {
        Main_Control.single_shot_seq++; Main_Control.Shoot_mode=Shoot_One; Shooter_Step();
        for(unsigned i=0;i<5;i++) Shooter_Step();
        shooter_motor[1].speed_rpm=-6400; Shooter_Step();
        shooter_motor[1].speed_rpm=-6500;
        Main_Control.Shoot_mode=Shoot_Fric_On; Shooter_Step();
    }
    CHECK(Shooter_Control.heat>25, "every friction-drop-completed single shot contributes heat exactly once");
#endif
    printf("shooter: %u failure(s)\n",failures); return failures != 0;
}
