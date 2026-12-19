#include <stdio.h>
#include <string.h>
#include <math.h>
#include <setjmp.h>
#include "FreeRTOS.h"
#include "../Task/GimbalTask.c"
#include "MainControlTask.h"
#include "app_IMU.h"
#include "app_PC.h"

static unsigned failures, disables, enables, commands, pc_sends;
static float last_pitch_position, last_pitch_velocity, last_pitch_torque, last_yaw_voltage;
static float requested_pitch_velocity, requested_pitch_torque;
static jmp_buf task_exit;
static uint32_t tick;
static RC_ctrl_t remote;
static uint8_t online=1, referee_valid=1;
motor_measure_t gimbal_motor[3];
Main_Control_t Main_Control;
IMU_Data_t mpu_data;
PC_Data_t PC_data;
BTB_Message_struct BTB_Message;
FDCAN_HandleTypeDef hfdcan1={FDCAN1}, hfdcan3={FDCAN3};
#define CHECK(c,m) do { if (!(c)) { printf("FAIL: %s\n",m); failures++; } } while (0)
TickType_t xTaskGetTickCount(void) { return tick; }
uint32_t HAL_GetTick(void) { return tick; }
void vTaskDelayUntil(TickType_t *t,TickType_t n) { tick+=n; longjmp(task_exit,1); }
void osDelay(unsigned n) { tick+=n; longjmp(task_exit,1); }
RC_ctrl_t *MainControl_GetNowInput(void) { return &remote; }
uint8_t MainControl_IsOnline(void) { return online; }
uint8_t MainControl_IsKMOnline(void) { return 0; }
uint8_t MainControl_KeyCheck(uint16_t k) { return 0; }
MainControl_StickInput_t MainControl_GetStickInput(void) { return (MainControl_StickInput_t){0,0,remote.ch[0],remote.ch[1]}; }
uint8_t Allow_TurnAround(void) { return 0; }
uint8_t BTB_RefereeIsValid(void) { return referee_valid; }
uint8_t PC_target_available(void) { return PC_data.init_flag==0 && PC_data.target_valid; }
void PC_calculate_feedforward(const PC_Data_t *p,uint8_t active,const fp32 a[6],const fp32 b[6],PC_Feedforward_t *out)
{ memset(out,0,sizeof(*out)); if(active) { out->pitch_velocity=requested_pitch_velocity; out->pitch_torque=requested_pitch_torque; } }
void SendData_PC(void) { pc_sends++; }
motor_measure_t *get_Gimbal_pitch_motor_measure_point(void) { return &gimbal_motor[0]; }
motor_measure_t *get_Gimbal_yaw_motor_measure_point(void) { return &gimbal_motor[1]; }
motor_measure_t *get_Gimbal_fold_motor_measure_point(void) { return &gimbal_motor[2]; }
HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *h,uint32_t id) { disables++; CHECK(h->Instance!=FDCAN1,"Yaw stop uses zero voltage");
    return HAL_OK;
}
HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *h,uint32_t id) { enables++; CHECK(h->Instance!=FDCAN1,"GM6020 needs no DM enable command");
    return HAL_OK;
}
void CAN_cmd_dm_clear_error(FDCAN_HandleTypeDef *h,uint32_t id) {}
void CAN_cmd_dm_mit_current(FDCAN_HandleTypeDef *h,uint32_t id,float t) { commands++; CHECK(h->Instance!=FDCAN1, "Yaw never receives a DM torque command"); }
void CAN_cmd_yaw(FDCAN_HandleTypeDef *h,int16_t v) { commands++; last_yaw_voltage=v; CHECK(h->Instance==FDCAN1,"Yaw voltage stays on CAN1"); }
void CAN_cmd_dm_mit(FDCAN_HandleTypeDef *h,uint32_t id,float p,float v,float kp,float kd,float t)
{ commands++; if(id==2) { last_pitch_position=p; last_pitch_velocity=v; last_pitch_torque=t; } }
#include "../APP/app_PID.c"

int main(void)
{
    Main_Control.Control_type=Security_Mode;
    if(setjmp(task_exit)==0) GimbalTask(NULL);
    CHECK(disables>=1 && last_yaw_voltage==0, "inhibited gimbal disables Pitch and zeros GM6020 voltage");
#ifdef GIMBAL_CONTROL_IMPLEMENTED
    Main_Control.Control_type=Control_Mode; Main_Control.Control_input=Control_Input_VT03;
    BTB_Message.init_flag=0; BTB_Message.HP_state=1;
    gimbal_motor[0].init_flag=gimbal_motor[1].init_flag=0;
    mpu_data.init_flag=0; mpu_data.USE_GYRO_YAW=10; mpu_data.INS_angle[1]=0;
    Gimbal_Calibration.ready=0;
    for(unsigned i=0;i<120;i++) { tick+=2; Gimbal_Step(); }
    CHECK(Gimbal_Control.active==0 && enables==0, "unmeasured limits do not enable movement");
    Gimbal_Calibration.pitch_level_rad=0; Gimbal_Calibration.pitch_min_deg=-15;
    Gimbal_Calibration.pitch_max_deg=20; Gimbal_Calibration.pitch_encoder_sign=1;
    Gimbal_Calibration.imu_pitch_sign=1; Gimbal_Calibration.imu_pitch_zero_deg=0;
    /* 双预设折叠要求两组 Pitch 范围有效，否则云台控制整体失能。 */
    pitch_prefold_limit[0]=20; pitch_prefold_limit[1]=-15;
    pitch_afterfold_limit[0]=20; pitch_afterfold_limit[1]=-15;
    Gimbal_Calibration.ready=1;
    Gimbal_Step();
    CHECK(enables>=1 && Gimbal_Control.active==0 && last_yaw_voltage==0, "rearm enables Pitch and holds zero GM6020 voltage");
    for(unsigned i=0;i<110;i++) { tick+=2; Gimbal_Step(); }
    CHECK(Gimbal_Control.active && fabsf(Gimbal_Control.yaw_set-10)<.01f, "rearm preserves current attitude");
    mpu_data.INS_gyro[0]=1.0f;
    Gimbal_Step();
    CHECK(fabsf(Gimbal_Control.yaw_speed_pid.fdb-57.29578f)<.01f, "IMU rad/s is converted to deg/s before yaw PID");
    CHECK(fabsf(last_yaw_voltage)<=yaw_voltage_limit+.001f, "yaw output uses bounded GM6020 voltage");
    gimbal_motor[0].DM_ecd=19.5f/57.29578f;
    Gimbal_Control.pitch_set=90; Gimbal_Step();
    CHECK(last_pitch_position*57.29578f<=20.01f, "pitch MIT command respects encoder mechanical limit");
    Main_Control.Gimbal_mode=Gimbal_AI; PC_data.init_flag=0; PC_data.target_valid=1;
    PC_data.raw_mode=2; PC_data.yaw_target=12; PC_data.pitch_target=0;
    Gimbal_Step(); CHECK(Gimbal_Control.ai_active, "valid vision targets enter auto aim");
    gimbal_motor[0].DM_ecd=20.0f/57.29578f; PC_data.pitch_target=30; PC_data.yaw_target=10; PC_data.fire_ready=1;
    requested_pitch_velocity=requested_pitch_torque=1; PITCH_MIT_PARAM[2]=1;
    Gimbal_Step();
    CHECK(last_pitch_velocity<=0 && last_pitch_torque<=0,
          "outward MIT feedforward is inhibited at the upper mechanical limit");
    CHECK(!Gimbal_AutoFireReady(), "unreachable visual pitch cannot become aligned by target clipping");
    requested_pitch_velocity=requested_pitch_torque=0; PITCH_MIT_PARAM[2]=0;
    PC_data.init_flag=1; Gimbal_Step();
    CHECK(!Gimbal_Control.ai_active && fabsf(Gimbal_Control.yaw_set-mpu_data.USE_GYRO_YAW)<.01f,
          "vision loss synchronizes manual target instead of replaying old aim");
    Gimbal_Calibration.imu_pitch_sign=-1; Gimbal_Calibration.imu_pitch_zero_deg=5;
    gimbal_motor[0].DM_ecd=0;
    mpu_data.INS_angle[1]=3; PC_data.init_flag=0; PC_data.pitch_target=2; Gimbal_Step();
    CHECK(fabsf(Gimbal_Control.pitch_set-3)<.01f,
          "visual pitch uses the same calibrated coordinate transform as IMU telemetry");
    /* 自动开火还要求折叠姿态到位，且已收到该姿态之后的视觉帧。 */
    gimbal_motor[2].init_flag=0; gimbal_motor[2].ERR=0;
    gimbal_motor[2].DM_ecd=0.0f; gimbal_motor[2].DM_speed_rad_s=0.0f;
    Gimbal_Control.fold_active=1; Gimbal_Control.fold_ready=1; Gimbal_Control.fold_pose=1;
    fold_extend_ecd=0.0f; fold_vision_seq=0xFFFFu;
    CHECK(Gimbal_AutoFireReady(), "reachable aligned visual target is allowed to fire");
    online=0; unsigned before=disables; Gimbal_Step();
    CHECK(!Gimbal_Control.active && disables>before && Gimbal_Control.yaw_speed_pid.Iout==0 && last_yaw_voltage==0,
          "remote loss immediately disables and clears PID");
    CHECK(pc_sends>0, "pose telemetry is scheduled even while gimbal is inhibited");
    Main_Control.Control_type=Security_Mode; online=1; Gimbal_Calibration.ready=0;
    gimbal_motor[0].DM_ecd=0.2f; gimbal_motor[1].DM_ecd=0.4f; mpu_data.INS_angle[1]=5;
    Gimbal_calibration_command=1; Gimbal_Step();
    gimbal_motor[0].DM_ecd=0.0f; mpu_data.INS_angle[1]=16;
    Gimbal_calibration_command=2; Gimbal_Step();
    gimbal_motor[0].DM_ecd=0.5f; mpu_data.INS_angle[1]=-12;
    Gimbal_calibration_command=3; Gimbal_Step();
    Gimbal_calibration_command=4; Gimbal_Step();
    CHECK(Gimbal_Calibration.ready && Gimbal_Calibration.imu_pitch_sign==-1 &&
          Gimbal_Calibration.pitch_min_deg<0 && Gimbal_Calibration.pitch_max_deg>0 &&
          fabsf(Gimbal_Calibration.yaw_forward_rad-.4f)<.01f,
          "safe-mode calibration captures level, endpoints and direction");
#endif
    printf("gimbal: %u failure(s)\n",failures); return failures != 0;
}
