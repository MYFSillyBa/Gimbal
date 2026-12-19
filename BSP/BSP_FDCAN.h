#ifndef BSP_FDCAN_H
#define BSP_FDCAN_H

#include "fdcan.h"
#include "stdbool.h"
#include "struct_typedef.h"

#define FDCAN_OFFLINE_MAX       5u

#define HALF_ECD_RANGE          4096.0f
#define ECD_RANGE               8192.0f

/* DM协议位置rad、速度rad/s和力矩Nm的映射范围，与电机参数一致 */
#define P_MIN      -12.56f
#define P_MAX       12.56f
#define V_MIN      -314.0f
#define V_MAX       314.0f
#define KP_MIN       0.0f
#define KP_MAX     500.0f
#define KD_MIN       0.0f
#define KD_MAX       5.0f
#define T_MIN      -20.0f
#define T_MAX       20.0f

/* Board-to-board: gimbal -> chassis 0x100, chassis -> gimbal 0x101. */
#define CAN1_BTB_TX_ID          0x100u
#define CAN1_BTB_RX_ID          0x101u
#define CAN1_BTB_ENCODER_TX_ID  0x102u
#define CAN1_BTB_UI_REFRESH_TX_ID 0x103u /* UI refresh key + AI fire-control state */
#define CAN1_BTB_REFEREE_RX_ID   0x104u /* power W, heat limit, cooling x10, current heat */
#define BTB_REFEREE_TIMEOUT_MS  100u
#define BTB_BULLET_SPEED_SEQ_MASK 0x02u /* chassis -> gimbal, data[0] bit 1 */

/*Yaw为GM6020，接CAN1，电机ID 1使用0x1FF首槽，反馈0x205*/
#define CAN1_YAW_TX_ID          0x1FFu
#define CAN1_YAW_RX_ID          0x205u

#define CAN3_DM_PITCH_TX_ID     0x02u
#define CAN3_DM_PITCH_RX_ID     0x12u
#define CAN3_DM_FOLD_TX_ID      0x03u
#define CAN3_DM_FOLD_RX_ID      0x13u

/* 拨弹电机换成 DM4310，接 CAN1，电机 ID 为 5。
 * 位置速度模式的指令帧是 0x100+ID=0x105，反馈帧是 Master ID=0x15。
 * 不能沿用 ID 1：0x101 是底盘发来的裁判状态帧，0x11 是 Yaw 反馈，两者都会冲突。 */
#define CAN1_DM_LOADER_ID       0x05u
#define CAN1_DM_LOADER_TX_ID    0x105u
#define CAN1_DM_LOADER_RX_ID    0x15u
#define CAN1_DM_LOADER_RX_ID_ALT 0x11u /* 兼容拨弹电机 Master ID 配成 0x11 的情况（Yaw 已改 GM6020，0x11 空闲） */

/* 拨弹反馈映射按当前电机助手截图：PMAX=12.5 rad、VMAX=314 rad/s。
 * 反馈量程必须与电机一致；VMAX是解码范围，不是目标转速。 */
#define LOADER_P_MAX            12.5f
#define LOADER_V_MAX            314.0f

/* DJI motors: CAN2 has two friction wheels. */
#define CAN2_FRIC_RIGHT_RX_ID   0x202u
#define CAN2_FRIC_LEFT_RX_ID    0x203u
#define CAN_DJI_CMD_0X200       0x200u

typedef struct {
    uint16_t last_ecd;
    uint16_t ecd;
    uint16_t raw_ecd; /*电机原始位置，DJI为0~8191，DM为16位协议值*/
    int64_t total_ecd; /* Unwrapped DJI motor encoder, in rotor counts. */
    uint8_t ecd_initialized;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;

    uint8_t ID;
    uint8_t ERR;
    fp32 DM_ecd; /*输出轴位置rad，GM6020也换算到此字段供标定和底盘跟随使用*/
    fp32 DM_speed_rad_s;
    fp32 Torque;
    uint8_t T_MOS;
    uint8_t T_Rotor;

    int16_t flag;
    int32_t flag_ecd;

    uint8_t init_flag;
    uint8_t offline_cnt;
    uint8_t offline_max_cnt;
    void (*heart_beat)(void *self);
    void (*clear_cnt)(void *self);
} motor_measure_t;

typedef struct {
    /* gimbal -> chassis */
    bool climb_flag;
    bool safe_mode;
    bool fric_state;
    bool AI_state;
    bool AI_Fire_Control;
    bool cover_state;
    bool reset_state;
    bool lob_state;
    bool Gyro_direction;
    bool drift;
    bool Fire_Control;
    bool V_sta;
    bool Keep_flag;
    bool WirelessCharge;
    bool layout_mode;
    char AImode;
    int8_t Chassis_Message;
    uint16_t calories;
    uint8_t Chassis_Control;
    int16_t Chassis_Vx;
    int16_t Chassis_Vy;
    int16_t Chassis_Vz;
    float lob_pitch;
    int16_t Chassis_mode;

    /* chassis -> gimbal */
    bool colour;
    uint8_t self_ID;
    bool HP_state;
    char ShootSpeed_limit;
    uint8_t bullet_speed_seq;
    bool bullet_speed_updated;
    bool outpost_state;
    bool v_power_flag;
    bool Shoot_Heat_flag; /* Fresh referee data and shooter output enabled. */
    float BulletSpeed;
    float K_chassis;
    uint16_t Shoot_Ammunition;
    uint8_t robot_level;
    uint16_t ChassisPower_limit; /* W */
    fp32 cooling_value;         /* heat units/s */
    uint16_t shoot_heat_limit;
    int16_t spin_speed_can;

    uint8_t init_flag;
    uint8_t offline_cnt;
    uint8_t offline_max_cnt;
    void (*heart_beat)(void *self);
    void (*clear_cnt)(void *self);
} BTB_Message_struct;

extern FDCAN_TxHeaderTypeDef hTxHeader;
extern volatile uint32_t g_fdcan_tx_ok_count;
extern volatile uint32_t g_fdcan_tx_error_count;
extern volatile uint32_t g_fdcan_tx_last_error_id;
extern volatile HAL_StatusTypeDef g_fdcan_tx_last_status;
extern volatile uint32_t loader_feedback_sequence;
extern BTB_Message_struct BTB_Message;
extern motor_measure_t gimbal_motor[3]; /*0 Pitch，1 Yaw，2 折叠*/
extern motor_measure_t shooter_motor[3];

void FDCAN_filter_Init(void);
void CAN_TX_init(FDCAN_TxHeaderTypeDef *tx_header);

void CAN1_BTB_Control(BTB_Message_struct *btb);
uint8_t BTB_RefereeIsValid(void);
void CAN1_BTB_EncoderFeedback(void);
void CAN1_BTB_UIRefreshRequest(uint8_t refresh_pressed, uint8_t ai_fire_control);
HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void CAN_cmd_yaw(FDCAN_HandleTypeDef *hfdcan, int16_t voltage); /*GM6020 ID1电压指令，限幅±25000*/
HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void CAN_cmd_dm_clear_error(FDCAN_HandleTypeDef *hfdcan, uint32_t id);
void CAN_read_loader_position(void); /*读取拨弹电机0x50完整位置，保留电机原有零点*/
void CAN_retry_loader_position(void); /*重发本次位置查询，不清除已收到的应答*/
uint8_t CAN_get_loader_position(fp32 *position); /*本次完整位置和新普通反馈均已到达时返回1，单位rad*/
/* 位置速度模式：目标位置 rad 与正值速度上限 rad/s，帧 ID 为 0x100+电机ID。 */
void CAN_cmd_dm_pos_speed(FDCAN_HandleTypeDef *hfdcan, uint32_t id, fp32 position, fp32 speed);
void CAN_cmd_dm_mit_current(FDCAN_HandleTypeDef *hfdcan, uint32_t id, fp32 torque);
void CAN_cmd_dm_mit(FDCAN_HandleTypeDef *hfdcan, uint32_t id,
                     fp32 position, fp32 velocity,
                     fp32 kp, fp32 kd, fp32 torque);
void CAN_cmd_friction(FDCAN_HandleTypeDef *hfdcan, int16_t right_current, int16_t left_current);

int float_to_uint(float x, float x_min, float x_max, int bits);

motor_measure_t *get_Gimbal_pitch_motor_measure_point(void);
motor_measure_t *get_Gimbal_yaw_motor_measure_point(void);
motor_measure_t *get_Gimbal_fold_motor_measure_point(void);
motor_measure_t *get_Shooter_loader_motor_measure_point(void);
motor_measure_t *get_Shooter_right_motor_measure_point(void);
motor_measure_t *get_Shooter_left_motor_measure_point(void);

void motor_heart_beat_func(void *motor);
void BTB_judge_heart_beat(BTB_Message_struct *btb);
void BTB_judge_clear_cnt(BTB_Message_struct *btb);

#endif /* BSP_FDCAN_H */
