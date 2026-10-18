#ifndef APP_PC_H
#define APP_PC_H

#include "struct_typedef.h"
#include <stdint.h>

#define PC_RX_FRAME_LENGTH      23u
#define PC_RX_BUF_NUM           64u
#define PC_TX_FRAME_LENGTH      8u
#define PC_OFFLINE_MAX          5u

#define PC_FRAME_HEAD           0xAAu

typedef enum {
    PC_ARMOR_NULL = 0,
    PC_ARMOR_HERO,
    PC_ARMOR_ENGINEER,
    PC_ARMOR_INFANTRY_3,
    PC_ARMOR_INFANTRY_4,
    PC_ARMOR_INFANTRY_5,
    PC_ARMOR_RUNE,
    PC_ARMOR_SENTRY,
    PC_ARMOR_OUTPOST,
    PC_ARMOR_BASE,
} PC_Armor_ID_e;

typedef struct PC_Data_s {
    fp32 PC_AI[12];
    fp32 yaw_target;
    fp32 pitch_target;
    fp32 distance;
    fp32 yaw_vel;   /* rad/s，视觉目标角速度 */
    fp32 pitch_vel; /* rad/s，视觉目标角速度 */
    fp32 yaw_acc;   /* rad/s²，视觉目标角加速度 */
    fp32 pitch_acc; /* rad/s²，视觉目标角加速度 */
    uint32_t frame_seq;
    uint8_t raw_mode;
    uint8_t fire_ready;
    uint8_t target_valid;
    PC_Armor_ID_e armor_id;

    uint8_t init_flag;
    uint8_t offline_cnt;
    uint8_t offline_max_cnt;

    void (*heart_beat)(void *self);
    void (*clear_cnt)(void *self);
} PC_Data_t;

extern PC_Data_t PC_data;
extern uint8_t pc_rx_buf[PC_RX_BUF_NUM];
extern volatile uint16_t g_pc_last_len;
extern volatile uint8_t g_pc_frame_ok;
extern volatile uint8_t g_pc_rx_snapshot[PC_RX_FRAME_LENGTH];

void PC_control_init(void);
void app_PC_rx_callback(const uint8_t *buf, uint16_t len);
void app_PC_rx_error(void);
void SendData_PC(void);
const PC_Data_t *get_PC_point(void);
uint8_t PC_target_available(void);
uint8_t PC_next_aim_mode(uint8_t mode);

typedef struct {
    fp32 yaw_velocity;   /* deg/s，叠加到 yaw 速度环目标 */
    fp32 pitch_velocity; /* rad/s，叠加到 pitch MIT 速度目标 */
    fp32 yaw_torque;     /* yaw MIT 力矩前馈 */
    fp32 pitch_torque;   /* pitch MIT 力矩前馈 */
} PC_Feedforward_t;
/* 参数顺序：速度系数、速度方向、速度限幅、加速度系数、加速度方向、力矩限幅。 */
void PC_calculate_feedforward(const PC_Data_t *pc, uint8_t active, const fp32 yaw_param[6], const fp32 pitch_param[6], PC_Feedforward_t *out);

#endif /* APP_PC_H */
