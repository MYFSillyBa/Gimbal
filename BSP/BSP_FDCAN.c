#include "BSP_FDCAN.h"
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"

static volatile fp32 loader_full_position; // 拨弹电机0x50寄存器的完整位置，rad
static volatile uint8_t loader_position_ready; // 本次完整位置查询已收到应答
static volatile uint8_t loader_feedback_ready; // 本次查询后已收到新的普通位置反馈
volatile uint32_t loader_feedback_sequence; // 实际接收的电机反馈序号
static volatile HAL_StatusTypeDef loader_read_tx_status; // 完整位置查询入队结果，HAL_OK为成功入队
static volatile uint32_t loader_read_rx_id; // 最近收到的位置查询报文CAN ID
static volatile uint32_t loader_read_rx_count; // 本次查询后收到的位置查询报文数量
static volatile uint8_t loader_read_rx_data[8]; // 最近收到的位置查询报文原始数据

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;
extern FDCAN_HandleTypeDef hfdcan3;

static void motor_heart_beat(void *motor);
static void motor_clear_cnt(void *motor);
static void btb_heart_beat(void *btb);
static void btb_clear_cnt(void *btb);
static void get_motor_measure_dji(motor_measure_t *motor, const uint8_t data[8]);
static void get_motor_measure_dm(motor_measure_t *motor, const uint8_t data[8]);
static HAL_StatusTypeDef fdcan_send(uint32_t id, FDCAN_HandleTypeDef *hfdcan, const uint8_t data[8]);

motor_measure_t gimbal_motor[3] = {
    /* No feedback has arrived at boot, so keep the gimbal inhibited until it does. */
    [0] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = FDCAN_OFFLINE_MAX},
    [1] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = FDCAN_OFFLINE_MAX},
    [2] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = FDCAN_OFFLINE_MAX},
};

motor_measure_t shooter_motor[3] = {
    /* 拨弹电机掉线阈值放宽到 200 ms，避免偶发丢帧就锁存 fault=3。 */
    [0] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = 20u},
    [1] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = FDCAN_OFFLINE_MAX},
    [2] = {.heart_beat = motor_heart_beat, .clear_cnt = motor_clear_cnt, .init_flag = 1u, .offline_max_cnt = FDCAN_OFFLINE_MAX},
};

BTB_Message_struct BTB_Message = {
    .heart_beat = btb_heart_beat,
    .clear_cnt = btb_clear_cnt,
    .offline_max_cnt = FDCAN_OFFLINE_MAX,
    .init_flag = 1u,
};

FDCAN_TxHeaderTypeDef hTxHeader;
volatile uint32_t g_fdcan_tx_ok_count;
volatile uint32_t g_fdcan_tx_error_count;
volatile uint32_t g_fdcan_tx_last_error_id;
volatile HAL_StatusTypeDef g_fdcan_tx_last_status;
static uint8_t btb_bullet_speed_seq_initialized;
static uint8_t btb_bullet_speed_seq;
static uint8_t btb_status_seen;
static uint8_t btb_referee_seen;
static uint32_t btb_last_status_tick;
static uint32_t btb_last_referee_tick;

uint8_t BTB_RefereeIsValid(void)
{
    const uint32_t now = HAL_GetTick();
    return (btb_status_seen != 0u && btb_referee_seen != 0u &&
            BTB_Message.init_flag == 0u &&
            (uint32_t)(now - btb_last_status_tick) <= BTB_REFEREE_TIMEOUT_MS &&
            (uint32_t)(now - btb_last_referee_tick) <= BTB_REFEREE_TIMEOUT_MS);
}

static void motor_heart_beat(void *motor)
{
    motor_measure_t *m = (motor_measure_t *)motor;

    m->offline_cnt++;
    if (m->offline_cnt > m->offline_max_cnt) {
        m->offline_cnt = m->offline_max_cnt;
        m->init_flag = 1;
    }
}

static void motor_clear_cnt(void *motor)
{
    motor_measure_t *m = (motor_measure_t *)motor;

    m->offline_cnt = 0;
    m->init_flag = 0;
}

void motor_heart_beat_func(void *motor)
{
    motor_heart_beat(motor);
}

static void btb_heart_beat(void *btb)
{
    BTB_Message_struct *msg = (BTB_Message_struct *)btb;

    msg->offline_cnt++;
    if (msg->offline_cnt > msg->offline_max_cnt) {
        msg->offline_cnt = msg->offline_max_cnt;
        msg->init_flag = 1;
    }
}

static void btb_clear_cnt(void *btb)
{
    BTB_Message_struct *msg = (BTB_Message_struct *)btb;

    msg->offline_cnt = 0;
    msg->init_flag = 0;
}

void BTB_judge_heart_beat(BTB_Message_struct *btb)
{
    btb_heart_beat(btb);
}

void BTB_judge_clear_cnt(BTB_Message_struct *btb)
{
    btb_clear_cnt(btb);
}

static void get_motor_measure_dji(motor_measure_t *motor, const uint8_t data[8])
{
    motor->last_ecd = motor->ecd;
    motor->ecd = (uint16_t)((uint16_t)data[0] << 8 | data[1]);
    motor->raw_ecd = motor->ecd;
    if (motor->ecd_initialized == 0u) {
        motor->total_ecd = motor->ecd;
        motor->last_ecd = motor->ecd;
        motor->ecd_initialized = 1u;
    } else {
        int32_t delta = (int32_t)motor->ecd - motor->last_ecd;
        if (delta > 4096) delta -= 8192;
        else if (delta < -4096) delta += 8192;
        motor->total_ecd += delta;
    }
    motor->speed_rpm = (int16_t)((uint16_t)data[2] << 8 | data[3]);
    motor->given_current = (int16_t)((uint16_t)data[4] << 8 | data[5]);
    motor->temperate = data[6];
    motor->ERR = data[7];
}

static void get_motor_measure_dm(motor_measure_t *motor, const uint8_t data[8])
{
    motor->ID = data[0] & 0x0Fu;
    motor->ERR = (data[0] >> 4) & 0x0Fu;
    motor->raw_ecd = (uint16_t)((uint16_t)data[1] << 8 | data[2]);
    motor->DM_ecd = (fp32)motor->raw_ecd / 65535.0f * (P_MAX - P_MIN) + P_MIN;
    motor->DM_speed_rad_s = (fp32)((uint16_t)data[3] << 4 | (data[4] >> 4)) / 4095.0f * (V_MAX - V_MIN) + V_MIN; /* rad/s */
    motor->Torque = (fp32)(((uint16_t)(data[4] & 0x0Fu) << 8) | data[5]) / 4095.0f * (T_MAX - T_MIN) + T_MIN;
    motor->T_MOS = data[6];
    motor->T_Rotor = data[7];
}

/* 拨弹电机按独立的位置/速度范围解析，避免与其它 DM4310 的范围配置混用。 */
static void get_motor_measure_dm_loader(motor_measure_t *motor, const uint8_t data[8])
{
    motor->ID = data[0] & 0x0Fu;
    motor->ERR = (data[0] >> 4) & 0x0Fu;
    motor->raw_ecd = (uint16_t)((uint16_t)data[1] << 8 | data[2]);
    motor->DM_ecd = (fp32)motor->raw_ecd / 65535.0f * (LOADER_P_MAX * 2.0f) - LOADER_P_MAX;
    motor->DM_speed_rad_s = (fp32)((uint16_t)data[3] << 4 | (data[4] >> 4)) / 4095.0f * (LOADER_V_MAX * 2.0f) - LOADER_V_MAX;
    motor->Torque = (fp32)(((uint16_t)(data[4] & 0x0Fu) << 8) | data[5]) / 4095.0f * (T_MAX - T_MIN) + T_MIN;
    motor->T_MOS = data[6];
    motor->T_Rotor = data[7];
}

void FDCAN_filter_Init(void)
{
    FDCAN_FilterTypeDef filter = {0};

    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x00;
    filter.FilterID2 = 0x00;

    HAL_FDCAN_ConfigFilter(&hfdcan1, &filter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan1,
                                 FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan1);

    filter.FilterIndex = 0;
    HAL_FDCAN_ConfigFilter(&hfdcan2, &filter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan2,
                                 FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan2);

    filter.FilterIndex = 0;
    HAL_FDCAN_ConfigFilter(&hfdcan3, &filter);
    HAL_FDCAN_ConfigGlobalFilter(&hfdcan3,
                                 FDCAN_REJECT, FDCAN_REJECT,
                                 FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
    HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
    HAL_FDCAN_Start(&hfdcan3);
}

void CAN_TX_init(FDCAN_TxHeaderTypeDef *tx_header)
{
    tx_header->IdType = FDCAN_STANDARD_ID;
    tx_header->TxFrameType = FDCAN_DATA_FRAME;
    tx_header->DataLength = FDCAN_DLC_BYTES_8;
    tx_header->ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header->BitRateSwitch = FDCAN_BRS_OFF;
    tx_header->FDFormat = FDCAN_CLASSIC_CAN;
    tx_header->TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx_header->MessageMarker = 0;
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    (void)RxFifo0ITs;

    while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) > 0) {
        if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) {
            break;
        }
        if (rx_header.IdType != FDCAN_STANDARD_ID || rx_header.RxFrameType != FDCAN_DATA_FRAME ||
            rx_header.DataLength != FDCAN_DLC_BYTES_8) continue;

        if (hfdcan->Instance == FDCAN1) {
            /*参数报文按电机ID和寄存器识别，不依赖普通反馈的Master ID*/
            if(rx_data[0] == CAN1_DM_LOADER_ID && rx_data[1] == 0u &&
               rx_data[2] == 0x33u && rx_data[3] == 0x50u)
            {
                uint8_t i; // 原始应答字节序号

                loader_read_rx_id = rx_header.Identifier;
                for(i = 0u; i < 8u; i++)
                    loader_read_rx_data[i] = rx_data[i];
                loader_read_rx_count++;
                if(rx_header.Identifier != 0x7FFu)
                {
                    fp32 position; // 电机完整位置浮点应答，rad

                    memcpy(&position, &rx_data[4], sizeof(position));
                    loader_full_position = position;
                    loader_position_ready = 1u;
                }
                continue;
            }
            if ((rx_header.Identifier == CAN1_BTB_RX_ID ||
                 rx_header.Identifier == CAN1_BTB_REFEREE_RX_ID) &&
                (rx_header.IdType != FDCAN_STANDARD_ID ||
                 rx_header.RxFrameType != FDCAN_DATA_FRAME ||
                 rx_header.DataLength != FDCAN_DLC_BYTES_8)) {
                continue;
            }
            switch (rx_header.Identifier) {
            case CAN1_BTB_RX_ID:
            {
                uint8_t bullet_speed_seq =
                    (uint8_t)((rx_data[0] & BTB_BULLET_SPEED_SEQ_MASK) != 0u);

                BTB_Message.ShootSpeed_limit = (char)((rx_data[0] >> 2) & 0x3Fu);
                BTB_Message.HP_state = (rx_data[0] & 0x01u) != 0u;
                BTB_Message.colour = (rx_data[1] & 0x08u) != 0u;
                BTB_Message.self_ID = rx_data[1] & 0x07u;
                BTB_Message.BulletSpeed = (fp32)rx_data[2] / 10.0f + 10.0f;
                BTB_Message.bullet_speed_seq = bullet_speed_seq;
                if (btb_bullet_speed_seq_initialized != 0u &&
                    bullet_speed_seq != btb_bullet_speed_seq) {
                    BTB_Message.bullet_speed_updated = true;
                }
                btb_bullet_speed_seq = bullet_speed_seq;
                btb_bullet_speed_seq_initialized = 1u;
                BTB_Message.Shoot_Heat_flag = (rx_data[3] & 0x01u) != 0u;
                BTB_Message.v_power_flag = (rx_data[4] & 0x01u) != 0u;
                BTB_Message.robot_level = rx_data[5];
                BTB_Message.K_chassis = 1.0f;
                BTB_Message.outpost_state = false;
                btb_last_status_tick = HAL_GetTick();
                btb_status_seen = 1u;
                btb_clear_cnt(&BTB_Message);
                break;
            }

            case CAN1_BTB_REFEREE_RX_ID:
                BTB_Message.ChassisPower_limit = (uint16_t)((uint16_t)rx_data[0] << 8 | rx_data[1]);
                BTB_Message.shoot_heat_limit = (uint16_t)((uint16_t)rx_data[2] << 8 | rx_data[3]);
                BTB_Message.cooling_value = (fp32)((uint16_t)((uint16_t)rx_data[4] << 8 | rx_data[5])) / 10.0f;
                BTB_Message.calories = (uint16_t)((uint16_t)rx_data[6] << 8 | rx_data[7]);
                btb_last_referee_tick = HAL_GetTick();
                btb_referee_seen = 1u;
                break;

            case CAN1_YAW_RX_ID:
                get_motor_measure_dji(&gimbal_motor[1], rx_data);
                gimbal_motor[1].ID = 1u;
                gimbal_motor[1].ERR = 0u; /*GM6020最后一字节为保留位*/
                gimbal_motor[1].raw_ecd = gimbal_motor[1].ecd;
                gimbal_motor[1].DM_ecd = (fp32)gimbal_motor[1].ecd * 6.283185307f / ECD_RANGE;
                gimbal_motor[1].DM_speed_rad_s = (fp32)gimbal_motor[1].speed_rpm * 6.283185307f / 60.0f;
                motor_clear_cnt(&gimbal_motor[1]);
                break;

            case CAN1_DM_LOADER_RX_ID:
            case CAN1_DM_LOADER_RX_ID_ALT:
                get_motor_measure_dm_loader(&shooter_motor[0], rx_data);
                motor_clear_cnt(&shooter_motor[0]);
                loader_feedback_sequence++;
                loader_feedback_ready = 1u;
                break;

            default:
                break;
            }
        } else if (hfdcan->Instance == FDCAN2) {
            switch (rx_header.Identifier) {
            case CAN2_FRIC_RIGHT_RX_ID:
                get_motor_measure_dji(&shooter_motor[1], rx_data);
                motor_clear_cnt(&shooter_motor[1]);
                break;

            case CAN2_FRIC_LEFT_RX_ID:
                get_motor_measure_dji(&shooter_motor[2], rx_data);
                motor_clear_cnt(&shooter_motor[2]);
                break;

            default:
                break;
            }
        } else if (hfdcan->Instance == FDCAN3) {
            switch (rx_header.Identifier) {
            case CAN3_DM_PITCH_RX_ID:
                get_motor_measure_dm(&gimbal_motor[0], rx_data);
                motor_clear_cnt(&gimbal_motor[0]);
                break;

            case CAN3_DM_FOLD_RX_ID:
                get_motor_measure_dm(&gimbal_motor[2], rx_data);
                motor_clear_cnt(&gimbal_motor[2]);
                break;

            default:
                break;
            }
        }
    }

    HAL_FDCAN_ActivateNotification(hfdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}

static HAL_StatusTypeDef fdcan_send(uint32_t id, FDCAN_HandleTypeDef *hfdcan, const uint8_t data[8])
{
    FDCAN_TxHeaderTypeDef tx_header = hTxHeader;
    HAL_StatusTypeDef status;

    tx_header.Identifier = id;
    /* 多个控制任务共用发送队列，完整入队操作在同一临界区执行。 */
    taskENTER_CRITICAL();
    status = HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &tx_header, (uint8_t *)data);
    g_fdcan_tx_last_status = status;
    if (status == HAL_OK) {
        g_fdcan_tx_ok_count++;
    } else {
        g_fdcan_tx_error_count++;
        g_fdcan_tx_last_error_id = id;
    }
    taskEXIT_CRITICAL();
    return status;
}

/*通过0x1FF首槽发送GM6020 ID1电压，其他槽清零*/
void CAN_cmd_yaw(FDCAN_HandleTypeDef *hfdcan, int16_t voltage)
{
    uint8_t data[8] = {0}; /*四台GM6020的电压指令*/
    if(voltage > 25000)
        voltage = 25000;
    if(voltage < -25000)
        voltage = -25000;
    data[0] = (uint8_t)((uint16_t)voltage >> 8);
    data[1] = (uint8_t)voltage;
    fdcan_send(CAN1_YAW_TX_ID, hfdcan, data);
}

HAL_StatusTypeDef CAN_cmd_dm_enable(FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    return fdcan_send(id, hfdcan, data);
}

HAL_StatusTypeDef CAN_cmd_dm_disable(FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    return fdcan_send(id, hfdcan, data);
}

void CAN_cmd_dm_clear_error(FDCAN_HandleTypeDef *hfdcan, uint32_t id)
{
    const uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
    fdcan_send(id, hfdcan, data);
}

/*参数读取使用0x7FF，目标为拨弹ID5，只读0x50当前位置*/
void CAN_read_loader_position(void)
{
    uint8_t i; // 查询接收记录的字节序号

    loader_position_ready = 0u;
    loader_feedback_ready = 0u;
    loader_read_rx_id = 0u;
    loader_read_rx_count = 0u;
    for(i = 0u; i < 8u; i++)
        loader_read_rx_data[i] = 0u;
    CAN_retry_loader_position();
}

/*同一次同步中重发查询，保留已经收到的位置或普通反馈*/
void CAN_retry_loader_position(void)
{
    const uint8_t data[8] = {CAN1_DM_LOADER_ID, 0u, 0x33u, 0x50u, 0u, 0u, 0u, 0u}; // 完整位置读取报文

    CAN_cmd_dm_disable(&hfdcan1, CAN1_DM_LOADER_TX_ID); // 刷新失能状态的普通位置反馈
    loader_read_tx_status = fdcan_send(0x7FFu, &hfdcan1, data);
}

uint8_t CAN_get_loader_position(fp32 *position)
{
    if(!loader_position_ready || !loader_feedback_ready ||
       shooter_motor[0].init_flag != 0u || shooter_motor[0].ERR != 0u ||
       !isfinite(loader_full_position))
        return 0u;
    *position = loader_full_position;
    return 1u;
}

void CAN_cmd_dm_pos_speed(FDCAN_HandleTypeDef *hfdcan, uint32_t id, fp32 position, fp32 speed)
{
    uint8_t data[8];
    uint8_t *pos = (uint8_t *)&position;
    uint8_t *vel = (uint8_t *)&speed;

    data[0] = pos[0];
    data[1] = pos[1];
    data[2] = pos[2];
    data[3] = pos[3];
    data[4] = vel[0];
    data[5] = vel[1];
    data[6] = vel[2];
    data[7] = vel[3];

    fdcan_send(id, hfdcan, data);
}

int float_to_uint(float x, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    float result;
    if (!isfinite(x)) x = 0.0f;

    if (x > x_max) {
        x = x_max;
    } else if (x < x_min) {
        x = x_min;
    }

    result = (x - offset) * ((float)((1 << bits) - 1)) / span;
    return (int)result;
}

void CAN_cmd_dm_mit_current(FDCAN_HandleTypeDef *hfdcan, uint32_t id, fp32 torque)
{
    uint8_t data[8];
    uint16_t p_int, v_int, kp_int, kd_int, t_int;

    p_int  = float_to_uint(0.0f,  P_MIN,  P_MAX,  16);
    v_int  = float_to_uint(0.0f,  V_MIN,  V_MAX,  12);
    kp_int = float_to_uint(0.0f,  KP_MIN, KP_MAX, 12);
    kd_int = float_to_uint(0.0f,  KD_MIN, KD_MAX, 12);
    t_int  = float_to_uint(torque, T_MIN, T_MAX,  12);

    data[0] = (uint8_t)(p_int >> 8);
    data[1] = (uint8_t)(p_int & 0xFF);
    data[2] = (uint8_t)(v_int >> 4);
    data[3] = (uint8_t)(((v_int & 0xF) << 4) | (kp_int >> 8));
    data[4] = (uint8_t)(kp_int & 0xFF);
    data[5] = (uint8_t)(kd_int >> 4);
    data[6] = (uint8_t)(((kd_int & 0xF) << 4) | (t_int >> 8));
    data[7] = (uint8_t)(t_int & 0xFF);

    fdcan_send(id, hfdcan, data);
}

void CAN_cmd_dm_mit(FDCAN_HandleTypeDef *hfdcan, uint32_t id,
                     fp32 position, fp32 velocity,
                     fp32 kp, fp32 kd, fp32 torque)
{
    uint8_t data[8];
    uint16_t p_int, v_int, kp_int, kd_int, t_int;

    p_int  = float_to_uint(position, P_MIN,  P_MAX,  16);
    v_int  = float_to_uint(velocity, V_MIN,  V_MAX,  12);
    kp_int = float_to_uint(kp,       KP_MIN, KP_MAX, 12);
    kd_int = float_to_uint(kd,       KD_MIN, KD_MAX, 12);
    t_int  = float_to_uint(torque,   T_MIN,  T_MAX,  12);

    data[0] = (uint8_t)(p_int >> 8);
    data[1] = (uint8_t)(p_int & 0xFF);
    data[2] = (uint8_t)(v_int >> 4);
    data[3] = (uint8_t)(((v_int & 0xF) << 4) | (kp_int >> 8));
    data[4] = (uint8_t)(kp_int & 0xFF);
    data[5] = (uint8_t)(kd_int >> 4);
    data[6] = (uint8_t)(((kd_int & 0xF) << 4) | (t_int >> 8));
    data[7] = (uint8_t)(t_int & 0xFF);

    fdcan_send(id, hfdcan, data);
}

void CAN_cmd_friction(FDCAN_HandleTypeDef *hfdcan, int16_t right_current, int16_t left_current)
{
    uint8_t data[8] = {0};

    data[2] = (uint8_t)(right_current >> 8);
    data[3] = (uint8_t)right_current;
    data[4] = (uint8_t)(left_current >> 8);
    data[5] = (uint8_t)left_current;
    fdcan_send(CAN_DJI_CMD_0X200, hfdcan, data);
}

void CAN1_BTB_Control(BTB_Message_struct *btb)
{
    uint16_t vx = (btb->Chassis_Vx < 0) ? (uint16_t)(-btb->Chassis_Vx) : (uint16_t)btb->Chassis_Vx;
    uint16_t vy = (btb->Chassis_Vy < 0) ? (uint16_t)(-btb->Chassis_Vy) : (uint16_t)btb->Chassis_Vy;
    uint16_t vz = (btb->Chassis_Vz < 0) ? (uint16_t)(-btb->Chassis_Vz) : (uint16_t)btb->Chassis_Vz;
    uint8_t data[8];

    vx &= 0x3FFFu;
    vy &= 0x3FFFu;
    vz &= 0x1FFFu;

    data[0] = (uint8_t)((btb->fric_state ? 1u : 0u) |
                        ((uint8_t)(btb->Chassis_mode & 0x03) << 1) |
                        ((btb->Keep_flag ? 1u : 0u) << 3) |
                        ((btb->Fire_Control ? 1u : 0u) << 4) |
                        (((uint8_t)btb->AImode & 0x03u) << 5) |
                        ((btb->climb_flag ? 1u : 0u) << 7));
    /* data[1].bit7 carries wireless-charge; the remaining bits retain Chassis_Message. */
    data[1] = (uint8_t)(((uint8_t)btb->Chassis_Message & 0x7Fu) |
                        ((btb->WirelessCharge ? 1u : 0u) << 7));
    data[2] = (uint8_t)(((vx >> 8) & 0x3Fu) |
                        ((btb->safe_mode ? 1u : 0u) << 6) |
                        ((btb->AI_state ? 1u : 0u) << 7));
    data[3] = (uint8_t)vx;
    data[4] = (uint8_t)(((vy >> 8) & 0x3Fu) |
                        ((btb->drift ? 1u : 0u) << 6) |
                        ((btb->reset_state ? 1u : 0u) << 7));
    data[5] = (uint8_t)vy;
    data[6] = (uint8_t)(((vz >> 8) & 0x1Fu) |
                        ((btb->Chassis_Vx < 0 ? 1u : 0u) << 5) |
                        ((btb->Chassis_Vy < 0 ? 1u : 0u) << 6) |
                        ((btb->Chassis_Vz < 0 ? 1u : 0u) << 7));
    data[7] = (uint8_t)vz;

    fdcan_send(CAN1_BTB_TX_ID, &hfdcan1, data);
}

void CAN1_BTB_EncoderFeedback(void)
{
    static uint8_t sequence;
    uint8_t data[8] = {0};

    /* 0x102: yaw/pitch DM position words, online flags, sequence, version. */
    data[0] = (uint8_t)(gimbal_motor[1].raw_ecd >> 8);
    data[1] = (uint8_t)gimbal_motor[1].raw_ecd;
    data[2] = (uint8_t)(gimbal_motor[0].raw_ecd >> 8);
    data[3] = (uint8_t)gimbal_motor[0].raw_ecd;
    data[4] = (uint8_t)((gimbal_motor[1].init_flag == 0u ? 0x01u : 0u) |
                        (gimbal_motor[0].init_flag == 0u ? 0x02u : 0u));
    data[5] = sequence++;
    data[6] = 0x01u;

    fdcan_send(CAN1_BTB_ENCODER_TX_ID, &hfdcan1, data);
}

void CAN1_BTB_UIRefreshRequest(uint8_t refresh_pressed, uint8_t ai_fire_control)
{
    uint8_t data[8] = {0};

    data[0] = (refresh_pressed != 0u) ? 1u : 0u;
    data[1] = (ai_fire_control != 0u) ? 1u : 0u;
    fdcan_send(CAN1_BTB_UI_REFRESH_TX_ID, &hfdcan1, data);
}

motor_measure_t *get_Gimbal_pitch_motor_measure_point(void)
{
    return &gimbal_motor[0];
}

motor_measure_t *get_Gimbal_yaw_motor_measure_point(void)
{
    return &gimbal_motor[1];
}

/*获取折叠电机反馈*/
motor_measure_t *get_Gimbal_fold_motor_measure_point(void)
{
    return &gimbal_motor[2];
}

motor_measure_t *get_Shooter_loader_motor_measure_point(void)
{
    return &shooter_motor[0];
}

motor_measure_t *get_Shooter_right_motor_measure_point(void)
{
    return &shooter_motor[1];
}

motor_measure_t *get_Shooter_left_motor_measure_point(void)
{
    return &shooter_motor[2];
}
