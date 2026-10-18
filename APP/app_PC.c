#include "app_PC.h"
#include "BSP_FDCAN.h"
#include "app_IMU.h"
#include "bsp_uart.h"
#include "usart.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

static void pc_heart_beat(void *self);
static void pc_clear_cnt(void *self);
static uint8_t pc_parse_frame(const uint8_t *buf);
static uint8_t pc_stream[PC_RX_FRAME_LENGTH];
static uint16_t pc_stream_len;

__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t pc_rx_buf[PC_RX_BUF_NUM];
__attribute__((section(".AXI_SRAM"), aligned(32)))
static uint8_t pc_tx_buf[PC_TX_FRAME_LENGTH];

PC_Data_t PC_data = {
    .heart_beat = pc_heart_beat,
    .clear_cnt = pc_clear_cnt,
    .offline_max_cnt = PC_OFFLINE_MAX,
    .init_flag = 1u,
};
volatile uint16_t g_pc_last_len;
volatile uint8_t g_pc_frame_ok;
volatile uint8_t g_pc_rx_snapshot[PC_RX_FRAME_LENGTH];

static void pc_invalidate(void)
{
    PC_data.init_flag = 1u;
    PC_data.target_valid = 0u;
    PC_data.fire_ready = 0u;
    PC_data.raw_mode = 0u;
    PC_data.yaw_vel = 0.0f;
    PC_data.pitch_vel = 0.0f;
    PC_data.yaw_acc = 0.0f;
    PC_data.pitch_acc = 0.0f;
    memset(PC_data.PC_AI + 4, 0, 4u * sizeof(fp32));
    BTB_Message.AI_state = false;
    g_pc_frame_ok = 0u;
}

static void pc_heart_beat(void *self)
{
    PC_Data_t *pc = self;
    taskENTER_CRITICAL(); /* 与 USART6 组帧互斥，避免心跳恰好清掉新收到的帧。 */
    BSP_USART_PC_Service();
    if (pc->offline_cnt < pc->offline_max_cnt) {
        pc->offline_cnt++;
    } else {
        pc_invalidate();
        pc_stream_len = 0u;
    }
    taskEXIT_CRITICAL();
}

static void pc_clear_cnt(void *self)
{
    PC_Data_t *pc = self;
    pc->offline_cnt = 0u;
    pc->init_flag = 0u;
}

void PC_control_init(void)
{
    pc_stream_len = 0u;
    pc_invalidate();
    BSP_USART_PC_Init(pc_rx_buf, PC_RX_BUF_NUM);
}

void app_PC_rx_error(void)
{
    pc_stream_len = 0u;
    pc_invalidate();
}

/* IEEE754 小端 float；不用非对齐指针强转。 */
static fp32 pc_read_float(const uint8_t *buf)
{
    uint32_t bits = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                    ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    fp32 value;
    memcpy(&value, &bits, sizeof(value));
    return value;
}

static uint8_t pc_parse_frame(const uint8_t *buf)
{
    /* 计算过程 9：接收 yaw 目标角还原。 */
    fp32 yaw = (fp32)buf[1] * 100.0f + (fp32)buf[2] + (fp32)buf[3] * 0.01f;
    /* 计算过程 10：接收 pitch 目标角还原。 */
    fp32 pitch = (fp32)buf[4] + (fp32)buf[5] * 0.01f - 90.0f;
    /* 计算过程 11：接收四个前馈量还原。 */
    fp32 yaw_vel = pc_read_float(buf + 7);
    fp32 pitch_vel = pc_read_float(buf + 11);
    fp32 yaw_acc = pc_read_float(buf + 15);
    fp32 pitch_acc = pc_read_float(buf + 19);
    if (buf[0] != PC_FRAME_HEAD || buf[1] > 3u || buf[2] >= 100u ||
        buf[3] >= 100u || buf[5] >= 100u || yaw >= 360.0f ||
        buf[6] > 2u || !isfinite(yaw_vel) || !isfinite(pitch_vel) ||
        !isfinite(yaw_acc) || !isfinite(pitch_acc)) {
        return 0u;
    }

    PC_data.clear_cnt(&PC_data);
    PC_data.yaw_target = yaw;
    PC_data.pitch_target = pitch;
    PC_data.distance = 0.0f; /* 新协议不再传距离、装甲板编号。 */
    PC_data.armor_id = PC_ARMOR_NULL;
    PC_data.raw_mode = buf[6];
    PC_data.target_valid = (uint8_t)(buf[6] != 0u && fabsf(pitch) < 45.0f);
    PC_data.fire_ready = (uint8_t)(PC_data.target_valid != 0u && buf[6] == 2u);
    PC_data.yaw_vel = yaw_vel;
    PC_data.pitch_vel = pitch_vel;
    PC_data.yaw_acc = yaw_acc;
    PC_data.pitch_acc = pitch_acc;
    PC_data.frame_seq++;
    PC_data.PC_AI[1] = yaw;
    PC_data.PC_AI[2] = pitch;
    PC_data.PC_AI[3] = (fp32)buf[6];
    PC_data.PC_AI[4] = yaw_vel;
    PC_data.PC_AI[5] = pitch_vel;
    PC_data.PC_AI[6] = yaw_acc;
    PC_data.PC_AI[7] = pitch_acc;
    BTB_Message.AI_state = PC_data.target_valid != 0u;
    for (uint16_t i = 0u; i < PC_RX_FRAME_LENGTH; i++) {
        g_pc_rx_snapshot[i] = buf[i];
    }
    g_pc_frame_ok = 1u;
    return 1u;
}

void app_PC_rx_callback(const uint8_t *buf, uint16_t len)
{
    g_pc_last_len = len;
    if (buf == NULL) {
        return;
    }
    /* 固定 23 字节，无 CRC/帧尾：跨 IDLE 分包、粘包，错帧逐字节找 AA。 */
    for (uint16_t i = 0u; i < len; i++) {
        if (pc_stream_len == 0u && buf[i] != PC_FRAME_HEAD) {
            continue;
        }
        pc_stream[pc_stream_len++] = buf[i];
        if (pc_stream_len == PC_RX_FRAME_LENGTH) {
            if (pc_parse_frame(pc_stream) != 0u) {
                pc_stream_len = 0u;
            } else {
                uint16_t next = 1u;
                while (next < PC_RX_FRAME_LENGTH && pc_stream[next] != PC_FRAME_HEAD) {
                    next++;
                }
                pc_stream_len = PC_RX_FRAME_LENGTH - next;
                memmove(pc_stream, pc_stream + next, pc_stream_len);
            }
        }
    }
}

uint8_t PC_target_available(void)
{
    return (uint8_t)(PC_data.init_flag == 0u && PC_data.target_valid != 0u &&
                     (PC_data.raw_mode == 1u || PC_data.raw_mode == 2u));
}

uint8_t PC_next_aim_mode(uint8_t mode)
{
    return mode == 0u ? 2u : (mode == 2u ? 3u : 0u);
}

static fp32 pc_limit_symmetric(fp32 value, fp32 maximum)
{
    if (!isfinite(value) || !isfinite(maximum) || maximum < 0.0f) {
        return 0.0f;
    }
    return value > maximum ? maximum : (value < -maximum ? -maximum : value);
}

void PC_calculate_feedforward(const PC_Data_t *pc, uint8_t active, const fp32 yaw_param[6], const fp32 pitch_param[6], PC_Feedforward_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));
    if (pc == NULL || yaw_param == NULL || pitch_param == NULL || active == 0u ||
        pc->init_flag != 0u || pc->target_valid == 0u ||
        (pc->raw_mode != 1u && pc->raw_mode != 2u)) {
        return;
    }
    out->yaw_velocity = pc_limit_symmetric(pc->yaw_vel * 57.2957795f * yaw_param[0] * yaw_param[1], yaw_param[2]);
    out->pitch_velocity = pc_limit_symmetric(pc->pitch_vel * pitch_param[0] * pitch_param[1], pitch_param[2]);
    out->yaw_torque = pc_limit_symmetric(pc->yaw_acc * yaw_param[3] * yaw_param[4], yaw_param[5]);
    out->pitch_torque = pc_limit_symmetric(pc->pitch_acc * pitch_param[3] * pitch_param[4], pitch_param[5]);
}

void SendData_PC(void)
{
    fp32 yaw = mpu_data.USE_GYRO_YAW;
    fp32 pitch = mpu_data.INS_angle[1];
    if (mpu_data.init_flag != 0u || huart8.gState != HAL_UART_STATE_READY || !isfinite(yaw) ||
        !isfinite(pitch) || pitch < -90.0f || pitch >= 166.0f) {
        return;
    }
    /* 计算过程 13：发送 yaw 归一化及编码。 */
    yaw = fmodf(yaw, 360.0f);    //yaw = yaw - (int)(yaw / 360.0f) * 360.0f;
    if (yaw < 0.0f) {
        yaw += 360.0f;
    }
    if (yaw >= 360.0f) {
        yaw = 0.0f;
    }
    /* 计算过程 16：发送弹速编码。 */
    uint8_t bullet_speed = 0u;
    if (BTB_Message.init_flag == 0u && isfinite(BTB_Message.BulletSpeed) &&
        BTB_Message.BulletSpeed > 0.0f && BTB_Message.BulletSpeed <= 25.5f) {
        bullet_speed = (uint8_t)(BTB_Message.BulletSpeed * 10.0f);
    }
    pc_tx_buf[0] = PC_FRAME_HEAD;
    pc_tx_buf[1] = (uint8_t)((uint16_t)yaw / 100u);
    pc_tx_buf[2] = (uint8_t)((uint16_t)yaw % 100u);
    pc_tx_buf[3] = (uint8_t)((uint32_t)(yaw * 100.0f) % 100u);

    /* 计算过程 14：发送 pitch 编码（保留原发送方式）。 */
    pc_tx_buf[4] = (uint8_t)(pitch + 90.0f);
    pc_tx_buf[5] = (uint8_t)(fabsf(pitch - (fp32)((int16_t)pitch)) * 100.0f);
    /* 计算过程 15：发送 mode_color 复合字节。 */
    pc_tx_buf[6] = (uint8_t)((BTB_Message.colour ? 0u : 1u) + (uint8_t)BTB_Message.AImode * 10u);
    pc_tx_buf[7] = bullet_speed;
    HAL_UART_Transmit_DMA(&huart8, pc_tx_buf, PC_TX_FRAME_LENGTH);
}

const PC_Data_t *get_PC_point(void)
{
    return &PC_data;
}
