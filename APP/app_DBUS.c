/**
 * @file    app_DBUS.c
 * @brief   DBUS / SBUS protocol — parsing, heartbeat, public API.
 *          Hardware-level DMA logic lives in bsp_uart.c.
 */

#include "app_DBUS.h"
#include "bsp_uart.h"
#include <stddef.h>    /* NULL */

/* ----------------------- Forward Declarations ----------------------------- */
static void rc_heart_beat(RC_ctrl_t *rc_data);
static void rc_clear_cnt (RC_ctrl_t *rc_data);
static uint8_t rc_frame_is_valid(const uint8_t *sbus_buf);

/* ----------------------- SBUS Receive Buffers ----------------------------- */
__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t  sbus_rx_buf[2][SBUS_RX_BUF_NUM];

/* ----------------------- Global RC Instance ------------------------------- */
RC_ctrl_t rc_ctrl = {
    .init_flag       = 1,
    .heart_beat      = (void (*)(void *))rc_heart_beat,
    .clear_cnt       = (void (*)(void *))rc_clear_cnt,
    .offline_max_cnt = RC_OFFLINE_MAX,
};

/* ----------------------- Heartbeat ---------------------------------------- */

static void rc_heart_beat(RC_ctrl_t *rc_data)
{
    rc_data->offline_cnt++;
    if (rc_data->offline_cnt > rc_data->offline_max_cnt) {
        rc_data->offline_cnt = rc_data->offline_max_cnt;
        rc_data->init_flag = 1;
    }
}

static void rc_clear_cnt(RC_ctrl_t *rc_data)
{
    rc_data->offline_cnt = 0;
    rc_data->init_flag = 0;
}

static uint8_t rc_frame_is_valid(const uint8_t *sbus_buf)
{
    uint16_t ch0, ch1, ch2, ch3, ch4;
    uint8_t s0, s1;

    if (sbus_buf == NULL) return 0u;

    ch0 = ( sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07FF;
    ch1 = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07FF;
    ch2 = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2)
         | (sbus_buf[4] << 10)) & 0x07FF;
    ch3 = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07FF;
    ch4 = sbus_buf[16] | (sbus_buf[17] << 8);

    s0 =  (sbus_buf[5] >> 4) & 0x0003;
    s1 = ((sbus_buf[5] >> 4) & 0x000C) >> 2;

    if (ch0 < RC_CH_VALUE_MIN || ch0 > RC_CH_VALUE_MAX) return 0u;
    if (ch1 < RC_CH_VALUE_MIN || ch1 > RC_CH_VALUE_MAX) return 0u;
    if (ch2 < RC_CH_VALUE_MIN || ch2 > RC_CH_VALUE_MAX) return 0u;
    if (ch3 < RC_CH_VALUE_MIN || ch3 > RC_CH_VALUE_MAX) return 0u;
    if (ch4 < RC_CH_VALUE_MIN || ch4 > RC_CH_VALUE_MAX) return 0u;

    if (!switch_is_up(s0) && !switch_is_mid(s0) && !switch_is_down(s0)) return 0u;
    if (!switch_is_up(s1) && !switch_is_mid(s1) && !switch_is_down(s1)) return 0u;

    return 1u;
}

/* ----------------------- SBUS Protocol Parser ----------------------------- */

/**
 * @brief  Parse 18-byte SBUS frame → RC_ctrl_t
 */
void sbus_to_rc(const uint8_t *sbus_buf, RC_ctrl_t *rc)
{
    if (sbus_buf == NULL || rc == NULL) return;

    rc->ch[0] = ( sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07FF;
    rc->ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07FF;
    rc->ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2)
             | (sbus_buf[4] << 10)) & 0x07FF;
    rc->ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07FF;

    rc->s[0] =  (sbus_buf[5] >> 4) & 0x0003;
    rc->s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;

    rc->x       = sbus_buf[6]  | (sbus_buf[7]  << 8);
    rc->y       = sbus_buf[8]  | (sbus_buf[9]  << 8);
    rc->z       = sbus_buf[10] | (sbus_buf[11] << 8);
    rc->press_l = sbus_buf[12];
    rc->press_r = sbus_buf[13];
    rc->v       = sbus_buf[14] | (sbus_buf[15] << 8);
    rc->ch[4]   = sbus_buf[16] | (sbus_buf[17] << 8);

    rc->ch[0] -= RC_CH_VALUE_OFFSET;
    rc->ch[1] -= RC_CH_VALUE_OFFSET;
    rc->ch[2] -= RC_CH_VALUE_OFFSET;
    rc->ch[3] -= RC_CH_VALUE_OFFSET;
    rc->ch[4] -= RC_CH_VALUE_OFFSET;

    /* dead zone */
    if (rc->ch[0] > -20 && rc->ch[0] < 20) rc->ch[0] = 0;
    if (rc->ch[1] > -20 && rc->ch[1] < 20) rc->ch[1] = 0;
    if (rc->ch[2] > -20 && rc->ch[2] < 20) rc->ch[2] = 0;
    if (rc->ch[3] > -20 && rc->ch[3] < 20) rc->ch[3] = 0;
}

/* ----------------------- Debug ------------------------------------------- */
volatile uint16_t g_dbus_last_len;       /* watchdog the actual len from HAL */
volatile uint8_t  g_dbus_rx_buf[36];     /* snapshot of last raw SBUS data   */

/* ----------------------- Public API --------------------------------------- */

/**
 * @brief  Called from bsp_uart's ISR when a completed SBUS frame arrives.
 */
void app_DBUS_rx_callback(const uint8_t *buf, uint16_t len)
{
    g_dbus_last_len = len;

    if (len >= RC_FRAME_LENGTH && rc_frame_is_valid(buf) != 0u) //加入帧数据合法性校验，防止错误数据疯车
    {
        /* snapshot first RC_FRAME_LENGTH bytes for debug */
        for (int i = 0; i < RC_FRAME_LENGTH; i++) g_dbus_rx_buf[i] = buf[i];
        sbus_to_rc(buf, &rc_ctrl);
        rc_ctrl.clear_cnt(&rc_ctrl);
    }
}

/**
 * @brief  Initialize DBUS — delegate DMA setup to bsp_uart.
 */
void DBus_Control_init(void)
{
    /* Call into BSP layer to configure USART3 DMA double-buffer.
     * sbus_rx_buf[2][SBUS_RX_BUF_NUM] is the static receive buffer. */
    BSP_USART_DBUS_Init((uint32_t *)sbus_rx_buf[0],
                        (uint32_t *)sbus_rx_buf[1],
                        RC_FRAME_LENGTH);
}

RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

uint8_t Key_Check(uint16_t Key)
{
    return (rc_ctrl.v & Key) ? 1 : 0;
}
