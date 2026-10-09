/**
 * @file    BSP_VT03.c
 * @brief   VT03 21-byte frame parser. UART DMA handling is in bsp_uart.c.
 */

#include "BSP_VT03.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>

#define VT03_RX_STREAM_SIZE     (VT03_DMA_BUFFER_SIZE + VT03_FRAME_LENGTH)

static void vt03_heart_beat(RC_ctrl_t *rc);
static void vt03_clear_cnt(RC_ctrl_t *rc);
static uint8_t vt03_frame_is_valid(const uint8_t *buf);
static uint16_t vt03_crc16_ccitt_false(const uint8_t *buf, uint16_t len);
static void vt03_process_rx_stream(void);

__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t vt03_rx_buf[2][VT03_DMA_BUFFER_SIZE];

VT03_ctrl_t vt03_ctrl = {
    .rc = {
        .init_flag = 1u,
        .heart_beat = (void (*)(void *))vt03_heart_beat,
        .clear_cnt = (void (*)(void *))vt03_clear_cnt,
        .offline_max_cnt = VT03_OFFLINE_MAX,
    },
};

volatile uint16_t g_vt03_last_len;
volatile uint32_t g_vt03_callback_count;
volatile uint32_t g_vt03_frame_ok_count;
volatile uint32_t g_vt03_frame_error_count;
volatile uint32_t g_vt03_no_header_count;
volatile uint32_t g_vt03_mode_error_count;
volatile uint32_t g_vt03_crc_error_count;
volatile uint16_t g_vt03_callback_snapshot_len;
volatile uint8_t  g_vt03_callback_snapshot[VT03_DMA_BUFFER_SIZE];
volatile uint8_t  g_vt03_rx_snapshot[VT03_FRAME_LENGTH];
volatile uint8_t  g_vt03_header_0;
volatile uint8_t  g_vt03_header_1;
volatile uint16_t g_vt03_crc_received;
volatile uint16_t g_vt03_crc_calculated;

static uint8_t vt03_rx_stream[VT03_RX_STREAM_SIZE];
static uint16_t vt03_rx_stream_len;

static void vt03_heart_beat(RC_ctrl_t *rc)
{
    rc->offline_cnt++;
    if (rc->offline_cnt > rc->offline_max_cnt) {
        rc->offline_cnt = rc->offline_max_cnt;
        rc->init_flag = 1u;
    }
}

static void vt03_clear_cnt(RC_ctrl_t *rc)
{
    rc->offline_cnt = 0u;
    rc->init_flag = 0u;
}

static uint16_t vt03_crc16_ccitt_false(const uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    while (len-- != 0u) {
        crc ^= (uint16_t)(*buf++) << 8;
        for (uint8_t bit = 0u; bit < 8u; bit++) {
            crc = (crc & 0x8000u) != 0u
                ? (uint16_t)((crc << 1) ^ 0x1021u)
                : (uint16_t)(crc << 1);
        }
    }

    return crc;
}

static uint8_t vt03_frame_is_valid(const uint8_t *buf)
{
    if (buf == NULL) {
        return 0u;
    }

    g_vt03_header_0 = buf[0];
    g_vt03_header_1 = buf[1];
    if (buf[0] != VT03_FRAME_HEAD_0 || buf[1] != VT03_FRAME_HEAD_1) {
        return 0u;
    }

    if (((buf[7] >> 4) & 0x03u) > VT03_MODE_S) {
        g_vt03_mode_error_count++;
        return 0u;
    }

    g_vt03_crc_received = (uint16_t)buf[19] | ((uint16_t)buf[20] << 8);
    g_vt03_crc_calculated = vt03_crc16_ccitt_false(buf, VT03_FRAME_LENGTH - 2u);
    if (g_vt03_crc_calculated != g_vt03_crc_received) {
        g_vt03_crc_error_count++;
#if VT03_REQUIRE_CRC
        return 0u;
#endif
    }

    return 1u;
}

static void vt03_parse_frame(const uint8_t *buf, VT03_ctrl_t *vt03)
{
    RC_ctrl_t *rc = &vt03->rc;

    rc->ch[0] = (int16_t)(buf[2] | ((buf[3] & 0x07u) << 8));
    rc->ch[1] = (int16_t)((buf[3] >> 3) | ((buf[4] & 0x3Fu) << 5));
    rc->ch[2] = (int16_t)((buf[4] >> 6) | (buf[5] << 2) | ((buf[6] & 0x01u) << 10));
    rc->ch[3] = (int16_t)((buf[6] >> 1) | ((buf[7] & 0x0Fu) << 7));
    rc->s[0] = (buf[7] >> 4) & 0x03u;
    vt03->pause_button = (buf[7] >> 6) & 0x01u;
    vt03->custom_left_button = (buf[7] >> 7) & 0x01u;
    vt03->custom_right_button = buf[8] & 0x01u;
    rc->ch[4] = (int16_t)((buf[8] >> 1) | ((buf[9] & 0x0Fu) << 7));
    vt03->trigger = (buf[9] >> 4) & 0x01u;
    rc->s[1] = vt03->trigger;

    rc->x = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
    rc->y = (int16_t)((uint16_t)buf[12] | ((uint16_t)buf[13] << 8));
    rc->z = (int16_t)((uint16_t)buf[14] | ((uint16_t)buf[15] << 8));
    rc->press_l = buf[16] & 0x03u;
    rc->press_r = (buf[16] >> 2) & 0x03u;
    vt03->press_m = (buf[16] >> 4) & 0x03u;
    rc->v = (uint16_t)buf[17] | ((uint16_t)buf[18] << 8);

    for (uint8_t channel = 0u; channel < 5u; channel++) {
        rc->ch[channel] -= RC_CH_VALUE_OFFSET;
        if (rc->ch[channel] > -20 && rc->ch[channel] < 20) {
            rc->ch[channel] = 0;
        }
    }
}

static void vt03_process_rx_stream(void)
{
    uint16_t start;

    while (vt03_rx_stream_len >= 2u) {
        for (start = 0u; start + 1u < vt03_rx_stream_len; start++) {
            if (vt03_rx_stream[start] == VT03_FRAME_HEAD_0 &&
                vt03_rx_stream[start + 1u] == VT03_FRAME_HEAD_1) {
                break;
            }
        }

        if (start + 1u >= vt03_rx_stream_len) {
            g_vt03_no_header_count++;
            /* Keep a trailing first header byte for the next DMA block. */
            if (vt03_rx_stream[vt03_rx_stream_len - 1u] == VT03_FRAME_HEAD_0) {
                vt03_rx_stream[0] = VT03_FRAME_HEAD_0;
                vt03_rx_stream_len = 1u;
            } else {
                vt03_rx_stream_len = 0u;
            }
            return;
        }

        if (start != 0u) {
            memmove(vt03_rx_stream, &vt03_rx_stream[start],
                    vt03_rx_stream_len - start);
            vt03_rx_stream_len -= start;
        }

        if (vt03_rx_stream_len < VT03_FRAME_LENGTH) {
            return;
        }

        for (uint16_t index = 0u; index < VT03_FRAME_LENGTH; index++) {
            g_vt03_rx_snapshot[index] = vt03_rx_stream[index];
        }

        if (vt03_frame_is_valid(vt03_rx_stream) != 0u) {
            vt03_parse_frame(vt03_rx_stream, &vt03_ctrl);
            vt03_ctrl.rc.clear_cnt(&vt03_ctrl.rc);
            g_vt03_frame_ok_count++;
            memmove(vt03_rx_stream, &vt03_rx_stream[VT03_FRAME_LENGTH],
                    vt03_rx_stream_len - VT03_FRAME_LENGTH);
            vt03_rx_stream_len -= VT03_FRAME_LENGTH;
        } else {
            /* A false header or corrupted frame: advance one byte and resync. */
            g_vt03_frame_error_count++;
            memmove(vt03_rx_stream, &vt03_rx_stream[1], vt03_rx_stream_len - 1u);
            vt03_rx_stream_len--;
        }
    }
}

void VT03_ResetRxStream(void)
{
    vt03_rx_stream_len = 0u;
}

void VT03_rx_callback(const uint8_t *buf, uint16_t len)
{
    g_vt03_last_len = len;
    g_vt03_callback_count++;

    if (buf == NULL || len == 0u) {
        g_vt03_callback_snapshot_len = 0u;
        return;
    }

    g_vt03_callback_snapshot_len = len <= VT03_DMA_BUFFER_SIZE
                                 ? len
                                 : VT03_DMA_BUFFER_SIZE;
    for (uint16_t index = 0u; index < g_vt03_callback_snapshot_len; index++) {
        g_vt03_callback_snapshot[index] = buf[index];
    }

    while (len-- != 0u) {
        if (vt03_rx_stream_len == VT03_RX_STREAM_SIZE) {
            /* Keep only enough trailing data to complete one possible frame. */
            memmove(vt03_rx_stream, &vt03_rx_stream[VT03_FRAME_LENGTH],
                    VT03_RX_STREAM_SIZE - VT03_FRAME_LENGTH);
            vt03_rx_stream_len -= VT03_FRAME_LENGTH;
            g_vt03_frame_error_count++;
        }

        vt03_rx_stream[vt03_rx_stream_len++] = *buf++;
    }

    vt03_process_rx_stream();
}

void VT03_Control_init(void)
{
    VT03_ResetRxStream();
    BSP_USART_VT03_Init((uint32_t *)vt03_rx_buf[0],
                        (uint32_t *)vt03_rx_buf[1],
                        VT03_FRAME_LENGTH);
}

RC_ctrl_t *VT03_GetRemoteControlPoint(void)
{
    return &vt03_ctrl.rc;
}

uint8_t VT03_Key_Check(uint16_t key)
{
    return (uint8_t)((vt03_ctrl.rc.v & key) != 0u);
}

uint8_t VT03_Is_Online(void)
{
    return (uint8_t)(vt03_ctrl.rc.init_flag == 0u);
}

uint8_t VT03_Is_Safe_Mode(void)
{
    return (uint8_t)(VT03_Is_Online() != 0u &&
                     vt03_ctrl.rc.s[0] == VT03_MODE_C);
}

uint8_t VT03_Is_KM_Mode(void)
{
    return (uint8_t)(VT03_Is_Online() != 0u &&
                     vt03_ctrl.rc.s[0] == VT03_MODE_S);
}
