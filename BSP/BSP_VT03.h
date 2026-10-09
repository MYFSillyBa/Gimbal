/**
 * @file    BSP_VT03.h
 * @brief   VT03 remote-control protocol and connection state.
 */

#ifndef BSP_VT03_H
#define BSP_VT03_H

#include "app_DBUS.h"

#define VT03_FRAME_LENGTH       21u
#define VT03_DMA_BUFFER_SIZE    (VT03_FRAME_LENGTH * 2u)
/* VT03 can briefly miss several frames; Power_Task checks every 10 ms. */
#define VT03_OFFLINE_MAX         50u

#define VT03_FRAME_HEAD_0       0xA9u
#define VT03_FRAME_HEAD_1       0x53u

#define VT03_MODE_C             0u
#define VT03_MODE_N             1u
#define VT03_MODE_S             2u

/* The supplied VT03 reference parser leaves CRC checking disabled. Keep the
 * calculated value for diagnostics, but do not reject a framed packet until
 * the transmitter's CRC variant has been confirmed. */
#define VT03_REQUIRE_CRC         0u

typedef struct {
    /* Keep common keyboard/mouse fields compatible with the existing tasks. */
    RC_ctrl_t rc;

    uint8_t pause_button;
    uint8_t custom_left_button;
    uint8_t custom_right_button;
    uint8_t trigger;
    uint8_t press_m;
} VT03_ctrl_t;

extern VT03_ctrl_t vt03_ctrl;
extern uint8_t vt03_rx_buf[2][VT03_DMA_BUFFER_SIZE];

extern volatile uint16_t g_vt03_last_len;
extern volatile uint32_t g_vt03_callback_count;
extern volatile uint32_t g_vt03_frame_ok_count;
extern volatile uint32_t g_vt03_frame_error_count;
extern volatile uint32_t g_vt03_no_header_count;
extern volatile uint32_t g_vt03_mode_error_count;
extern volatile uint32_t g_vt03_crc_error_count;
extern volatile uint16_t g_vt03_callback_snapshot_len;
extern volatile uint8_t  g_vt03_callback_snapshot[VT03_DMA_BUFFER_SIZE];
extern volatile uint8_t  g_vt03_rx_snapshot[VT03_FRAME_LENGTH];
extern volatile uint8_t  g_vt03_header_0;
extern volatile uint8_t  g_vt03_header_1;
extern volatile uint16_t g_vt03_crc_received;
extern volatile uint16_t g_vt03_crc_calculated;

void VT03_Control_init(void);
void VT03_ResetRxStream(void);
void VT03_rx_callback(const uint8_t *buf, uint16_t len);

RC_ctrl_t *VT03_GetRemoteControlPoint(void);
uint8_t VT03_Key_Check(uint16_t key);
uint8_t VT03_Is_Online(void);
uint8_t VT03_Is_Safe_Mode(void);
uint8_t VT03_Is_KM_Mode(void);

#endif /* BSP_VT03_H */
