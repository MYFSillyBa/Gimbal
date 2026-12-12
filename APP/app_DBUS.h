/**
 * @file    app_DBUS.h
 * @brief   DBUS remote control receiver - structs, macros, public API
 */

#ifndef APP_DBUS_H
#define APP_DBUS_H

#include "struct_typedef.h"

/* ----------------------- SBUS / DBUS Constants ---------------------------- */
#define RC_FRAME_LENGTH         18u
#define SBUS_RX_BUF_NUM         (RC_FRAME_LENGTH * 2u) /* 每块 DMA 缓冲区的接收容量 */

#define RC_CH_VALUE_MIN         ((int16_t)  364)
#define RC_CH_VALUE_OFFSET      ((int16_t) 1024)
#define RC_CH_VALUE_MAX         ((int16_t) 1684)

/* ----------------------- Switch Positions --------------------------------- */
#define RC_SW_UP                ((uint8_t)1)
#define RC_SW_MID               ((uint8_t)3)
#define RC_SW_DOWN              ((uint8_t)2)

#define switch_is_down(s)       ((s) == RC_SW_DOWN)
#define switch_is_mid(s)        ((s) == RC_SW_MID)
#define switch_is_up(s)         ((s) == RC_SW_UP)

/* ----------------------- PC Key Definitions ------------------------------- */
#define KEY_W                   ((uint16_t)1 << 0)
#define KEY_S                   ((uint16_t)1 << 1)
#define KEY_A                   ((uint16_t)1 << 2)
#define KEY_D                   ((uint16_t)1 << 3)
#define KEY_SHIFT               ((uint16_t)1 << 4)
#define KEY_CTRL                ((uint16_t)1 << 5)
#define KEY_Q                   ((uint16_t)1 << 6)
#define KEY_E                   ((uint16_t)1 << 7)
#define KEY_R                   ((uint16_t)1 << 8)
#define KEY_F                   ((uint16_t)1 << 9)
#define KEY_G                   ((uint16_t)1 << 10)
#define KEY_Z                   ((uint16_t)1 << 11)
#define KEY_X                   ((uint16_t)1 << 12)
#define KEY_C                   ((uint16_t)1 << 13)
#define KEY_V                   ((uint16_t)1 << 14)
#define KEY_B                   ((uint16_t)1 << 15)

#define RC_OFFLINE_MAX          2

/* ----------------------- Data Structure ----------------------------------- */
typedef struct {
    int16_t  ch[5];
    uint8_t  s[2];
    int16_t  x, y, z;
    uint8_t  press_l, press_r;
    uint16_t v;

    uint8_t  init_flag;
    uint8_t  offline_cnt;
    uint8_t  offline_max_cnt;

    void   (*heart_beat)(void *self);
    void   (*clear_cnt)(void *self);
} RC_ctrl_t;

/* ----------------------- Public API --------------------------------------- */

extern RC_ctrl_t  rc_ctrl;

/* debug: watch g_dbus_last_len to see what HAL reports */
extern volatile uint16_t g_dbus_last_len;
extern volatile uint8_t  g_dbus_rx_buf[36];

void        sbus_to_rc(const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);
void        DBus_Control_init(void);
RC_ctrl_t  *get_remote_control_point(void);
uint8_t     Key_Check(uint16_t Key);

/**
 * @brief  Called by bsp_uart when a complete SBUS frame arrives.
 *         Do NOT call this directly from application code.
 */
void        app_DBUS_rx_callback(const uint8_t *buf, uint16_t len);

#endif /* APP_DBUS_H */
