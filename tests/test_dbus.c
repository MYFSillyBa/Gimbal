#include <stdio.h>
#include <string.h>
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wsign-compare"
#include "../APP/app_DBUS.c"
#pragma GCC diagnostic pop

static unsigned failures; /*DBUS校验测试失败数*/
#define CHECK(c,m) do { if(!(c)) { printf("FAIL: %s\n",m); failures++; } } while(0)

void BSP_USART_DBUS_Init(uint32_t *a, uint32_t *b, uint32_t n) {}

/*四个摇杆居中，发射档位有效，拨轮使用指定原始值*/
static void make_frame(uint8_t frame[18], uint16_t wheel)
{
    uint64_t bits = (uint64_t)1024 | ((uint64_t)1024 << 11) |
                    ((uint64_t)1024 << 22) | ((uint64_t)1024 << 33) |
                    ((uint64_t)RC_SW_UP << 44) | ((uint64_t)RC_SW_MID << 46); /*前六字节的摇杆和档位*/

    memset(frame, 0, 18);
    for(unsigned i = 0; i < 6; i++) /*摇杆和档位字节下标*/
        frame[i] = (uint8_t)(bits >> (8u * i));
    frame[16] = (uint8_t)wheel;
    frame[17] = (uint8_t)(wheel >> 8);
}

int main(void)
{
    uint8_t frame[18]; /*输入的DBUS原始帧*/
    const uint16_t wheels[] = {0, 100, 324, 363, 364, 1024, 1684, 1685, 1724, 2047}; /*拨轮中值、摇杆边界和11位边界*/

    for(unsigned i = 0; i < sizeof(wheels) / sizeof(wheels[0]); i++) /*拨轮测试值下标*/
    {
        make_frame(frame, wheels[i]);
        rc_ctrl.init_flag = 1u;
        rc_ctrl.offline_cnt = 2u;
        app_DBUS_rx_callback(frame, sizeof(frame));
        CHECK(rc_ctrl.init_flag == 0u && rc_ctrl.offline_cnt == 0u,
              "valid 11-bit dial refreshes the remote heartbeat");
        CHECK(rc_ctrl.ch[4] == (int16_t)(wheels[i] - 1024), "dial value is decoded without clipping");
    }

    make_frame(frame, 2048u);
    rc_ctrl.offline_cnt = 1u;
    app_DBUS_rx_callback(frame, sizeof(frame));
    CHECK(rc_ctrl.offline_cnt == 1u, "dial bits above the 11-bit field are rejected");
    make_frame(frame, 65535u);
    app_DBUS_rx_callback(frame, sizeof(frame));
    CHECK(rc_ctrl.offline_cnt == 1u, "corrupt all-ones dial is rejected");

    make_frame(frame, 1024u);
    frame[0] = 0u;
    frame[1] &= 0xF8u;
    app_DBUS_rx_callback(frame, sizeof(frame));
    CHECK(rc_ctrl.offline_cnt == 1u, "stick range validation remains active");
    make_frame(frame, 1024u);
    frame[5] &= 0xCFu;
    app_DBUS_rx_callback(frame, sizeof(frame));
    CHECK(rc_ctrl.offline_cnt == 1u, "invalid switch positions remain rejected");
    make_frame(frame, 1024u);
    app_DBUS_rx_callback(frame, 17u);
    CHECK(rc_ctrl.offline_cnt == 1u, "short frames cannot refresh the heartbeat");
    rc_ctrl.heart_beat(&rc_ctrl);
    rc_ctrl.heart_beat(&rc_ctrl);
    CHECK(rc_ctrl.init_flag == 1u, "remote loss still times out after rejected frames");

    printf("dbus: %u failure(s)\n", failures);
    return failures != 0;
}
