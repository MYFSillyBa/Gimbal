#include <stdio.h>
#include <string.h>
#include <math.h>
#include "../APP/app_IMU.c"

static unsigned failures;
#define CHECK(c, m) do { if (!(c)) { printf("FAIL: %s\n", m); failures++; } } while (0)
void BSP_USART_IMU_Init(uint32_t *a, uint32_t *b, uint32_t n) {}

static void frame(uint8_t out[50], float yaw)
{
    memset(out, 0, 50);
    out[0] = 0x5a; out[1] = 0xa5; out[2] = 44;
    out[6] = 0x83; out[10] = 0x0b;
    float fields[9] = {1,2,3, 0.1f,0.2f,0.3f, 4,5,yaw};
    memcpy(out + 14, fields, sizeof(fields));
    uint16_t crc = 0;
    crc16_update(&crc, out, 4);
    crc16_update(&crc, out + 6, 44);
    out[4] = (uint8_t)crc; out[5] = (uint8_t)(crc >> 8);
}

int main(void)
{
    uint8_t a[50], b[50], joined[105];
    frame(a, 179); frame(b, -179);
    IMU_control_init();
    CHECK(mpu_data.init_flag != 0, "IMU is offline until first valid frame");
    app_IMU_rx_callback(a, 17);
    CHECK(mpu_data.init_flag != 0, "partial frame must not refresh heartbeat");
    app_IMU_rx_callback(a + 17, 33);
    CHECK(mpu_data.init_flag == 0 && fabsf(mpu_data.INS_angle[0] - 179) < .01f,
          "split HI83 frame must decode");
    joined[0] = 0xff; joined[1] = 0x5a; joined[2] = 0;
    memcpy(joined + 3, b, 50); memcpy(joined + 53, a, 50);
    app_IMU_rx_callback(joined, 103);
    CHECK(fabsf(mpu_data.INS_angle[0] - 179) < .01f && fabsf(mpu_data.USE_GYRO_YAW - 179) < .01f,
          "multiple frames with noise preserve continuous yaw");
    b[18] ^= 0x01;
    mpu_data.offline_cnt = 3;
    app_IMU_rx_callback(b, 50);
    CHECK(mpu_data.offline_cnt == 3, "CRC failure must not refresh IMU heartbeat");
    frame(b, -179); app_IMU_rx_callback(b, 50);
    CHECK(fabsf(mpu_data.USE_GYRO_YAW - 181) < .01f, "parser recovers after bad CRC");
    frame(a, NAN); mpu_data.offline_cnt = 3; app_IMU_rx_callback(a, 50);
    CHECK(mpu_data.offline_cnt == 3 && isfinite(mpu_data.INS_angle[0]), "non-finite attitude is rejected");
    printf("imu: %u failure(s)\n", failures);
    return failures != 0;
}
