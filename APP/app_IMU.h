#ifndef APP_IMU_H
#define APP_IMU_H

#include "struct_typedef.h"
#include <stdint.h>

#define IMU_RX_BUF_NUM          64u
#define IMU_FRAME_MIN_LENGTH    50u
#define IMU_FRAME_MAX_LENGTH    384u
#define IMU_OFFLINE_MAX         5u

typedef struct HI83_IMU_Data_s {
    float acc_b[3];          /* X, Y, Z, m/s^2 */
    float gyr_b[3];          /* X, Y, Z, rad/s */
    float rpy[3];            /* roll, pitch, yaw, deg */
    uint16_t main_status;
    uint8_t ins_status;
    uint32_t data_bitmap;
    uint16_t data_length;
    uint16_t crc_received;
    uint16_t crc_calculated;
} HI83_IMU_Data_t;

typedef struct IMU_Data_s {
    fp32 INS_angle[3];      /* yaw, pitch, roll in degrees */
    fp32 INS_gyro[3];       /* yaw, pitch, roll gyro feedback */
    fp32 INS_accel[3];
    fp32 USE_GYRO_YAW;      /* continuous yaw for control */

    uint16_t CRCReceived;
    uint16_t CRCCalculated;
    uint16_t data_length;
    uint16_t main_status;
    uint8_t ins_status;
    uint32_t data_bitmap;

    uint8_t init_flag;
    uint8_t offline_cnt;
    uint8_t offline_max_cnt;

    void (*heart_beat)(void *self);
    void (*clear_cnt)(void *self);
} IMU_Data_t;

extern IMU_Data_t mpu_data;
extern uint8_t imu_rx_buf[2][IMU_RX_BUF_NUM];

void IMU_control_init(void);
void app_IMU_rx_callback(const uint8_t *buf, uint16_t len);
void app_IMU_rx_error(void);
uint8_t HI83_IMU_ParseFrame(const uint8_t *frame, uint16_t frame_len, HI83_IMU_Data_t *out);
const fp32 *get_INS_angle_point(void);
const fp32 *get_gyro_data_point(void);

#endif /* APP_IMU_H */
