#include "app_IMU.h"
#include "bsp_uart.h"
#include <stddef.h>
#include <string.h>
#include <math.h>
#include "robot_config.h"

__attribute__((section(".AXI_SRAM"), aligned(32)))
uint8_t imu_rx_buf[2][IMU_RX_BUF_NUM];

static void imu_heart_beat(void *imu);
static void imu_clear_cnt(void *imu);
static void crc16_update(uint16_t *current_crc, const uint8_t *src, uint32_t len);
static uint8_t imu_yaw_initialized;
static uint8_t imu_stream[IMU_FRAME_MAX_LENGTH];
static uint16_t imu_stream_len;

#define HI83_TAG                0x83u
#define HI83_FIXED_PAYLOAD_LEN  8u
#define HI83_BITMAP_ACC_B       (1u << 0)
#define HI83_BITMAP_GYR_B       (1u << 1)
#define HI83_BITMAP_RPY         (1u << 3)
#define HI83_REQUIRED_BITMAP    (HI83_BITMAP_ACC_B | HI83_BITMAP_GYR_B | HI83_BITMAP_RPY)

IMU_Data_t mpu_data = {
    .heart_beat = imu_heart_beat,
    .clear_cnt = imu_clear_cnt,
    .offline_max_cnt = IMU_OFFLINE_MAX,
    .init_flag = 1u,
};

static void imu_heart_beat(void *imu)
{
    IMU_Data_t *data = (IMU_Data_t *)imu;

    data->offline_cnt++;
    if (data->offline_cnt > data->offline_max_cnt) {
        data->offline_cnt = data->offline_max_cnt;
        data->init_flag = 1;
    }
}

static void imu_clear_cnt(void *imu)
{
    IMU_Data_t *data = (IMU_Data_t *)imu;

    data->offline_cnt = 0;
    data->init_flag = 0;
}

static uint16_t le_u16(const uint8_t *buf)
{
    return (uint16_t)buf[0] | ((uint16_t)buf[1] << 8);
}

static uint32_t le_u32(const uint8_t *buf)
{
    return (uint32_t)buf[0] |
           ((uint32_t)buf[1] << 8) |
           ((uint32_t)buf[2] << 16) |
           ((uint32_t)buf[3] << 24);
}

static fp32 le_f32(const uint8_t *buf)
{
    uint32_t raw = le_u32(buf);
    fp32 value;

    memcpy(&value, &raw, sizeof(value));
    return value;
}

static uint16_t hi83_bitmap_field_size(uint8_t bit)
{
    switch (bit) {
    case 0:  /* acc_b: float[3] */
    case 1:  /* gyr_b: float[3] */
    case 2:  /* mag_b: float[3] */
    case 3:  /* rpy: float[3] */
    case 9:  /* inclination: float[3] */
    case 10: /* heave_surge_sway: float[3] */
    case 11: /* heave_surge_sway_frq: float[3] */
    case 12: /* vel_enu: float[3] */
    case 13: /* acc_enu: float[3] */
        return 12u;
    case 4:  /* quat: float[4] */
        return 16u;
    case 5:  /* system_time_us: uint64_t */
    case 6:  /* utc */
        return 8u;
    case 7:  /* air_pressure: float */
    case 8:  /* temperature: float */
    case 15: /* gnss_quality_nv */
    case 16: /* od_speed: float */
        return 4u;
    case 14: /* ins_lon_lat_msl: double[3] */
        return 24u;
    default:
        return 0u;
    }
}

static uint8_t hi83_parse_payload(const uint8_t *payload, uint16_t data_len, HI83_IMU_Data_t *out)
{
    const uint8_t *field;
    const uint8_t *end;
    uint8_t bit;
    uint8_t acc_updated = 0u;
    uint8_t gyr_updated = 0u;
    uint8_t rpy_updated = 0u;

    if (out == NULL || data_len < HI83_FIXED_PAYLOAD_LEN || payload[0] != HI83_TAG) {
        return 0u;
    }

    out->main_status = le_u16(&payload[1]);
    out->ins_status = payload[3];
    out->data_bitmap = le_u32(&payload[4]);

    if ((out->data_bitmap & HI83_REQUIRED_BITMAP) != HI83_REQUIRED_BITMAP) {
        return 0u;
    }

    field = &payload[HI83_FIXED_PAYLOAD_LEN];
    end = &payload[data_len];

    for (bit = 0u; bit <= 16u; bit++) {
        uint16_t field_size;
        uint32_t bit_mask = 1u << bit;

        if ((out->data_bitmap & bit_mask) == 0u) {
            continue;
        }

        field_size = hi83_bitmap_field_size(bit);
        if (field_size == 0u || (uint32_t)(end - field) < field_size) {
            return 0u;
        }

        switch (bit) {
        case 0:
            out->acc_b[0] = le_f32(&field[0]);
            out->acc_b[1] = le_f32(&field[4]);
            out->acc_b[2] = le_f32(&field[8]);
            acc_updated = 1u;
            break;
        case 1:
            out->gyr_b[0] = le_f32(&field[0]);
            out->gyr_b[1] = le_f32(&field[4]);
            out->gyr_b[2] = le_f32(&field[8]);
            gyr_updated = 1u;
            break;
        case 3:
            out->rpy[0] = le_f32(&field[0]);
            out->rpy[1] = le_f32(&field[4]);
            out->rpy[2] = le_f32(&field[8]);
            rpy_updated = 1u;
            break;
        default:
            break;
        }

        field += field_size;
    }

    return (uint8_t)(acc_updated != 0u && gyr_updated != 0u && rpy_updated != 0u);
}

uint8_t HI83_IMU_ParseFrame(const uint8_t *frame, uint16_t frame_len, HI83_IMU_Data_t *out)
{
    uint8_t crc_header[4];
    uint16_t crc = 0u;
    uint16_t data_len;

    if (frame == NULL || out == NULL || frame_len < IMU_FRAME_MIN_LENGTH) {
        return 0u;
    }

    if (frame[0] != 0x5Au || frame[1] != 0xA5u) {
        return 0u;
    }

    data_len = le_u16(&frame[2]);
    if ((uint32_t)data_len + 6u > frame_len) {
        return 0u;
    }

    crc_header[0] = frame[0];
    crc_header[1] = frame[1];
    crc_header[2] = frame[2];
    crc_header[3] = frame[3];

    out->data_length = data_len;
    out->crc_received = le_u16(&frame[4]);
    crc16_update(&crc, crc_header, sizeof(crc_header));
    crc16_update(&crc, &frame[6], data_len);
    out->crc_calculated = crc;

    if (crc != out->crc_received) {
        return 0u;
    }

    if (hi83_parse_payload(&frame[6], data_len, out) == 0u) {
        return 0u;
    }
    for (uint8_t i = 0u; i < 3u; i++) {
        if (!isfinite(out->acc_b[i]) || !isfinite(out->gyr_b[i]) || !isfinite(out->rpy[i])) {
            return 0u;
        }
    }
    return 1u;
}

static uint8_t imu_parse_frame(const uint8_t *buf, uint16_t len, IMU_Data_t *imu)
{
    HI83_IMU_Data_t hi83_data;
    fp32 last_yaw;

    if (imu == NULL || HI83_IMU_ParseFrame(buf, len, &hi83_data) == 0u) {
        return 0u;
    }

    last_yaw = imu->INS_angle[0];

    imu->INS_accel[0] = hi83_data.acc_b[0];
    imu->INS_accel[1] = hi83_data.acc_b[1];
    imu->INS_accel[2] = hi83_data.acc_b[2];
    imu->INS_gyro[0] = hi83_data.gyr_b[ROBOT_IMU_YAW_GYRO_AXIS];
    imu->INS_gyro[1] = hi83_data.gyr_b[ROBOT_IMU_PITCH_GYRO_AXIS];
    imu->INS_gyro[2] = hi83_data.gyr_b[ROBOT_IMU_ROLL_GYRO_AXIS];
    imu->INS_angle[2] = hi83_data.rpy[0];
    imu->INS_angle[1] = hi83_data.rpy[1];
    imu->INS_angle[0] = hi83_data.rpy[2];
    imu->CRCReceived = hi83_data.crc_received;
    imu->CRCCalculated = hi83_data.crc_calculated;
    imu->data_length = hi83_data.data_length;
    imu->main_status = hi83_data.main_status;
    imu->ins_status = hi83_data.ins_status;
    imu->data_bitmap = hi83_data.data_bitmap;

    if (imu_yaw_initialized == 0u) {
        imu->USE_GYRO_YAW = (imu->INS_angle[0] < 0.0f) ?
                            (360.0f + imu->INS_angle[0]) :
                            imu->INS_angle[0];
        imu_yaw_initialized = 1u;
    } else if (imu->INS_angle[0] - last_yaw > 180.0f) {
        imu->USE_GYRO_YAW -= 360.0f;
        imu->USE_GYRO_YAW += imu->INS_angle[0] - last_yaw;
    } else if (imu->INS_angle[0] - last_yaw < -180.0f) {
        imu->USE_GYRO_YAW += 360.0f;
        imu->USE_GYRO_YAW += imu->INS_angle[0] - last_yaw;
    } else {
        imu->USE_GYRO_YAW += imu->INS_angle[0] - last_yaw;
    }

    imu_clear_cnt(imu);
    return 1u;
}

void app_IMU_rx_callback(const uint8_t *buf, uint16_t len)
{
    if (buf == NULL) return;
    while (len-- != 0u) {
        if (imu_stream_len == sizeof(imu_stream)) {
            memmove(imu_stream, imu_stream + 1, --imu_stream_len);
        }
        imu_stream[imu_stream_len++] = *buf++;
        while (imu_stream_len >= 2u) {
            uint16_t frame_len = 0u;
            if (imu_stream[0] == 0x5au && imu_stream[1] == 0xa5u) {
                if (imu_stream_len < 4u) break;
                uint32_t total = (uint32_t)le_u16(imu_stream + 2) + 6u;
                if (total >= IMU_FRAME_MIN_LENGTH && total <= sizeof(imu_stream)) {
                    if (imu_stream_len < total) break;
                    if (imu_parse_frame(imu_stream, (uint16_t)total, &mpu_data) != 0u) {
                        frame_len = (uint16_t)total;
                    }
                }
            }
            if (frame_len == 0u) frame_len = 1u;
            imu_stream_len -= frame_len;
            memmove(imu_stream, imu_stream + frame_len, imu_stream_len);
        }
    }
}

void app_IMU_rx_error(void)
{
    mpu_data.init_flag = 1u;
    imu_stream_len = 0u;
}

void IMU_control_init(void)
{
    memset(imu_rx_buf, 0, sizeof(imu_rx_buf));
    app_IMU_rx_error();
    imu_yaw_initialized = 0u;
    BSP_USART_IMU_Init((uint32_t *)imu_rx_buf[0],
                       (uint32_t *)imu_rx_buf[1],
                       IMU_RX_BUF_NUM);
}

const fp32 *get_INS_angle_point(void)
{
    return mpu_data.INS_angle;
}

const fp32 *get_gyro_data_point(void)
{
    return mpu_data.INS_gyro;
}

static void crc16_update(uint16_t *current_crc, const uint8_t *src, uint32_t len)
{
    uint32_t crc = *current_crc;

    for (uint32_t j = 0; j < len; j++) {
        crc ^= (uint32_t)src[j] << 8;
        for (uint32_t i = 0; i < 8; i++) {
            uint32_t next = crc << 1;
            if ((crc & 0x8000u) != 0u) {
                next ^= 0x1021u;
            }
            crc = next;
        }
    }

    *current_crc = (uint16_t)crc;
}
