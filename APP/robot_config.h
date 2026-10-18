#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Confirmed hardware: both DM4310 axes on CAN1, yaw ID 1 and pitch ID 2. */

/* Set to 1 only after the measured mechanical limits/signs below are filled. */
#define ROBOT_GIMBAL_CALIBRATED    0u
#define ROBOT_PITCH_LEVEL_RAD      0.0f
#define ROBOT_IMU_PITCH_ZERO_DEG   0.0f
#define ROBOT_PITCH_MIN_DEG        (-10.0f)
#define ROBOT_PITCH_MAX_DEG        10.0f
#define ROBOT_PITCH_ENCODER_SIGN   1.0f
#define ROBOT_YAW_OUTPUT_SIGN      1.0f
#define ROBOT_YAW_FORWARD_RAD      0.89411974f /* Previous project value; measure on new car. */
#define ROBOT_IMU_YAW_SIGN         1.0f
#define ROBOT_IMU_PITCH_SIGN       1.0f
#define ROBOT_IMU_YAW_GYRO_AXIS    2u
#define ROBOT_IMU_PITCH_GYRO_AXIS  1u
#define ROBOT_IMU_ROLL_GYRO_AXIS   0u

/* Initial limits for commissioning; these are not measured vehicle tuning. */
#define ROBOT_YAW_MAX_SPEED_DPS    120.0f
#define ROBOT_PITCH_MAX_SPEED_DPS  45.0f
#define ROBOT_YAW_MAX_TORQUE       1.0f
#define ROBOT_PITCH_MAX_TORQUE     1.0f
#define ROBOT_CONTROL_DT          0.002f

#endif
