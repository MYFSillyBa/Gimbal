# 新车云台接线、操作与标定

## 硬件配置

Yaw、Pitch 和折叠电机均使用 DM4310；折叠电机本次接入通信与反馈，动作控制尚未接入。

| 功能 | 总线 | 电机设置 | 接收/反馈 ID |
| --- | --- | --- | --- |
| Yaw | CAN1 | DM4310，MIT 模式，CAN ID 1、Master ID 0x11 | 发送 0x01，反馈 0x11 |
| Pitch | CAN3 | DM4310，MIT 模式，CAN ID 2、Master ID 0x12 | 发送 0x02，反馈 0x12 |
| 折叠 | CAN3 | DM4310，MIT 模式，CAN ID 3、Master ID 0x13 | 发送 0x03，反馈 0x13 |
| 拨弹 | CAN1 | M2006 + C610，ID 1，原厂 36:1，直连 12 槽拨弹盘 | 控制 0x200，反馈 0x201 |
| 右摩擦轮 | CAN2 | 无减速箱 M3508 + C620，ID 2 | 控制 0x200，反馈 0x202 |
| 左摩擦轮 | CAN2 | 无减速箱 M3508 + C620，ID 3 | 控制 0x200，反馈 0x203 |

三路 CAN 的现有配置均为 1 Mbps。DM 的 P_MAX/V_MAX/T_MAX 可在调参助手修改，必须与 BSP_FDCAN.h 的 P/V/T 范围一致；本次保留原有 ±6.28319 rad、±30 rad/s、±10 N.m 映射。反馈与 MIT 指令均使用电机协议的输出轴坐标，不再额外乘减速比。CAN3 分别接收 Pitch 和折叠反馈，CAN1 不再接收 Pitch 反馈。

VT03 使用 USART2，HI83 使用 UART4，视觉使用 UART8。DBUS 驱动保留，但本赛季不参与操作源选择。VT03 CRC 策略维持原工程的 VT03_REQUIRE_CRC 配置，尚未用实机确认该校验变体。

## 首次标定

集中参数位于 APP/robot_config.h。由于新车没有实测值，ROBOT_GIMBAL_CALIBRATED 默认是 0；两台云台电机保持失能，底盘不会使用旧中位做云台跟随旋转。

在遥控器 C 档下使用调试器 Watch 完成手动采点。移动云台到指定位置，写一次 Gimbal_calibration_command；等其自动回到 0，并确认 Gimbal_calibration_result 为 1，再进行下一步。

1. 把枪口摆到水平、Yaw 朝底盘正前方，写命令 1，记录水平与朝前位置。
2. 手动摆到允许的最低位置，写命令 2。
3. 手动摆到允许的最高位置，写命令 3。
4. 写命令 4，检查 Gimbal_Calibration.ready 为 1。俯仰方向从上下端点推算，软限位各向内留 1°。

命令 5 清除本次标定。结果码：1 成功，2 电机或 IMU 未在线，3 未在安全模式，4 采点顺序错误，5 限位范围不合法。采点使用电机反馈与 IMU，不发送自动寻限位或改写电机零点的指令。

需要观察的反馈：gimbal_motor[0] 为 Pitch，gimbal_motor[1] 为 Yaw，gimbal_motor[2] 为折叠电机；DM_ecd 单位 rad，DM_speed_rpm 虽沿用旧名字，实际单位是协议的 rad/s。mpu_data.INS_angle 为 yaw/pitch/roll、单位 deg，INS_gyro 为 rad/s。默认 HI83 gyro 轴对应 Z/Y/X，可在 app_IMU.c 修改。

标定值暂存在 RAM，复位后不会保留。确认采点正确后，将 Gimbal_Calibration 中的 yaw_forward_rad、pitch_level_rad、pitch_min_deg、pitch_max_deg、pitch_encoder_sign、imu_pitch_sign、imu_pitch_zero_deg 对应填入 robot_config.h，最后将 ROBOT_GIMBAL_CALIBRATED 设为 1 并重新编译。底盘跟随直接使用同一份 yaw_forward_rad。

## 操作映射

换档或遥控器掉线后会清理模式，开关按键须先松开再按。

| 档位 | 操作 | 功能 |
| --- | --- | --- |
| C | 安全档 | 云台失能、发射停止、底盘指令归零 |
| N | 左摇杆 | 底盘移动 |
| N | 右摇杆 | Yaw / Pitch |
| N | 左自定义键 | 摩擦轮开关 |
| N | 右自定义键 | 跟随 / 不跟随 |
| N | 暂停键 | 自瞄模式开关 |
| N | 扳机 | 跟随时 180° 转向，不跟随时切换小陀螺 |
| N | 负向拨轮 | 短拨单发，持续 500 ms 后连发；回中停止连发 |
| N | 正向拨轮 | 小陀螺方向选择，不触发射击 |
| S | WASD / 鼠标 | 底盘移动 / 云台移动 |
| S | Z | 摩擦轮开关 |
| S | 左鼠标 | 单发，按住 150 ms 后连发 |
| S | 右鼠标 | 自瞄，失去目标后转手动并同步当前位置 |
| S | Q | 自动开火开关，仅有效自瞄目标允许开火 |
| S | Shift / X | 小陀螺 / 不跟随 |
| S | E / G | 180° 转向 / 左转 90° 偏置开关 |
| S | B / V | 切换视觉识别模式 / 请求底盘 UI 刷新 |
| S | C | 允许时切换原有超电加速状态 |

## 控制与发射

Yaw 使用 IMU 角度/角速度串级控制，输出为限幅后的 MIT 力矩。Pitch 使用 IMU 角度外环，输出电机位置偏移，再由电机内部 MIT kp/kd 控制；机械限位同时限制位置及朝外的视觉前馈。PITCH_MIT_PARAM 是电机内部 kp、kd、力矩前馈系数，kd 保持为正。ROBOT_PITCH_MAX_TORQUE 只限制前馈力矩，不是电机内部位置/阻尼项的总力矩上限。

有效操作源、IMU、两台电机、标定、底盘心跳和存活状态均满足后，云台同步当前姿态，使能后等待 200 ms，再接受目标；禁用期间清 PID。默认 PID 与速度/力矩限制用于初次调试，必须按新车载荷调节。Yaw 参数为 YAW_ANGLE_PID/YAW_SPEED_PID（自瞄对应 AI 数组）；Pitch 实际使用 PITCH_MIT_ANGLE_PID/PITCH_MIT_AI_ANGLE_PID 和 PITCH_MIT_PARAM，旧 PITCH_ANGLE_PID/PITCH_SPEED_PID 数组不参与这个 MIT 控制分支。

单发沿用参考工程的摩擦轮掉速判定：收到一次请求后直接以 SHOOTER_LOADER_ONE_RPM（默认电机轴 2000 rpm）拨弹，不等待摩擦轮达速。两侧摩擦轮转速绝对值曾达到目标的 99.375%，并在单发开始至少 10 ms 后任意一侧跌出该范围，结束本发。未检测到掉速时，约 500 ms 后正常退出，倒转时间也计入；不再按编码器一槽定位，超时不锁故障。

连发继续要求摩擦轮按正确方向连续达速 20 ms，并按热量限速。12 槽、36:1 时 SHOOTER_KEEP_MAX_FREQ=16 对应 2880 rpm 电机轴。槽数与减速比用于连发转速换算及行程热估计。

Shoot_Stop 在同一周期取消拨弹与卡弹反转。每次连发会话的堵转反转最多重试 3 次，退回后重新经过同一段路不会清零重试预算。热估计按历史最远前进行程统计，单发检测到摩擦轮掉速时会补记该发热量，并防止与行程计热重复。Shooter_Control.fault 为 2 表示堵转重试耗尽、3 表示发射电机掉线。发生故障后先关闭摩擦轮再重新开启，避免重连后重放旧的开火请求。自动开火另要求原始视觉目标在机械范围内可达、同一视觉帧的实际误差进入 1.5° 范围、视觉允许开火、裁判数据新鲜、热量允许。

## 验证

在 Gimbal 目录执行主机回归：

```powershell
python tests/test_gimbal_control.py --cc 'D:/CLion 2026.2.3.1/bin/mingw/bin/gcc.exe'
cmake --build build/codex-referee-review --parallel 4
```

测试编译实际控制 C 代码，覆盖 VT03 操作、实际串口 IRQ 分发、循环 DMA 拆包/跨界、校验错误、单发掉速和超时、卡弹与掉线、云台重使能、标定与限位。测试不需要连接电机。实际方向、机械范围、弹速与 PID 稳定性仍需上车测量。
