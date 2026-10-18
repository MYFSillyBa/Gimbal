#include "ShooterTask.h"
#include "MainControlTask.h"
#include "math.h"
#include <stdint.h>
#include <stdlib.h>
#include "app_PC.h"
#include "GimbalTask.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

Shooter_Control_t Shooter_Control; //发射机构控制数据

static const fp32 Fire_PID[5] = {15.0f, 0.0f, 20.0f, 16000.0f, 2000.0f};     //摩擦轮    Kp、Ki、Kd、输出限幅、积分限幅
static const fp32 Loader_PID[5] = {15.0f, 0.0f, 20.0f, 10000.0f, 2000.0f};   //拨弹盘  Kp、Ki、Kd、输出限幅、积分限幅

static struct {
    uint32_t sequence;
    uint8_t pending, one_active, one_heat_counted, one_fric_ready_seen, jam_retries, heat_session_active;
    uint16_t ready_ticks, one_ticks, jam_ticks, reverse_ticks;
    int64_t heat_high_water, heat_progress;
} shooter_state;
static uint16_t heat_correct_up_cnt;

typedef struct {
    TickType_t tick;   //本次射击的系统节拍
    uint8_t valid;     //记录有效、尚未匹配反馈
} shooter_speed_history_t;

static shooter_speed_history_t shooter_speed_history[SHOOTER_SPEED_HISTORY_LEN];   //待匹配弹速反馈的射击记录
static uint8_t shooter_speed_history_head;                                         //下一条射击记录写入位置
static fp32 shooter_speed_model_k = SHOOTER_SPEED_MODEL_K_INIT;                    //弹速模型斜率：转速 = k × 弹速 + b
static fp32 shooter_speed_model_b;                                                 //弹速模型转速偏置（rpm）

static void ShooterInit(Shooter_Control_t *ctrl) //初始化电机反馈、PID 和发射控制参数
{
    ctrl->loader_motor = get_Shooter_loader_motor_measure_point();
    ctrl->right_fric_motor = get_Shooter_right_motor_measure_point();
    ctrl->left_fric_motor = get_Shooter_left_motor_measure_point();

    PID_init(&ctrl->loader_pid,
             PID_POSITION,
             Loader_PID,
             Loader_PID[3],
             Loader_PID[4],
             0, 0, 0);
    PID_init(&ctrl->right_fric_pid,
             PID_POSITION,
             Fire_PID,
             Fire_PID[3],
             Fire_PID[4],
             0, 0, 0);
    PID_init(&ctrl->left_fric_pid,
             PID_POSITION,
             Fire_PID,
             Fire_PID[3],
             Fire_PID[4],
             0, 0, 0);

    ctrl->heat = 0.0f;
    ctrl->heat_limited_loader_rpm = SHOOTER_LOADER_RPM;
    ctrl->fric_target_rpm = SHOOTER_FRIC_RPM;
}

static fp32 ShooterLimit(fp32 value,fp32 min,fp32 max)
{
  if(value < min) return min;
  if(value > max) return max;
  return value;
}

static uint8_t shooter_heat_can_fire(void) //判断当前热量是否允许发射
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; //裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories);

    if(BTB_RefereeIsValid() == 0u || BTB_Message.Shoot_Heat_flag == 0u)
    {
        return 0u;
    }
    if(heat_limit <= SHOOTER_HEAT_RESERVED)
    {
        return 0u;
    }

    return (uint8_t)(heat < heat_limit - SHOOTER_HEAT_RESERVED);
}

static void shooter_fric_speed_record_shot(void) //记录射击时刻，用于匹配弹速反馈
{
    shooter_speed_history[shooter_speed_history_head].tick = xTaskGetTickCount();
    shooter_speed_history[shooter_speed_history_head].valid = 1u;
    shooter_speed_history_head = (uint8_t)((shooter_speed_history_head + 1u) % SHOOTER_SPEED_HISTORY_LEN);
}

static void shooter_fric_speed_update(void) //根据弹速反馈修正摩擦轮目标转速
{
    const TickType_t now = xTaskGetTickCount();
    const TickType_t delay = pdMS_TO_TICKS(SHOOTER_SPEED_FEEDBACK_DELAY_MS);
    const TickType_t window = pdMS_TO_TICKS(SHOOTER_SPEED_FEEDBACK_WINDOW_MS);
    uint8_t best_index = 0u;     //最匹配的射击记录索引
    uint8_t best_found = 0u;     //已找到匹配记录
    TickType_t best_error = 0u;  //最小反馈时间偏差（系统节拍）
    uint8_t i;                   //射击记录索引

    for(i = 0u; i < SHOOTER_SPEED_HISTORY_LEN; i++)
    {
        if(shooter_speed_history[i].valid != 0u && (TickType_t)(now - shooter_speed_history[i].tick) > delay + window)
        {
            shooter_speed_history[i].valid = 0u;
        }
    }

    if(BTB_Message.bullet_speed_updated != false)
    {
        fp32 measured_speed = BTB_Message.BulletSpeed; //裁判系统实测弹速（m/s）

        BTB_Message.bullet_speed_updated = false;
        for(i = 0u; i < SHOOTER_SPEED_HISTORY_LEN; i++)
        {
            TickType_t elapsed;      //距本次射击的时间（系统节拍）
            TickType_t timing_error; //实际与预计反馈延时之差（系统节拍）

            if(shooter_speed_history[i].valid == 0u)
            {
                continue;
            }

            elapsed = (TickType_t)(now - shooter_speed_history[i].tick);
            timing_error = (elapsed > delay) ? (elapsed - delay) : (delay - elapsed);
            if(timing_error <= window && (best_found == 0u || timing_error < best_error))
            {
                best_index = i;
                best_error = timing_error;
                best_found = 1u;
            }
        }

        if(best_found != 0u)
        {
            fp32 error = SHOOTER_TARGET_BULLET_SPEED_MPS - measured_speed; //目标弹速与实测弹速之差（m/s）

            shooter_speed_history[best_index].valid = 0u;
            if(fabsf(error) >= SHOOTER_SPEED_ERROR_DEADBAND_MPS)
            {
                shooter_speed_model_k += SHOOTER_SPEED_MODEL_K_LEARNING_RATE * error;
                shooter_speed_model_b += SHOOTER_SPEED_MODEL_B_LEARNING_RATE * error;
            }
        }
    }

    shooter_speed_model_k = ShooterLimit(shooter_speed_model_k,
                                          SHOOTER_SPEED_MODEL_K_MIN,
                                          SHOOTER_SPEED_MODEL_K_MAX);
    shooter_speed_model_b = ShooterLimit(shooter_speed_model_b,
                                          SHOOTER_SPEED_MODEL_B_MIN,
                                          SHOOTER_SPEED_MODEL_B_MAX);
    Shooter_Control.fric_target_rpm = ShooterLimit(
        shooter_speed_model_k * SHOOTER_TARGET_BULLET_SPEED_MPS + shooter_speed_model_b,
        SHOOTER_FRIC_RPM_MIN,
        SHOOTER_FRIC_RPM_MAX);
}

static void shooter_heat_update(int64_t position, uint8_t online)
{
    int64_t forward_position = position * SHOOTER_LOADER_DIRECTION;
    uint8_t requested = (uint8_t)(Main_Control.Shoot_mode == Shoot_Keep || shooter_state.one_active ||
        shooter_state.pending || Main_Control.single_shot_seq != shooter_state.sequence);
    if (online == 0u || requested == 0u || shooter_state.heat_session_active == 0u) {
        shooter_state.heat_high_water = forward_position;
        shooter_state.heat_progress = 0;
        shooter_state.heat_session_active = (uint8_t)(online != 0u && requested != 0u);
    } else if (forward_position > shooter_state.heat_high_water) {
        /* Only new forward territory counts; backing out and returning to a jam
         * must neither create fictitious rounds nor reset the retry budget. */
        shooter_state.heat_progress += forward_position - shooter_state.heat_high_water;
        shooter_state.heat_high_water = forward_position;
        const int64_t slot = (int64_t)(SHOOTER_LOADER_COUNTS_PER_SLOT + 0.5f);
        while (shooter_state.heat_progress >= slot) {
            shooter_state.heat_progress -= slot;
            Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
            shooter_fric_speed_record_shot();
            if (shooter_state.one_active) shooter_state.one_heat_counted = 1u;
        }
    }
    if (BTB_RefereeIsValid() != 0u && BTB_Message.Shoot_Heat_flag != 0u) {
        Shooter_Control.heat = fmaxf(0, Shooter_Control.heat - BTB_Message.cooling_value * 0.002f);
        if (Shooter_Control.heat < (fp32)BTB_Message.calories) Shooter_Control.heat = (fp32)BTB_Message.calories;
        if (Shooter_Control.heat - BTB_Message.calories >= 5.0f) heat_correct_up_cnt++;
        else heat_correct_up_cnt = 0u;
        if (heat_correct_up_cnt >= 250u) {
            heat_correct_up_cnt = 0u;
            Shooter_Control.heat = fmaxf((fp32)BTB_Message.calories, Shooter_Control.heat - 5.0f);
        }
    }
}

static void shooter_keep_heat_limit_update(void) //根据热量和冷却速率限制连发拨弹转速
{
    fp32 heat_limit = (fp32)BTB_Message.shoot_heat_limit; //裁判系统热量上限
    const fp32 heat = fmaxf(Shooter_Control.heat, (fp32)BTB_Message.calories);
    fp32 omega_min;                                       //冷却允许的持续射频（发/s）
    fp32 omega_time;                                      //射频衰减时间参数
    fp32 shoot_k;                                         //射频衰减系数
    fp32 shoot_delta;                                     //射频计算判别式
    fp32 omega;                                           //热量限制后的射频（发/s）

    if(BTB_RefereeIsValid() == 0u || heat_limit <= SHOOTER_HEAT_RESERVED ||
       BTB_Message.Shoot_Heat_flag == 0u || BTB_Message.cooling_value <= 2.0f)
    {
        Shooter_Control.heat_limited_loader_rpm = 0.0f;
        return;
    }

    omega_min = ((fp32)BTB_Message.cooling_value - 1.5f) / 10.0f;
    omega_min = ShooterLimit(omega_min, 0.0f, SHOOTER_KEEP_MAX_FREQ - 0.1f);
    omega_time = (heat_limit - SHOOTER_HEAT_RESERVED) / (5.0f * (SHOOTER_KEEP_MAX_FREQ - omega_min));
    shoot_k = (omega_min - SHOOTER_KEEP_MAX_FREQ) / omega_time;
    shoot_delta = 25.0f * (SHOOTER_KEEP_MAX_FREQ - omega_min) * (SHOOTER_KEEP_MAX_FREQ - omega_min) + 5.0f * shoot_k * heat;

    if(shoot_delta < 0.0f)
    {
        omega = omega_min;
    }
    else
    {
        omega = omega_min + sqrtf(shoot_delta) / 5.0f;
    }

    Shooter_Control.heat_limited_loader_rpm = ShooterLimit(omega * SHOOTER_LOADER_RPM_PER_HZ,
                                                        0.0f, SHOOTER_LOADER_RPM);
}

void Shooter_Init(void)
{
    ShooterInit(&Shooter_Control);
    memset(&shooter_state, 0, sizeof(shooter_state));
    shooter_state.sequence = Main_Control.single_shot_seq;
    Shooter_Control.fault = Shooter_Control.loader_busy = Shooter_Control.fric_ready = 0u;
    heat_correct_up_cnt = 0u;
}

static void shooter_cancel_motion(uint32_t sequence)
{
    shooter_state.sequence = sequence;
    shooter_state.pending = shooter_state.one_active = 0u;
    shooter_state.one_fric_ready_seen = 0u;
    shooter_state.one_ticks = shooter_state.jam_ticks = shooter_state.reverse_ticks = 0u;
    shooter_state.heat_session_active = 0u;
    shooter_state.heat_progress = 0;
    Shooter_Control.loader_busy = 0u;
    PID_clear(&Shooter_Control.loader_pid);
}

void Shooter_Step(void)
{
    motor_measure_t loader, right, left;
    Main_Control_t control;
    taskENTER_CRITICAL();
    loader = *Shooter_Control.loader_motor;
    right = *Shooter_Control.right_fric_motor;
    left = *Shooter_Control.left_fric_motor;
    control = Main_Control;
    taskEXIT_CRITICAL();

    uint8_t online = (uint8_t)(loader.init_flag == 0u && right.init_flag == 0u && left.init_flag == 0u);
    if (online == 0u && control.Control_type == Control_Mode && control.Shoot_mode != Shoot_Stop) {
        Shooter_Control.fault = 3u;
    }
    uint8_t enabled = (uint8_t)(control.Control_type == Control_Mode && MainControl_IsOnline() &&
                               online && control.Shoot_mode != Shoot_Stop && Shooter_Control.fault != 3u);
    if (BTB_RefereeIsValid() && BTB_Message.HP_state == 0u) enabled = 0u;
    shooter_heat_update(loader.total_ecd, online);
    shooter_fric_speed_update();
    shooter_keep_heat_limit_update();
    uint8_t heat_can_fire = shooter_heat_can_fire();
    uint8_t auto_permitted = (uint8_t)(control.Gimbal_mode != Gimbal_AI ||
                                      BTB_Message.AI_Fire_Control == 0u || Gimbal_AutoFireReady());
    fp32 fric_target = enabled ? Shooter_Control.fric_target_rpm : 0;
    fp32 loader_target = 0;
    uint8_t speed_ready = (uint8_t)(
        right.speed_rpm <= -(int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm) &&
        left.speed_rpm >= (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm));
    /* Original single-shot detector uses instantaneous speed magnitudes.
     * The signed, sustained-ready interlock above remains for continuous fire. */
    uint8_t one_fric_ready = (uint8_t)(
        abs(right.speed_rpm) >= (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm) &&
        abs(left.speed_rpm) >= (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm));
    if (enabled && speed_ready) {
        if (shooter_state.ready_ticks < SHOOTER_FRIC_READY_TICKS) shooter_state.ready_ticks++;
    } else shooter_state.ready_ticks = 0;
    Shooter_Control.fric_ready = shooter_state.ready_ticks >= SHOOTER_FRIC_READY_TICKS;

    if (!enabled) {
        shooter_cancel_motion(control.single_shot_seq);
        shooter_state.ready_ticks = shooter_state.jam_retries = 0u;
        /* Require an explicit stop after motor feedback loss. */
        if (control.Shoot_mode == Shoot_Stop || control.Control_type == Security_Mode) Shooter_Control.fault = 0u;
        PID_clear(&Shooter_Control.right_fric_pid);
        PID_clear(&Shooter_Control.left_fric_pid);
    } else if (!heat_can_fire || !auto_permitted) {
        shooter_cancel_motion(control.single_shot_seq);
    } else if (Shooter_Control.fault == 0u) {
        if (control.single_shot_seq != shooter_state.sequence) {
            shooter_state.sequence = control.single_shot_seq;
            shooter_state.pending = 1u;
        }
        if (control.Shoot_mode == Shoot_Fric_On && !shooter_state.one_active && !shooter_state.pending) {
            shooter_state.reverse_ticks = shooter_state.jam_ticks = 0u;
            shooter_state.jam_retries = 0u;
        }
        if (control.Shoot_mode == Shoot_Keep) {
            shooter_state.pending = shooter_state.one_active = 0u;
        } else if (shooter_state.pending && !shooter_state.one_active) {
            shooter_state.pending = 0u;
            shooter_state.one_active = 1u;
            shooter_state.one_heat_counted = 0u;
            shooter_state.one_fric_ready_seen = one_fric_ready;
            shooter_state.one_ticks = 0u;
        }
        if (shooter_state.one_active) {
            /* As in the reference: run at fixed RPM, observe ready -> not ready,
             * and count the entire execution time, including jam reversal. */
            if (one_fric_ready) shooter_state.one_fric_ready_seen = 1u;
            shooter_state.one_ticks++;
            uint8_t shot_detected = (uint8_t)(shooter_state.one_fric_ready_seen &&
                shooter_state.one_ticks >= SHOOTER_ONE_MIN_TICKS && !one_fric_ready);
            if (shot_detected || shooter_state.one_ticks >= SHOOTER_ONE_TIMEOUT_TICKS) {
                if (shot_detected && !shooter_state.one_heat_counted) {
                    Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
                    shooter_fric_speed_record_shot();
                }
                shooter_state.heat_session_active = 0u;
                shooter_state.heat_progress = 0;
                shooter_state.one_active = shooter_state.one_fric_ready_seen = 0u;
                shooter_state.reverse_ticks = shooter_state.jam_ticks = shooter_state.one_ticks = 0u;
                shooter_state.jam_retries = 0u;
                PID_clear(&Shooter_Control.loader_pid);
            }
        }
        if (shooter_state.reverse_ticks > 0u) {
            loader_target = SHOOTER_REVERSE_RPM * SHOOTER_LOADER_DIRECTION;
            shooter_state.reverse_ticks--;
        } else if (shooter_state.one_active) {
            loader_target = SHOOTER_LOADER_ONE_RPM * SHOOTER_LOADER_DIRECTION;
        } else if (control.Shoot_mode == Shoot_Keep && Shooter_Control.fric_ready) {
            loader_target = Shooter_Control.heat_limited_loader_rpm * SHOOTER_LOADER_DIRECTION;
        }
        if (fabsf(loader_target) > 500 && abs(loader.speed_rpm) < SHOOTER_JAM_SPEED_RPM &&
            shooter_state.reverse_ticks == 0u) {
            if (++shooter_state.jam_ticks > 25u) {
                shooter_state.jam_ticks = 0u;
                if (shooter_state.jam_retries >= SHOOTER_MAX_JAM_RETRIES) {
                    Shooter_Control.fault = 2u;
                    shooter_cancel_motion(control.single_shot_seq);
                    loader_target = 0;
                } else {
                    shooter_state.jam_retries++;
                    shooter_state.reverse_ticks = 60u;
                    loader_target = SHOOTER_REVERSE_RPM * SHOOTER_LOADER_DIRECTION;
                }
            }
        } else shooter_state.jam_ticks = 0u;
    }
    Shooter_Control.loader_busy = shooter_state.one_active || shooter_state.pending || shooter_state.reverse_ticks > 0u;
    Shooter_Control.right_current = enabled ? PID_calc(&Shooter_Control.right_fric_pid, right.speed_rpm, -fric_target) : 0;
    Shooter_Control.left_current = enabled ? PID_calc(&Shooter_Control.left_fric_pid, left.speed_rpm, fric_target) : 0;
    Shooter_Control.loader_current = enabled && heat_can_fire && auto_permitted && Shooter_Control.fault == 0u ?
        PID_calc(&Shooter_Control.loader_pid, loader.speed_rpm, loader_target) : 0;
    Shooter_Control.loader_current = ShooterLimit(Shooter_Control.loader_current, -10000, 10000);
    BTB_Message.fric_state = fric_target > 0;
    BTB_Message.Fire_Control = loader_target * SHOOTER_LOADER_DIRECTION > 0;
    CAN_cmd_loader(&hfdcan1, (int16_t)Shooter_Control.loader_current);
    CAN_cmd_friction(&hfdcan2, (int16_t)Shooter_Control.right_current, (int16_t)Shooter_Control.left_current);
}

void Shooter_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(2UL);
    TickType_t last_wake = xTaskGetTickCount();
    (void)argument;
    Shooter_Init();
    for (;;) {
        Shooter_Step();
        vTaskDelayUntil(&last_wake, period);
    }
}
