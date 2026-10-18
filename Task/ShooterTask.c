#include "ShooterTask.h"
#include "MainControlTask.h"
#include "math.h"
#include <stdint.h>
#include <stdlib.h>
#include "app_PC.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

Shooter_Control_t Shooter_Control; //发射机构控制数据

static const fp32 Fire_PID[5] = {15.0f, 0.0f, 20.0f, 16000.0f, 2000.0f};     //摩擦轮    Kp、Ki、Kd、输出限幅、积分限幅
static const fp32 Loader_PID[5] = {15.0f, 0.0f, 20.0f, 16000.0f, 2000.0f};   //拨弹盘  Kp、Ki、Kd、输出限幅、积分限幅

static uint8_t loader_one_active;                                //单发执行标志
static uint8_t shoot_keep;                                       //单发持续拨弹标志
static uint8_t fric_ready_seen;                                  //本次单发中摩擦轮曾达速
static uint16_t one_shoot_ticks;                                 //单发执行次数（每次 2 ms）
static uint16_t reverse_keep;                                    //反转剩余次数（每次 2 ms）
static uint8_t heat_status;                                      //热量检测状态：0 检测，1 记弹，2 停止
static uint8_t heat_up_flag;                                     //当前摩擦轮转速上升标志
static uint8_t heat_last_up_flag;                                //上次摩擦轮转速上升标志
static uint16_t heat_last_speed = (uint16_t)SHOOTER_FRIC_RPM;    //上次摩擦轮平均转速（rpm）
static uint16_t heat_total_speed = (uint16_t)SHOOTER_FRIC_RPM;   //当前摩擦轮平均转速（rpm）
static uint16_t heat_speed_min;                                  //转速下降段最低值（rpm）
static uint16_t heat_speed_max;                                  //转速上升段最高值（rpm）
static uint8_t heat_speed_valid;                                 //转速检测已初始化
static uint16_t heat_correct_up_cnt;                             //估算热量偏高的连续次数
static uint16_t heat_correct_down_cnt;                           //估算热量偏低的连续次数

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

static void shooter_heat_update(void) //估算射击热量，计入冷却并校正
{
    fp32 avg_speed = ((fp32)abs(Shooter_Control.left_fric_motor->speed_rpm) + (fp32)abs(Shooter_Control.right_fric_motor->speed_rpm)) * 0.5f;

    switch(heat_status)
    {
        case 0u:
            if(avg_speed > Shooter_Control.fric_target_rpm - 500.0f)
            {
                heat_last_up_flag = heat_up_flag;
                heat_last_speed = heat_total_speed;
                heat_total_speed = (uint16_t)avg_speed;

                if(heat_total_speed > heat_last_speed)
                {
                    heat_speed_max = heat_total_speed;
                    heat_up_flag = 1u;
                }
                if(heat_total_speed < heat_last_speed)
                {
                    heat_speed_min = heat_total_speed;
                    heat_up_flag = 0u;
                }
                if(heat_speed_valid == 0u)
                {
                    heat_speed_valid = 1u;
                    heat_speed_min = heat_total_speed;
                    heat_speed_max = heat_total_speed;
                    break;
                }
                if(heat_up_flag != 0u && heat_last_up_flag == 0u && Shooter_Control.fric_target_rpm - (fp32)heat_speed_min > SHOOTER_HEAT_DROP_RPM)
                {
                    heat_status = 1u;
                }
            }
            else if(Main_Control.Shoot_mode == Shoot_Stop)
            {
                heat_status = 2u;
            }
        break;

        case 1u:
            Shooter_Control.heat += SHOOTER_HEAT_PER_BULLET;
            shooter_fric_speed_record_shot();
            heat_status = 0u;
        break;

        case 2u:

        default:
            if(Main_Control.Shoot_mode != Shoot_Stop)
            {
                heat_status = 0u;
            }
        break;
    }

    if(Shooter_Control.heat > 0.0f)
    {
        Shooter_Control.heat -= (fp32)BTB_Message.cooling_value / 500.0f;
    }

    if(Shooter_Control.heat < 0.0f)
    {
        Shooter_Control.heat = 0.0f;
    }

    if(Shooter_Control.heat - (fp32)BTB_Message.calories >= 5.0f)
    {
        heat_correct_up_cnt++;
    }
    else
    {
        heat_correct_up_cnt = 0u;
    }

    if(heat_correct_up_cnt >= 250u)
    {
        heat_correct_up_cnt = 0u;
        Shooter_Control.heat = ShooterLimit(Shooter_Control.heat - 5.0f, 0.0f, 1000.0f);
    }

    if(Shooter_Control.heat - (fp32)BTB_Message.calories <= -5.0f)
    {
        heat_correct_down_cnt++;
    }
    else
    {
        heat_correct_down_cnt = 0u;
    }
    if(heat_correct_down_cnt >= 250u)
    {
        heat_correct_down_cnt = 0u;
        Shooter_Control.heat += 5.0f;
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

void Shooter_Task(void *argument)
{
    const TickType_t delay_2ms = pdMS_TO_TICKS(2UL);
    TickType_t last_wake = xTaskGetTickCount();
    uint16_t jam_cnt = 0; //连续堵转次数（每次 2 ms）
    (void)argument;

    ShooterInit(&Shooter_Control);

    for(;;)
    {
        fp32 fric_target = 0.0f;     //本轮摩擦轮目标转速（rpm）
        fp32 loader_target = 0.0f;   //本轮拨弹盘目标转速（rpm）
        uint8_t fire_active = 0u;    //本轮正在拨弹
        uint8_t heat_can_fire;       //热量是否允许发射
        uint8_t fric_ready;          //两侧摩擦轮是否均已达速

        shooter_fric_speed_update();
        fric_ready = (uint8_t)(
            abs(Shooter_Control.right_fric_motor->speed_rpm) >=
                (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm) &&
            abs(Shooter_Control.left_fric_motor->speed_rpm) >=
                (int16_t)(SHOOTER_DROP_DETECT_GAIN * Shooter_Control.fric_target_rpm));
        shooter_heat_update();
        shooter_keep_heat_limit_update();
        heat_can_fire = shooter_heat_can_fire();

        if(Main_Control.Control_type == Control_Mode)
        {
            if(Main_Control.Shoot_mode != Shoot_Stop)
            {
                fric_target = Shooter_Control.fric_target_rpm;
            }

            if(Main_Control.Shoot_mode == Shoot_Keep && heat_can_fire != 0u)
            {
                loader_target = Shooter_Control.heat_limited_loader_rpm;
                loader_one_active = 0u;
                shoot_keep = 0u;
                fire_active = (uint8_t)(loader_target > 0.0f);
            }
            else if(Main_Control.Shoot_mode == Shoot_One && heat_can_fire != 0u)
            {
                if(loader_one_active == 0u)
                {
                    loader_one_active = 1u;
                    shoot_keep = 1;
                    fric_ready_seen = fric_ready;
                    one_shoot_ticks = 0u;
                }
                loader_target = SHOOTER_LOADER_ONE_RPM;
                fire_active = 1u;
            }
            else if(shoot_keep != 0u && heat_can_fire != 0u)
            {
                loader_target = SHOOTER_LOADER_ONE_RPM;
                fire_active = 1u;
            }
            else if(heat_can_fire == 0u)
            {
                loader_one_active = 0u;
                shoot_keep = 0u;
                fric_ready_seen = 0u;
                one_shoot_ticks = 0u;
            }
        }

        if(fire_active != 0u && Shooter_Control.loader_motor->speed_rpm > -(int16_t)SHOOTER_JAM_SPEED_RPM && Shooter_Control.loader_motor->speed_rpm < (int16_t)SHOOTER_JAM_SPEED_RPM)
        {
            jam_cnt++;
        }
        else
        {
            jam_cnt = 0;
        }

        if(jam_cnt > 25u)
        {
            reverse_keep = 60u;
            jam_cnt = 0;
        }
        if(reverse_keep > 0u)
        {
            loader_target = SHOOTER_REVERSE_RPM;
            reverse_keep--;
        }

        Shooter_Control.right_current = PID_calc(&Shooter_Control.right_fric_pid,
                                                 (fp32)Shooter_Control.right_fric_motor->speed_rpm,
                                                 -fric_target);
        Shooter_Control.left_current = PID_calc(&Shooter_Control.left_fric_pid,
                                                (fp32)Shooter_Control.left_fric_motor->speed_rpm,
                                                fric_target);
        Shooter_Control.loader_current = PID_calc(&Shooter_Control.loader_pid,
                                                  (fp32)Shooter_Control.loader_motor->speed_rpm,
                                                  loader_target);

        if(Main_Control.Control_type == Security_Mode)
        {
            PID_clear(&Shooter_Control.right_fric_pid);
            PID_clear(&Shooter_Control.left_fric_pid);
            PID_clear(&Shooter_Control.loader_pid);
            loader_one_active = 0u;
            shoot_keep = 0u;
            fric_ready_seen = 0u;
            one_shoot_ticks = 0u;
            reverse_keep = 0u;
            Shooter_Control.right_current = 0.0f;
            Shooter_Control.left_current = 0.0f;
            Shooter_Control.loader_current = 0.0f;
        }

        if(Main_Control.Shoot_mode == Shoot_Stop)
        {
            shoot_keep = 0;
            loader_one_active = 0u;
            fric_ready_seen = 0u;
            one_shoot_ticks = 0u;
            reverse_keep = 0u;
        }

        if(shoot_keep != 0u)
        {
            if(one_shoot_ticks < SHOOTER_ONE_TIMEOUT_TICKS)
            {
                one_shoot_ticks++;
            }
            if(fric_ready != 0u)
            {
                fric_ready_seen = 1u;
            }

            if((fric_ready_seen != 0u &&
                 one_shoot_ticks >= SHOOTER_ONE_MIN_TICKS &&
                 fric_ready == 0u) ||
                one_shoot_ticks >= SHOOTER_ONE_TIMEOUT_TICKS)
            {
                shoot_keep = 0;
                loader_one_active = 0u;
                fric_ready_seen = 0u;
                one_shoot_ticks = 0u;
            }
        }

        BTB_Message.fric_state = (fric_target > 0.0f);
        BTB_Message.Fire_Control = (loader_target > 0.0f);

        CAN_cmd_loader(&hfdcan1, (int16_t)Shooter_Control.loader_current);
        CAN_cmd_friction(&hfdcan2,(int16_t)Shooter_Control.right_current,(int16_t)Shooter_Control.left_current);

        vTaskDelayUntil(&last_wake, delay_2ms);
    }
}
