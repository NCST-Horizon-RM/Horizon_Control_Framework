//
// Created by user on 2026/10/16.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_SHOOT_CTRL_H
#define HORIZON_CONTROL_FRAMEWORK_SHOOT_CTRL_H

#include <stdint.h>
#include "Robot_Config.h"
#include "Classic_Control.h"
#include "Referee.h"

typedef struct {
    float base;              // 动态基准线
    float last_val;          // 记录上一次的转速，用于算斜率
    float max_drop_in_round; // 记录单次触发过程中的最大跌落深度
    bool  armed;             // 触发状态
    uint32_t cnt;            // 计弹总数
    uint32_t last_cnt;
    float t_out_timer;       // 超时倒计时（秒）
    float cool_down_timer;   // 冷却倒计时（秒）
    bool  init;              // 初始化标志
} ShootDet_t;

typedef enum {
    FEEDER_STOP = 0,
    FEEDER_SINGLE,
    FEEDER_BURST
} FeederMode_e;

typedef struct {
    FeederMode_e mode;
    int32_t target_pos_cnt;      // 目标弹槽索引 (绝对位置)
    uint8_t last_trigger_state;  // 记录上一次触发状态 (用于单发边缘检测)
    float   target_freq;         //目标弹频
} Feeder_t;

typedef struct {
    float motor_ratio;//电机减速比
    float feed_ratio;//齿轮减速比
    float slot_num;//弹槽数
    bool use_smoothing ;//是否平滑模式的标志位
    float Counts_Shoot;//电机减速比*齿轮减速比/弹槽数
    float First_Lfire_speed;
    float First_Rfire_speed;
    float First_Ufire_speed;
    float Second_Lfire_speed;
    float Second_Rfire_speed;
    float Second_Ufire_speed;
    int8_t dir_sign ;

    PID_t Bmotor_P;
    PID_t Bmotor_S;
    PID_t First_Lfire_S;
    PID_t First_Rfire_S;
    PID_t First_Ufire_S;
    PID_t Second_Lfire_S;
    PID_t Second_Rfire_S;
    PID_t Second_Ufire_S;

    ShootDet_t Det_Count;
    Feeder_t Feeder_Count;
} Shoot_Ctrl_Block_t;

//射击检测初始参数
#define BASE_DT          0.005f   // 200Hz 对应的基准 dt (5ms)
#define K_UP_BASE        0.673f   // 200Hz 对应的上升系数
#define K_DN_BASE        0.142f   // 200Hz 对应的下降系数
#define TH_FIRE          200.0f   // 触发阈值
#define TH_FIRE_MAX      1200.0f  // 最大触发阈值
#define TH_RST_SAFE      100.0f   // 复位阈值
#define RELATIVE_RECOVER 0.25f    // 回升比例
// 转换为时域物理量
#define MIN_SLOPE_PER_SEC (80.0f / BASE_DT)      // 最小斜率
#define TIMEOUT_DURATION  (14.0f * BASE_DT)      // 超时时间
#define COOLDOWN_DURATION (2.0f * BASE_DT)       // 冷却时间

// 拨盘电流指令交给 Motor_Task；摩擦轮仍在本模块通过 FDCAN1/2 发送。
typedef struct {
    float feed_current;
} Shoot_Control_Output_t;

uint8_t Shoot_Control_Init(void);
void Shoot_Control_Task(const Shoot_Motor_Group_t *g_motor, float dt,
                        Shoot_Control_Output_t *output);
bool Update_Shoot_Det_Dynamic(float speed1, float speed2, float dt, ShootDet_t *det);
float Heat_Freq_Ctrl(float kp, float heat_max,float heat_now,float cool, bool is_shot, float dt, float max_freq, float remain_heat);

#endif //HORIZON_CONTROL_FRAMEWORK_SHOOT_CTRL_H
