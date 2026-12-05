//
// Created by user on 2026/11/28.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_LONGMENJIA_CTRL_H
#define HORIZON_CONTROL_FRAMEWORK_LONGMENJIA_CTRL_H

#include <stdbool.h>
#include <stdint.h>
#include "Classic_Control.h"
#include "DJI_Motor.h"
#include "Gantry_Convert.h"

// 右手系：正前 X+、正左 Y+、正上 Z+。时间积分只在固定周期任务执行。
#define GANTRY_CONTROL_PERIOD_MS       1U
#define GANTRY_CONTROL_DT              ((float)GANTRY_CONTROL_PERIOD_MS / 1000.0f)

// 机械参数（导程、总减速比、行程、最大速度、Z 固定距离）为待标定值，
// 直接内联在 Longmenjia_Ctrl.c 的 gantry_config、速度换算与固定距离处。

// TODO: 按安装方向标定，只允许 +1 / -1；同轴目标相同，方向作用于反馈和电流。
#define GANTRY_X_MOTOR1_DIR            1
#define GANTRY_X_MOTOR2_DIR            1
#define GANTRY_Y_MOTOR_DIR             1
#define GANTRY_Z_MOTOR1_DIR            1
#define GANTRY_Z_MOTOR2_DIR            1

// 其余调参入口：Longmenjia_Ctrl.c 的配置表/PID 初始化；CAN 接线见 Robot_Config.c。

typedef enum {
    GANTRY_AXIS_X = 0, // 前后平移轴
    GANTRY_AXIS_Y,     // 左右平移轴
    GANTRY_AXIS_Z,     // 上下升降轴
    GANTRY_AXIS_COUNT  // 轴数量，用于数组长度和循环上界
} Gantry_Axis_e;

typedef struct {
    DJI_MOTOR_DATA_Typedef data; // 公共 DJI 驱动反馈，由 CAN 接收回调更新
    int32_t boot_encoder;       // 首个真实反馈的连续编码器计数，上电原点依据
    volatile bool received;    // 是否收到过有效首帧，排除启动期假在线
} Gantry_Motor_Feedback_t;

typedef struct __attribute__((aligned(4))) {
    Gantry_Motor_Feedback_t x[2]; // X 轴两台 M2006 的原始反馈
    Gantry_Motor_Feedback_t y;    // Y 轴一台 M2006 的原始反馈
    Gantry_Motor_Feedback_t z[2]; // Z 轴两台 M3508 的原始反馈
} Gantry_Motor_Group_t;

typedef struct {
    float lead_m_per_rev;  // 丝杠导程，单位 m/圈
    float reduction_ratio; // 电机转子转数 / 丝杠转数，含全部减速传动
    float min_m;           // 相对软件原点的最小目标坐标，单位 m
    float max_m;           // 相对软件原点的最大目标坐标，单位 m
    float max_current;     // 每台电机的电流指令幅值上限，DJI 协议原始值
    int8_t direction[2];   // 各电机方向，只允许 +1/-1；Y 轴只使用第一个
    uint8_t motor_count;   // 本轴实际电机数量，X/Z 为 2，Y 为 1
} Gantry_Axis_Config_t;

typedef struct {
    PID_t Position_P;         // 位置环状态：编码器计数 -> 电机目标 RPM
    PID_t Speed_S;            // 速度环状态：RPM -> 电流指令原始值
    int32_t origin_encoder;   // 本电机的软件原点，可在回零后重新记录
    int32_t feedback_encoder; // 临界区快照：原始连续编码器计数
    int32_t boot_encoder;     // 临界区快照：首帧连续编码器计数
    int64_t encoder;          // 相对软件原点、按物理轴正向归一化的位置计数
    int32_t speed_rpm;        // 临界区快照：按物理轴正向归一化的转子 RPM
    int16_t current;          // 本周期最终电流指令，已限幅并转换为电机方向
    bool online;              // 已收到首帧且反馈在线、未超时
} Gantry_Motor_Ctrl_t;

typedef struct {
    Gantry_Motor_Ctrl_t motor[2]; // 本轴各电机的反馈快照与控制状态
    float distance_m;            // 相对上电/最近一次软件回零原点的累计目标，m
    float speed_mps;             // 本周期遥控速度指令，m/s；停机时为 0
    int32_t encoder_target;      // 同轴电机共用的相对原点绝对目标计数
    bool online;                 // 本轴所有电机均在线，任一掉线则整轴停止
    bool origin_valid;           // 本轴已统一建立各电机的软件原点
    bool reset_pending;          // 等待整轴有效反馈后统一重取原点
} Gantry_Axis_Ctrl_t;

typedef struct {
    int16_t x[2]; // X 轴两台电机的 CAN 电流指令
    int16_t y;    // Y 轴电机的 CAN 电流指令
    int16_t z[2]; // Z 轴两台电机的 CAN 电流指令
} Gantry_Current_t;

typedef struct {
    Gantry_Axis_Ctrl_t axis[GANTRY_AXIS_COUNT]; // X/Y/Z 三轴运行状态
    int16_t ch_x;          // DBUS CH1 快照，正常范围 -660~660
    int16_t ch_y;          // DBUS CH0 快照，正常范围 -660~660
    bool enabled;          // 遥控有效且系统允许运行
    bool initialized;      // PID 与控制状态已完成初始化
    bool z_fixed_pending;  // 等待首次使能/回零后应用 Z 固定距离
} Gantry_Ctrl_Block_t;

uint8_t Gantry_Control_Init(void);
Gantry_Current_t Gantry_Control_Task(const Gantry_Motor_Group_t *g_motor);
const Gantry_Ctrl_Block_t *Gantry_Control_Get_State(void);
void Gantry_Motor_Resolve(void *instance, uint8_t *rx_data);

// 与控制任务在同一任务上下文调用；目标是相对原点的绝对位置，接口也会限制行程。
void gantry_set_x_target(int32_t encoder);
void gantry_set_y_target(int32_t encoder);
void gantry_set_z_target(int32_t encoder);
// 回零动作由外部完成；本接口只重置软件原点。离线轴等真实反馈恢复后再取原点。
void gantry_reset_distance(void);

#endif //HORIZON_CONTROL_FRAMEWORK_LONGMENJIA_CTRL_H
