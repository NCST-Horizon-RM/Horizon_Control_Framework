//
// Created by user on 2026/11/28.
//

#include "Longmenjia_Ctrl.h"
#include "All_define.h"
#include "Horizon_MATH.h"
#include "Robot_Config.h"
#include "System_State.h"
#include <string.h>

_Static_assert((GANTRY_X_MOTOR1_DIR == 1 || GANTRY_X_MOTOR1_DIR == -1) &&
               (GANTRY_X_MOTOR2_DIR == 1 || GANTRY_X_MOTOR2_DIR == -1) &&
               (GANTRY_Y_MOTOR_DIR == 1 || GANTRY_Y_MOTOR_DIR == -1) &&
               (GANTRY_Z_MOTOR1_DIR == 1 || GANTRY_Z_MOTOR1_DIR == -1) &&
               (GANTRY_Z_MOTOR2_DIR == 1 || GANTRY_Z_MOTOR2_DIR == -1),
               "Gantry motor direction must be +1 or -1");

static Gantry_Ctrl_Block_t gantry_ctrl;
// TODO: 机械参数与电流上限仍需实机标定；导程单位 m/圈，总减速比为电机转子到丝杠
// （含内置减速器），目标范围单位 m，电流使用 DJI 原始值。
static const Gantry_Axis_Config_t gantry_config[GANTRY_AXIS_COUNT] = {
    [GANTRY_AXIS_X] = {
        .lead_m_per_rev = 0.008f,
        .reduction_ratio = 36.0f,
        .min_m = 0.0f, .max_m = 0.50f,
        .max_current = 3000.0f,
        .direction = {GANTRY_X_MOTOR1_DIR, GANTRY_X_MOTOR2_DIR}, .motor_count = 2U
    },
    [GANTRY_AXIS_Y] = {
        .lead_m_per_rev = 0.008f,
        .reduction_ratio = 36.0f,
        .min_m = 0.0f, .max_m = 0.50f,
        .max_current = 3000.0f,
        .direction = {GANTRY_Y_MOTOR_DIR, 1}, .motor_count = 1U
    },
    [GANTRY_AXIS_Z] = {
        .lead_m_per_rev = 0.008f,
        .reduction_ratio = 19.0f,
        .min_m = 0.0f, .max_m = 0.30f,
        .max_current = 5000.0f,
        .direction = {GANTRY_Z_MOTOR1_DIR, GANTRY_Z_MOTOR2_DIR}, .motor_count = 2U
    }
};

static void Gantry_Clear_Axis(Gantry_Axis_e axis);
static void Gantry_Set_Distance(Gantry_Axis_e axis, float distance_m);
static void Gantry_Set_Encoder_Target(Gantry_Axis_e axis, int32_t encoder);
static void Gantry_Snapshot_Axis(Gantry_Axis_e axis, const Gantry_Motor_Feedback_t *feedback, uint32_t now);
static void Gantry_Update_Feedback(Gantry_Axis_e axis);
static void Gantry_Control_Axis(Gantry_Axis_e axis);
static float Gantry_Channel_Speed(int16_t channel, int8_t direction);

const Gantry_Ctrl_Block_t *Gantry_Control_Get_State(void)
{
    return &gantry_ctrl;
}

/**
 * @brief 复用现有 DJI 反馈解析，仅新增首帧记录；距离积分与 PID 在任务中执行
 */
void Gantry_Motor_Resolve(void *instance, uint8_t *rx_data)
{
    if (instance == NULL || rx_data == NULL) return;
    Gantry_Motor_Feedback_t *feedback = instance;
    const uint16_t encoder = ((uint16_t)rx_data[0] << 8) | rx_data[1];
    if (encoder >= ENCODER_CNT_PER_REV) return;

    // 避免公共解析器用零初值判断首帧跨圈，原点取首个真实反馈。
    if (!feedback->received) feedback->data.Angle_now = (int16_t)encoder;
    DJI_Motor_Resolve(&feedback->data, rx_data);
    if (!feedback->received) {
        feedback->boot_encoder = feedback->data.Angle_Infinite;
        feedback->received = true;
    }
}

/**
 * @brief 龙门架控制初始化，不清除 CAN 中断已经接收的电机反馈
 * @return uint8_t 初始化状态，与云台接口相同，1 表示完成
 */
uint8_t Gantry_Control_Init(void)
{
    memset(&gantry_ctrl, 0, sizeof(gantry_ctrl));
    // TODO: 各轴当前使用同一组初始增益 {Kp, Ki, Kd}，仅供低电流调试。
    float position_pid[3] = {0.02f, 0.0f, 0.0f};
    float speed_pid[3] = {5.0f, 0.0f, 0.0f};
    for (uint8_t axis = 0; axis < GANTRY_AXIS_COUNT; ++axis) {
        const Gantry_Axis_Config_t *config = &gantry_config[axis];
        for (uint8_t motor = 0; motor < config->motor_count; ++motor) {
            Gantry_Motor_Ctrl_t *ctrl = &gantry_ctrl.axis[axis].motor[motor];
            // 位置环：最大输出 2000 RPM，积分上限 200 RPM，变速积分 A/B 为计数。
            PID_Init(&ctrl->Position_P, 2000.0f, 200.0f,
                     position_pid, 10000.0f, 1000.0f,
                     0, 0, 0, Integral_Limit | ChangingIntegrationRate | ErrorHandle);
            // 速度环：输出受本轴电流上限约束，积分上限 1000，A/B 单位 RPM。
            PID_Init(&ctrl->Speed_S, config->max_current, 1000.0f,
                     speed_pid, 2000.0f, 200.0f,
                     0, 0, 0, Integral_Limit | ChangingIntegrationRate | ErrorHandle);
        }
    }
    gantry_ctrl.z_fixed_pending = true;
    gantry_ctrl.initialized = true;
    return 1;
}

/**
 * @brief 以实际单位限制行程，目标始终由累计距离换算，电机方向不参与换算
 */
static void Gantry_Set_Distance(Gantry_Axis_e axis, float distance_m)
{
    const Gantry_Axis_Config_t *config = &gantry_config[axis];
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    ctrl->distance_m = MATH_Limit_float(distance_m, config->min_m, config->max_m);
    ctrl->encoder_target = gantry_m_to_encoder(ctrl->distance_m, config->lead_m_per_rev,
                                              config->reduction_ratio);
}

void gantry_set_x_target(int32_t encoder)
{
    Gantry_Set_Encoder_Target(GANTRY_AXIS_X, encoder);
}

void gantry_set_y_target(int32_t encoder)
{
    Gantry_Set_Encoder_Target(GANTRY_AXIS_Y, encoder);
}

void gantry_set_z_target(int32_t encoder)
{
    Gantry_Set_Encoder_Target(GANTRY_AXIS_Z, encoder);
    gantry_ctrl.z_fixed_pending = false; // 显式接口可用于固定位置标定，不接遥控通道
}

// 编码器接口保留调用者的整数目标，避免先转 float 米再转回时丢失低位计数。
static void Gantry_Set_Encoder_Target(Gantry_Axis_e axis, int32_t encoder)
{
    const Gantry_Axis_Config_t *config = &gantry_config[axis];
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    const int32_t min_encoder = gantry_m_to_encoder(config->min_m, config->lead_m_per_rev, config->reduction_ratio);
    const int32_t max_encoder = gantry_m_to_encoder(config->max_m, config->lead_m_per_rev, config->reduction_ratio);
    if (encoder < min_encoder) encoder = min_encoder;
    if (encoder > max_encoder) encoder = max_encoder;
    ctrl->encoder_target = encoder;
    ctrl->distance_m = MATH_Limit_float(gantry_encoder_to_m(encoder, config->lead_m_per_rev, config->reduction_ratio),
                                       config->min_m, config->max_m);
}

/**
 * @brief 软件回零；不执行寻零运动，同轴反馈有效时统一重取各电机原点
 * @note 只在本控制任务中、机械已处于期望原点时调用。
 */
void gantry_reset_distance(void)
{
    for (uint8_t axis = 0; axis < GANTRY_AXIS_COUNT; ++axis) {
        Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
        ctrl->distance_m = 0.0f;
        ctrl->encoder_target = 0;
        ctrl->reset_pending = true;
        Gantry_Clear_Axis((Gantry_Axis_e)axis);
    }
    gantry_ctrl.z_fixed_pending = true;
}

static void Gantry_Clear_Axis(Gantry_Axis_e axis)
{
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    ctrl->speed_mps = 0.0f;
    for (uint8_t motor = 0; motor < gantry_config[axis].motor_count; ++motor) {
        PID_Clear(&ctrl->motor[motor].Position_P);
        PID_Clear(&ctrl->motor[motor].Speed_S);
        ctrl->motor[motor].current = 0;
    }
}

// 调用方在短临界区内完成快照，浮点积分与 PID 在恢复中断后运行。
static void Gantry_Snapshot_Axis(Gantry_Axis_e axis, const Gantry_Motor_Feedback_t *feedback, uint32_t now)
{
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    const Gantry_Axis_Config_t *config = &gantry_config[axis];
    ctrl->online = true;
    for (uint8_t motor = 0; motor < config->motor_count; ++motor) {
        Gantry_Motor_Ctrl_t *state = &ctrl->motor[motor];
        const Gantry_Motor_Feedback_t *source = &feedback[motor];
        state->feedback_encoder = source->data.Angle_Infinite;
        state->boot_encoder = source->boot_encoder;
        state->speed_rpm = (int32_t)source->data.Speed_now * config->direction[motor];
        state->online = source->received && source->data.offline.is_online &&
            (uint32_t)(now - source->data.offline.last_feed_tick) <= MOTOR_OFFLINE_TIME;
        if (!state->online) ctrl->online = false;
    }
}

static void Gantry_Update_Feedback(Gantry_Axis_e axis)
{
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    const Gantry_Axis_Config_t *config = &gantry_config[axis];
    if (!ctrl->online) return;

    for (uint8_t motor = 0; motor < config->motor_count; ++motor) {
        Gantry_Motor_Ctrl_t *state = &ctrl->motor[motor];
        if (ctrl->reset_pending) {
            state->origin_encoder = state->feedback_encoder;
        } else if (!ctrl->origin_valid) {
            state->origin_encoder = state->boot_encoder;
        }
        state->encoder = ((int64_t)state->feedback_encoder - state->origin_encoder) * config->direction[motor];
    }
    ctrl->origin_valid = true;
    ctrl->reset_pending = false;
}

static float Gantry_Channel_Speed(int16_t channel, int8_t direction)
{
    // 沿用 DBUS 的 -660~660 原始范围，中心死区为 +/-10；满杆 0.005 m/s 待按机构能力标定。
    if (channel >= -10 && channel <= 10) return 0.0f;
    return MATH_Limit_float((float)channel, -660.0f, 660.0f) /
           660.0f * 0.005f * direction;
}

static void Gantry_Control_Axis(Gantry_Axis_e axis)
{
    Gantry_Axis_Ctrl_t *ctrl = &gantry_ctrl.axis[axis];
    const Gantry_Axis_Config_t *config = &gantry_config[axis];
    if (!gantry_ctrl.enabled || !ctrl->online || ctrl->reset_pending) {
        Gantry_Clear_Axis(axis);
        return;
    }
    for (uint8_t motor = 0; motor < config->motor_count; ++motor) {
        Gantry_Motor_Ctrl_t *state = &ctrl->motor[motor];
        PID_Calculate(&state->Position_P, (float)state->encoder, (float)ctrl->encoder_target);
        PID_Calculate(&state->Speed_S, (float)state->speed_rpm, state->Position_P.Output);
        state->current = (int16_t)MATH_Limit_float(state->Speed_S.Output * config->direction[motor],
                                                  -config->max_current, config->max_current);
    }
}

/**
 * @brief 固定 GANTRY_CONTROL_DT 周期计算龙门架电流，由任务层统一 CAN 下发
 * @note 与云台相同：目标 -> 位置 PID -> 速度 PID -> 电流限幅。
 *       失联/锁定只清 PID 和电流，保留位置目标；掉线轴不继续积分。
 */
Gantry_Current_t Gantry_Control_Task(const Gantry_Motor_Group_t *g_motor)
{
    Gantry_Current_t current = {0}; // 返回用电流包，运行状态只保留 motor[].current
    if (!gantry_ctrl.initialized || g_motor == NULL) {
        gantry_ctrl.enabled = false;
        for (uint8_t axis = 0; axis < GANTRY_AXIS_COUNT; ++axis) Gantry_Clear_Axis((Gantry_Axis_e)axis);
        return current;
    }

    const uint32_t irq_state = __get_PRIMASK();
    __disable_irq();
    const uint32_t now = HAL_GetTick();
    Gantry_Snapshot_Axis(GANTRY_AXIS_X, g_motor->x, now);
    Gantry_Snapshot_Axis(GANTRY_AXIS_Y, &g_motor->y, now);
    Gantry_Snapshot_Axis(GANTRY_AXIS_Z, g_motor->z, now);
    gantry_ctrl.ch_x = DBUS.Remote.CH1;
    gantry_ctrl.ch_y = DBUS.Remote.CH0;
    // last_feed_tick != 0 和有效开关值排除离线检测器的上电宽限假在线。
    // 使能沿用现有系统解锁状态，本 App 没有独立的云台使能按键。
    gantry_ctrl.enabled = DBUS.offline.is_online && DBUS.offline.last_feed_tick != 0U &&
        (uint32_t)(now - DBUS.offline.last_feed_tick) <= DBUS_OFFLINE_TIME &&
        DBUS.Remote.S1 >= 1U && DBUS.Remote.S1 <= 3U && DBUS.Remote.S2 >= 1U && DBUS.Remote.S2 <= 3U &&
        sys_state.global_mode == GLOBAL_NORMAL_MATCH;
    __set_PRIMASK(irq_state);

    for (uint8_t axis = 0; axis < GANTRY_AXIS_COUNT; ++axis) Gantry_Update_Feedback((Gantry_Axis_e)axis);
    if (gantry_ctrl.enabled) {
        if (gantry_ctrl.axis[GANTRY_AXIS_X].online) {
            gantry_ctrl.axis[GANTRY_AXIS_X].speed_mps = Gantry_Channel_Speed(gantry_ctrl.ch_x, 1);
            if (gantry_ctrl.axis[GANTRY_AXIS_X].speed_mps != 0.0f) {
                Gantry_Set_Distance(GANTRY_AXIS_X, gantry_ctrl.axis[GANTRY_AXIS_X].distance_m +
                                   gantry_ctrl.axis[GANTRY_AXIS_X].speed_mps * GANTRY_CONTROL_DT);
            }
        }
        if (gantry_ctrl.axis[GANTRY_AXIS_Y].online) {
            // CH0 正方向向右，转换为右手坐标系的 Y+ 向左。
            gantry_ctrl.axis[GANTRY_AXIS_Y].speed_mps = Gantry_Channel_Speed(gantry_ctrl.ch_y, -1);
            if (gantry_ctrl.axis[GANTRY_AXIS_Y].speed_mps != 0.0f) {
                Gantry_Set_Distance(GANTRY_AXIS_Y, gantry_ctrl.axis[GANTRY_AXIS_Y].distance_m +
                                   gantry_ctrl.axis[GANTRY_AXIS_Y].speed_mps * GANTRY_CONTROL_DT);
            }
        }
        if (gantry_ctrl.z_fixed_pending && gantry_ctrl.axis[GANTRY_AXIS_Z].online) {
            // TODO: 0.10 m 为待实测标定的上电/回零原点到工作高度距离。
            Gantry_Set_Distance(GANTRY_AXIS_Z, 0.10f);
            gantry_ctrl.z_fixed_pending = false;
        }
    }
    for (uint8_t axis = 0; axis < GANTRY_AXIS_COUNT; ++axis) Gantry_Control_Axis((Gantry_Axis_e)axis);
    current.x[0] = gantry_ctrl.axis[GANTRY_AXIS_X].motor[0].current;
    current.x[1] = gantry_ctrl.axis[GANTRY_AXIS_X].motor[1].current;
    current.y = gantry_ctrl.axis[GANTRY_AXIS_Y].motor[0].current;
    current.z[0] = gantry_ctrl.axis[GANTRY_AXIS_Z].motor[0].current;
    current.z[1] = gantry_ctrl.axis[GANTRY_AXIS_Z].motor[1].current;
    return current;
}
