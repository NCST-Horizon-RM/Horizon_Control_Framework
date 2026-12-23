//
// Created by user on 2026/10/16.
//

#include "Gimbal_Ctrl.h"
#include "All_define.h"
#include "Comm_DualBoard.h"
#include "Horizon_MATH.h"
#include "System_State.h"
#include "IMU_Task.h"
#include "Robot_Config.h"
#include "Robot_Cmd.h"
#include "Vofa.h"
#include <math.h>

#define PITCH_RESUME_RATE_DEG_S  30.0f  // 恢复时参考角度的变化速率，度/秒。
#define PITCH_RESUME_MAX_DT_S    0.01f  // 恢复斜坡单次步长使用的最大周期，秒。

// Pitch 为 0° 时的重力补偿电流指令，抬头为正，按实机标定。0
volatile float pitch_gravity_ff_current = 0.0f;

static Gimbal_Ctrl_Block_t gimbal_ctrl;
static Feedforward_t pitch_gravity_ff;

const Gimbal_Ctrl_Block_t *Gimbal_Control_Get_State(void)
{
    return &gimbal_ctrl;
}

/**
 * @brief 云台控制初始化
 * @param MOTOR 云台电机总结构体指针
 * @return uint8_t 初始化状态
 */
uint8_t Gimbal_Control_Init(void)
{
    gimbal_ctrl.pitch_resume_state = PITCH_RESUME_PENDING;
    // Pitch PID参数初始化
    float PID_Pitch_P[3] = {0.575f,   0.0f,  0.0f};
    PID_Init(&gimbal_ctrl.Pitch_P, 200.0f, 40.0f, PID_Pitch_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Pitch_S[3] = {14.75f,   0.01f,   0.0f};
    PID_Init(&gimbal_ctrl.Pitch_S, 200.0f, 12.5f, PID_Pitch_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float Pitch_Gravity_FF[3] = {pitch_gravity_ff_current, 0.0f, 0.0f};
    Feedforward_Init(&pitch_gravity_ff, gimbal_ctrl.Pitch_S.MaxOut, Pitch_Gravity_FF,
                     0.0f, 0, 0);
    //Yaw PID参数初始化
    float PID_Yaw_P[3] = {0.395f,   0.0f,  0.0f};
    PID_Init(&gimbal_ctrl.Yaw_P, 200.0f, 30.0f, PID_Yaw_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Yaw_S[3] = {-7.285f,   -0.0015f,   0.0f};
    PID_Init(&gimbal_ctrl.Yaw_S, 400.0f, 0.65f, PID_Yaw_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //向系统下发底盘当前状态，准备中
    System_State_Report(ID_GIMBAL, STATUS_PREPARING);
    return 1;
}

/**
 * @brief 计算本周期云台电流
 */
Gimbal_Current_t Gimbal_Control_Task(const Gimbal_Motor_Group_t *g_motor, const IMU_Data_t *g_imu,
                                    float dt_s)
{
    Gimbal_Current_t current = {0};
    // 空指针保护
    if (g_motor == NULL || g_imu == NULL) {
        gimbal_ctrl.pitch_resume_state = PITCH_RESUME_PENDING;
        System_State_Report(ID_GIMBAL, STATUS_ERROR);
        return current;
    }
    // 状态汇报
    if (!Is_Group_Online(GIMBAL)) {
        System_State_Report(ID_GIMBAL, STATUS_LOST);
    }
    else{System_State_Report(ID_GIMBAL, STATUS_RUN);}
    // 判断系统状态
    bool is_system_locked = (sys_state.global_mode == GLOBAL_SAFE_LOCK ||
                             sys_state.global_mode == GLOBAL_STANDBY ||
                             sys_state.global_mode == GLOBAL_INIT_STAGE);

    if (gimbal_cmd.mode == GIMBAL_CMD_SAFE || is_system_locked || sys_state.error.bit.remote_lost)
    {
        gimbal_ctrl.pitch_resume_state = PITCH_RESUME_PENDING;
        // 清空PID
        PID_Clear(&gimbal_ctrl.Pitch_P);
        PID_Clear(&gimbal_ctrl.Pitch_S);
        PID_Clear(&gimbal_ctrl.Yaw_P);
        PID_Clear(&gimbal_ctrl.Yaw_S);
        return current;
    }

    gimbal_ctrl.Yaw_P.Ref = g_imu->yaw + normalize_to_pi((gimbal_cmd.target_yaw - g_imu->yaw) * DEG2RAD) * RAD2DEG;
    PID_Calculate(&gimbal_ctrl.Yaw_P, g_imu->yaw, gimbal_ctrl.Yaw_P.Ref);
    PID_Calculate(&gimbal_ctrl.Yaw_S, g_imu->gyro[2],
                  gimbal_ctrl.Yaw_P.Output - gimbal_cmd.target_yaw_rate);
    current.yaw = gimbal_ctrl.Yaw_S.Output;

    const float pitch = g_imu->pitch;
    float pitch_ref = gimbal_cmd.target_pitch;
    float pitch_rate_ff = gimbal_cmd.target_pitch_rate;
    // 恢复首周期以当前姿态为目标，随后从位置环上一周期的 Ref 逐步追到目标。
    if (gimbal_ctrl.pitch_resume_state == PITCH_RESUME_PENDING)
    {
        pitch_ref = pitch;
        pitch_rate_ff = 0.0f;
        gimbal_ctrl.pitch_resume_state = PITCH_RESUME_RAMP;
    }
    else if (gimbal_ctrl.pitch_resume_state == PITCH_RESUME_RAMP)
    {
        const float ramp_dt_s = dt_s > 0.0f ? fminf(dt_s, PITCH_RESUME_MAX_DT_S) : 0.0f;
        const float step = PITCH_RESUME_RATE_DEG_S * ramp_dt_s;
        const float last_ref = gimbal_ctrl.Pitch_P.Ref;
        const float remaining = pitch_ref - last_ref;
        if (fabsf(remaining) <= step) {
            gimbal_ctrl.pitch_resume_state = PITCH_RESUME_DONE;
        } else {
            pitch_ref = last_ref + MATH_Limit_float(remaining, -step, step);
            pitch_rate_ff = 0.0f;
        }
    }
    PID_Calculate(&gimbal_ctrl.Pitch_P, pitch, pitch_ref);
    PID_Calculate(&gimbal_ctrl.Pitch_S, g_imu->gyro[1], gimbal_ctrl.Pitch_P.Output - pitch_rate_ff);

    const float gravity_ref = cosf(pitch * DEG2RAD);
    pitch_gravity_ff.c[0] = pitch_gravity_ff_current;
    const float gravity_current = Feedforward_Calculate(&pitch_gravity_ff, gravity_ref);
    const float pitch_max_out = gimbal_ctrl.Pitch_S.MaxOut;
    // Pitch 电流指令按正值上抬、负值下压的方向映射。
    current.pitch = MATH_Limit_float(gimbal_ctrl.Pitch_S.Output + gravity_current,
                                     -pitch_max_out, pitch_max_out);
    if ((pitch <= GIMBAL_PITCH_MIN_DEG && current.pitch < 0.0f) ||
        (pitch >= GIMBAL_PITCH_MAX_DEG && current.pitch > 0.0f)) {
        // 到软限位后只允许离开限位，避免被截掉的指令继续积累。
        current.pitch = 0.0f;
        gimbal_ctrl.Pitch_S.Iout = 0.0f;
    }
    return current;
}
