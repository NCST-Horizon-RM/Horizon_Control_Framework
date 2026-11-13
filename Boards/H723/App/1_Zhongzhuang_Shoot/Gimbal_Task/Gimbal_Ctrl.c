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

// Pitch 为 0° 时的重力补偿电流指令，抬头为正，按实机标定。
volatile float pitch_gravity_ff_current = 1.5f;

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
    // Pitch PID参数初始化
    float PID_Pitch_P[3] = {0.685f,   0.00125f,  0.0f};
    PID_Init(&gimbal_ctrl.Pitch_P, 200.0f, 40.0f, PID_Pitch_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Pitch_S[3] = {4.75f,   0.00125f,   0.0f};
    PID_Init(&gimbal_ctrl.Pitch_S, 200.0f, 50.0f, PID_Pitch_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float Pitch_Gravity_FF[3] = {pitch_gravity_ff_current, 0.0f, 0.0f};
    Feedforward_Init(&pitch_gravity_ff, gimbal_ctrl.Pitch_S.MaxOut, Pitch_Gravity_FF,
                     0.0f, 0, 0);
    //Yaw PID参数初始化
    float PID_Yaw_P[3] = {0.55f,   0.00175f,  0.001f};
    PID_Init(&gimbal_ctrl.Yaw_P, 200.0f, 30.0f, PID_Yaw_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Yaw_S[3] = {16.5f,   0.0f,   0.0f};
    PID_Init(&gimbal_ctrl.Yaw_S, 400.0f, 30.0f, PID_Yaw_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    //向系统下发底盘当前状态，准备中
    System_State_Report(ID_GIMBAL, STATUS_PREPARING);
    return 1;
}

/**
 * @brief 计算本周期云台电流
 */
Gimbal_Current_t Gimbal_Control_Task(const Gimbal_Motor_Group_t *g_motor, const IMU_Data_t *g_imu)
{
    Gimbal_Current_t current = {0};
    // 空指针保护
    if (g_motor == NULL || g_imu == NULL) {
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

    if (gimbal_cmd.mode == GIMBAL_CMD_SAFE || is_system_locked)
    {
        // 清空PID
        PID_Clear(&gimbal_ctrl.Pitch_P);
        PID_Clear(&gimbal_ctrl.Pitch_S);
        PID_Clear(&gimbal_ctrl.Yaw_P);
        PID_Clear(&gimbal_ctrl.Yaw_S);
    }
    else
    {
        gimbal_ctrl.Yaw_P.Ref = g_imu->yaw + normalize_to_pi((gimbal_cmd.target_yaw - g_imu->yaw) * DEG2RAD) * RAD2DEG;
        PID_Calculate(&gimbal_ctrl.Yaw_P, g_imu->yaw, gimbal_ctrl.Yaw_P.Ref);
        PID_Calculate(&gimbal_ctrl.Yaw_S,g_imu->gyro[2],gimbal_ctrl.Yaw_P.Output - gimbal_cmd.target_yaw_rate);

        PID_Calculate(&gimbal_ctrl.Pitch_P, g_imu->pitch, gimbal_cmd.target_pitch);
        PID_Calculate(&gimbal_ctrl.Pitch_S, -g_imu->gyro[1], gimbal_ctrl.Pitch_P.Output - gimbal_cmd.target_pitch_rate);
    }

    if (gimbal_cmd.mode != GIMBAL_CMD_SAFE && !is_system_locked)
    {
        current.yaw = gimbal_ctrl.Yaw_S.Output;
        const float gravity_ref = cosf(g_imu->pitch * DEG2RAD);
        pitch_gravity_ff.c[0] = pitch_gravity_ff_current;
        const float gravity_current = Feedforward_Calculate(&pitch_gravity_ff, gravity_ref);
        const float pitch_max_out = gimbal_ctrl.Pitch_S.MaxOut;
        // 合成输出限幅后，将抬头为正的控制输出转换成电机电流方向。
        current.pitch = -MATH_Limit_float(gimbal_ctrl.Pitch_S.Output + gravity_current,
                                         -pitch_max_out, pitch_max_out);
    }
    return current;
}
