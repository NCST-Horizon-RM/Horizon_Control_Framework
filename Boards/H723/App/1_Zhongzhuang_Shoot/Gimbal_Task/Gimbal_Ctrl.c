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
    // Pitch PID参数初始化
    float PID_Pitch_P[3] = {0.4f,   0.0f,  0.0f};
    PID_Init(&gimbal_ctrl.Pitch_P, 200.0f, 40.0f, PID_Pitch_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Pitch_S[3] = {12.75f,   0.0f,   0.0f};
    PID_Init(&gimbal_ctrl.Pitch_S, 200.0f, 50.0f, PID_Pitch_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float Pitch_Gravity_FF[3] = {pitch_gravity_ff_current, 0.0f, 0.0f};
    Feedforward_Init(&pitch_gravity_ff, gimbal_ctrl.Pitch_S.MaxOut, Pitch_Gravity_FF,
                     0.0f, 0, 0);
    //Yaw PID参数初始化
    float PID_Yaw_P[3] = {0.5f,   0.0f,  0.0f};
    PID_Init(&gimbal_ctrl.Yaw_P, 200.0f, 30.0f, PID_Yaw_P,
        0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    float PID_Yaw_S[3] = {-10.5f,   0.0f,   0.0f};
    PID_Init(&gimbal_ctrl.Yaw_S, 400.0f, 30.0f, PID_Yaw_S,
             0, 0, 0, 0, 0, Integral_Limit | ErrorHandle);
    // Yaw 角速度反馈低通，截止频率 50 Hz，最大采样间隔 20 ms。
    First_Order_Filter_Init(&gimbal_ctrl.Yaw_Speed_Filter, 50.0f, 0.02f);
    //向系统下发底盘当前状态，准备中
    System_State_Report(ID_GIMBAL, STATUS_PREPARING);
    return 1;
}

/**
 * @brief 计算本周期云台电流
 */
Gimbal_Current_t Gimbal_Control_Task(const Gimbal_Motor_Group_t *g_motor, const IMU_Data_t *g_imu,float dt_s)
{
    Gimbal_Current_t current = {0};
    // 空指针保护
    if (g_motor == NULL || g_imu == NULL) {
        First_Order_Filter_Reset(&gimbal_ctrl.Yaw_Speed_Filter, 0.0f);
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

    const bool control_disabled = gimbal_cmd.mode == GIMBAL_CMD_SAFE || is_system_locked;
    if (control_disabled)
    {
        First_Order_Filter_Reset(&gimbal_ctrl.Yaw_Speed_Filter, g_imu->gyro[2]);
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
        First_Order_Filter_Calculate(&gimbal_ctrl.Yaw_Speed_Filter, g_imu->gyro[2], dt_s);
        PID_Calculate(&gimbal_ctrl.Yaw_S, gimbal_ctrl.Yaw_Speed_Filter.Output,
                      gimbal_ctrl.Yaw_P.Output - gimbal_cmd.target_yaw_rate);

        PID_Calculate(&gimbal_ctrl.Pitch_P, g_imu->pitch, gimbal_cmd.target_pitch);
        PID_Calculate(&gimbal_ctrl.Pitch_S, g_imu->gyro[1], gimbal_ctrl.Pitch_P.Output - gimbal_cmd.target_pitch_rate);
    }

    if (!control_disabled)
    {
        current.yaw = gimbal_ctrl.Yaw_S.Output;
        const float gravity_ref = cosf(g_imu->pitch * DEG2RAD);
        pitch_gravity_ff.c[0] = pitch_gravity_ff_current;
        const float gravity_current = Feedforward_Calculate(&pitch_gravity_ff, gravity_ref);
        const float pitch_max_out = gimbal_ctrl.Pitch_S.MaxOut;
        // Pitch 反馈反号后，电流映射同步反号，保持闭环负反馈。
        current.pitch = MATH_Limit_float(gimbal_ctrl.Pitch_S.Output + gravity_current,
                                         -pitch_max_out, pitch_max_out);
    }
    return current;
}
