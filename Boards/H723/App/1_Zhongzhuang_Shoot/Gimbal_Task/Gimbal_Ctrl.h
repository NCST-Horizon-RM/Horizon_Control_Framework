//
// Created by user on 2026/10/16.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H
#define HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H

#include <stdint.h>
#include "Robot_Config.h"
#include "IMU_Task.h"
typedef struct {
    PID_t Pitch_P;
    PID_t Pitch_S;
    PID_t Yaw_P;
    PID_t Yaw_S;
    float real_yaw_target;
} Gimbal_Ctrl_Block_t;
// 本周期的电流指令，由 Motor_Task 汇总到同一帧发送。
typedef struct {
    float yaw_current;
    float pitch_current;
} Gimbal_Control_Output_t;

uint8_t Gimbal_Control_Init(void);
void Gimbal_Control_Task(const Gimbal_Motor_Group_t *g_motor, const IMU_Data_t *g_imu,
                         Gimbal_Control_Output_t *output);

#endif //HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H
