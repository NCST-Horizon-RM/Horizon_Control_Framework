//
// Created by user on 2026/10/16.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H
#define HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H

#include <stdint.h>
#include "Robot_Config.h"
#include "IMU_Task.h"

typedef enum {
    PITCH_RESUME_PENDING = 0,
    PITCH_RESUME_RAMP,
    PITCH_RESUME_DONE
} Pitch_Resume_State_e;

typedef struct {
    PID_t Pitch_P;
    PID_t Pitch_S;
    PID_t Yaw_P;
    PID_t Yaw_S;
    float real_yaw_target;
    Pitch_Resume_State_e pitch_resume_state;
} Gimbal_Ctrl_Block_t;

typedef struct {
    float pitch;
    float yaw;
} Gimbal_Current_t;

uint8_t Gimbal_Control_Init(void);
Gimbal_Current_t Gimbal_Control_Task(const Gimbal_Motor_Group_t *g_motor, const IMU_Data_t *g_imu,
                                    float dt_s);
const Gimbal_Ctrl_Block_t *Gimbal_Control_Get_State(void);

#endif //HORIZON_CONTROL_FRAMEWORK_GIMBAL_CTRL_H
