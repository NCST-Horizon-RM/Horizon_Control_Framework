//
// Created by CaoKangqi on 2026/6/25.
//

#ifndef H7_FRAMEWORK_ROBOT_CONFIG_H
#define H7_FRAMEWORK_ROBOT_CONFIG_H

#include "BSP_TIM.h"
#include "DJI_Motor.h"
#include "DM_Motor.h"
#include "LK_Motor.h"
#include "Referee.h"
#include "DBUS.h"
#include "Aim_Vision.h"
#include "DualBoard_Frame.h"
#include "VT13.h"
#include "Power_CAP.h"

// USART10 用途：1 为视觉收发，0 为 VOFA 调试。
#define USART10_VISION_ENABLED 1

typedef struct __attribute__((aligned(4))){
    DM_MOTOR_DATA_Typedef DM4310_Pitch;
    DM_MOTOR_DATA_Typedef DM4310_Yaw;
} Gimbal_Motor_Group_t;

typedef struct __attribute__((aligned(4))){
    DJI_MOTOR_DATA_Typedef DJI_3508_First_Shoot_L;
    DJI_MOTOR_DATA_Typedef DJI_3508_First_Shoot_R;
    DJI_MOTOR_DATA_Typedef DJI_3508_First_Shoot_U;
    DJI_MOTOR_DATA_Typedef DJI_3508_Second_Shoot_L;
    DJI_MOTOR_DATA_Typedef DJI_3508_Second_Shoot_R;
    DJI_MOTOR_DATA_Typedef DJI_3508_Second_Shoot_U;
    DM_MOTOR_DATA_Typedef  DM4310_Feed;
} Shoot_Motor_Group_t;

extern Gimbal_Motor_Group_t  gimbal_motors;
extern Shoot_Motor_Group_t   shoot_motors;

extern Referee_Data_t Referee;
extern DBUS_Typedef   DBUS;
extern VT13_Typedef   VT13;
extern Cap_t          cap;
extern C2G_t C2G;
extern Vision_Recv_t vision_Recv;

extern BSP_PWM_t imu_heater_pwm;
extern BSP_PWM_t trigger_pwm;

void Robot_Config_Init(void);

#endif //H7_FRAMEWORK_ROBOT_CONFIG_H
