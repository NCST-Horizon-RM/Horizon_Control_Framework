//
// Created by CaoKangqi on 2026/6/25.
//
#include "Offline_Detector.h"
#include "BSP_UART.h"
#include "BSP_CAN.h"
#include "All_define.h"
#include "DBUS.h"
#include "VT13.h"
#include "Referee.h"
#include "Robot_Config.h"
#include "Aim_Vision.h"
#include "DualBoard_Frame.h"
#include "Comm_DualBoard.h"
#include "Power_CAP.h"
#include "System_State.h"
#include "IMU_Task.h"
#include "Robot_Cmd.h"

// 设备数据实例：ISR 写 / 任务读（裸全局 volatile）`
Gimbal_Motor_Group_t gimbal_motors;
Shoot_Motor_Group_t shoot_motors;

VT13_Typedef VT13 = {0};
static uint8_t VT13_RX_DATA[21]__attribute__((section(".RAM_D2")));
DBUS_Typedef DBUS = {0};
static uint8_t DBUS_RX_DATA[18]__attribute__((section(".RAM_D2")));
Cap_t cap;
Referee_Data_t Referee = {0};
static uint8_t REFEREE_RX_BUF[2][REFEREE_RXFRAME_LENGTH]__attribute__((section(".RAM_D2")));
C2G_t C2G = {0};
#if USART10_VISION_ENABLED
static uint8_t VISION_RX_DATA[2][VISION_RECV_LEN] __attribute__((section(".RAM_D2")));
#endif
Vision_Recv_t vision_Recv;
/* ================= 链接器段自动注册 ================= */

UART_RX_NODE(&huart5, 100000,0,0, 18, DBUS_RX_DATA, NULL, 18, &DBUS, DBUS_Resolved);
OFFLINE_NODE(&DBUS.offline, DBUS_OFFLINE_TIME, GROUP_NONE);

UART_RX_NODE(&huart7, 921600,0,0, 21, VT13_RX_DATA, NULL, 21, &VT13, VT13_Resolved);
OFFLINE_NODE(&VT13.offline, DBUS_OFFLINE_TIME, GROUP_NONE);

UART_RX_NODE(&huart1, 115200, 0, 0, 0, REFEREE_RX_BUF[0], REFEREE_RX_BUF[1],
             REFEREE_RXFRAME_LENGTH, &Referee, Referee_System_Frame_Update);
OFFLINE_NODE(&Referee.offline, REFEREE_OFFLINE_TIME, GROUP_NONE);

#if USART10_VISION_ENABLED
UART_RX_NODE(&huart10, 115200, 0, 0, VISION_RECV_LEN,
             VISION_RX_DATA[0], VISION_RX_DATA[1], VISION_RECV_LEN,
             &vision_Recv, Vision_UART_Rx_Callback);
OFFLINE_NODE(&vision_Recv.offline, VISION_OFFLINE_TIME, GROUP_NONE);
#endif

CAN_RX_NODE(FDCAN3, 0x232, &C2G, DualBoard_CAN_Rx_Callback);

CAN_RX_NODE(FDCAN1, 0x201, &shoot_motors.DJI_3508_First_Shoot_L, DJI_Motor_Resolve);
OFFLINE_NODE(&shoot_motors.DJI_3508_First_Shoot_L.offline, MOTOR_OFFLINE_TIME, SHOOT);

CAN_RX_NODE(FDCAN1, 0x202, &shoot_motors.DJI_3508_First_Shoot_R, DJI_Motor_Resolve);
OFFLINE_NODE(&shoot_motors.DJI_3508_First_Shoot_R.offline, MOTOR_OFFLINE_TIME, SHOOT);

CAN_RX_NODE(FDCAN1, 0x203, &shoot_motors.DJI_3508_First_Shoot_U, DJI_Motor_Resolve);
OFFLINE_NODE(&shoot_motors.DJI_3508_First_Shoot_U.offline, MOTOR_OFFLINE_TIME, SHOOT);

// CAN_RX_NODE(FDCAN1, 0x205, &shoot_motors.DJI_3508_Second_Shoot_L, DJI_Motor_Resolve);
// OFFLINE_NODE(&shoot_motors.DJI_3508_Second_Shoot_L.offline, MOTOR_OFFLINE_TIME, SHOOT);
//
// CAN_RX_NODE(FDCAN1, 0x206, &shoot_motors.DJI_3508_Second_Shoot_R, DJI_Motor_Resolve);
// OFFLINE_NODE(&shoot_motors.DJI_3508_Second_Shoot_R.offline, MOTOR_OFFLINE_TIME, SHOOT);
//
// CAN_RX_NODE(FDCAN1, 0x207, &shoot_motors.DJI_3508_Second_Shoot_U, DJI_Motor_Resolve);
// OFFLINE_NODE(&shoot_motors.DJI_3508_Second_Shoot_U.offline, MOTOR_OFFLINE_TIME, SHOOT);

CAN_RX_NODE(FDCAN2, 0x301, &gimbal_motors.DM4310_Pitch, DM_1to4_Resolve);
OFFLINE_NODE(&gimbal_motors.DM4310_Pitch.offline, MOTOR_OFFLINE_TIME, GIMBAL);

CAN_RX_NODE(FDCAN2, 0x302, &gimbal_motors.DM4310_Yaw, DM_1to4_Resolve);
OFFLINE_NODE(&gimbal_motors.DM4310_Yaw.offline, MOTOR_OFFLINE_TIME, GIMBAL);

CAN_RX_NODE(FDCAN2, 0x303, &shoot_motors.DM4310_Feed, DM_1to4_Resolve);
OFFLINE_NODE(&shoot_motors.DM4310_Feed.offline, MOTOR_OFFLINE_TIME, SHOOT);
// 设备通过链接器段自动装配，无需运行时注册
void Robot_Config_Init(void)
{
}
