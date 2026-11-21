//
// Created by CaoKangqi on 2026/6/14.
//
#include "All_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "BSP_SPI.h"
#include "Robot_Config.h"
#include "DBUS.h"
#include "Power_CAP.h"
#include "Referee.h"
#include "Robot_Cmd.h"
#include "System_State.h"
#include "WS2812.h"
#include "System_Indicator.h"
#include "Vofa.h"
#include "VT13.h"
#include "Gimbal_Ctrl.h"
#include "Shoot_Ctrl.h"

//指令中心任务 200Hz
static uint32_t CMD_DWT_Count = 0;
static float cmd_period_s = 0.0f;
void Command_Task(void *argument)
{
    (void)argument;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xTimeIncrement = pdMS_TO_TICKS(5);//绝对延时5ms

    CMD_DWT_Count = DWT->CYCCNT;
    Robot_Cmd_Init();
    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xTimeIncrement);

        cmd_period_s = DWT_GetDeltaT(&CMD_DWT_Count);
        Robot_Cmd_Update();
    }
}

// IMU任务 中断触发
static TaskHandle_t xIMUTaskHandle = NULL;
static void IMU_Interrupt_Handler(void) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    if (xIMUTaskHandle != NULL) {
        xTaskNotifyFromISR(xIMUTaskHandle, 0, eIncrement, &xHigherPriorityTaskWoken);
        portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}
static uint32_t INS_DWT_Count = 0;
static float imu_period_s = 0.0f;
void IMU_Task(void *argument) {
    (void)argument;
    xIMUTaskHandle = xTaskGetCurrentTaskHandle();
    // 向 BSP 层注册中断回调
    BSP_SPI_RegisterIRQCallback(IMU_Interrupt_Handler);
    INS_DWT_Count = DWT->CYCCNT;
    for(;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        imu_period_s = DWT_GetDeltaT(&INS_DWT_Count);
        IMU_Update_Task(&IMU_Data, imu_period_s);
    }
}
//运动控制任务 1000Hz
static IMU_Data_t imu ={0};
static uint32_t motor_DWT_Count = 0;
static float motor_period_s = 0.0f;
void Motor_Task(void *argument)
{
    (void)argument;
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xTimeIncrement = pdMS_TO_TICKS(1);//绝对延时1ms

    motor_DWT_Count = DWT->CYCCNT;
    Shoot_Control_Init();
    Gimbal_Control_Init();
    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xTimeIncrement);

        motor_period_s = DWT_GetDeltaT(&motor_DWT_Count);
        const float feed_current = Shoot_Control_Task(&shoot_motors, motor_period_s);
        const Gimbal_Current_t gimbal_current = Gimbal_Control_Task(&gimbal_motors, &IMU_Data);
        // 一拖四控制帧的前三路对应反馈 ID 0x301、0x302、0x303。
        DM_Motor_Send(&hfdcan2, 0x3FE, gimbal_current.pitch, gimbal_current.yaw, feed_current, 0.0f);
    }
}

// 自定义任务1 200Hz
static uint32_t TASK1_DWT_Count = 0;
static float TASK1_Period_S = 0.0f;
void StartTask01(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xTimeIncrement = pdMS_TO_TICKS(5);//绝对延时5m

    TASK1_DWT_Count = DWT->CYCCNT;
    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xTimeIncrement);

        TASK1_Period_S = DWT_GetDeltaT(&TASK1_DWT_Count);
        // Pitch 和 Yaw 各发送目标角度、实测角度、目标角速度、实测角速度。

    }
}

// 自定义任务2 1000Hz
static uint32_t TASK2_DWT_Count = 0;
static float TASK2_Period_S = 0.0f;
void StartTask02(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xTimeIncrement = pdMS_TO_TICKS(1);//绝对延时1ms
    const Shoot_Ctrl_Block_t *ctrl = Shoot_Control_Get_State();
    TASK2_DWT_Count = DWT->CYCCNT;
    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xTimeIncrement);

        TASK2_Period_S = DWT_GetDeltaT(&TASK2_DWT_Count);
        // 避免两次读取之间收到新的测速报文，导致 CH3 和 CH14 错配。
        taskENTER_CRITICAL();
        const float measured_speed = Referee.shoot_data.initial_speed;
        const uint16_t shoot_rx_seq = Referee.shoot_rx_seq;
        taskEXIT_CRITICAL();

        // CH0-CH7 为实测轮速、弹速和拨盘状态，CH8-CH13 为左、右、上轮的目标转速和电流指令。
        VOFA_JustFloat(&huart7, 8,
                       (float)shoot_motors.DJI_3508_First_Shoot_L.Speed_now,
                       (float)shoot_motors.DJI_3508_First_Shoot_R.Speed_now,
                       (float)shoot_motors.DJI_3508_First_Shoot_U.Speed_now,
                       Referee.shoot_data.initial_speed,
                       ctrl->Bmotor_P.Ref, (float)shoot_motors.DM4310_Feed.Angle_Infinite,
                       ctrl->Bmotor_S.Ref, (float)shoot_motors.DM4310_Feed.Speed_now);
    }
}

//定时器中断
void MY_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
    //定时器4 1000Hz
    if (htim->Instance == TIM4) {
        WS2812_Ticks();
        DWT_SysTimeUpdate();
        Offline_Monitor();
        System_State_Update(&Referee);
        System_Indicator_Ticks();
    }
    //定时器6 500Hz
    if (htim->Instance == TIM6) {

    }
    //定时器7 200Hz
    if (htim->Instance == TIM7) {

    }
}
