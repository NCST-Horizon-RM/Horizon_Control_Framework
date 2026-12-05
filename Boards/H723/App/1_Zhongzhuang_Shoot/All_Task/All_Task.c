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
        const Gimbal_Current_t gimbal_current = Gimbal_Control_Task(&gimbal_motors, &IMU_Data,
                                                                  motor_period_s);
        // 一拖四控制帧的前三路对应反馈 ID 0x301、0x302、0x303。
        DM_Motor_Send(&hfdcan2, 0x3FE, gimbal_current.yaw, gimbal_current.pitch, feed_current, 0.0f);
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
    }
}

// 自定义任务2 1000Hz
static uint32_t TASK2_DWT_Count = 0;
static float TASK2_Period_S = 0.0f;
void StartTask02(void *argument)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xTimeIncrement = pdMS_TO_TICKS(1);//绝对延时1ms
    const Gimbal_Ctrl_Block_t *ctrl = Gimbal_Control_Get_State();
    TASK2_DWT_Count = DWT->CYCCNT;
    for(;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xTimeIncrement);

        TASK2_Period_S = DWT_GetDeltaT(&TASK2_DWT_Count);
        // 快照控制目标、IMU 反馈、弹速与轮速，避免组帧期间数据交错。
        taskENTER_CRITICAL();
        const float pitch_position_ref = ctrl->Pitch_P.Ref;
        const float pitch_position = IMU_Data.pitch;
        const float pitch_speed_ref = ctrl->Pitch_S.Ref;
        const float pitch_speed = IMU_Data.gyro[1];
        const float yaw_position_ref = ctrl->Yaw_P.Ref;
        const float yaw_position = IMU_Data.yaw;
        const float yaw_speed_ref = ctrl->Yaw_S.Ref;
        const float yaw_speed = IMU_Data.gyro[2];
        const float yaw_speed_filtered = ctrl->Yaw_Speed_Filter.Output;
        const float yaw_current_cmd = ctrl->Yaw_S.Output;
        const float bullet_speed = Referee.shoot_data.initial_speed;
        const float left_friction_rpm = (float)shoot_motors.DJI_3508_First_Shoot_L.Speed_now;
        const float right_friction_rpm = (float)shoot_motors.DJI_3508_First_Shoot_R.Speed_now;
        const float upper_friction_rpm = (float)shoot_motors.DJI_3508_First_Shoot_U.Speed_now;
        taskEXIT_CRITICAL();

        // CH0~3: Pitch 目标角度、实际角度、目标角速度、实际角速度。
        // CH4~7: Yaw   目标角度、实际角度、目标角速度、实际角速度。
        // CH8: 裁判系统反馈的弹丸初速度，单位为 m/s。
        // CH9~11: 左、右、上摩擦轮实际转速，单位为 rpm，保留旋转方向符号。
        // CH12: Yaw 滤波后角速度，速度环实际使用的反馈，单位为 rad/s。
        // CH13: Yaw 速度环输出，取整前的电流指令。
        // 角度单位为度，角速度单位为 rad/s；CH7 保留滤波前反馈用于对照。
        VOFA_JustFloat(&huart7, 14,
                       pitch_position_ref, pitch_position, pitch_speed_ref, pitch_speed,
                       yaw_position_ref, yaw_position, yaw_speed_ref, yaw_speed,
                       bullet_speed,
                       left_friction_rpm, right_friction_rpm, upper_friction_rpm,
                       yaw_speed_filtered, yaw_current_cmd);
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
