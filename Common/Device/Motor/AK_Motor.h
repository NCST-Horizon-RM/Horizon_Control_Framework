//
// Created by lemon on 2026/12/20.
//

#ifndef HORIZON_CONTROL_FRAMEWORK_AK_MOTOR_H
#define HORIZON_CONTROL_FRAMEWORK_AK_MOTOR_H

#include "BSP_CAN.h"
#include "Horizon_MATH.h"
#include "Offline_Detector.h"

#define IQ_id 0x01U

typedef struct
{
    Offline_Check_t offline;
    int8_t temp_c;
    uint8_t error;
    int16_t Angle_last;
    int16_t Angle_now;
    int16_t Speed_last;
    int16_t Speed_now;
    int16_t current;
    int8_t temperature;
    int32_t Angle_Infinite;
    int16_t Laps;
    float ralativeAngle;
}AK_MOTOR_DATA_Typedef;

void AK_Motor_IQ_Resolve(void* instance, uint8_t* rx_data);
void AK_Motor_IQ_Send(hcan_t* hcan, uint32_t motor_id, int32_t I);

#endif //HORIZON_CONTROL_FRAMEWORK_AK_MOTOR_H
