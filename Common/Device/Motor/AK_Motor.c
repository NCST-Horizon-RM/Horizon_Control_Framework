//
// Created by lemon on 2026/12/20.
//

#include "AK_Motor.h"

/**
 * @brief AK电机伺服电流模式数据解析函数
 * @param motor   电机结构体指针
 * @param rx_data 接收到的8字节数据数组
 * @note  角度已换算为大疆电机角度范围
 */

void AK_Motor_IQ_Resolve(void* instance, uint8_t* rx_data)
{
    AK_MOTOR_DATA_Typedef* DATA = instance;

    DATA->offline.last_feed_tick = HAL_GetTick();
    DATA->Angle_last = DATA->Angle_now;
    DATA->Angle_now  = (int16_t)(((rx_data[0] << 8) | rx_data[1])*8192/3600);
    DATA->Speed_last = DATA->Speed_now;
    int16_t spd_raw = (int16_t)((rx_data[2] << 8) | rx_data[3]);
    DATA->Speed_now  = OneFilter1(spd_raw,DATA->Speed_last, 30000);
    DATA->current    = (int16_t)((rx_data[4] << 8) | rx_data[5]);
    DATA->temperature = rx_data[6];
    DATA->error      = rx_data[7];

    // 统一处理越界/圈数逻辑
    int16_t diff = DATA->Angle_now - DATA->Angle_last;
    if      (diff < -4000) DATA->Laps++;
    else if (diff >  4000) DATA->Laps--;

    // 圈数异常保护
    if (DATA->Laps > 32500 || DATA->Laps < -32500) {
        DATA->Laps = 0;
    }

    DATA->Angle_Infinite = (int32_t)((DATA->Laps << 13) + DATA->Angle_now);
}

/**
 * @brief AK电机伺服电流模式控制
 * @param hcan      CAN 句柄
 * @param id        电机 ID (Base ID)
 * @param I         期望电机电流输出
 */

void AK_Motor_IQ_Send(hcan_t* hcan, uint32_t motor_id, int32_t I) {
    if (I < -40000 || I > 40000) return;
    uint32_t AK_id = (IQ_id << 8) | motor_id;
    uint32_t value = (uint32_t)I;
    uint8_t data[8];
    data[0] = (uint8_t)(value >> 24);
    data[1] = (uint8_t)(value >> 16);
    data[2] = (uint8_t)(value >> 8);
    data[3] = (uint8_t)value;
    CAN_Send_Ext_Msg(hcan, AK_id, data, 4);
}