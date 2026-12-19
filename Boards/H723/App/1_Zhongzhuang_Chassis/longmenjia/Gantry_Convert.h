#ifndef HORIZON_CONTROL_FRAMEWORK_GANTRY_CONVERT_H
#define HORIZON_CONTROL_FRAMEWORK_GANTRY_CONVERT_H

#include <stdint.h>

// M2006 / M3508 电机转子编码器每圈计数。
#define ENCODER_CNT_PER_REV 8192U

// 米 -> 转子编码器计数；导程单位 m/圈，减速比为转子转数 / 丝杠转数。
// 四舍五入（半计数远离零），超出 int32_t 范围时饱和；非法输入返回 0。
int32_t gantry_m_to_encoder(float distance_m, float lead_m_per_rev, float reduction_ratio);

// 转子编码器计数 -> 米；超出 float 范围时饱和；非法机械参数返回 0。
float gantry_encoder_to_m(int32_t encoder, float lead_m_per_rev, float reduction_ratio);

#endif // HORIZON_CONTROL_FRAMEWORK_GANTRY_CONVERT_H
