#include "Gantry_Convert.h"

#include <float.h>
#include <limits.h>
#include <math.h>

int32_t gantry_m_to_encoder(float distance_m, float lead_m_per_rev, float reduction_ratio)
{
    if (!isfinite(distance_m) || !isfinite(lead_m_per_rev) || !isfinite(reduction_ratio) ||
        lead_m_per_rev <= 0.0f || reduction_ratio <= 0.0f) {
        return 0;
    }

    const double counts = (double)distance_m * (double)reduction_ratio *
                          (double)ENCODER_CNT_PER_REV / (double)lead_m_per_rev;
    // 先限幅再舍入，避免超范围浮点数转换为整数。
    if (counts >= (double)INT32_MAX) return INT32_MAX;
    if (counts <= (double)INT32_MIN) return INT32_MIN;

    const int64_t rounded = (int64_t)llround(counts);
    return (int32_t)rounded;
}

float gantry_encoder_to_m(int32_t encoder, float lead_m_per_rev, float reduction_ratio)
{
    if (!isfinite(lead_m_per_rev) || !isfinite(reduction_ratio) ||
        lead_m_per_rev <= 0.0f || reduction_ratio <= 0.0f) {
        return 0.0f;
    }

    const double distance_m = (double)encoder * (double)lead_m_per_rev /
                              ((double)reduction_ratio * (double)ENCODER_CNT_PER_REV);
    if (distance_m >= (double)FLT_MAX) return FLT_MAX;
    if (distance_m <= -(double)FLT_MAX) return -FLT_MAX;
    return (float)distance_m;
}
