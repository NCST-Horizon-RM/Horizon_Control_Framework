/**
 * @file       vqf_filter.c
 * @brief      VQF姿态滤波算法
 * @note
 */
#include "vqf_filter.h"
#include <float.h>
#include <math.h>
#include <string.h>

#define EPS 1e-7f
#define M_PIf       3.14159265358979323846f
#define M_SQRT2f    1.41421356237309504880f

struct VQF_FILTER_t vqf_filter;

static inline float vqf_square(float x) { return x * x; }
static inline float vqf_max(float a, float b) { return a > b ? a : b; }

static inline void vqf_clip(vqf_real_t vec[], size_t N, vqf_real_t min, vqf_real_t max) {
    for (size_t i = 0; i < N; i++) {
        if (vec[i] < min) vec[i] = min;
        else if (vec[i] > max) vec[i] = max;
    }
}

/* 优化向量归一化：将 N 次除法降为 1 次除法 + N 次乘法 */
static inline void vqf_normalize3(vqf_real_t vec[3]) {
    vqf_real_t s = vec[0]*vec[0] + vec[1]*vec[1] + vec[2]*vec[2];
    if (s < 1e-12f) return;
    vqf_real_t inv = 1.0f / sqrtf(s);
    vec[0] *= inv; vec[1] *= inv; vec[2] *= inv;
}

static inline void vqf_normalize4(vqf_real_t vec[4]) {
    vqf_real_t s = vec[0]*vec[0] + vec[1]*vec[1] + vec[2]*vec[2] + vec[3]*vec[3];
    if (s < 1e-12f) return;
    vqf_real_t inv = 1.0f / sqrtf(s);
    vec[0] *= inv; vec[1] *= inv; vec[2] *= inv; vec[3] *= inv;
}

/* 四元数乘法内联展开 */
static inline void vqf_quatMultiply(const vqf_real_t q1[4], const vqf_real_t q2[4], vqf_real_t out[4]) {
    vqf_real_t w = q1[0]*q2[0] - q1[1]*q2[1] - q1[2]*q2[2] - q1[3]*q2[3];
    vqf_real_t x = q1[0]*q2[1] + q1[1]*q2[0] + q1[2]*q2[3] - q1[3]*q2[2];
    vqf_real_t y = q1[0]*q2[2] - q1[1]*q2[3] + q1[2]*q2[0] + q1[3]*q2[1];
    vqf_real_t z = q1[0]*q2[3] + q1[1]*q2[2] - q1[2]*q2[1] + q1[3]*q2[0];
    out[0] = w; out[1] = x; out[2] = y; out[3] = z;
}

/* 优化四元数旋转向量：利用向量叉乘特性，减少 3 次乘法并极大节省寄存器 */
static inline void vqf_quatRotate(const vqf_real_t q[4], const vqf_real_t v[3], vqf_real_t out[3]) {
    vqf_real_t tx = 2.0f * (q[2]*v[2] - q[3]*v[1]);
    vqf_real_t ty = 2.0f * (q[3]*v[0] - q[1]*v[2]);
    vqf_real_t tz = 2.0f * (q[1]*v[1] - q[2]*v[0]);

    out[0] = v[0] + q[0]*tx + (q[2]*tz - q[3]*ty);
    out[1] = v[1] + q[0]*ty + (q[3]*tx - q[1]*tz);
    out[2] = v[2] + q[0]*tz + (q[1]*ty - q[2]*tx);
}

/* 优化滤波单步计算：利用 b1 = 2*b0 与 b2 = b0 的数学特性 */
static inline vqf_real_t filterStep(vqf_real_t x, const vqf_double_t b[3], const vqf_double_t a[2], vqf_double_t state[2]) {
    vqf_double_t b0_x = b[0] * (vqf_double_t)x;
    vqf_double_t y = b0_x + state[0];
    state[0] = 2.0 * b0_x - a[0] * y + state[1];
    state[1] = b0_x - a[1] * y;
    return (vqf_real_t)y;
}

static void filterInitialState(vqf_real_t x0, const vqf_double_t b[3], const vqf_double_t a[2], vqf_double_t out[]) {
    out[0] = (vqf_double_t)x0 * (1.0 - b[0]);
    out[1] = (vqf_double_t)x0 * (b[2] - a[1]);
}

static void filterVec(const vqf_real_t x[], size_t N, vqf_real_t tau, vqf_real_t Ts, const vqf_double_t b[3],
                      const vqf_double_t a[2], vqf_double_t state[], vqf_real_t out[]) {
    if (isnan(state[0])) {
        if (isnan(state[1])) {
            state[1] = 0;
            for (size_t i = 0; i < N; i++) state[2+i] = 0;
        }
        state[1]++;
        for (size_t i = 0; i < N; i++) {
            state[2+i] += x[i];
            out[i] = (vqf_real_t)(state[2+i] / state[1]);
        }
        if (state[1] * Ts >= tau) {
            for (size_t i = 0; i < N; i++) {
                filterInitialState(out[i], b, a, state + 2*i);
            }
        }
        return;
    }
    for (size_t i = 0; i < N; i++) {
        out[i] = filterStep(x[i], b, a, state + 2*i);
    }
}

static void filterCoeffs(vqf_real_t tau, vqf_real_t Ts, vqf_double_t outB[], vqf_double_t outA[]) {
    vqf_double_t fc = (M_SQRT2 / (2.0 * 3.14159265358979323846)) / (vqf_double_t)(tau);
    vqf_double_t C = tan(3.14159265358979323846 * fc * (vqf_double_t)(Ts));
    vqf_double_t D = C*C + M_SQRT2*C + 1.0;
    vqf_double_t b0 = (C*C) / D;
    outB[0] = b0; outB[1] = 2.0 * b0; outB[2] = b0;
    outA[0] = 2.0 * (C*C - 1.0) / D;
    outA[1] = (1.0 - M_SQRT2*C + C*C) / D;
}

static inline void matrix3SetToScaledIdentity(vqf_real_t scale, vqf_real_t out[9]) {
    out[0] = scale; out[1] = 0.0f;  out[2] = 0.0f;
    out[3] = 0.0f;  out[4] = scale; out[5] = 0.0f;
    out[6] = 0.0f;  out[7] = 0.0f;  out[8] = scale;
}

/* 矩阵乘法展开，消除函数调用与通用索引开销 */
static inline void matrix3Multiply(const vqf_real_t A[9], const vqf_real_t B[9], vqf_real_t out[9]) {
    vqf_real_t tmp[9];
    tmp[0] = A[0]*B[0] + A[1]*B[3] + A[2]*B[6];
    tmp[1] = A[0]*B[1] + A[1]*B[4] + A[2]*B[7];
    tmp[2] = A[0]*B[2] + A[1]*B[5] + A[2]*B[8];

    tmp[3] = A[3]*B[0] + A[4]*B[3] + A[5]*B[6];
    tmp[4] = A[3]*B[1] + A[4]*B[4] + A[5]*B[7];
    tmp[5] = A[3]*B[2] + A[4]*B[5] + A[5]*B[8];

    tmp[6] = A[6]*B[0] + A[7]*B[3] + A[8]*B[6];
    tmp[7] = A[6]*B[1] + A[7]*B[4] + A[8]*B[7];
    tmp[8] = A[6]*B[2] + A[7]*B[5] + A[8]*B[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline void matrix3MultiplyTpsFirst(const vqf_real_t A[9], const vqf_real_t B[9], vqf_real_t out[9]) {
    vqf_real_t tmp[9];
    tmp[0] = A[0]*B[0] + A[3]*B[3] + A[6]*B[6];
    tmp[1] = A[0]*B[1] + A[3]*B[4] + A[6]*B[7];
    tmp[2] = A[0]*B[2] + A[3]*B[5] + A[6]*B[8];

    tmp[3] = A[1]*B[0] + A[4]*B[3] + A[7]*B[6];
    tmp[4] = A[1]*B[1] + A[4]*B[4] + A[7]*B[7];
    tmp[5] = A[1]*B[2] + A[4]*B[5] + A[7]*B[8];

    tmp[6] = A[2]*B[0] + A[5]*B[3] + A[8]*B[6];
    tmp[7] = A[2]*B[1] + A[5]*B[4] + A[8]*B[7];
    tmp[8] = A[2]*B[2] + A[5]*B[5] + A[8]*B[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline void matrix3MultiplyTpsSecond(const vqf_real_t A[9], const vqf_real_t B[9], vqf_real_t out[9]) {
    vqf_real_t tmp[9];
    tmp[0] = A[0]*B[0] + A[1]*B[1] + A[2]*B[2];
    tmp[1] = A[0]*B[3] + A[1]*B[4] + A[2]*B[5];
    tmp[2] = A[0]*B[6] + A[1]*B[7] + A[2]*B[8];

    tmp[3] = A[3]*B[0] + A[4]*B[1] + A[5]*B[2];
    tmp[4] = A[3]*B[3] + A[4]*B[4] + A[5]*B[5];
    tmp[5] = A[3]*B[6] + A[4]*B[7] + A[5]*B[8];

    tmp[6] = A[6]*B[0] + A[7]*B[1] + A[8]*B[2];
    tmp[7] = A[6]*B[3] + A[7]*B[4] + A[8]*B[5];
    tmp[8] = A[6]*B[6] + A[7]*B[7] + A[8]*B[8];
    memcpy(out, tmp, sizeof(tmp));
}

static inline bool matrix3Inv(const vqf_real_t in[9], vqf_real_t out[9]) {
    vqf_double_t A = (vqf_double_t)in[4]*in[8] - (vqf_double_t)in[5]*in[7];
    vqf_double_t D = (vqf_double_t)in[2]*in[7] - (vqf_double_t)in[1]*in[8];
    vqf_double_t G = (vqf_double_t)in[1]*in[5] - (vqf_double_t)in[2]*in[4];
    vqf_double_t B = (vqf_double_t)in[5]*in[6] - (vqf_double_t)in[3]*in[8];
    vqf_double_t E = (vqf_double_t)in[0]*in[8] - (vqf_double_t)in[2]*in[6];
    vqf_double_t H = (vqf_double_t)in[2]*in[3] - (vqf_double_t)in[0]*in[5];
    vqf_double_t C = (vqf_double_t)in[3]*in[7] - (vqf_double_t)in[4]*in[6];
    vqf_double_t F = (vqf_double_t)in[1]*in[6] - (vqf_double_t)in[0]*in[7];
    vqf_double_t I = (vqf_double_t)in[0]*in[4] - (vqf_double_t)in[1]*in[3];

    vqf_double_t det = (vqf_double_t)in[0]*A + (vqf_double_t)in[1]*B + (vqf_double_t)in[2]*C;
    if (fabs(det) <= 1e-12) {
        memset(out, 0, 9 * sizeof(vqf_real_t));
        return false;
    }
    vqf_double_t invDet = 1.0 / det;
    out[0] = (vqf_real_t)(A * invDet); out[1] = (vqf_real_t)(D * invDet); out[2] = (vqf_real_t)(G * invDet);
    out[3] = (vqf_real_t)(B * invDet); out[4] = (vqf_real_t)(E * invDet); out[5] = (vqf_real_t)(H * invDet);
    out[6] = (vqf_real_t)(C * invDet); out[7] = (vqf_real_t)(F * invDet); out[8] = (vqf_real_t)(I * invDet);
    return true;
}

void vqf_init(struct VQF_FILTER_t *f, float dt)
{
    f->tauAcc = 3.0f;
    f->motionBiasEstEnabled = true;
    f->restBiasEstEnabled = true;
    f->biasSigmaInit = 0.5f;
    f->biasForgettingTime = 100.0f;
    f->biasClip = 2.0f;
    f->biasSigmaMotion = 0.1f;
    f->biasVerticalForgettingFactor = 0.0001f;
    f->biasSigmaRest = 0.03f;
    f->restMinT = 1.5f;
    f->restFilterTau = 0.5f;
    f->restThGyr = 2.0f;
    f->restThAcc = 0.5f;

    f->gyrTs = dt;
    f->accTs = dt;

    filterCoeffs(f->tauAcc, f->accTs, f->accLpB, f->accLpA);
    f->biasP0 = vqf_square(f->biasSigmaInit * 100.0f);
    f->biasV = vqf_square(0.1f * 100.0f) * f->accTs / f->biasForgettingTime;

    vqf_real_t pMotion = vqf_square(f->biasSigmaMotion * 100.0f);
    f->biasMotionW = vqf_square(pMotion) / f->biasV + pMotion;
    f->biasVerticalW = f->biasMotionW / vqf_max(f->biasVerticalForgettingFactor, 1e-10f);

    vqf_real_t pRest = vqf_square(f->biasSigmaRest * 100.0f);
    f->biasRestW = vqf_square(pRest) / f->biasV + pRest;

    filterCoeffs(f->restFilterTau, f->gyrTs, f->restGyrLpB, f->restGyrLpA);
    filterCoeffs(f->restFilterTau, f->accTs, f->restAccLpB, f->restAccLpA);

    f->gyrQuat[0] = 1.0f; f->gyrQuat[1] = 0.0f; f->gyrQuat[2] = 0.0f; f->gyrQuat[3] = 0.0f;
    f->accQuat[0] = 1.0f; f->accQuat[1] = 0.0f; f->accQuat[2] = 0.0f; f->accQuat[3] = 0.0f;
    f->restDetected = false;
    memset(f->lastAccLp, 0, sizeof(f->lastAccLp));
    memset(f->bias, 0, sizeof(f->bias));
    matrix3SetToScaledIdentity(f->biasP0, f->biasP);

    for (size_t i = 0; i < 6; i++) {
        f->accLpState[i] = NAN;
        f->restGyrLpState[i] = NAN;
        f->restAccLpState[i] = NAN;
    }
    for (size_t i = 0; i < 18; i++) f->motionBiasEstRLpState[i] = NAN;
    for (size_t i = 0; i < 4; i++) f->motionBiasEstBiasLpState[i] = NAN;
    for (size_t i = 0; i < 3; i++) {
        f->restLastGyrLp[i] = NAN;
        f->restLastAccLp[i] = 0.0f;
    }
    f->restLastSquaredDeviations[0] = f->restLastSquaredDeviations[1] = 0.0f;
    f->restT = 0.0f;

    f->pitch = 0.0f; f->roll = 0.0f; f->yaw = 0.0f;
    f->yaw_laps = 0.0f; f->last_yaw = 0.0f; f->YawTotalAngle = 0.0f;
    f->lastAccCorrAngularRate = 0.0f;
}

void vqf_update(struct VQF_FILTER_t *f, float gx, float gy, float gz, float ax, float ay, float az)
{
    vqf_real_t gyr[3] = {gx, gy, gz};
    vqf_real_t acc[3] = {ax, ay, az};

    /* ----------------- 更新陀螺仪 ----------------- */
    if (f->restBiasEstEnabled) {
        filterVec(gyr, 3, f->restFilterTau, f->gyrTs, f->restGyrLpB, f->restGyrLpA,
                  f->restGyrLpState, f->restLastGyrLp);
        f->restLastSquaredDeviations[0] = vqf_square(gyr[0] - f->restLastGyrLp[0])
                + vqf_square(gyr[1] - f->restLastGyrLp[1]) + vqf_square(gyr[2] - f->restLastGyrLp[2]);

        vqf_real_t biasClip = f->biasClip * (M_PIf / 180.0f);
        if (f->restLastSquaredDeviations[0] >= vqf_square(f->restThGyr * (M_PIf / 180.0f))
                || fabsf(f->restLastGyrLp[0]) > biasClip || fabsf(f->restLastGyrLp[1]) > biasClip
                || fabsf(f->restLastGyrLp[2]) > biasClip) {
            f->restT = 0.0f;
            f->restDetected = false;
        }
    }

    vqf_real_t gyrNoBias[3] = {gyr[0] - f->bias[0], gyr[1] - f->bias[1], gyr[2] - f->bias[2]};
    vqf_real_t gyrNormSq = gyrNoBias[0]*gyrNoBias[0] + gyrNoBias[1]*gyrNoBias[1] + gyrNoBias[2]*gyrNoBias[2];

    if (gyrNormSq > 1e-12f) {
        vqf_real_t gyrNorm = sqrtf(gyrNormSq);
        vqf_real_t half_angle = 0.5f * gyrNorm * f->gyrTs;
        vqf_real_t c, s_norm;

        /* 高精度泰勒展开优化：在 float32 精度极限内完全等价且避免三角函数调用 */
        if (half_angle < 0.1f) {
            vqf_real_t ha2 = half_angle * half_angle;
            c = 1.0f - 0.5f * ha2 + (1.0f / 24.0f) * ha2 * ha2;
            s_norm = (0.5f * f->gyrTs) * (1.0f - (1.0f / 6.0f) * ha2 + (1.0f / 120.0f) * ha2 * ha2);
        } else {
            c = cosf(half_angle);
            s_norm = sinf(half_angle) / gyrNorm;
        }

        vqf_real_t gyrStepQuat[4] = {c, s_norm * gyrNoBias[0], s_norm * gyrNoBias[1], s_norm * gyrNoBias[2]};
        vqf_quatMultiply(f->gyrQuat, gyrStepQuat, f->gyrQuat);
        vqf_normalize4(f->gyrQuat);
    }

    /* ----------------- 更新加速度计 ----------------- */
    if (acc[0] == 0.0f && acc[1] == 0.0f && acc[2] == 0.0f) return;

    if (f->restBiasEstEnabled) {
        filterVec(acc, 3, f->restFilterTau, f->accTs, f->restAccLpB, f->restAccLpA,
                  f->restAccLpState, f->restLastAccLp);
        f->restLastSquaredDeviations[1] = vqf_square(acc[0] - f->restLastAccLp[0])
                + vqf_square(acc[1] - f->restLastAccLp[1]) + vqf_square(acc[2] - f->restLastAccLp[2]);

        if (f->restLastSquaredDeviations[1] >= vqf_square(f->restThAcc)) {
            f->restT = 0.0f;
            f->restDetected = false;
        } else {
            f->restT += f->accTs;
            if (f->restT >= f->restMinT) f->restDetected = true;
        }
    }

    vqf_real_t accEarth[3];
    vqf_quatRotate(f->gyrQuat, acc, accEarth);
    filterVec(accEarth, 3, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->accLpState, f->lastAccLp);

    vqf_quatRotate(f->accQuat, f->lastAccLp, accEarth);
    vqf_normalize3(accEarth);

    vqf_real_t accCorrQuat[4];
    vqf_real_t q_w = sqrtf((accEarth[2] + 1.0f) * 0.5f);
    if (q_w > 1e-6f) {
        vqf_real_t half_inv_qw = 0.5f / q_w;
        accCorrQuat[0] = q_w;
        accCorrQuat[1] =  accEarth[1] * half_inv_qw;
        accCorrQuat[2] = -accEarth[0] * half_inv_qw;
        accCorrQuat[3] = 0.0f;
    } else {
        accCorrQuat[0] = 0.0f; accCorrQuat[1] = 1.0f; accCorrQuat[2] = 0.0f; accCorrQuat[3] = 0.0f;
    }
    vqf_quatMultiply(accCorrQuat, f->accQuat, f->accQuat);
    vqf_normalize4(f->accQuat);

    /* 优化点：移除原无用计算 acosf(accEarth[2]) / f->accTs */

    /* ----------------- 卡尔曼零偏估计 ----------------- */
    if (f->motionBiasEstEnabled || f->restBiasEstEnabled) {
        vqf_real_t biasClip = f->biasClip * (M_PIf / 180.0f);
        vqf_real_t accGyrQuat[4], R[9], biasLp[2];

        vqf_quatMultiply(f->accQuat, f->gyrQuat, accGyrQuat);

        /* 优化点：提取四元数公共乘积项，减少 66% 乘法运算 */
        vqf_real_t q0 = accGyrQuat[0], q1 = accGyrQuat[1], q2 = accGyrQuat[2], q3 = accGyrQuat[3];
        vqf_real_t x2 = q1 + q1, y2 = q2 + q2, z2 = q3 + q3;
        vqf_real_t xx = q1 * x2, yy = q2 * y2, zz = q3 * z2;
        vqf_real_t xy = q1 * y2, xz = q1 * z2, yz = q2 * z2;
        vqf_real_t wx = q0 * x2, wy = q0 * y2, wz = q0 * z2;

        R[0] = 1.0f - (yy + zz);
        R[1] = xy - wz;
        R[2] = xz + wy;
        R[3] = xy + wz;
        R[4] = 1.0f - (xx + zz);
        R[5] = yz - wx;
        R[6] = xz - wy;
        R[7] = yz + wx;
        R[8] = 1.0f - (xx + yy);

        biasLp[0] = R[0]*f->bias[0] + R[1]*f->bias[1] + R[2]*f->bias[2];
        biasLp[1] = R[3]*f->bias[0] + R[4]*f->bias[1] + R[5]*f->bias[2];

        filterVec(R, 9, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->motionBiasEstRLpState, R);
        filterVec(biasLp, 2, f->tauAcc, f->accTs, f->accLpB, f->accLpA, f->motionBiasEstBiasLpState, biasLp);

        vqf_real_t w[3], e[3];
        bool isRestUpdate = false;

        if (f->restDetected && f->restBiasEstEnabled) {
            e[0] = f->restLastGyrLp[0] - f->bias[0];
            e[1] = f->restLastGyrLp[1] - f->bias[1];
            e[2] = f->restLastGyrLp[2] - f->bias[2];
            w[0] = w[1] = w[2] = f->biasRestW;
            isRestUpdate = true;
        } else if (f->motionBiasEstEnabled) {
            vqf_real_t invTs = 1.0f / f->accTs;
            e[0] = -accEarth[1]*invTs + biasLp[0] - (R[0]*f->bias[0] + R[1]*f->bias[1] + R[2]*f->bias[2]);
            e[1] =  accEarth[0]*invTs + biasLp[1] - (R[3]*f->bias[0] + R[4]*f->bias[1] + R[5]*f->bias[2]);
            e[2] = -(R[6]*f->bias[0] + R[7]*f->bias[1] + R[8]*f->bias[2]);
            w[0] = f->biasMotionW; w[1] = f->biasMotionW; w[2] = f->biasVerticalW;
        } else {
            w[0] = -1.0f;
        }

        if (f->biasP[0] < f->biasP0) f->biasP[0] += f->biasV;
        if (f->biasP[4] < f->biasP0) f->biasP[4] += f->biasV;
        if (f->biasP[8] < f->biasP0) f->biasP[8] += f->biasV;

        if (w[0] >= 0.0f) {
            vqf_clip(e, 3, -biasClip, biasClip);
            vqf_real_t K[9];

            if (isRestUpdate) {
                /* 优化点：静止快路径 (R = I)。直接规避 5 次无意义的大矩阵通用乘法 */
                memcpy(K, f->biasP, sizeof(K));
                K[0] += w[0]; K[4] += w[1]; K[8] += w[2];
                matrix3Inv(K, K);
                matrix3Multiply(f->biasP, K, K); // K 此时为卡尔曼增益 K_gain
            } else {
                matrix3MultiplyTpsSecond(f->biasP, R, K);
                matrix3Multiply(R, K, K);
                K[0] += w[0]; K[4] += w[1]; K[8] += w[2];
                matrix3Inv(K, K);
                matrix3MultiplyTpsFirst(R, K, K);
                matrix3Multiply(f->biasP, K, K); // K 此时为卡尔曼增益 K_gain
            }

            /* 更新 bias */
            f->bias[0] += K[0]*e[0] + K[1]*e[1] + K[2]*e[2];
            f->bias[1] += K[3]*e[0] + K[4]*e[1] + K[5]*e[2];
            f->bias[2] += K[6]*e[0] + K[7]*e[1] + K[8]*e[2];

            /* 更新协方差矩阵 P = P - K*R*P */
            if (isRestUpdate) {
                matrix3Multiply(K, f->biasP, K); // R = I
            } else {
                matrix3Multiply(K, R, K);
                matrix3Multiply(K, f->biasP, K);
            }

            for (size_t i = 0; i < 9; i++) f->biasP[i] -= K[i];

            vqf_clip(f->bias, 3, -biasClip, biasClip);
        }
    }
}

void vqf_output(struct VQF_FILTER_t *f)
{
    vqf_quatMultiply(f->accQuat, f->gyrQuat, f->q);

    float q0 = f->q[0], q1 = f->q[1], q2 = f->q[2], q3 = f->q[3];

    float sinp = 2.0f * (q0 * q2 - q1 * q3);
    if (sinp > 1.0f) sinp = 1.0f;
    else if (sinp < -1.0f) sinp = -1.0f;

    f->pitch = asinf(sinp) * RAD2DEG;
    f->roll  = atan2f(2.0f * (q0 * q1 + q2 * q3), 1.0f - 2.0f * (q1 * q1 + q2 * q2)) * RAD2DEG;
    f->yaw   = atan2f(2.0f * (q1 * q2 + q0 * q3), 1.0f - 2.0f * (q2 * q2 + q3 * q3)) * RAD2DEG;

    float yaw_diff = f->yaw - f->last_yaw;
    if (yaw_diff > 180.0f) {
        yaw_diff -= 360.0f;
        f->yaw_laps--;
    } else if (yaw_diff < -180.0f) {
        yaw_diff += 360.0f;
        f->yaw_laps++;
    }
    f->YawTotalAngle += yaw_diff;
    f->last_yaw = f->yaw;
}