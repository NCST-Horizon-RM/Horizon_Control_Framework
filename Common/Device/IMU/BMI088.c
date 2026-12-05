//
// 由 CaoKangqi 创建于 2026/7/6。
//
#include "BMI088.h"

#include <string.h>
#include "BSP_DWT.h"

float acc_res = 0;
float gyr_res = 0;

/* 设备状态仅由 CPU 访问，可以继续放在 DTCM 或 CCM 中。 */
#define ACCEL_CS(state) BSP_SPI_Accel_CS(state)
#define GYRO_CS(state) BSP_SPI_Gyro_CS(state)
#define BMI088_DEG2RAD 0.01745329251994329577f

enum { BMI_IDLE, BMI_GYRO, BMI_ACCEL, BMI_TEMP };
static uint8_t initialized;
static uint8_t acquisition_phase;
static uint8_t io_error;
static uint8_t staging_raw[14];
static uint8_t latest_raw[14];
static float latest_acc_res, latest_gyr_res;
static uint32_t consumed_sequence;
static BMI088_DMAStats dma_stats;

static void BMI088_DataReadyISR(void);

static void BMI088_StartPhase(void);
static void BMI088_DMAComplete(const uint8_t *rx, uint16_t size, BSP_SPI_Status_t status) {
    if (!initialized || acquisition_phase == BMI_IDLE) return;
    if (status != BSP_SPI_OK || rx == NULL) {
        ++dma_stats.errors;
        acquisition_phase = BMI_IDLE;
        return; /* 恢复回调可能在任务上下文执行，此处不通知 APP。 */
    }
    if (acquisition_phase == BMI_GYRO && size == 7) {
        memcpy(staging_raw, rx + 1, 6);
        acquisition_phase = BMI_ACCEL;
    } else if (acquisition_phase == BMI_ACCEL && size == 8) {
        memcpy(staging_raw + 6, rx + 2, 6);
        acquisition_phase = BMI_TEMP;
    } else if (acquisition_phase == BMI_TEMP && size == 4) {
        memcpy(staging_raw + 12, rx + 2, 2);
        /* BSP 在短临界区内顺序执行完成回调。
         * 先发布完整的 14 字节原始帧，再调用原 APP 的通知接口。 */
        memcpy(latest_raw, staging_raw, sizeof(latest_raw));
        latest_acc_res = acc_res;
        latest_gyr_res = gyr_res;
        ++dma_stats.frames;
        dma_stats.valid = 1;
        acquisition_phase = BMI_IDLE;
        BSP_SPI_NotifyReadyFromISR();
        return;
    } else {
        ++dma_stats.errors;
        acquisition_phase = BMI_IDLE;
        return;
    }
    BMI088_StartPhase();
}

static void BMI088_StartPhase(void) {
    uint8_t tx[8] = {0}; /* BSP 会立即复制发送数据，DMA 不直接访问该栈数组。 */
    uint16_t length;
    BSP_SPI_Target target;
    if (acquisition_phase == BMI_GYRO) {
        tx[0] = REG_GYRO_X_L | 0x80;
        length = 7;
        target = BSP_SPI_GYRO;
    } else {
        tx[0] = (acquisition_phase == BMI_ACCEL ? REG_ACC_XOUT_L : REG_TEMP_M) | 0x80;
        length = acquisition_phase == BMI_ACCEL ? 8 : 4;
        target = BSP_SPI_ACCEL;
    }
    if (BSP_SPI_TransferDMA(target, tx, length, BMI088_DMAComplete) != BSP_SPI_OK) {
        ++dma_stats.errors;
        acquisition_phase = BMI_IDLE;
    }
}

static void BMI088_DataReadyISR(void) {
    uint32_t key = BSP_SPI_EnterCritical();
    if (initialized) {
        if (acquisition_phase == BMI_IDLE) {
            acquisition_phase = BMI_GYRO;
            BMI088_StartPhase();
        } else {
            ++dma_stats.missed_drdy; /* 只采集最新数据，不积压过期的采集请求。 */
        }
    }
    BSP_SPI_ExitCritical(key);
}

static uint8_t BMI088_Pause(void) {
    uint32_t key = BSP_SPI_EnterCritical();
    uint8_t resume = initialized;
    initialized = 0;
    dma_stats.valid = 0;
    BSP_SPI_ExitCritical(key);
    BSP_SPI_Status_t result = BSP_SPI_AbortDMA();
    key = BSP_SPI_EnterCritical();
    acquisition_phase = BMI_IDLE;
    /* 总线可能已被超时恢复流程占用。此时尚未改动寄存器，
     * 保留原配置，待恢复完成后继续采集。 */
    if (result != BSP_SPI_OK) initialized = resume;
    BSP_SPI_ExitCritical(key);
    return result == BSP_SPI_OK;
}

/* 内部接口：写加速度计寄存器。 */
static void Accel_WriteReg(uint8_t reg, uint8_t val) {
    uint8_t cmd[2] = {reg & 0x7F, val};
    BSP_SPI_Accel_CS(0);
    if (BSP_SPI_Transmit(cmd, 2, 10) != BSP_SPI_OK) io_error = 1;
    BSP_SPI_Accel_CS(1);
}

/* 内部接口：读加速度计寄存器。 */
static uint8_t Accel_ReadReg(uint8_t reg) {
    uint8_t addr = reg | 0x80;
    uint8_t val[2] = {0};
    BSP_SPI_Accel_CS(0);
    if (BSP_SPI_Transmit(&addr, 1, 10) != BSP_SPI_OK) io_error = 1;
    if (BSP_SPI_Receive(val, 2, 10) != BSP_SPI_OK) io_error = 1;
    BSP_SPI_Accel_CS(1);
    return val[1];
}

/* 内部接口：写陀螺仪寄存器。 */
static void Gyro_WriteReg(uint8_t reg, uint8_t val) {
    uint8_t cmd[2] = {reg & 0x7F, val};
    BSP_SPI_Gyro_CS(0);
    if (BSP_SPI_Transmit(cmd, 2, 10) != BSP_SPI_OK) io_error = 1;
    BSP_SPI_Gyro_CS(1);
}

/* 内部接口：读陀螺仪寄存器。 */
static uint8_t Gyro_ReadReg(uint8_t reg) {
    uint8_t addr = reg | 0x80, val = 0;
    BSP_SPI_Gyro_CS(0);
    if (BSP_SPI_Transmit(&addr, 1, 10) != BSP_SPI_OK) io_error = 1;
    if (BSP_SPI_Receive(&val, 1, 10) != BSP_SPI_OK) io_error = 1;
    BSP_SPI_Gyro_CS(1);
    return val;
}

static void BMI088_ConfigureFormat(AccelODR_t a_odr, AccelFS_t a_fsr,
                                   GyroODR_BW_t g_odr_bw, GyroFS_t g_fsr);

uint8_t BMI088_Init(void) {
    if (!BMI088_Pause()) return 3;
    io_error = 0;
    uint8_t dummy = 0;
    // ================= Accel 启动流修正 =================
    // 1. 向 Accel 发送盲读，强制使其从 I2C 切换为 SPI 模式
    ACCEL_CS(0);
    uint8_t dummy_addr = REG_ACC_CHIP_ID | 0x80;
    if (BSP_SPI_Transmit(&dummy_addr, 1, 10) != BSP_SPI_OK) io_error = 1;
    if (BSP_SPI_Receive(&dummy, 1, 10) != BSP_SPI_OK) io_error = 1; // 触发 CSB1 上升沿
    ACCEL_CS(1);
    DWT_Delay_ms(5);
    // 2. 检查 Accel 芯片 ID
    if (Accel_ReadReg(REG_ACC_CHIP_ID) != BMI088_ACC_CHIP_ID_VAL) {
        return 1;
    }
    // 3. Accel 软复位
    Accel_WriteReg(REG_ACC_SOFTRESET, BMI088_SOFTRESET_VAL);
    DWT_Delay_ms(50);
    // 软复位可能恢复为 I2C 模式，再次执行一次丢弃结果的 SPI 访问。
    (void)Accel_ReadReg(REG_ACC_CHIP_ID);
    if (Accel_ReadReg(REG_ACC_CHIP_ID) != BMI088_ACC_CHIP_ID_VAL) return 1;

    // 先写 ACC_PWR_CONF(0x7C) = 0x00，从挂起切到活动
    Accel_WriteReg(REG_ACC_PWR_CONF, 0x00);
    DWT_Delay_ms(10);
    // 再写 ACC_PWR_CTRL(0x7D) = 0x04，开启加速度计主电源
    Accel_WriteReg(REG_ACC_PWR_CTRL, 0x04);
    DWT_Delay_ms(50);
    // ================= Gyro 启动流 =================
    // 5. 检查 Gyro 芯片 ID
    if (Gyro_ReadReg(REG_GYRO_CHIP_ID) != BMI088_GYRO_CHIP_ID_VAL) {
        return 2;
    }
    // 6. Gyro 软复位
    Gyro_WriteReg(REG_GYRO_SOFTRESET, BMI088_SOFTRESET_VAL);
    DWT_Delay_ms(50);
    // 7. 唤醒 Gyro (写 0x00 进入 Normal Mode)
    Gyro_WriteReg(REG_GYRO_LPM1, 0x00);
    DWT_Delay_ms(30);  // Gyro 唤醒需要 30ms 稳定
    // 8. 配置量程与采样率
    BMI088_ConfigureFormat(ACC_ODR_1600Hz, ACCEL_FS_6G, GYR_ODR_1000Hz_BW_116Hz, GYRO_FS_2000DPS);

    // ================= 中断配置 =================
    // Accel INT1: 推挽输出(0<<1), 低电平有效(0<<2), 开启中断(1<<3)
    Accel_WriteReg(REG_ACC_INT1_IO_CTRL, 0x08);
    Accel_WriteReg(REG_ACC_INT_MAP_DATA, (1 << 2)); // 映射 DRDY 到 INT1
    // Gyro INT3: 推挽输出, 低电平有效 -> 对应 0x00
    Gyro_WriteReg(REG_GYRO_INT3_INT4_IO_CONF, 0x00);
    Gyro_WriteReg(REG_GYRO_CTRL, 0x80);             // 开启 Gyro 的 DRDY
    Gyro_WriteReg(REG_GYRO_INT3_INT4_IO_MAP, 0x01); // 映射 DRDY 到 INT3

    if (io_error) return 3;
    BSP_SPI_RegisterDataReadyCallback(BMI088_DataReadyISR);
    uint32_t key = BSP_SPI_EnterCritical();
    initialized = 1;
    BSP_SPI_ExitCritical(key);
    return 0;
}

static void BMI088_ConfigureFormat(AccelODR_t a_odr, AccelFS_t a_fsr, GyroODR_BW_t g_odr_bw, GyroFS_t g_fsr) {
    // 配置加速度计，位 7 必须置 1。
    Accel_WriteReg(REG_ACC_CONF, 0x80 | (0x02 << 4) | a_odr);
    Accel_WriteReg(REG_ACC_RANGE, a_fsr);

    // 配置陀螺仪，位 7 必须置 1。
    Gyro_WriteReg(REG_GYRO_BANDWIDTH, 0x80 | g_odr_bw);
    Gyro_WriteReg(REG_GYRO_RANGE, g_fsr);

    // 计算原始数据到物理量的转换系数。
    acc_res = (3.0f * (float)(1 << a_fsr)) / 32768.0f * 9.81f; // 对应加速度量程 3G、6G、12G、24G。
    gyr_res = (2000.0f / (float)(1 << g_fsr)) / 32768.0f * BMI088_DEG2RAD; // 2000, 1000, 500...
}

/* 运行中修改采样配置时，先取消当前帧，再访问寄存器。 */
void BMI088_SetFormat(AccelODR_t a_odr, AccelFS_t a_fsr, GyroODR_BW_t g_odr_bw, GyroFS_t g_fsr) {
    uint8_t resume = initialized;
    if (!BMI088_Pause()) return;
    io_error = 0;
    BMI088_ConfigureFormat(a_odr, a_fsr, g_odr_bw, g_fsr);
    uint32_t key = BSP_SPI_EnterCritical();
    initialized = resume && !io_error;
    BSP_SPI_ExitCritical(key);
}

uint8_t BMI088_IsDataReady(void) {
    if (!initialized) return 0;
    if (!BSP_SPI_IRQCallbackRegistered()) return Accel_ReadReg(REG_ACC_STATUS) & 0x80;
    uint32_t key = BSP_SPI_EnterCritical();
    uint8_t ready = dma_stats.valid && dma_stats.frames != consumed_sequence;
    BSP_SPI_ExitCritical(key);
    return ready;
}

static void BMI088_ResolveWithScale(const uint8_t raw[14], float a_scale, float g_scale,
                                  float gyro[3], float accel[3], float *temperature) {
    for (unsigned i = 0; i < 3; ++i) {
        if (gyro != NULL)
            gyro[i] = (int16_t)((uint16_t)raw[2*i] | ((uint16_t)raw[2*i+1] << 8)) * g_scale;
        if (accel != NULL)
            accel[i] = (int16_t)((uint16_t)raw[6+2*i] | ((uint16_t)raw[7+2*i] << 8)) * a_scale;
    }
    int16_t temp = (int16_t)(((uint16_t)raw[12] << 3) | (raw[13] >> 5));
    if (temp > 1023) temp -= 2048;
    if (temperature != NULL) *temperature = temp * 0.125f + 23.0f;
}

void BMI088_ResolveRaw(const uint8_t raw_data[14], float gyro[3], float accel[3], float *temperature) {
    if (raw_data != NULL)
        BMI088_ResolveWithScale(raw_data, acc_res, gyr_res, gyro, accel, temperature);
}

/* APP 注册通知回调前，保留原有的阻塞式寄存器读取方式。 */
static uint8_t BMI088_ReadRegisters(BSP_SPI_Target target, uint8_t reg,
                                    uint8_t *rx, uint16_t size) {
    uint8_t addr = reg | 0x80;
    if (target == BSP_SPI_ACCEL) ACCEL_CS(0); else GYRO_CS(0);
    BSP_SPI_Status_t result = BSP_SPI_Transmit(&addr, 1, 10);
    if (result == BSP_SPI_OK) result = BSP_SPI_Receive(rx, size, 10);
    if (target == BSP_SPI_ACCEL) ACCEL_CS(1); else GYRO_CS(1);
    return result == BSP_SPI_OK;
}

void BMI088_read(float gyro[3], float accel[3], float *temperature) {
    uint8_t raw[14];
    float a_scale, g_scale;
    uint32_t key = BSP_SPI_EnterCritical();
    if (BSP_SPI_IRQCallbackRegistered()) {
        uint8_t valid = dma_stats.valid;
        if (valid) {
            memcpy(raw, latest_raw, sizeof(raw));
            a_scale = latest_acc_res;
            g_scale = latest_gyr_res;
            consumed_sequence = dma_stats.frames;
        }
        BSP_SPI_ExitCritical(key);
        /* 不向调用者提供半帧，也不注入零值或 NaN。
         * 首个完整帧尚未就绪时，保留调用者原有的输出值。 */
        if (valid) BMI088_ResolveWithScale(raw, a_scale, g_scale, gyro, accel, temperature);
        return;
    }
    BSP_SPI_ExitCritical(key);
    if (!initialized) return;
    uint8_t a[7], g[6], t[3];
    if (!BMI088_ReadRegisters(BSP_SPI_ACCEL, REG_ACC_XOUT_L, a, sizeof(a)) ||
        !BMI088_ReadRegisters(BSP_SPI_GYRO, REG_GYRO_X_L, g, sizeof(g)) ||
        !BMI088_ReadRegisters(BSP_SPI_ACCEL, REG_TEMP_M, t, sizeof(t))) return;
    memcpy(raw, g, 6);
    memcpy(raw + 6, a + 1, 6);
    memcpy(raw + 12, t + 1, 2);
    BMI088_ResolveRaw(raw, gyro, accel, temperature);
}

void BMI088_Read_Fast(float gyro[3], float accel[3], float *temperature) {
    BMI088_read(gyro, accel, temperature);
}

void BMI088_GetDMAStats(BMI088_DMAStats *stats) {
    if (stats == NULL) return;
    uint32_t key = BSP_SPI_EnterCritical();
    *stats = dma_stats;
    BSP_SPI_ExitCritical(key);
}
