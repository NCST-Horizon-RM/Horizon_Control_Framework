//
// 由 CaoKangqi 创建于 2026/6/13。
//

#ifndef F4_FRAMEWORK_BSP_SPI_H
#define F4_FRAMEWORK_BSP_SPI_H

#include <stdint.h>

typedef enum {
    BSP_SPI_OK = 0,
    BSP_SPI_ERROR,
    BSP_SPI_BUSY
} BSP_SPI_Status_t;

// 提供给 BMI088 的片选控制接口
void BSP_SPI_Accel_CS(uint8_t state);
void BSP_SPI_Gyro_CS(uint8_t state);

BSP_SPI_Status_t BSP_SPI_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout);
BSP_SPI_Status_t BSP_SPI_Receive(uint8_t *data, uint16_t size, uint32_t timeout);

/* 仅在完整帧接收成功后从中断上下文通知。 */
void BSP_SPI_RegisterIRQCallback(void (*callback)(void));
uint8_t BSP_SPI_IRQCallbackRegistered(void);
void BSP_SPI_RegisterDataReadyCallback(void (*callback)(void));
void BSP_SPI_NotifyReadyFromISR(void);

typedef enum { BSP_SPI_ACCEL, BSP_SPI_GYRO } BSP_SPI_Target;
/* 成功回调在 SPI 完成中断中执行；错误回调由超时监测定时器在停止 DMA 后执行。
 * 接收缓冲由 BSP 持有，仅在回调期间有效。请求被拒绝时不调用回调。
 * 错误回调不允许调用 RTOS 的 FromISR 接口。 */
typedef void (*BSP_SPI_DMACallback)(const uint8_t *rx, uint16_t size, BSP_SPI_Status_t status);
typedef struct {
    uint32_t started, completed, errors, timeouts, recovery_failures;
} BSP_SPI_DMAStats;

/* 返回前复制发送数据，单次最多 32 字节，片选由 BSP 管理。
 * 异步使用前须通过 RegisterIRQCallback 注册回调并启动超时监测。 */
BSP_SPI_Status_t BSP_SPI_TransferDMA(BSP_SPI_Target target, const uint8_t *tx,
                                    uint16_t size, BSP_SPI_DMACallback callback);
BSP_SPI_Status_t BSP_SPI_AbortDMA(void); /* 仅在任务上下文调用，同时取消待执行的传输回调。 */
void BSP_SPI_GetDMAStats(BSP_SPI_DMAStats *stats);
uint32_t BSP_SPI_EnterCritical(void);
void BSP_SPI_ExitCritical(uint32_t key);

#endif //F4_FRAMEWORK_BSP_SPI_H
