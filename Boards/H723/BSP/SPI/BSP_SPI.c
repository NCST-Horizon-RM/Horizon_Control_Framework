#include "BSP_SPI.h"
#include "main.h"

#include <string.h>
#include "FreeRTOS.h"
#include "timers.h"

extern SPI_HandleTypeDef hspi2;

static void SPI_CachePrepare(uint8_t *tx, uint8_t *rx) {
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
        SCB_CleanDCache_by_Addr((uint32_t *)tx, 32);
        SCB_CleanInvalidateDCache_by_Addr((uint32_t *)rx, 32);
    }
    __DSB();
}

static void SPI_CacheComplete(uint8_t *rx) {
    if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U)
        SCB_InvalidateDCache_by_Addr((uint32_t *)rx, 32);
    __DSB();
}

enum { SPI_IDLE, SPI_ACTIVE, SPI_FAULT, SPI_RECOVERING };
static volatile uint8_t spi_phase;
static uint32_t spi_started_ms;
static uint16_t spi_length;
static BSP_SPI_DMACallback spi_done;
static void (*imu_irq_callback)(void);
static void (*imu_drdy_callback)(void);
static uint8_t watchdog_started;
static StaticTimer_t watchdog_storage;
static TimerHandle_t watchdog_timer;
static BSP_SPI_DMAStats spi_stats;
static uint8_t spi_tx[32] __attribute__((section(".RAM_D2"), aligned(32)));
static uint8_t spi_rx[32] __attribute__((section(".RAM_D2"), aligned(32)));

uint32_t BSP_SPI_EnterCritical(void) {
    uint32_t key = __get_PRIMASK();
    __disable_irq();
    return key;
}

void BSP_SPI_ExitCritical(uint32_t key) { __set_PRIMASK(key); }

void BSP_SPI_Accel_CS(uint8_t state) {
    HAL_GPIO_WritePin(ACC_CS_GPIO_Port, ACC_CS_Pin, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void BSP_SPI_Gyro_CS(uint8_t state) {
    HAL_GPIO_WritePin(GYRO_CS_GPIO_Port, GYRO_CS_Pin, state ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void SPI_Deselect(void) {
    BSP_SPI_Accel_CS(1);
    BSP_SPI_Gyro_CS(1);
}

BSP_SPI_Status_t BSP_SPI_Transmit(const uint8_t *data, uint16_t size, uint32_t timeout) {
    if (spi_phase != SPI_IDLE) return BSP_SPI_BUSY;
    return HAL_SPI_Transmit(&hspi2, (uint8_t *)data, size, timeout) == HAL_OK
        ? BSP_SPI_OK : BSP_SPI_ERROR;
}

BSP_SPI_Status_t BSP_SPI_Receive(uint8_t *data, uint16_t size, uint32_t timeout) {
    if (spi_phase != SPI_IDLE) return BSP_SPI_BUSY;
    return HAL_SPI_Receive(&hspi2, data, size, timeout) == HAL_OK
        ? BSP_SPI_OK : BSP_SPI_ERROR;
}

static uint8_t SPI_DMAStopped(void) {
    SPI_HandleTypeDef *h = &hspi2;
    return h->hdmarx != NULL && h->hdmatx != NULL &&
        !(((DMA_Stream_TypeDef *)h->hdmarx->Instance)->CR & DMA_SxCR_EN) &&
        !(((DMA_Stream_TypeDef *)h->hdmatx->Instance)->CR & DMA_SxCR_EN);
}

/* 仅在任务上下文执行。退出临界区前先进入恢复状态，避免 HAL 停止 DMA 时被 DRDY 启动新事务。
 * 两路 DMA 都要检查并停止，防止 HAL 启动失败后只留下一路运行。 */
static BSP_SPI_Status_t SPI_AbortHardware(void) {
    SPI_HandleTypeDef *h = &hspi2;
    HAL_StatusTypeDef result = HAL_SPI_Abort(h);
    DMA_HandleTypeDef *dma[2] = {h->hdmarx, h->hdmatx};
    for (unsigned i = 0; i < 2; ++i) {
        if (dma[i] == NULL) continue;
        DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)dma[i]->Instance;
        if ((stream->CR & DMA_SxCR_EN) || dma[i]->State == HAL_DMA_STATE_BUSY) {
            if (HAL_DMA_Abort(dma[i]) != HAL_OK) result = HAL_ERROR;
        }
    }
    SPI_Deselect();
    return result == HAL_OK && SPI_DMAStopped() && h->State == HAL_SPI_STATE_READY
        ? BSP_SPI_OK : BSP_SPI_ERROR;
}

BSP_SPI_Status_t BSP_SPI_AbortDMA(void) {
    if (__get_IPSR() != 0U) return BSP_SPI_ERROR;
    uint32_t key = BSP_SPI_EnterCritical();
    if (spi_phase == SPI_RECOVERING) {
        BSP_SPI_ExitCritical(key);
        return BSP_SPI_BUSY;
    }
    spi_done = NULL; /* 主动取消传输后，不再调用原传输的回调。 */
    if (spi_phase == SPI_IDLE && SPI_DMAStopped() &&
        hspi2.State == HAL_SPI_STATE_READY) {
        SPI_Deselect();
        BSP_SPI_ExitCritical(key);
        return BSP_SPI_OK;
    }
    spi_phase = SPI_RECOVERING;
    BSP_SPI_ExitCritical(key);
    BSP_SPI_Status_t result = SPI_AbortHardware();
    key = BSP_SPI_EnterCritical();
    spi_phase = result == BSP_SPI_OK ? SPI_IDLE : SPI_FAULT;
    if (result != BSP_SPI_OK) ++spi_stats.recovery_failures;
    BSP_SPI_ExitCritical(key);
    return result;
}

static void SPI_Watchdog(TimerHandle_t timer) {
    (void)timer;
    uint32_t key = BSP_SPI_EnterCritical();
    if (spi_phase == SPI_ACTIVE && (uint32_t)(HAL_GetTick() - spi_started_ms) >= 5U) {
        spi_phase = SPI_FAULT;
        ++spi_stats.timeouts;
    }
    if (spi_phase != SPI_FAULT) {
        BSP_SPI_ExitCritical(key);
        return;
    }
    spi_phase = SPI_RECOVERING;
    BSP_SPI_ExitCritical(key);
    BSP_SPI_Status_t result = SPI_AbortHardware();
    key = BSP_SPI_EnterCritical();
    if (result == BSP_SPI_OK) {
        BSP_SPI_DMACallback callback = spi_done;
        spi_done = NULL;
        spi_phase = SPI_IDLE;
        /* 错误回调在任务上下文执行，与成功完成的中断回调不同。
         * 此处只复位设备采集状态，不调用 APP 的中断通知函数。 */
        if (callback != NULL) callback(NULL, 0, BSP_SPI_ERROR);
    } else {
        ++spi_stats.recovery_failures;
        spi_phase = SPI_FAULT; /* 停止失败时保持故障状态，后续停止成功前禁止复用缓冲区。 */
    }
    BSP_SPI_ExitCritical(key);
}

void BSP_SPI_RegisterIRQCallback(void (*callback)(void)) {
    /* 在 IMU 任务中注册回调。使用静态软件定时器，
     * 不分配堆内存、不新增任务，阻塞式 HAL 恢复操作放在任务上下文执行。 */
    if (callback != NULL && !watchdog_started) {
        if (watchdog_timer == NULL)
            watchdog_timer = xTimerCreateStatic("SPI DMA", pdMS_TO_TICKS(2), pdTRUE,
                                                NULL, SPI_Watchdog, &watchdog_storage);
        if (watchdog_timer == NULL || xTimerStart(watchdog_timer, 0) != pdPASS) {
            ++spi_stats.recovery_failures;
            return; /* 超时监测未启动时，不允许启用 DMA 采集。 */
        }
        watchdog_started = 1;
    }
    uint32_t key = BSP_SPI_EnterCritical();
    imu_irq_callback = callback;
    /* 传感器 DRDY 为低有效。 */
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GYRO_INT_Pin;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GYRO_INT_GPIO_Port, &gpio);
    HAL_NVIC_SetPriority(SPI2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(SPI2_IRQn);
    BSP_SPI_ExitCritical(key);
}

uint8_t BSP_SPI_IRQCallbackRegistered(void) { return imu_irq_callback != NULL; }

void BSP_SPI_RegisterDataReadyCallback(void (*callback)(void)) {
    uint32_t key = BSP_SPI_EnterCritical();
    imu_drdy_callback = callback;
    BSP_SPI_ExitCritical(key);
}

void BSP_SPI_NotifyReadyFromISR(void) {
    if (__get_IPSR() != 0U && imu_irq_callback != NULL) imu_irq_callback();
}

BSP_SPI_Status_t BSP_SPI_TransferDMA(BSP_SPI_Target target, const uint8_t *tx,
                                    uint16_t size, BSP_SPI_DMACallback callback) {
    if (tx == NULL || callback == NULL || size == 0 || size > sizeof(spi_tx) ||
        (target != BSP_SPI_ACCEL && target != BSP_SPI_GYRO)) return BSP_SPI_ERROR;
    if (!watchdog_started) return BSP_SPI_ERROR;
    uint32_t key = BSP_SPI_EnterCritical();
    if (spi_phase != SPI_IDLE) {
        BSP_SPI_ExitCritical(key);
        return BSP_SPI_BUSY;
    }
    if (!SPI_DMAStopped() || hspi2.State != HAL_SPI_STATE_READY) {
        spi_phase = SPI_FAULT;
        BSP_SPI_ExitCritical(key);
        return BSP_SPI_ERROR;
    }
    /* 显式填充发送缓冲，不依赖启动清零，兼容 NOLOAD 内存段。 */
    memset(spi_tx, 0, sizeof(spi_tx));
    memcpy(spi_tx, tx, size);
    SPI_CachePrepare(spi_tx, spi_rx);
    spi_done = callback;
    spi_length = size;
    spi_started_ms = HAL_GetTick();
    spi_phase = SPI_ACTIVE;
    SPI_Deselect();
    if (target == BSP_SPI_ACCEL) BSP_SPI_Accel_CS(0);
    else BSP_SPI_Gyro_CS(0);
    HAL_StatusTypeDef result = HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx, spi_rx, size);
    if (result != HAL_OK) {
        ++spi_stats.errors;
        spi_done = NULL; /* 启动失败的请求通过返回值报错，不再额外调用回调。 */
        spi_phase = SPI_FAULT; /* HAL 可能已启动一路 DMA，交给恢复流程统一停止。 */
        SPI_Deselect();
    } else {
        ++spi_stats.started;
        __HAL_DMA_DISABLE_IT(hspi2.hdmarx, DMA_IT_HT);
        __HAL_DMA_DISABLE_IT(hspi2.hdmatx, DMA_IT_HT);
    }
    BSP_SPI_ExitCritical(key);
    return result == HAL_OK ? BSP_SPI_OK : BSP_SPI_ERROR;
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi) {
    if (hspi != &hspi2) return;
    uint32_t key = BSP_SPI_EnterCritical();
    if (spi_phase == SPI_ACTIVE) {
        /* 同优先级下，RX 中断可能先于待处理的 TX 中断执行。
         * 接续下一段前先处理 TX 完成事件，避免其 HAL 句柄仍处于忙状态。 */
        if (hspi->hdmatx->State == HAL_DMA_STATE_BUSY)
            HAL_DMA_IRQHandler(hspi->hdmatx);
        if (spi_phase != SPI_ACTIVE || !SPI_DMAStopped() ||
            hspi->hdmatx->State != HAL_DMA_STATE_READY) {
            ++spi_stats.errors;
            spi_phase = SPI_FAULT;
            SPI_Deselect();
            BSP_SPI_ExitCritical(key);
            return;
        }
        /* H7 普通 DMA 模式通过 SPI EOT 中断进入此处，不能只按 DMA 传输完成判断事务结束。 */
        SPI_CacheComplete(spi_rx);
        SPI_Deselect();
        BSP_SPI_DMACallback callback = spi_done;
        spi_done = NULL;
        spi_phase = SPI_IDLE;
        ++spi_stats.completed;
        if (callback != NULL) callback(spi_rx, spi_length, BSP_SPI_OK);
    }
    BSP_SPI_ExitCritical(key);
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
    if (hspi != &hspi2) return;
    uint32_t key = BSP_SPI_EnterCritical();
    if (spi_phase == SPI_ACTIVE) {
        ++spi_stats.errors;
        spi_phase = SPI_FAULT;
        SPI_Deselect();
    }
    BSP_SPI_ExitCritical(key);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin != GYRO_INT_Pin) return;
    if (imu_irq_callback != NULL && imu_drdy_callback != NULL) imu_drdy_callback();
}

void BSP_SPI_GetDMAStats(BSP_SPI_DMAStats *stats) {
    if (stats == NULL) return;
    uint32_t key = BSP_SPI_EnterCritical();
    *stats = spi_stats;
    BSP_SPI_ExitCritical(key);
}
