#ifndef __INLINE_CURRENT_SENSE_H
#define __INLINE_CURRENT_SENSE_H

#include "main.h"
#include "adc.h"

/** @defgroup InlineCurrentSense_Defines 在线电流采样硬件参数
 *  硬件链路：相线电流 -> 0.01 Ω 采样电阻 (R11/R12) -> INA240A2 (50 V/V, 1.65 V 零偏) -> STM32 12位 ADC
 * @{
 */
#define CS_ADC_VREF        3.3f    /**< ADC 参考电压 VDDA (V)，与 INA240 的 VS/REF2 共用 3.3V */
#define CS_ADC_MAX         4095.0f /**< 12 位 ADC 满量程码值 (2^12 - 1) */
#define CS_SHUNT_W_OHM     0.01265f /**< W 相 R11 等效阻值 (Ω)：10 mΩ 电阻 + 非开尔文走线约 2.3 mΩ（RMS 标定） */
#define CS_SHUNT_V_OHM     0.0100f /**< V 相 R12 标称阻值 (Ω) */
#define CS_AMP_GAIN        50.0f   /**< INA240A2 固定电压放大倍数 (V/V) */
/**< 两相各自单 LSB 对应电流 (A/LSB)：Vref / (4095 * R_shunt * Gain) */
#define CS_ADC_TO_AMP_W    (CS_ADC_VREF / (CS_ADC_MAX * CS_SHUNT_W_OHM * CS_AMP_GAIN))
#define CS_ADC_TO_AMP_V    (CS_ADC_VREF / (CS_ADC_MAX * CS_SHUNT_V_OHM * CS_AMP_GAIN))

#define CS_OFFSET_SAMPLES  128U    /**< 上电静态 0A 零偏校准的连续平均采样次数 */
#define CS_ADC_TIMEOUT_MS  2U      /**< 单次注入组硬件转换等待超时 (ms)，防外设异常死等 */
/** @} */

/**
 * @brief 三相在线电流采样结果结构体
 */
typedef struct
{
  uint16_t raw_w; /**< W 相原始 ADC 码值 [0, 4095] (PA4 / ADC1_IN4 / 注入组 Rank1) */
  uint16_t raw_v; /**< V 相原始 ADC 码值 [0, 4095] (PA5 / ADC1_IN5 / 注入组 Rank2) */
  float    iu;    /**< U 相电流 (A)，硬件无采样电阻，由基尔霍夫定律 -(iv + iw) 反推 */
  float    iv;    /**< V 相电流 (A)，正值表示电流从 DRV8313 流入电机 */
  float    iw;    /**< W 相电流 (A)，正值表示电流从 DRV8313 流入电机 */
} InlineCurrentSense_t;

HAL_StatusTypeDef inline_current_sense_init(float *off_w, float *off_v);
HAL_StatusTypeDef inline_current_sense_read_raw(uint16_t *raw_w, uint16_t *raw_v);
HAL_StatusTypeDef inline_current_sense_read(InlineCurrentSense_t *out);

#endif
