#include "InlineCurrentSense.h"

/**
 * 静态 0A 零偏码值（理想值 = 4095 / 2 ≈ 2048，对应 INA240 输出 1.65V）
 * 实际值受运放失调电压与 ADC 零漂影响，在 inline_current_sense_init() 中实测覆盖
 */
static float s_off_w = 2048.0f; /**< W 相 (PA4 / U7) 实测 0A 零偏码值 */
static float s_off_v = 2048.0f; /**< V 相 (PA5 / U8) 实测 0A 零偏码值 */

/**
 * 25 kHz TIM2_TRGO 硬件触发 JEOC 中断累加缓冲（主循环 1 kHz 读取时约平均 25 拍）
 */
static volatile uint32_t s_acc_w   = 0U; /**< W 相原始码值累加和 */
static volatile uint32_t s_acc_v   = 0U; /**< V 相原始码值累加和 */
static volatile uint32_t s_acc_cnt = 0U; /**< 本周期已累计的硬件触发采样次数 */

/**
 * @brief  原子取出并清零中断累加器（短关中断防止读写 32 位累加值时被 25 kHz 中断撕裂）
 * @param[out] sum_w W 相累计和输出
 * @param[out] sum_v V 相累计和输出
 * @retval 本次取出的累计采样次数
 */
static uint32_t fetch_and_clear_acc(uint32_t *sum_w, uint32_t *sum_v)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();

  *sum_w       = s_acc_w;
  *sum_v       = s_acc_v;
  uint32_t cnt = s_acc_cnt;
  s_acc_w      = 0U;
  s_acc_v      = 0U;
  s_acc_cnt    = 0U;

  if (!primask)
  {
    __enable_irq();
  }
  return cnt;
}

/**
 * @brief  25 kHz ADC1 注入组转换完成中断处理函数（由 ADC1_2_IRQHandler 直接调用）
 * @note   仅读取 JDR1/JDR2 并累加，耗时 < 2 us，确保不拖慢无 FPU Cortex-M3 主循环
 */
void inline_current_sense_irq_handler(void)
{
  /*绕过HAL库直接读取注入数据寄存器，把中断耗时压到 小于 2 us*/
  s_acc_w += (uint16_t)hadc1.Instance->JDR1; //直接读取 STM32 ADC1 的注入数据寄存器 1 和 2，分别对应 W 相和 V 相的相线电流
  s_acc_v += (uint16_t)hadc1.Instance->JDR2;
  s_acc_cnt++;
}

/**
 * @brief  初始化在线电流采样：ADC 自校准 -> 启动 TIM2_TRGO 硬件触发中断 -> 标定 0A 零偏
 * @note   必须在 DRV_EN 拉低（电机无电流）且 TIM2 已启动输出（CCR=0 或零电压）时调用，
 *         保证在真实 25 kHz PWM 硬件触发链路下标定出准确 0A 中点。
 * @param[out] off_w 可选，输出标定得到的 W 相零偏码值（不需要可传 NULL）
 * @param[out] off_v 可选，输出标定得到的 V 相零偏码值（不需要可传 NULL）
 * @retval HAL_StatusTypeDef HAL 状态码
 */
HAL_StatusTypeDef inline_current_sense_init(float *off_w, float *off_v)
{
  HAL_StatusTypeDef ret;
  uint32_t sum_w = 0U;
  uint32_t sum_v = 0U;
  uint32_t cnt;
  uint32_t tickstart;

  /* 1. STM32F103 上电先做一次 ADC 硬件自校准（此时尚未开启 JEXTTRIG，不会被 TIM2 打断） */
  ret = HAL_ADCEx_Calibration_Start(&hadc1);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* 2. 清空累加器并开启注入组外部触发 (T2_TRGO) + JEOC 中断 */
  (void)fetch_and_clear_acc(&sum_w, &sum_v);
  ret = HAL_ADCEx_InjectedStart_IT(&hadc1);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* 3. 等待 25 kHz 硬件中断累计满 CS_OFFSET_SAMPLES (128 拍 ≈ 5.1 ms)，带超时保护 */
  tickstart = HAL_GetTick();
  while (s_acc_cnt < CS_OFFSET_SAMPLES)
  {
    if ((HAL_GetTick() - tickstart) > CS_ADC_TIMEOUT_MS)
    {
      return HAL_TIMEOUT;
    }
  }

  /* 4. 原子取出累计均值作为 0A 零偏，后续保持 25 kHz 中断持续在后台运行 */
  cnt     = fetch_and_clear_acc(&sum_w, &sum_v);
  s_off_w = (float)sum_w / (float)cnt;
  s_off_v = (float)sum_v / (float)cnt;

  if (off_w != NULL)
  {
    *off_w = s_off_w;
  }
  if (off_v != NULL)
  {
    *off_v = s_off_v;
  }
  return HAL_OK;
}

/**
 * @brief  读取上一周期 25 kHz 过采样平均后的两相 ADC 值，并换算为三相物理电流 (A)
 * @param[out] out 输出结构体指针，包含平均原始码值 (raw_w/v) 与三相电流 (iu/iv/iw)
 * @retval HAL_OK    读取成功
 * @retval HAL_BUSY  尚未收到新的硬件触发样本
 * @retval HAL_ERROR 入参为空
 */
HAL_StatusTypeDef inline_current_sense_read(InlineCurrentSense_t *out)
{
  uint32_t sum_w = 0U;
  uint32_t sum_v = 0U;
  uint32_t cnt;

  if (out == NULL)
  {
    return HAL_ERROR;
  }

  /* 1. 原子取出自上次读取以来累计的全部硬件触发样本 */
  cnt = fetch_and_clear_acc(&sum_w, &sum_v);
  if (cnt == 0U)
  {
    return HAL_BUSY;
  }

  /* 2. 用浮点均值保留过采样小数分辨率，扣除 0A 零偏并换算为安培 (A)：
   *    原理图中 IN+ 接驱动端、IN- 接电机端，故正向差值直接对应电流流入电机
   */
  float avg_w = (float)sum_w / (float)cnt;
  float avg_v = (float)sum_v / (float)cnt;
  out->raw_w  = (uint16_t)(avg_w + 0.5f);
  out->raw_v  = (uint16_t)(avg_v + 0.5f);
  out->iw     = (avg_w - s_off_w) * CS_ADC_TO_AMP_W;
  out->iv     = (avg_v - s_off_v) * CS_ADC_TO_AMP_V;

  /* 3. 三相绕组中性点悬空满足基尔霍夫电流定律 Iu + Iv + Iw = 0，反推未采样的 U 相电流 */
  out->iu = -(out->iv + out->iw);
  return HAL_OK;
}
