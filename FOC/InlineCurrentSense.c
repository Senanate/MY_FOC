#include "InlineCurrentSense.h"

/**
 * 静态 0A 零偏码值（理想值 = 4095 / 2 ≈ 2048，对应 INA240 输出 1.65V）
 * 实际值受运放失调电压与 ADC 零漂影响，在 inline_current_sense_init() 中实测覆盖
 */
static float s_off_w = 2048.0f; /**< W 相 (PA4 / U7) 实测 0A 零偏码值 */
static float s_off_v = 2048.0f; /**< V 相 (PA5 / U8) 实测 0A 零偏码值 */

/**
 * @brief  软件触发一次 ADC1 注入组扫描，同步读取 W/V 两相原始 12 位 ADC 值
 * @param[out] raw_w W 相原始码值输出指针 (PA4 / ADC1_IN4 / Rank1)
 * @param[out] raw_v V 相原始码值输出指针 (PA5 / ADC1_IN5 / Rank2)
 * @retval HAL_OK      转换并读取成功
 * @retval HAL_ERROR   入参为空或启动 ADC 失败
 * @retval HAL_TIMEOUT 等待硬件转换完成超时
 */
HAL_StatusTypeDef inline_current_sense_read_raw(uint16_t *raw_w, uint16_t *raw_v)
{
  HAL_StatusTypeDef ret;
  uint32_t tickstart;

  if (raw_w == NULL || raw_v == NULL)
  {
    return HAL_ERROR;
  }

  /* 1. 清除上次 JEOC 标志并置位 JSWSTART，触发注入组自动按序扫描 Rank1(CH4) -> Rank2(CH5) */
  ret = HAL_ADCEx_InjectedStart(&hadc1);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* 2. 等待注入序列转换完成标志 JEOC 置位：
   *    注入组扫描完所有通道后硬件才会拉高 JEOC（12MHz 下仅需几微秒）。
   *    这里直接轮询 JEOC，避免调用 F1 HAL 的 InjectedPollForConversion，
   *    因为该函数在多通道扫描 (JL>0) 下会退化为固定次数的死循环盲等，白白浪费数百微秒。
   */
  tickstart = HAL_GetTick();
  while (__HAL_ADC_GET_FLAG(&hadc1, ADC_FLAG_JEOC) == RESET)
  {
    if ((HAL_GetTick() - tickstart) > CS_ADC_TIMEOUT_MS)
    {
      return HAL_TIMEOUT;
    }
  }

  /* 3. 清除注入开始/完成标志（F1 硬件会同时置位 EOC，需一并清除以防状态残留） */
  __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JSTRT | ADC_FLAG_JEOC | ADC_FLAG_EOC);

  /* 4. 从注入组专用数据寄存器 JDR1/JDR2 分别取出两相结果，不会被后续常规组覆盖 */
  *raw_w = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_1);
  *raw_v = (uint16_t)HAL_ADCEx_InjectedGetValue(&hadc1, ADC_INJECTED_RANK_2);
  return HAL_OK;
}

/**
 * @brief  初始化在线电流采样：执行 ADC 硬件自校准并标定 0A 零偏
 * @note   必须在电机无电流时调用（例如 DRV_EN 拉低，或三相输出零电压时），
 *         否则会把实际负载电流误算进零偏导致后续测量整体偏移。
 * @param[out] off_w 可选，输出标定得到的 W 相零偏码值（不需要可传 NULL）
 * @param[out] off_v 可选，输出标定得到的 V 相零偏码值（不需要可传 NULL）
 * @retval HAL_StatusTypeDef HAL 状态码
 */
HAL_StatusTypeDef inline_current_sense_init(float *off_w, float *off_v)
{
  HAL_StatusTypeDef ret;
  uint32_t sum_w = 0U;
  uint32_t sum_v = 0U;
  uint16_t rw = 0U;
  uint16_t rv = 0U;
  uint16_t i;

  /* 1. STM32F103 上电必须执行一次 ADC 内部电容阵列自校准，用于消除芯片自身零点误差 */
  ret = HAL_ADCEx_Calibration_Start(&hadc1);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* 2. 在 0A 静态下连续采样 CS_OFFSET_SAMPLES 次求平均，抑制单次采样随机噪声 */
  for (i = 0U; i < CS_OFFSET_SAMPLES; i++)
  {
    ret = inline_current_sense_read_raw(&rw, &rv);
    if (ret != HAL_OK)
    {
      return ret;
    }
    sum_w += rw;
    sum_v += rv;
  }

  /* 3. 记录两相实际 0A 中点码值，供后续换算真实电流时扣除 */
  s_off_w = (float)sum_w / (float)CS_OFFSET_SAMPLES;
  s_off_v = (float)sum_v / (float)CS_OFFSET_SAMPLES;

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
 * @brief  采集两相原始 ADC 并换算为三相物理电流 (A)
 * @param[out] out 输出结构体指针，包含原始码值 (raw_w/v) 与三相电流 (iu/iv/iw)
 * @retval HAL_StatusTypeDef HAL 状态码
 */
HAL_StatusTypeDef inline_current_sense_read(InlineCurrentSense_t *out)
{
  HAL_StatusTypeDef ret;

  if (out == NULL)
  {
    return HAL_ERROR;
  }

  /* 1. 读取 W/V 两相原始 12 位码值 */
  ret = inline_current_sense_read_raw(&out->raw_w, &out->raw_v);
  if (ret != HAL_OK)
  {
    return ret;
  }

  /* 2. 扣除 0A 零偏并乘以标度系数，换算为安培 (A)：
   *    V_out - V_zero = I * R_shunt * Gain
   *    => I = (raw - offset) * (Vref / 4095) / (R_shunt * Gain)
   *    原理图中 IN+ 接驱动端、IN- 接电机端，故正向差值直接对应电流流入电机
   */
  out->iw = ((float)out->raw_w - s_off_w) * CS_ADC_TO_AMP_W;
  out->iv = ((float)out->raw_v - s_off_v) * CS_ADC_TO_AMP_V;

  /* 3. 三相绕组中性点悬空满足基尔霍夫电流定律 Iu + Iv + Iw = 0，反推未采样的 U 相电流 */
  out->iu = -(out->iv + out->iw);
  return HAL_OK;
}
