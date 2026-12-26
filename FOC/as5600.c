#include "as5600.h"


/** @brief 过零判定阈值：单次采样跳变超过 0.8 圈 (4096 * 0.8 ≈ 3277) 视为跨零点 */
#define AS5600_WRAP_THRESHOLD  3277


static uint16_t s_raw_prev       = 0; /**< 上一次读取的原始角度值 [0, 4095] */
static int32_t  s_full_rotations = 0; /**< 累计完整旋转圈数（可正可负） */


/**
 * @brief  初始化 AS5600 多圈计数的起始参考位置
 * @retval HAL_StatusTypeDef HAL 库 I2C 状态码
 */
HAL_StatusTypeDef as5600_init(void) {
  uint8_t conf_h=AS5600_CONF_FAST_FOC;
  uint16_t raw = 0;
/* 写易失配置寄存器（不烧录 OTP），将默认 16x 慢滤波 (~2.2 ms) 切为 2x + 快速滤波 (~0.286 ms) */
  (void)HAL_I2C_Mem_Write(&hi2c1, AS5600_I2C_ADDR, AS5600_REG_CONF_H,
                          I2C_MEMADD_SIZE_8BIT, &conf_h, 1U, AS5600_I2C_TIMEOUT);
  HAL_StatusTypeDef ret = as5600_read_raw(&raw);

  if (ret == HAL_OK) {
    s_raw_prev = raw;
    s_full_rotations = 0;
  }
  return ret;
}

/**
 * @brief  通过 I2C1 连续读取 0x0C、0x0D 两个字节并拼接为 12 位原始角度
 * @param[out] raw_angle 原始角度输出指针，范围 [0, 4095]
 * @retval HAL_StatusTypeDef HAL 库 I2C 状态码
 */
HAL_StatusTypeDef as5600_read_raw(uint16_t *raw_angle) {
  uint8_t buf[2] = {0};
  HAL_StatusTypeDef ret;

  if (raw_angle == NULL) {
    return HAL_ERROR;
  }

  ret = HAL_I2C_Mem_Read(&hi2c1, AS5600_I2C_ADDR, AS5600_REG_RAW_ANGLE,
                         I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf),
                         AS5600_I2C_TIMEOUT);
  if (ret == HAL_OK) {
    /* 0x0C 高 4 位为保留位，按 0x0FFF 屏蔽确保只取有效 12 位 */
    *raw_angle = (uint16_t)((((uint16_t)buf[0] << 8U) | buf[1]) & 0x0FFFU);
  }
  return ret;
}

/**
 * @brief  读取 AS5600 磁铁检测状态寄存器 (0x0B)
 * @param[out] status 状态字节输出指针
 * @retval HAL_StatusTypeDef HAL 库 I2C 状态码
 */
HAL_StatusTypeDef as5600_read_status(uint8_t *status) {
  if (status == NULL) {
    return HAL_ERROR;
  }

  return HAL_I2C_Mem_Read(&hi2c1, AS5600_I2C_ADDR, AS5600_REG_STATUS,
                          I2C_MEMADD_SIZE_8BIT, status, 1U, AS5600_I2C_TIMEOUT);
}

/**
 * @brief  读取并计算多圈连续累计机械角度
 * @param[out] angle_rad 累计机械角度输出指针 (rad)
 * @param[out] raw_out   可选，同步输出本次 12 位原始角度值 [0, 4095]
 * @retval HAL_StatusTypeDef HAL 库 I2C 状态码
 */
HAL_StatusTypeDef as5600_get_angle(float *angle_rad, uint16_t *raw_out) {
  uint16_t raw = 0;
  int32_t diff;
  HAL_StatusTypeDef ret;

  if (angle_rad == NULL) {
    return HAL_ERROR;
  }

  ret = as5600_read_raw(&raw);
  if (ret != HAL_OK) {
    return ret;
  }

  /* 检测 0 <-> 4095 过零翻转：正转过零差值为大负数，反转过零差值为大正数 */
  diff = (int32_t)raw - (int32_t)s_raw_prev;
  if (diff > AS5600_WRAP_THRESHOLD) {
    s_full_rotations--;
  } else if (diff < -AS5600_WRAP_THRESHOLD) {
    s_full_rotations++;
  }
  s_raw_prev = raw;

  if (raw_out != NULL) {
    *raw_out = raw;
  }

  *angle_rad =
      ((float)s_full_rotations + ((float)raw / AS5600_CPR)) * AS5600_TWO_PI;
  return HAL_OK;
}
