#ifndef __AS5600_H
#define __AS5600_H

#include "main.h"
#include "i2c.h"

/** @defgroup AS5600_Defines AS5600 常量与寄存器定义
 * @{
 */
#define AS5600_I2C_ADDR       (0x36U << 1)  /**< AS5600 7 位地址 0x36，HAL 库需左移 1 位 */
#define AS5600_REG_CONF_H     0x07U         /**< 配置寄存器高字节 (bit5=WD, bit4:2=FTH, bit1:0=SF) */
#define AS5600_CONF_FAST_FOC  0x07U         /**< WD=0, FTH=001(6 LSB快速滤波), SF=11(2x最快慢滤波 0.286ms) */
#define AS5600_REG_STATUS     0x0BU         /**< 磁铁状态寄存器地址 (MD/ML/MH) */
#define AS5600_REG_RAW_ANGLE  0x0CU         /**< 原始角度寄存器首地址 (0x0C 高 4 位, 0x0D 低 8 位) */

#define AS5600_CPR            4096.0f       /**< 12 位分辨率，每圈计数值 */
#define AS5600_TWO_PI         6.2831853f    /**< 2 * PI (rad) */
#define AS5600_I2C_TIMEOUT    10U           /**< I2C 通信超时时间 (ms)，防止总线异常卡死 */

#define AS5600_STATUS_MD      (1U << 5)     /**< STATUS bit5：检测到磁铁（正常应为 1） */
#define AS5600_STATUS_ML      (1U << 4)     /**< STATUS bit4：磁场过弱 / 磁铁太远 */
#define AS5600_STATUS_MH      (1U << 3)     /**< STATUS bit3：磁场过强 / 磁铁太近 */
/** @} */

HAL_StatusTypeDef as5600_init(void);

HAL_StatusTypeDef as5600_read_raw(uint16_t *raw_angle);

HAL_StatusTypeDef as5600_read_status(uint8_t *status);

HAL_StatusTypeDef as5600_get_angle(float *angle_rad, uint16_t *raw_out);
#endif