#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>
#include <stdio.h>

/** @defgroup Serial_RTT_Config RTT/串口控制指令配置
 * @{
 */
#define RTT_TARGET_VEL_MAX  50.0f /**< 速度环允许的目标机械角速度上限 (rad/s，约 477 RPM)，防误输入猛冲 */
#define RTT_TARGET_IQ_MAX   0.30f /**< 力矩环允许的目标 q 轴电流上限 (A)，匹配 U_LIMIT=2V 起步安全范围 */
#define RTT_CMD_BUF_SIZE    32U   /**< 单条文本指令最大行缓冲长度（含结束符 '\0'） */
/** @} */

/**
 * @brief  非阻塞轮询 RTT 下行通道 0，按行解析目标设定值指令（转速或电流）
 * @note   支持格式（以 '\n' 或 '\r' 结尾）：纯数字（如 "0.1"、"-0.15"、"15"、"0"）
 *         以及带前缀格式（如 "v=15"、"vel=-10"、"i=0.1"、"iq=-0.15"）。
 *         非法指令自动忽略；若 max_abs > 0，合法值会对称限幅到 [-max_abs, +max_abs]。
 * @param  val_out  输出参数，仅在解析到新有效指令时写入目标设定值
 * @param  max_abs  安全限幅上限（传 <= 0 表示不限幅）
 * @retval 1 表示收到并解析出新的有效指令；0 表示无新指令或指令无效
 */
uint8_t rtt_cmd_poll(float *val_out, float max_abs);

#endif
