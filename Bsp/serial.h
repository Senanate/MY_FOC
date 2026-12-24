#ifndef __SERIAL_H
#define __SERIAL_H

#include <stdint.h>
#include <stdio.h>

/** @defgroup Serial_RTT_Config RTT/串口调速指令配置
 * @{
 */
#define RTT_TARGET_VEL_MAX  50.0f /**< RTT 调速允许的目标机械角速度上限 (rad/s，约 477 RPM)，防误输入猛冲 */
#define RTT_CMD_BUF_SIZE    32U   /**< 单条文本指令最大行缓冲长度（含结束符 '\0'） */
/** @} */

/**
 * @brief  非阻塞轮询 RTT 下行通道 0，按行解析目标转速指令
 * @note   支持格式（以 '\n' 或 '\r' 结尾）：纯数字（如 "15"、"-10.5"、"0"）
 *         以及带前缀格式（如 "v=15"、"V15"、"vel=15"、"vel:-10"）。
 *         非法指令自动忽略；合法值会限幅到 [-RTT_TARGET_VEL_MAX, +RTT_TARGET_VEL_MAX]。
 * @param  vel_out  输出参数，仅在解析到新有效指令时写入目标角速度 (rad/s)
 * @retval 1 表示收到并解析出新的有效转速指令；0 表示无新指令或指令无效
 */
uint8_t rtt_cmd_poll(float *vel_out);

#endif
