#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/**
 * @brief 位置式 PID 控制器实例
 * @note  通过将 ki 或 kd 设为 0，可分别作为 P / PI / PD / PID 控制器使用：
 *        - P  控制：ki = 0, kd = 0
 *        - PI 控制：kd = 0（带条件积分抗饱和）
 *        - PD 控制：ki = 0（带首拍防微分尖峰保护）
 *        - PID控制：kp / ki / kd 均启用
 */
typedef struct {
    float   kp;           /**< 比例增益 Kp */
    float   ki;           /**< 积分增益 Ki（置 0 时关闭积分） */
    float   kd;           /**< 微分增益 Kd（置 0 时关闭微分） */
    float   output_limit; /**< 输出对称限幅幅值 (> 0 限幅到 [-limit, +limit]，<= 0 不限幅) */
    float   integral;     /**< 积分项累计值 */
    float   prev_error;   /**< 上一周期误差，用于计算微分项 */
    uint8_t has_prev;     /**< 是否已有上一周期误差（0=首拍跳过微分，防启动尖峰） */
} PIDController_t;

/**
 * @brief  初始化 PID 控制器参数并清空内部状态
 * @param  pid           PID 控制器实例指针
 * @param  kp            比例增益
 * @param  ki            积分增益（传 0 关闭积分）
 * @param  kd            微分增益（传 0 关闭微分）
 * @param  output_limit  输出限幅幅值（传 <= 0 表示不限幅）
 */
void pid_init(PIDController_t *pid, float kp, float ki, float kd, float output_limit);

/**
 * @brief  仅复位 PID 内部状态（积分累计与历史误差），保留当前参数
 * @param  pid  PID 控制器实例指针
 */
void pid_reset(PIDController_t *pid);

/**
 * @brief  执行一次 PID 控制计算
 * @param  pid    PID 控制器实例指针
 * @param  error  当前控制误差（目标值 - 实测值）
 * @param  dt     本次采样周期 Ts (s)
 * @retval 本周期控制器输出值
 */
float pid_update(PIDController_t *pid, float error, float dt);

#endif
