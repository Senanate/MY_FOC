#ifndef __FILTER_H
#define __FILTER_H

/**
 * @brief 一阶低通滤波器实例（离散 RC 低通模型）
 * @note  截止频率 fc = 1 / (2 * PI * tf)；tf 越大越平滑，但相位滞后也越大
 */
typedef struct {
    float tf;     /**< 滤波时间常数 Tf (s)，<= 0 时关闭滤波、直接透传输入 */
    float y_prev; /**< 上一采样周期的滤波输出值 y[k-1] */
} LowPassFilter_t;

/**
 * @brief  初始化或复位一阶低通滤波器
 * @param  f   滤波器实例指针
 * @param  tf  滤波时间常数 (s)，传入 <= 0 时按 0 处理（直通）
 */
void lpf_init(LowPassFilter_t *f, float tf);

/**
 * @brief  执行一次一阶低通滤波更新
 * @param  f      滤波器实例指针
 * @param  input  当前采样周期的原始输入 x[k]
 * @param  dt     距上一次更新的实际采样周期 Ts (s)
 * @retval 本周期滤波后的输出值 y[k]
 */
float lpf_update(LowPassFilter_t *f, float input, float dt);

#endif
