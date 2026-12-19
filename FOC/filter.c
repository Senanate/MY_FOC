#include "filter.h"
#include <stddef.h>

/**
 * @brief  初始化或复位一阶低通滤波器
 * @param  f   滤波器实例指针
 * @param  tf  滤波时间常数 (s)，传入 <= 0 时关闭滤波（直通）
 */
void lpf_init(LowPassFilter_t *f, float tf)
{
    if (f == NULL)
    {
        return;
    }

    /* 负时间常数无物理意义，钳位为 0 表示禁用滤波 */
    f->tf     = (tf > 0.0f) ? tf : 0.0f;
    f->y_prev = 0.0f;
}

/**
 * @brief  按后向欧拉离散化的一阶 RC 低通公式更新滤波输出
 * @note   递推公式：y[k] = y[k-1] + (dt / (tf + dt)) * (x[k] - y[k-1])
 *         等价于：  y[k] = (1 - a) * y[k-1] + a * x[k]，其中 a = dt / (tf + dt)
 * @param  f      滤波器实例指针
 * @param  input  当前原始输入 x[k]
 * @param  dt     本次采样周期 (s)
 * @retval 滤波输出 y[k]
 */
float lpf_update(LowPassFilter_t *f, float input, float dt)
{
    /* 空指针保护：直接返回原始输入，避免异常崩溃 */
    if (f == NULL)
    {
        return input;
    }

    /* tf <= 0 时不启用滤波，直通输出并同步更新历史值 */
    if (f->tf <= 0.0f)
    {
        f->y_prev = input;
        return input;
    }

    /* dt <= 0 表示时间未推进，保持上次输出并防止 tf + dt 异常 */
    if (dt <= 0.0f)
    {
        return f->y_prev;
    }

    /* 一阶惯性环节增量形式：y[k] = y[k-1] + alpha * (x[k] - y[k-1])，alpha = dt / (tf + dt) */
    f->y_prev += (dt / (f->tf + dt)) * (input - f->y_prev);
    return f->y_prev;
}
