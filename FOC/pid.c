#include "pid.h"
#include <stddef.h>

/**
 * @brief  初始化 PID 控制器参数并清空内部状态
 */
void pid_init(PIDController_t *pid, float kp, float ki, float kd, float output_limit)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp           = kp;
    pid->ki           = ki;
    pid->kd           = kd;
    /* 负限幅无物理意义，钳位为 0 表示不限幅 */
    pid->output_limit = (output_limit > 0.0f) ? output_limit : 0.0f;

    pid_reset(pid);
}

/**
 * @brief  清空积分与历史误差，用于启停切换或故障恢复时防残留冲击
 */
void pid_reset(PIDController_t *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->integral   = 0.0f;
    pid->prev_error = 0.0f;
    pid->has_prev   = 0U;
}

/**
 * @brief  执行一次位置式 PID 计算（含输出限幅、条件积分抗饱和、首拍防微分尖峰）
 */
float pid_update(PIDController_t *pid, float error, float dt)
{
    /* 空指针保护 */
    if (pid == NULL)
    {
        return 0.0f;
    }

    /* 1. 比例项 P */
    float p_term = pid->kp * error;

    /* 2. 积分项 I：仅在 ki != 0 且时间推进 (dt > 0) 时累计 */
    float i_delta = 0.0f;
    float i_next  = (pid->ki != 0.0f) ? pid->integral : 0.0f;
    if (pid->ki != 0.0f && dt > 0.0f)
    {
        i_delta = pid->ki * error * dt;
        i_next  = pid->integral + i_delta;

        /* 限制积分项本身不超过输出限幅，避免长期累计过大 */
        if (pid->output_limit > 0.0f)
        {
            if (i_next >  pid->output_limit) i_next =  pid->output_limit;
            if (i_next < -pid->output_limit) i_next = -pid->output_limit;
        }
    }

    /* 3. 微分项 D：首拍仅记录误差不差分，避免上电或复位瞬间产生微分尖峰 */
    float d_term = 0.0f;
    if (dt > 0.0f)
    {
        if (pid->kd != 0.0f && pid->has_prev)
        {
            d_term = pid->kd * (error - pid->prev_error) / dt;
        }
        pid->prev_error = error;
        pid->has_prev   = 1U;
    }

    /* 4. 汇总输出并执行限幅与条件积分抗饱和 */
    float out = p_term + i_next + d_term;
    if (pid->output_limit > 0.0f)
    {
        if (out > pid->output_limit)
        {
            out = pid->output_limit;
            /* 正向饱和时仅允许向退饱和方向积分，防止堵转后松手猛冲 */
            if (i_delta < 0.0f)
            {
                pid->integral = i_next;
            }
        }
        else if (out < -pid->output_limit)
        {
            out = -pid->output_limit;
            /* 负向饱和时仅允许向退饱和方向积分 */
            if (i_delta > 0.0f)
            {
                pid->integral = i_next;
            }
        }
        else
        {
            pid->integral = i_next;
        }
    }
    else
    {
        pid->integral = i_next;
    }

    return out;
}
