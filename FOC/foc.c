#include "foc.h"

#define TWO_PI      6.2831853f
#define PWM_PERIOD  1440.0f
#define SQRT3_2     0.8660254f // sqrt(3)/2

#define U_DC        12.0f   // 母线电压 (V)
#define U_LIMIT     1.5f    // 开环相电压 (V)：云台电机 1.5~2.5V；航模低阻电机先从 0.4~0.8V 试！
#define POLE_PAIRS  7       // 电机极对数（2804/2204 云台电机通常为 7）

static float shaft_angle = 0.0f;

// 角度归一化到 [0, 2*PI)
static float normalize_angle(float angle)
{
    float a = fmodf(angle, TWO_PI);
    return (a >= 0.0f) ? a : (a + TWO_PI);
}

// 核心 FOC 输出：输入 (Uq, Ud, 电角度)，输出三相 SVPWM 占空比
void set_phase_voltage(float Uq, float Ud, float angle_el)
{
    // 限幅保护，最大不失真相电压为 U_DC / sqrt(3) ≈ 0.577 * U_DC
    float u_max_safe = U_DC * 0.577f;
    float limit = (U_LIMIT < u_max_safe) ? U_LIMIT : u_max_safe;
    if (Uq >  limit) Uq =  limit;
    if (Uq < -limit) Uq = -limit;
    if (Ud >  limit) Ud =  limit;
    if (Ud < -limit) Ud = -limit;

    angle_el = normalize_angle(angle_el);
    float sa = sinf(angle_el);
    float ca = cosf(angle_el);

    // 1. 逆 Park 变换：(Ud, Uq) -> (Ualpha, Ubeta)
    float Ualpha = Ud * ca - Uq * sa;
    float Ubeta  = Ud * sa + Uq * ca;

    // 2. 逆 Clarke 变换：(Ualpha, Ubeta) -> 三相电压 (Ua, Ub, Uc)
    float Ua =  Ualpha;
    float Ub = -0.5f * Ualpha + SQRT3_2 * Ubeta;
    float Uc = -0.5f * Ualpha - SQRT3_2 * Ubeta;

    // 3. 零序分量中点注入（数学上完全等价于七段式 SVPWM）
    float Umin = Ua;
    if (Ub < Umin) Umin = Ub;
    if (Uc < Umin) Umin = Uc;

    float Umax = Ua;
    if (Ub > Umax) Umax = Ub;
    if (Uc > Umax) Umax = Uc;

    float Ucenter = 0.5f * (Umax + Umin);

    // 4. 换算为 [0, 1] 占空比并写入 TIM2 CCR
    float da = (Ua - Ucenter) / U_DC + 0.5f;
    float db = (Ub - Ucenter) / U_DC + 0.5f;
    float dc = (Uc - Ucenter) / U_DC + 0.5f;

    if (da < 0.0f) da = 0.0f; else if (da > 1.0f) da = 1.0f;
    if (db < 0.0f) db = 0.0f; else if (db > 1.0f) db = 1.0f;
    if (dc < 0.0f) dc = 0.0f; else if (dc > 1.0f) dc = 1.0f;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, (uint32_t)(da * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, (uint32_t)(db * PWM_PERIOD));
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_3, (uint32_t)(dc * PWM_PERIOD));
}

// 开环速度控制：按目标角速度 (rad/s) 累加角度并拖动定子磁场旋转
void velocity_openloop(float target_vel, float Ts)
{
    shaft_angle = normalize_angle(shaft_angle + target_vel * Ts);
    float angle_el = shaft_angle * POLE_PAIRS;
    set_phase_voltage(U_LIMIT, 0.0f, angle_el);
}
