#include "foc.h"
#include "as5600.h"
#include "filter.h"

#define TWO_PI      6.2831853f
#define PWM_PERIOD  1440.0f    // TIM2 ARR 计数值，对应 100% 占空比
#define SQRT3_2     0.8660254f // sqrt(3)/2

#define U_DC        12.0f   // 母线电压 (V)
#define U_LIMIT     2.0f    // 相电压限幅 (V)：先限在 1.5V，避免归位/反转电流拉垮限流电源
#define POLE_PAIRS  7       // 电机极对数（2804 云台电机通常为 7）
#define U_ALIGN     1.5f    // 校准相电压 (V)
#define POS_KP      15.0f   // 位置外环比例增益 (rad/s per rad)：误差 1 rad -> 目标转速 10 rad/s
#define VEL_LIMIT   8.0f    // 最大归位转速限制 (rad/s ≈ 57 RPM)，防止大角度归零过冲振荡
#define VEL_KP      0.25f   // 速度环比例增益 (V per rad/s)
#define VEL_KI      1.50f   // 速度环积分增益 (V per rad)，消除稳态静差
#define VEL_LPF_TF  0.010f  // 速度低通滤波时间常数 (s)，抑制 AS5600 12 位差分量化噪声

static float shaft_angle  = 0.0f; // 开环模式累计机械角度 (rad)
static float s_zero_el    = 0.0f; // 电角度零偏 (rad)，由 foc_align_sensor() 校准得到
static float s_sensor_dir = 1.0f; // 编码器方向 (+1/-1)，确保闭环换相为负反馈
static float           s_prev_angle   = 0.0f;                 // 上一周期机械角度 (rad)，用于差分求角速度
static uint8_t         s_vel_ready    = 0U;                   // s_prev_angle 是否已同步，防止掉线恢复首拍差分尖峰
static float           s_vel_integral = 0.0f;                 // 速度环 PI 积分累计项 (V)
static LowPassFilter_t s_vel_lpf      = {VEL_LPF_TF, 0.0f};   // 速度一阶低通滤波器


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

// 1. 上电自动校准编码器方向与电角度零偏
HAL_StatusTypeDef foc_align_sensor(void)
{
    float angle_a = 0.0f;
    float angle_b = 0.0f;
    float delta;
    uint16_t i;

    // 先偏置到 90° 电角度再拉回 0°，避免转子刚好卡在 180° 不稳定平衡点
    set_phase_voltage(0.0f, U_ALIGN, 0.25f * TWO_PI);
    HAL_Delay(150);
    set_phase_voltage(0.0f, U_ALIGN, 0.0f);
    HAL_Delay(350);

    if (as5600_get_angle(&angle_a, NULL) != HAL_OK)
    {
        set_phase_voltage(0.0f, 0.0f, 0.0f);
        return HAL_ERROR;
    }

    // 缓慢旋转 1 个电周期 (0 -> 2*PI)，根据编码器增量自动判断方向
    for (i = 1U; i <= 200U; i++)
    {
        set_phase_voltage(0.0f, U_ALIGN, TWO_PI * ((float)i / 200.0f));
        HAL_Delay(2);
    }
    HAL_Delay(150);

    if (as5600_get_angle(&angle_b, NULL) != HAL_OK)
    {
        set_phase_voltage(0.0f, 0.0f, 0.0f);
        return HAL_ERROR;
    }

    delta = angle_b - angle_a;
    if (delta > 0.2f)
    {
        s_sensor_dir = 1.0f;
    }
    else if (delta < -0.2f)
    {
        s_sensor_dir = -1.0f;
    }
    else
    {
        // 转子未随磁场转动，切断输出防止盲目驱动
        set_phase_voltage(0.0f, 0.0f, 0.0f);
        return HAL_ERROR;
    }

    // 此时定子 d 轴在 2*PI (即 0° 电角度)，记录电角度零偏并初始化滤波/积分状态
    s_zero_el      = normalize_angle(s_sensor_dir * (float)POLE_PAIRS * angle_b);
    foc_velocity_reset();
    s_prev_angle   = angle_b;
    s_vel_ready    = 1U;

    set_phase_voltage(0.0f, 0.0f, 0.0f);//校准完成后立即泄压
    return HAL_OK;
}

// 闭环换相力矩输出：将目标力矩电压 uq 施加在与转子磁场正交的 q 轴上
void foc_set_torque(float uq, float angle_rad)
{
    // 机械角换算为真实电角度，并乘以 s_sensor_dir 保证传感器反向时仍为负反馈
    float angle_el = normalize_angle(s_sensor_dir * (float)POLE_PAIRS * angle_rad - s_zero_el);
    set_phase_voltage(s_sensor_dir * uq, 0.0f, angle_el);
}

// 位置闭环锁定：PD 控制，将转子锁定在 target_rad 对应的机械角度
void foc_position_lock(float target_rad, float angle_rad, float Ts)
{
    // 保护采样周期，避免异常间隔导致微分项突变
    if (Ts <= 0.0f || Ts > 0.05f)
    {
        Ts = 0.001f;
    }

    // 差分估算机械角速度并一阶低通滤波，抑制 AS5600 12 位量化毛刺
    float vel_raw  = (angle_rad - s_prev_angle) / Ts;
    s_prev_angle   = angle_rad;
    float vel_filt = lpf_update(&s_vel_lpf, vel_raw, Ts);

    // 位置外环 P（带限速）+ 速度内环 P：线性区内等价于高阻尼 PD，大误差时限速防过冲与大电流
    float pos_err    = target_rad - angle_rad;
    float vel_target = POS_KP * pos_err;
    if (vel_target >  VEL_LIMIT) vel_target =  VEL_LIMIT;
    if (vel_target < -VEL_LIMIT) vel_target = -VEL_LIMIT;

    float uq = VEL_KP * (vel_target - vel_filt);

    // 复用闭环换相输出（内部已做方向修正与 U_LIMIT 限幅）
    foc_set_torque(uq, angle_rad);
}

// 复位速度环内部状态（上电校准完成或通信故障断电后调用，防积分残留与首拍尖峰）
void foc_velocity_reset(void)
{
    s_vel_integral = 0.0f;
    s_vel_ready    = 0U;
    lpf_init(&s_vel_lpf, VEL_LPF_TF);
}

// 闭环速度控制：带抗积分饱和的 PI 控制，将机械角速度稳在 target_vel (rad/s)
float foc_velocity_control(float target_vel, float angle_rad, float Ts)
{
    if (Ts <= 0.0f || Ts > 0.05f)
    {
        Ts = 0.001f;
    }

    float vel_raw = 0.0f;
    if (s_vel_ready)
    {
        vel_raw = (angle_rad - s_prev_angle) / Ts;
    }
    else
    {
        s_vel_ready = 1U;
    }
    s_prev_angle = angle_rad;

    float vel_filt = lpf_update(&s_vel_lpf, vel_raw, Ts);
    float vel_err  = target_vel - vel_filt;

    float u_max_safe = U_DC * 0.577f;
    float u_max      = (U_LIMIT < u_max_safe) ? U_LIMIT : u_max_safe;

    float p_term = VEL_KP * vel_err;
    float i_next = s_vel_integral + VEL_KI * vel_err * Ts;
    if (i_next >  u_max) i_next =  u_max;
    if (i_next < -u_max) i_next = -u_max;

    // 条件积分抗饱和：输出限幅时仅允许向退饱和方向积分，防堵转松手猛冲
    float uq = p_term + i_next;
    if (uq > u_max)
    {
        uq = u_max;
        if (vel_err < 0.0f) s_vel_integral = i_next;
    }
    else if (uq < -u_max)
    {
        uq = -u_max;
        if (vel_err > 0.0f) s_vel_integral = i_next;
    }
    else
    {
        s_vel_integral = i_next;
    }

    foc_set_torque(uq, angle_rad);
    return vel_filt;
}
