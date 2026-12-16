#include "foc.h"
#include "as5600.h"
#define TWO_PI      6.2831853f
#define PWM_PERIOD  1440.0f
#define SQRT3_2     0.8660254f // sqrt(3)/2

#define U_DC        12.0f   // 母线电压 (V)
#define U_LIMIT     3.0f    // 开环相电压 (V)：云台电机 1.5~2.5V；航模低阻电机先从 0.4~0.8V 试！
#define POLE_PAIRS  7       // 电机极对数（2804/2204 云台电机通常为 7）
#define U_ALIGN     2.0f    // 校准相电压 (V)，首次测试建议 1.5~2.0V
#define POS_KP      4.0f    // 位置比例增益 (V/rad)，从小往大调
#define POS_KD      0.08f   // 速度阻尼增益 (V/(rad/s))，先设 0 试纯 P，微振再加大
#define VEL_LPF_TF  0.010f  // 速度低通滤波时间常数 (s)

static float shaft_angle = 0.0f;
static float s_zero_el    = 0.0f; //电角度零偏
static float s_sensor_dir = 1.0f;//编码器方向
static float s_prev_angle = 0.0f;
static float s_vel_filt   = 0.0f;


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

    // 此时定子 d 轴在 2*PI (即 0° 电角度)，记录电角度零偏并初始化滤波状态
    s_zero_el    = normalize_angle(s_sensor_dir * (float)POLE_PAIRS * angle_b);
    s_prev_angle = angle_b;
    s_vel_filt   = 0.0f;

    set_phase_voltage(0.0f, 0.0f, 0.0f);//校准完成后立即泄压
    return HAL_OK;
}

// 闭环换相力矩输出（力矩验真阶段直接调用此函数）
void foc_set_torque(float uq, float angle_rad)
{
    float angle_el = normalize_angle(s_sensor_dir * (float)POLE_PAIRS * angle_rad - s_zero_el);
    set_phase_voltage(s_sensor_dir * uq, 0.0f, angle_el);
}