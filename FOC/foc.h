#ifndef __FOC_H
#define __FOC_H

#include <math.h>
#include "main.h"
#include "tim.h"

void set_phase_voltage(float Uq, float Ud, float angle_el);       /* 输入 (Uq, Ud, 电角度) 输出三相 SVPWM */
void velocity_openloop(float target_vel, float Ts);               /* 开环速度拖动测试 */
void foc_set_torque(float uq, float angle_rad);                   /* 闭环换相力矩输出（需先校准） */
HAL_StatusTypeDef foc_align_sensor(void);                            /* 上电自动校准编码器方向与电角度零偏 */
void foc_position_lock(float target_rad, float angle_rad, float Ts); /* 单角度位置闭环锁定 (PD) */
void foc_velocity_reset(void);                                       /* 复位速度环积分与滤波状态 */
float foc_velocity_control(float target_vel, float angle_rad, float Ts); /* 闭环速度控制 (PI)，返回滤波后角速度 (rad/s) */
void foc_clarke_park(float iu, float iv, float iw, float angle_rad, float *id_out, float *iq_out); /* Clarke+Park 变换求 Id/Iq（Iq 与正转速同向） */
void foc_current_reset(void);                                                                      /* 复位电流环 PI 积分与低通滤波状态 */
void foc_current_control(float target_iq, float iu, float iv, float iw, float angle_rad, float Ts,
                         float *id_out, float *iq_out);                                            /* 闭环电流力矩控制 (Id=0, Iq=target_iq) */

#endif

