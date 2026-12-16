#ifndef __FOC_H
#define __FOC_H

#include <math.h>
#include "main.h"
#include "tim.h"

void set_phase_voltage(float Uq, float Ud, float angle_el);
void velocity_openloop(float target_vel, float Ts);
void foc_set_torque(float uq, float angle_rad);
HAL_StatusTypeDef foc_align_sensor(void);
void foc_position_lock(float target_rad, float angle_rad, float Ts);
#endif
