#ifndef __FOC_H
#define __FOC_H

#include <math.h>
#include "main.h"
#include "tim.h"

void set_phase_voltage(float Uq, float Ud, float angle_el);
void velocity_openloop(float target_vel, float Ts);

#endif
