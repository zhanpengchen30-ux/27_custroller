#ifndef GRAVITY_MODEL_H
#define GRAVITY_MODEL_H

#include <stdint.h>

extern volatile float g_gravity_zero[6];
extern volatile float g_grav_sign;
extern volatile float g_j4_gain;
extern volatile uint8_t g_grav_enable;
extern volatile float g_thA_deg;
extern volatile float g_thB_deg;
extern volatile float g_thC_deg;
extern volatile float g_cosA;
extern volatile float g_cosB;
extern volatile float g_cosC;
extern volatile uint8_t g_grav_zero_cmd;

/* q 必须已经加上 g_gravity_zero。 */
void Arm_CalcGravityTorque(float q[6], float tau_g[6]);
void Arm_GravityZeroCapture(float q[6]);

#endif
