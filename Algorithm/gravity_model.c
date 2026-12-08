#include "gravity_model.h"
#include <math.h>

#define G_CONST 9.80665f

/* 集总重力参数，单位 kg·m，静态标定直接改这三个数：
   τ2/g = K1·cosθA + K2_j2·cosθB + K3_j2·cosθC
   τ3/g =              K2·cosθB + K3·cosθC
   K1 = m_A·lc_A + (m_B+m_C)·L_A
   K2 = m_B·lc_B + m_C·L_B
   K3 = m_C·lc_C                 （含 J6 电机 370 g；对 J2/J3 影响 <0.05 N·m）

   J2 为什么单独一套 K2_j2/K3_j2：
   J2 与 J3 共用 K2/K3 时，35 个 kp 锁位测点无法同时拟合好——J2 的残差
   在 θB 的 cos 符号翻转两侧会变号（θA=-150.4/elbow+100.5 欠 0.094 N·m，
   θA=-153.3/elbow+35.9 过 0.057 N·m，θA 只差 3 deg）。给 J2 独立一对系数后
   RMS 0.119→0.112、最大 0.424→0.317，且 J3 一个数都不用动。
   K2/K3 是物理量（第二连杆质量矩），两轴分开标定说明装配/线缆对 J2 的
   影响不能用同一组集总参数描述——这是实测结论，不是笔误。 */
volatile float g_K1 = 0.2100f;
volatile float g_K2 = 0.1482f;      /* J3 用，勿与 J2 混用 */
volatile float g_K3 = -0.0020f;     /* J3/J4/J5 用 */
volatile float g_K2_j2 = 0.1298f;   /* 仅 J2 */
volatile float g_K3_j2 = -0.0058f;  /* 仅 J2 */

/* 静态辨识的力矩偏置，单位 N·m，使用模型坐标（在轴方向和 scale 之前）。 */
/* J2 常数偏置。演变：-0.138（仅 5 个相近姿态，局部过拟合）
   → -0.033（32 点全周，scale=0.889）→ -0.047（并入 12-08 三个 kp=15 测点后，
   与 J2 独立 K2_j2/K3_j2 配套，scale 归 1.0）。
   注意：offset 与 scale 互相补偿，必须成对改。 */
volatile float g_grav_offset_j2 = -0.047f;
volatile float g_grav_offset_j3 = 0.0f;

/* 符号已由当前装配实机确认，不要随 CAD 推导覆盖。 */
volatile float g_sign_q2 = 1.0f;
volatile float g_sign_q3 = -1.0f;
volatile float g_sign_q5 = 1.0f;
volatile float g_grav_sign = -1.0f;

/* 仅覆盖段 C 的偏心，段 B 的横向偏置尚未建模。 */
volatile float g_j4_gain = 0.0f;
volatile uint8_t g_grav_enable = 1;

volatile float g_thA_deg = 0.0f;
volatile float g_thB_deg = 0.0f;
volatile float g_thC_deg = 0.0f;
volatile float g_cosA = 0.0f;
volatile float g_cosB = 0.0f;
volatile float g_cosC = 0.0f;

/* 电机内部已保存机械零点，软件重力基准默认不再叠加。 */
volatile float g_gravity_zero[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
volatile uint8_t g_grav_zero_cmd = 0;

static float Grav_J4Fade(float th_deg)
{
    const float a = fabsf(th_deg);
    if (a <= 80.0f) return 1.0f;
    if (a >= 88.0f) return 0.0f;
    return (88.0f - a) * 0.125f;
}

void Arm_CalcGravityTorque(float q[6], float tau_g[6])
{
    const float thA = g_sign_q2 * q[1];
    const float thB = thA + g_sign_q3 * q[2];
    const float thC = thB + g_sign_q5 * q[4];

    g_thA_deg = thA * 57.29578f;
    g_thB_deg = thB * 57.29578f;
    g_thC_deg = thC * 57.29578f;

    const float cA = cosf(thA);
    const float cB = cosf(thB);
    const float cC = cosf(thC);
    g_cosA = cA;
    g_cosB = cB;
    g_cosC = cC;

    tau_g[0] = 0.0f;
    tau_g[1] = g_grav_sign * G_CONST * (g_K1 * cA + g_K2_j2 * cB + g_K3_j2 * cC)
             + g_grav_offset_j2;
    tau_g[2] = g_grav_sign * G_CONST * (g_K2 * cB + g_K3 * cC)
             + g_grav_offset_j3;
    tau_g[3] = g_grav_sign * G_CONST * g_K3 * g_j4_gain
             * sinf(q[4]) * cB * sinf(q[3]) * Grav_J4Fade(g_thB_deg);
    tau_g[4] = g_grav_sign * G_CONST * g_K3 * cC;
    tau_g[5] = 0.0f;
}

void Arm_GravityZeroCapture(float q[6])
{
    for (int i = 0; i < 6; i++) {
        g_gravity_zero[i] = -q[i];
    }
}
