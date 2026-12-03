#include "arm_control.h"
#include "arm_state.h"
#include "bsp_can2.h"
#include "gravity_model.h"
#include "joint_mapping.h"
#include "limit_filter.h"
#include "safety.h"
#include <math.h>

volatile float g_grav_dir_j2 = 1.0f;
volatile float g_grav_dir_j3 = -1.0f;
volatile float g_grav_dir_j5 = 1.0f;
volatile float g_grav_dir_j4 = 1.0f;
volatile float g_scale_j2 = 0.87f;
/* J3：1.10 在肘深翻区（thetaB≈193deg，tau3=-1.43 N·m）过补 0.124 N·m（8.7%），
   整条臂被自己的补偿推着往翻的方向跑。降到 1.05 后该点残差约 +0.05。
   注意 J3 的模型形状仍有缺陷：thetaB=193 与 292 两点隐含增益差 20%
   （q5 相差 60 度，而 g_K3 基本等于没建模腕部），单一 scale 拟合不了，
   故本值只是折中。若 thetaB≈290 出现肘部下垂，需要固定 thetaB 改变 q5
   重新辨识 K3。 */
volatile float g_scale_j3 = 1.05f;
volatile float g_scale_j4 = 1.0f;
volatile float g_scale_j5 = 0.0f;
volatile float g_drag_kd = 0.20f;
volatile float g_j4_kd = 0.5f;
volatile uint8_t g_j5_comp_enable = 0;
volatile float g_calib_kp = 0.0f;
/* 标定专用阻尼，只作用于被辨识的 J2/J3。
   腕部 J4/J5/J6 惯量小，大 kd 叠加背隙与速度量化会引起高频抖振。
   上限受 DM_KD_MAX=5.0 约束。 */
volatile float g_calib_kd = 1.0f;
/* 置 1 锁存静止时的 J2/J3 角度，置 0 回到拖动。 */
volatile uint8_t g_pose_hold_enable = 0;
volatile ArmFaultSnapshot_t g_fault_snapshot;
volatile float g_dbg_comp_scaled[2];
volatile float g_dbg_hold_torque[2];
volatile float g_dbg_comp_target[2];
volatile float g_dbg_torque_tracking[2];

static const float TAU_LIMITS[6] = {1.5f, 4.2f, 1.8f, 1.5f, 1.0f, 0.8f};
/* 软保持刚度。J2 在 thetaA≈270deg 附近是倒立摆：实测补偿斜率
   dtau2/dtheta_A = -1.50 ~ -1.69 N·m/rad，即重力本身带 +1.5~1.7 的负刚度
   （越过顶点就往 360deg 水平位滑）。纯前馈只能把这个斜坡抹到 ±0.1 N·m，
   抹不平，所以必须用位置刚度把它压过去：净刚度 = HOLD_KP - 1.7。
   8.0 手感太硬（推 5deg 就有 0.7 N·m 顶回来），8.0 -> 5.0 -> 3.5 逐级降：
   3.5 的净刚度只有 +1.8，仍然为正（压得住倒立摆，只是回中慢），
   推 5deg 的顶回力 0.31 N·m，接近"有点黏的零刚度"，示教手感可以接受。 */
volatile float g_hold_kp[2] = {3.5f, 2.5f};
/* 保持在位的阻尼。电机自带的 kd 吃的是未滤波速度，DM 静止时测速仍有
   ±0.2 rad/s 的量化跳变，kd 大了会变成力矩噪声，臂会抖。
   所以这几档阻尼走软件（下面 v_filt 先做 20 Hz 低通），电机 kd 仍用 g_drag_kd。
   跟随 kp=3.5 重算：kd ≈ 2*sqrt(K*J)，K=1.8、J≈0.05 时 0.6，
   取 0.50（zeta≈0.83）略欠阻尼，回中带一点过冲，手感"活"而不"黏"。 */
volatile float g_hold_kd[2] = {0.50f, 0.35f};
/* 保持力矩限幅同时决定"捕获窗口"：kp=3.5、限幅 1.2 N·m -> ±19.8deg。
   太大就失去保护，太小则稍微一碰就饱和掉出去。 */
volatile float g_hold_tau_limit[2] = {1.20f, 0.60f};
static const float HOLD_CAPTURE_SPEED = 0.10f;

volatile uint16_t g_grav_stat = 0;

#define GRAV_STAT_ENABLE    (1u << 0)
#define GRAV_STAT_CLAMPED   (1u << 1)
#define GRAV_STAT_RAMPING   (1u << 2)
#define GRAV_STAT_REAR_A    (1u << 3)
#define GRAV_STAT_REAR_B    (1u << 4)
#define GRAV_STAT_REAR_C    (1u << 5)
#define GRAV_STAT_SAG       (1u << 7)
#define GRAV_STAT_THERMAL   (1u << 8)

/* 各轴独立降额，避免一个热轴拖掉整条臂。
   阈值取 95/110：DM 系列转子保护一般在 120 度以上，原来的 70/80 会让
   一次几分钟的悬停标定就把 J2 的前馈削到 0，臂随即垮下来。
   另加 5 度回差，避免温度在阈值附近抖动时前馈以 10% 为台阶来回跳。 */
volatile float g_thermal_derate_start = 95.0f;
volatile float g_thermal_derate_end = 110.0f;
volatile float g_thermal_derate_hyst = 5.0f;
/* 降额下限：绝不允许把带重力负载的关节前馈切到 0。
   前馈归零 = 直接松手，比过热更危险；保底 0.60 让它缓慢下沉而不是砸下来。 */
volatile float g_thermal_min_scale = 0.60f;
volatile float g_thermal_scale = 1.0f;
volatile float g_thermal_scale_j2 = 1.0f;
volatile float g_thermal_scale_j3 = 1.0f;

volatile float g_dbg_ff_j2 = 0.0f;
volatile float g_dbg_ff_j3 = 0.0f;
volatile float g_dbg_damp_j2 = 0.0f;
volatile float g_dbg_damp_j3 = 0.0f;
volatile float g_dbg_out_j2 = 0.0f;
volatile float g_dbg_out_j3 = 0.0f;
volatile uint32_t g_heal_cnt = 0;
volatile uint32_t g_loop_cnt = 0;
volatile uint16_t g_dbg_sag_cnt = 0;
volatile float g_dbg_err_j2 = 0.0f;
volatile float g_dbg_err_j3 = 0.0f;
volatile float g_dbg_err_j5 = 0.0f;
volatile float g_dbg_tau_cmd_j2 = 0.0f;
volatile float g_dbg_tau_cmd_j3 = 0.0f;
volatile float g_dbg_tau_cmd_j5 = 0.0f;

void Arm_Control_Init(void)
{
    Arm_State_Init();
}

void Arm_Control_Loop(void)
{
    g_loop_cnt++;
    Joint_UpdateState(g_arm.motors, g_arm.q, g_arm.v);

    static float calib_hold[6] = {0};
    static uint8_t calib_prev = 0;
    if (g_calib_kp > 0.0f && !calib_prev) {
        for (int i = 0; i < 6; i++) calib_hold[i] = g_arm.q[i];
    }
    calib_prev = (g_calib_kp > 0.0f) ? 1u : 0u;

    if (g_grav_zero_cmd == 1) {
        g_pose_hold_enable = 0;
        Arm_GravityZeroCapture(g_arm.q);
        g_grav_zero_cmd = 2;
    }

    float q_gravity[6];
    for (int i = 0; i < 6; i++) q_gravity[i] = g_arm.q[i] + g_gravity_zero[i];
    Arm_CalcGravityTorque(q_gravity, g_arm.tau_gravity);

    uint16_t stat = 0;
    if (g_grav_enable) stat |= GRAV_STAT_ENABLE;
    if (g_cosA < 0.0f) stat |= GRAV_STAT_REAR_A;
    if (g_cosB < 0.0f) stat |= GRAV_STAT_REAR_B;
    if (g_cosC < 0.0f) stat |= GRAV_STAT_REAR_C;

    g_dbg_err_j2 = g_grav_dir_j2 * g_arm.motors[1].tor - g_arm.tau_gravity[1];
    g_dbg_err_j3 = g_grav_dir_j3 * g_arm.motors[2].tor - g_arm.tau_gravity[2];
    g_dbg_err_j5 = g_grav_dir_j5 * g_arm.motors[4].tor - g_arm.tau_gravity[4];

    const uint8_t safety_ok = Safety_CheckArm(&g_arm);
    const uint8_t any_offline = g_safety_diag.offline_mask != 0;
    static uint8_t prev_safety_ok = 1;
    static uint8_t prev_any_offline = 1;   /* 上电时全部未回帧，不记为掉线事件 */
    if ((prev_safety_ok && !safety_ok) || (!prev_any_offline && any_offline)) {
        g_fault_snapshot.tick_ms = HAL_GetTick();
        g_fault_snapshot.reason = g_safety_diag.reason;
        g_fault_snapshot.offline_mask = g_safety_diag.offline_mask;
        g_fault_snapshot.hot_mask = g_safety_diag.hot_mask;
        for (int i = 0; i < 6; i++) {
            g_fault_snapshot.rx_age_ms[i] = g_safety_diag.rx_age_ms[i];
            g_fault_snapshot.drive_status[i] = can2_motor_rx_status[i];
            g_fault_snapshot.q[i] = g_arm.q[i];
            g_fault_snapshot.v[i] = g_arm.v[i];
            g_fault_snapshot.previous_ff[i] = g_arm.tau_final[i];
            g_fault_snapshot.feedback[i] = g_arm.motors[i].tor;
        }
        g_fault_snapshot.count++;
        if (!safety_ok) BSP_CAN2_AbortPendingOnSafetyStop();
        if (g_grav_enable) g_dbg_sag_cnt++;
    }
    prev_safety_ok = safety_ok;
    prev_any_offline = any_offline;
    if (!safety_ok) stat |= GRAV_STAT_SAG;

    /* 电机断电后重新上电会回到失能态：上线瞬间补一次使能；
       仍离线的每 500 ms 补一次，故障只清一次，避免反复清掉真实保护。 */
    {
        static uint32_t t_heal = 0;
        static uint8_t prev_online[6];
        static uint8_t cleared[6];
        const uint32_t now = HAL_GetTick();

        for (int i = 0; i < 6; i++) {
            if (g_arm.is_online[i] && !prev_online[i]) {
                DM_J4310_Enable(g_arm.motors[i].id);
                cleared[i] = 0;
                g_heal_cnt++;
            }
            prev_online[i] = g_arm.is_online[i];
        }

        if (now > 3000 && (now - t_heal) >= 500) {
            t_heal = now;
            for (int i = 0; i < 6; i++) {
                if (g_arm.is_online[i]) continue;
                if (!cleared[i]) {
                    DM_J4310_ClearError(g_arm.motors[i].id);
                    cleared[i] = 1;
                }
                DM_J4310_Enable(g_arm.motors[i].id);
                g_heal_cnt++;
            }
        }
    }

    float thermal_scale[6];
    {
        /* 回差锁存：超温后必须回落到 start - hyst 以下才解除降额。 */
        static uint8_t derate_latched[6];
        for (int i = 0; i < 6; i++) {
            float t_hot = g_arm.motors[i].t_mos;
            if (g_arm.motors[i].t_rotor > t_hot) t_hot = g_arm.motors[i].t_rotor;
            thermal_scale[i] = 1.0f;

            if (!derate_latched[i]) {
                if (t_hot <= g_thermal_derate_start) continue;
                derate_latched[i] = 1;
            } else if (t_hot < (g_thermal_derate_start - g_thermal_derate_hyst)) {
                derate_latched[i] = 0;
                continue;
            }

            float span = g_thermal_derate_end - g_thermal_derate_start;
            if (span < 1.0f) span = 1.0f;
            float lo = g_thermal_min_scale;
            if (lo > 1.0f) lo = 1.0f;
            if (lo < 0.0f) lo = 0.0f;
            thermal_scale[i] = Math_Clamp((g_thermal_derate_end - t_hot) / span, lo, 1.0f);
            stat |= GRAV_STAT_THERMAL;
        }
    }
    g_thermal_scale_j2 = thermal_scale[1];
    g_thermal_scale_j3 = thermal_scale[2];
    g_thermal_scale = thermal_scale[1];

    static uint8_t hold_active = 0;
    static float hold_q[2];
    /* 软件阻尼用的低通速度。hold 关闭时 alpha=1，直接跟随，避免下次打开
       瞬间拿着一个几秒钟前的旧速度去出力矩。 */
    static float v_filt[2];
    uint8_t hold_requested = g_pose_hold_enable != 0;
    if (hold_requested && (!safety_ok || g_arm.mode != ARM_SYS_ZERO_FORCE ||
        !g_arm.is_online[1] || !g_arm.is_online[2] || !g_grav_enable ||
        g_calib_kp > 0.0f || thermal_scale[1] < 1.0f || thermal_scale[2] < 1.0f)) {
        g_pose_hold_enable = 0;
        hold_requested = 0;
    }
    if (hold_requested && !hold_active) {
        if (fabsf(g_arm.v[1]) <= HOLD_CAPTURE_SPEED &&
            fabsf(g_arm.v[2]) <= HOLD_CAPTURE_SPEED) {
            hold_q[0] = g_arm.q[1];
            hold_q[1] = g_arm.q[2];
        } else {
            g_pose_hold_enable = 0;
            hold_requested = 0;
        }
    }
    hold_active = hold_requested;
    {
        /* 20 Hz 一阶低通：alpha = 1 - exp(-2*pi*20*0.002) ≈ 0.22 */
        const float vf_alpha = hold_active ? 0.22f : 1.0f;
        for (int i = 0; i < 2; i++) {
            v_filt[i] += vf_alpha * (g_arm.v[i + 1] - v_filt[i]);
        }
    }
    for (int i = 0; i < 2; i++) {
        g_dbg_comp_scaled[i] = 0.0f;
        g_dbg_hold_torque[i] = 0.0f;
        g_dbg_comp_target[i] = 0.0f;
    }

    for (int i = 0; i < 6; i++) {
        const float p_tgt = (g_calib_kp > 0.0f) ? calib_hold[i] : g_arm.q[i];
        g_arm.motors[i].p_des = p_tgt;
        g_arm.motors[i].v_des = 0.0f;
        g_arm.motors[i].kp = g_calib_kp;

        if (!g_arm.is_online[i] || !safety_ok) {
            g_arm.motors[i].kp = 0.0f;
            g_arm.motors[i].kd = 0.0f;
            g_arm.motors[i].t_ff = 0.0f;
            g_arm.tau_final[i] = 0.0f;
            DM_J4310_SendMIT(&g_arm.motors[i]);
            continue;
        }

        /* 标定阻尼只给 J2/J3；其余轴维持拖动阻尼，避免腕部抖振。 */
        g_arm.motors[i].kd = ((g_calib_kp > 0.0f) && (i == 1 || i == 2)) ? g_calib_kd
                           : ((i == 3) ? g_j4_kd : g_drag_kd);

        float comp_tor = (g_grav_enable && g_calib_kp <= 0.0f) ? g_arm.tau_gravity[i] : 0.0f;
        comp_tor *= thermal_scale[i];
        if (i == 1) {
            comp_tor *= g_grav_dir_j2 * g_scale_j2;
        } else if (i == 2) {
            comp_tor *= g_grav_dir_j3 * g_scale_j3;
        } else if (i == 3) {
            comp_tor *= g_grav_dir_j4 * g_scale_j4;
        } else if (i == 4) {
            comp_tor = g_j5_comp_enable ? comp_tor * g_grav_dir_j5 * g_scale_j5 : 0.0f;
        } else {
            comp_tor = 0.0f;
        }

        if (i == 1 || i == 2) g_dbg_comp_scaled[i - 1] = comp_tor;
        if (hold_active && (i == 1 || i == 2)) {
            /* 位置修正与重力前馈共用力矩限幅和斜坡。
               P 项压住 J2 在 thetaA≈270deg 的负刚度，D 项用低通后的速度，
               否则速度量化噪声会被 kd=1.1 放大成 ±0.22 N·m 的抖动。 */
            const float error = hold_q[i - 1] - g_arm.q[i];
            const float limit = g_hold_tau_limit[i - 1];
            float hold_torque = g_hold_kp[i - 1] * error - g_hold_kd[i - 1] * v_filt[i - 1];
            hold_torque = Math_Clamp(hold_torque, -limit, limit);
            g_dbg_hold_torque[i - 1] = hold_torque;
            comp_tor += hold_torque;
        }
        if (i == 1 || i == 2) g_dbg_comp_target[i - 1] = comp_tor;

        const float clamped = Math_Clamp(comp_tor, -TAU_LIMITS[i], TAU_LIMITS[i]);
        if (fabsf(comp_tor) > TAU_LIMITS[i]) stat |= GRAV_STAT_CLAMPED;
        if (fabsf(clamped - g_arm.tau_final[i]) > 0.1f) stat |= GRAV_STAT_RAMPING;

        g_arm.tau_final[i] = Math_Ramp(clamped, g_arm.tau_final[i], 0.03f);
        g_arm.motors[i].t_ff = g_arm.tau_final[i];

        DM_J4310_SendMIT(&g_arm.motors[i]);
    }

    g_dbg_ff_j2 = g_arm.motors[1].t_ff;
    g_dbg_ff_j3 = g_arm.motors[2].t_ff;
    g_dbg_damp_j2 = -g_arm.motors[1].kd * g_arm.v[1];
    g_dbg_damp_j3 = -g_arm.motors[2].kd * g_arm.v[2];
    g_dbg_out_j2 = g_dbg_ff_j2 + g_dbg_damp_j2;
    g_dbg_out_j3 = g_dbg_ff_j3 + g_dbg_damp_j3;
    g_dbg_tau_cmd_j2 = g_dbg_out_j2 + g_arm.motors[1].kp
        * (g_arm.motors[1].p_des - g_arm.q[1]);
    g_dbg_tau_cmd_j3 = g_dbg_out_j3 + g_arm.motors[2].kp
        * (g_arm.motors[2].p_des - g_arm.q[2]);
    g_dbg_tau_cmd_j5 = g_arm.motors[4].t_ff - g_arm.motors[4].kd * g_arm.v[4]
        + g_arm.motors[4].kp * (g_arm.motors[4].p_des - g_arm.q[4]);
    g_dbg_torque_tracking[0] = g_arm.motors[1].tor - g_dbg_tau_cmd_j2;
    g_dbg_torque_tracking[1] = g_arm.motors[2].tor - g_dbg_tau_cmd_j3;
    g_grav_stat = stat;
}
