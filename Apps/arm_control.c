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
/* 1.0 表示系数已直接拟合到实测负载，不再需要额外缩放。
   配套 g_grav_offset_j2=-0.047 与 J2 独立的 g_K2_j2/g_K3_j2。
   历史：0.87（配 offset -0.138）→ 0.889（配 offset -0.033）
   → 1.0（配 J2 独立 K2/K3，35 点 RMS 0.112、最大 0.317）。
   调 offset 或 K 必须同时重算 scale，三者互相补偿，不可单独改一个。
   已知弱点：θA≈-178 deg（elbow 近直、臂朝正后）仍过补约 0.32 N·m，
   LocalTrim 的 near_minus_180 只抵了 0.325，该姿态需要单独再标。 */
volatile float g_scale_j2 = 1.0f;
/* 置 0 可在同一版固件上对照原前馈。 */
volatile uint8_t g_j2_pose_trim_enable = 1;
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
volatile float g_dbg_thermal_torque_removed[2];
volatile float g_dbg_hold_torque[2];
volatile float g_dbg_hold_i[2];
volatile float g_dbg_comp_target[2];
volatile float g_dbg_torque_tracking[2];

static const float TAU_LIMITS[6] = {1.5f, 4.2f, 1.8f, 1.5f, 1.0f, 0.8f};
/* 软保持刚度。J2 在 thetaA≈270deg（竖直位）附近最难受：这一段重力载荷
   从 0 长到满量程，实测 dtau2/dtheta_A ≈ -1.5 ~ -1.7 N·m/rad。余弦前馈
   的斜率与重力斜率相抵（这也是为什么不能靠调 g_scale 把它抹平），残下来
   的是一段恒定偏置，而这段偏偏是"力臂最长、库仑摩擦最小"的地方：一点
   偏置就能把它从 280deg 一路推到 360deg 的水平位（70 s 日志实测），中间
   不会自己停 —— 这就是"往 360 度飘"。前馈抹不平，只能叠闭环位置刚度。
   注意净刚度就是 kp 本身，不存在"kp 减去 1.7"这回事（早先那句是错的）。
   调参历程 8.0 -> 5.0 -> 3.5 -> 2.0 -> 1.5，每次都是"推起来太硬"。
   1.5 的推 5deg 顶回力只有 0.131 N·m，配合下面的拖动跟随，手感接近
   "带一点回中的自由拖动"。刚度降下来后精度交给积分项（静态误差仍归零），
   所以没必要为了准而硬。 */
volatile float g_hold_kp[2] = {1.5f, 1.2f};
/* 保持在位的阻尼。电机自带的 kd 吃的是未滤波速度，DM 静止时测速仍有
   ±0.2 rad/s 的量化跳变，kd 大了会变成力矩噪声，臂会抖。
   所以这几档阻尼走软件（下面 v_filt 先做 20 Hz 低通），电机 kd 仍用 g_drag_kd。
   kd 按 kp 同步降：kp=1.5、J2≈0.05 kg·m^2 时临界阻尼要 2*sqrt(kp*J)≈0.55，
   这里取 0.25 是**故意欠阻尼**（zeta≈0.46）。阻尼给足了会变"黏"，推的时候
   手上能明显感觉到一层滞涩；欠一点反而像"活的"，回中时会轻微过冲但收得住。 */
volatile float g_hold_kd[2] = {0.25f, 0.18f};
/* 保持力矩限幅。它同时是"推起来有多硬"的硬上限：1.2 N·m 时相当于要举起
   半个臂的重量才推得动，实测根本推不动。0.40 N·m 对应 kp=1.5 的 ±15.3deg
   保持带，超出后由拖动跟随接管，不会顶死。 */
volatile float g_hold_tau_limit[2] = {0.40f, 0.25f};
/* 积分项：吃掉模型残余力矩，让静态误差归零。
   P 项只能把残余折算成位置偏差（偏差 = 残余/kp）：kp 降到 1.5 以后，残余
   0.25 N·m 会停在 9.5deg 的偏差上，表现就是"某些姿态会慢慢往下沉"。加积分
   后不管模型差 0.1 还是 0.3 N·m，都会被积到刚好抵消，静态误差归零 —— 这也是
   敢把 kp 一路降到 1.5 的原因：刚度只管稳，精度由 I 项兜。
   ki 取 1.5：误差 2deg(0.035rad) 时每秒积 0.052 N·m，约 4 秒收敛。
   积分限幅远小于力矩限幅，防止持续偏置把臂推走。 */
volatile float g_hold_ki[2] = {1.5f, 1.0f};
volatile float g_hold_i_limit[2] = {0.30f, 0.15f};
/* 拖动跟随的门槛。固件没有"人正在拖"的输入，只能从状态推断：
   误差已经超出保持带、而且臂确实在动 —— 那就是人在推，把目标点挪到
   当前位置，别跟人较劲。松手后速度归零，目标就停在松手的地方。
   注意两个条件必须同时成立：
     - 只看速度不行：真失稳时臂也会动，跟着失稳方向跑就完了；
     - 只看误差也不行：慢漂移的误差也会长大，那正好是积分该修的东西。
   err 取 0.035 rad(2.0deg)：小于它按 P+I 正常纠（对应 kp=1.5 时 0.053 N·m
   的顶回力，正常示教微调不会触发跟随）；大于它且速度够就是拖动。
   speed 上限 0.8 rad/s，超过认为是跑飞而不是人手。 */
volatile float g_hold_follow_err = 0.035f;
volatile float g_hold_follow_speed = 0.10f;
/* 控制周期 2 ms（见 Tasks/task_arm_control.c 的 control_period_ms）。
   积分按固定 dt 累加，改控制周期必须同步改这里。 */
static const float HOLD_DT = 0.002f;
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

/* 各轴使用独立降额。默认窗口取现有过温恢复点至停机点，
   过温判断和降额共用同一拍的电机温度。
   0.60 会在零力模式下直接抽掉 40% 重力前馈，手臂当场失去支撑，
   而且并不省热 —— 托住负载的那份力本来就该出。改 0.80 只作提示性衰减。 */
#define THERMAL_MIN_SCALE_DEFAULT 0.80f
volatile float g_thermal_derate_start = OVERTEMP_RELEASE_C;
volatile float g_thermal_derate_end = OVERTEMP_TRIP_C;
volatile float g_thermal_derate_hyst = 5.0f;
/* 停机前保留非零前馈比例。 */
volatile float g_thermal_min_scale = THERMAL_MIN_SCALE_DEFAULT;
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

/* 等效姿态共用同一修正。离开实测带后用 10° 平滑过渡到零。 */
static float J2_TrimWeight(float delta_deg, float plateau_half_width_deg)
{
    float distance_deg = fabsf(delta_deg);
    if (distance_deg > 180.0f) {
        distance_deg = fabsf(remainderf(delta_deg, 360.0f));
    }
    const float w = Math_Clamp(1.0f - (distance_deg - plateau_half_width_deg) * 0.1f,
                               0.0f, 1.0f);
    return w * w * (3.0f - 2.0f * w);
}

static float J2_LocalTrim(float a_deg, float b_deg, float c_deg)
{
    const float elbow_deg = b_deg - a_deg;
    const float wrist_deg = c_deg - b_deg;

    /* 226.9~241.2° 的同类肘腕姿态实测差 +0.13~+0.18 N·m。
       0.115 是模型坐标的试补量，经过 J2 的 0.87 比例后约 +0.10 N·m。 */
    const float trim_at_elbow_132 = 0.115f * J2_TrimWeight(a_deg - 234.0f, 8.0f)
                                  * J2_TrimWeight(elbow_deg - 132.0f, 4.0f)
                                  * J2_TrimWeight(wrist_deg - 78.0f, 4.0f);

    /* 12 月 4 日第 4 组的实测差约 +0.10 N·m，先在测点附近补约 +0.07 N·m。 */
    const float trim_at_elbow_104 = 0.080f * J2_TrimWeight(a_deg - 233.0f, 2.0f)
                                  * J2_TrimWeight(elbow_deg - 104.0f, 2.0f)
                                  * J2_TrimWeight(wrist_deg - 104.0f, 2.0f);

    /* 12 月 6 日 Kp=30 静态锁位。腕近直时，两个水平端的 J2 偏差
       与中间姿态异号。先补一部分实测差值，姿态超出测量范围后平滑退出。 */
    const float aligned_elbow = J2_TrimWeight(elbow_deg, 8.0f);
    const float aligned_wrist = J2_TrimWeight(wrist_deg, 6.0f);
    const float near_zero = -0.172f * J2_TrimWeight(a_deg + 24.0f, 26.0f) * aligned_elbow;
    const float near_minus_180 = -0.325f * J2_TrimWeight(a_deg + 178.0f, 6.0f) * aligned_elbow;

    /* 12 月 8 日修正：θA≈-120° 这一项是「肘伸直」构型独有的偏差，只该由
       肘角门控。原先它被外层 aligned_wrist 乘掉：θA=-92.47、肘-5.7°、腕-74.8°
       的锁位点（实测 tor 0.310，模型只给 0.165，欠补 0.145 N·m）腕折 75°，
       权重归零 → 该项完全失效。同时去掉 folded_elbow（肘 132°）这一分支：
       该构型由上面的 trim_at_elbow_132 单独覆盖，重复叠加会过补。
       36 点验证：RMS 0.1130→0.0957，最大偏差不变，无一个点变差。 */
    const float near_vertical = 0.126f * J2_TrimWeight(a_deg + 120.0f, 28.0f)
                              * aligned_elbow;

    return trim_at_elbow_132 + trim_at_elbow_104
         + aligned_wrist * (near_zero + near_minus_180)
         + near_vertical;
}

void Arm_Control_Init(void)
{
    Arm_State_Init();
}

void Arm_Control_Loop(void)
{
    g_loop_cnt++;
    /* 先检查反馈时间戳，再读取角度，发布的角度至少与在线判定所依据的回帧一样新。 */
    const uint8_t safety_ok = Safety_CheckArm(&g_arm) && g_arm.mode != ARM_SYS_EMERGENCY;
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
        /* Watch 的配置受停机点约束，并至少保留 1°C 的降额窗口。 */
        const float start_setting = g_thermal_derate_start;
        const float end_setting = g_thermal_derate_end;
        const float hyst_setting = g_thermal_derate_hyst;
        const float min_setting = g_thermal_min_scale;
        const float start = Math_Clamp(isfinite(start_setting) ? start_setting : OVERTEMP_RELEASE_C,
                                       0.0f, OVERTEMP_TRIP_C - 1.0f);
        const float end = Math_Clamp(isfinite(end_setting) ? end_setting : OVERTEMP_TRIP_C,
                                     start + 1.0f, OVERTEMP_TRIP_C);
        const float hyst = Math_Clamp(isfinite(hyst_setting) ? hyst_setting : 5.0f, 0.0f, start);
        const float min_scale = (min_setting > 0.0f && min_setting <= 1.0f)
                              ? min_setting : THERMAL_MIN_SCALE_DEFAULT;
        for (int i = 0; i < 6; i++) {
            const float t_hot = g_safety_diag.motor_temp_c[i];
            thermal_scale[i] = 1.0f;

            if (!derate_latched[i]) {
                if (t_hot <= start) continue;
                derate_latched[i] = 1;
            } else if (t_hot <= start - hyst) {
                derate_latched[i] = 0;
                continue;
            }

            const float fraction = Math_Clamp((t_hot - start) / (end - start), 0.0f, 1.0f);
            thermal_scale[i] = 1.0f - (1.0f - min_scale) * fraction;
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
    /* 积分器状态。必须在重新捕获时清零，否则会把上一次姿态攒下的积分
       带过来，一开保持就被顶一下。 */
    static float hold_i[2];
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
            hold_i[0] = 0.0f;
            hold_i[1] = 0.0f;
        } else {
            g_pose_hold_enable = 0;
            hold_requested = 0;
        }
    }
    hold_active = hold_requested;
    if (!hold_active) {
        hold_i[0] = 0.0f;
        hold_i[1] = 0.0f;
    }
    {
        /* 20 Hz 一阶低通：alpha = 1 - exp(-2*pi*20*0.002) ≈ 0.22 */
        const float vf_alpha = hold_active ? 0.22f : 1.0f;
        for (int i = 0; i < 2; i++) {
            v_filt[i] += vf_alpha * (g_arm.v[i + 1] - v_filt[i]);
        }
    }
    for (int i = 0; i < 2; i++) {
        g_dbg_comp_scaled[i] = 0.0f;
        g_dbg_thermal_torque_removed[i] = 0.0f;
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

        float comp_tor = 0.0f;
        if (g_grav_enable && g_calib_kp <= 0.0f) {
            comp_tor = g_arm.tau_gravity[i];
            if (i == 1 && g_j2_pose_trim_enable && g_arm.mode == ARM_SYS_ZERO_FORCE &&
                g_arm.is_online[2] && g_arm.is_online[4]) {
                comp_tor += J2_LocalTrim(g_thA_deg, g_thB_deg, g_thC_deg);
            }
        }
        const float comp_before_thermal = comp_tor;
        comp_tor *= thermal_scale[i];
        if (i == 1 || i == 2) {
            const float axis_scale = (i == 1) ? g_grav_dir_j2 * g_scale_j2 : g_grav_dir_j3 * g_scale_j3;
            comp_tor *= axis_scale;
            g_dbg_thermal_torque_removed[i - 1] = comp_before_thermal * axis_scale - comp_tor;
        } else if (i == 3) {
            comp_tor *= g_grav_dir_j4 * g_scale_j4;
        } else if (i == 4) {
            comp_tor = g_j5_comp_enable ? comp_tor * g_grav_dir_j5 * g_scale_j5 : 0.0f;
        } else {
            comp_tor = 0.0f;
        }

        if (i == 1 || i == 2) g_dbg_comp_scaled[i - 1] = comp_tor;
        if (hold_active && (i == 1 || i == 2)) {
            /* 拖动跟随：误差超出保持带 + 臂确实在动 -> 认定是人在拖，
               把目标点挪到当前位置（清零积分），这样推起来是零阻力的，
               松手瞬间目标就停在松手的位置。 */
            const float vs = fabsf(v_filt[i - 1]);
            if (fabsf(hold_q[i - 1] - g_arm.q[i]) > g_hold_follow_err &&
                vs > g_hold_follow_speed && vs < 0.80f) {
                hold_q[i - 1] = g_arm.q[i];
                hold_i[i - 1] = 0.0f;
            }

            /* P 项压住 J2 在 thetaA≈270deg 的负刚度，D 项用低通后的速度，
               否则速度量化噪声会被 kd 放大成力矩抖动。
               I 项负责吃掉模型残余，让静态误差归零；拖动中或 P 已饱和时
               不积分，避免 windup。 */
            const float error = hold_q[i - 1] - g_arm.q[i];
            const float limit = g_hold_tau_limit[i - 1];
            const float p_term = g_hold_kp[i - 1] * error;
            const float d_term = g_hold_kd[i - 1] * v_filt[i - 1];

            if (fabsf(v_filt[i - 1]) < 0.15f &&
                fabsf(p_term + hold_i[i - 1]) < limit) {
                float integ = hold_i[i - 1] + g_hold_ki[i - 1] * error * HOLD_DT;
                integ = Math_Clamp(integ, -g_hold_i_limit[i - 1], g_hold_i_limit[i - 1]);
                hold_i[i - 1] = integ;
            }
            g_dbg_hold_i[i - 1] = hold_i[i - 1];

            float hold_torque = p_term + hold_i[i - 1] - d_term;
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
