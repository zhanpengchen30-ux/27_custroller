#include "safety.h"

#define TIMEOUT_THRESHOLD_MS 200
#define RECOVERY_GOOD_CYCLES 50

volatile ArmSafetyDiag_t g_safety_diag;

/* 正常运行时单轴掉线只停该轴。过温进入急停后，整臂保持零力，
   直到冷却且连续 50 拍全轴在线。期间任一轴掉线都会重置恢复计数。 */
uint8_t Safety_CheckArm(ArmState_t *arm)
{
    static uint8_t overtemp_latch = 0;
    static uint16_t all_ok_cycles = 0;

    g_safety_diag.offline_mask = 0;
    g_safety_diag.hot_mask = 0;
    for (int i = 0; i < 6; i++) {
        const uint32_t last_rx = arm->motors[i].last_update_time;
        const uint32_t age = HAL_GetTick() - last_rx;
        g_safety_diag.rx_age_ms[i] = last_rx == 0 ? UINT32_MAX : age;
        if (last_rx == 0 || age > TIMEOUT_THRESHOLD_MS) {
            g_safety_diag.offline_mask |= (1u << i);
            arm->is_online[i] = 0;
        } else {
            arm->is_online[i] = 1;
        }
        const float mos = arm->motors[i].t_mos;
        const float rotor = arm->motors[i].t_rotor;
        const float motor_temp = (mos > rotor) ? mos : rotor;
        g_safety_diag.motor_temp_c[i] = motor_temp;
        if (motor_temp > OVERTEMP_TRIP_C) g_safety_diag.hot_mask |= (1u << i);
    }

    g_safety_diag.reason = 0;
    if (arm->mode == ARM_SYS_INIT && HAL_GetTick() < 2500) {
        g_safety_diag.reason = 1;
        return 1;
    }

    if (g_safety_diag.hot_mask) {
        overtemp_latch = 1;
    } else if (overtemp_latch) {
        uint8_t cool = 1;
        for (int i = 0; i < 6; i++) {
            if (g_safety_diag.motor_temp_c[i] > OVERTEMP_RELEASE_C) {
                cool = 0;
                break;
            }
        }
        if (cool) overtemp_latch = 0;
    }
    if (overtemp_latch) {
        g_safety_diag.reason = 3;
        arm->mode = ARM_SYS_EMERGENCY;
        all_ok_cycles = 0;
        return 0;
    }

    if (arm->mode == ARM_SYS_EMERGENCY) {
        if (g_safety_diag.offline_mask) all_ok_cycles = 0;
        else all_ok_cycles++;
        if (all_ok_cycles < RECOVERY_GOOD_CYCLES) {
            g_safety_diag.reason = 4;
            return 0;
        }
        all_ok_cycles = 0;
        arm->mode = ARM_SYS_ZERO_FORCE;
    }
    if (g_safety_diag.offline_mask) g_safety_diag.reason = 2;
    return 1;
}
