#include "safety.h"

#define TIMEOUT_THRESHOLD_MS 200
#define OVERTEMP_TRIP_C       85.0f
#define OVERTEMP_RELEASE_C    80.0f
#define RECOVERY_GOOD_FRAMES  50

volatile ArmSafetyDiag_t g_safety_diag;

/* 单轴掉线只停该轴，其余轴继续补偿；只有过温才整臂停。
   返回值 0 表示整臂停止（过温或过温恢复等待）。 */
uint8_t Safety_CheckArm(ArmState_t *arm)
{
    static uint8_t overtemp_latch = 0;
    static uint16_t all_ok_frames = 0;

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
        if (arm->motors[i].t_mos > OVERTEMP_TRIP_C ||
            arm->motors[i].t_rotor > OVERTEMP_TRIP_C)
            g_safety_diag.hot_mask |= (1u << i);
    }

    g_safety_diag.reason = 0;
    if (HAL_GetTick() < 2500) {
        g_safety_diag.reason = 1;
        return 1;
    }

    if (g_safety_diag.hot_mask) {
        overtemp_latch = 1;
    } else if (overtemp_latch) {
        uint8_t cool = 1;
        for (int i = 0; i < 6; i++) {
            if (arm->motors[i].t_mos > OVERTEMP_RELEASE_C ||
                arm->motors[i].t_rotor > OVERTEMP_RELEASE_C) {
                cool = 0;
                break;
            }
        }
        if (cool) overtemp_latch = 0;
    }
    if (overtemp_latch) {
        g_safety_diag.reason = 3;
        arm->mode = ARM_SYS_EMERGENCY;
        all_ok_frames = 0;
        return 0;
    }

    if (g_safety_diag.offline_mask) {
        g_safety_diag.reason = 2;
        all_ok_frames = 0;
        return 1;
    }

    if (all_ok_frames < RECOVERY_GOOD_FRAMES) all_ok_frames++;
    if (arm->mode == ARM_SYS_EMERGENCY) {
        if (all_ok_frames < RECOVERY_GOOD_FRAMES) {
            g_safety_diag.reason = 4;
            return 0;
        }
        arm->mode = ARM_SYS_ZERO_FORCE;
    }
    return 1;
}
