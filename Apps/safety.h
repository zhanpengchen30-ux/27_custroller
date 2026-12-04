#ifndef SAFETY_H
#define SAFETY_H

#include "arm_state.h"

#define OVERTEMP_TRIP_C       85.0f
#define OVERTEMP_RELEASE_C    80.0f

/* reason: 0 正常，1 启动，2 正常运行中有轴掉线，3 过温，4 急停恢复等待。 */
typedef struct {
    uint32_t rx_age_ms[6];
    uint8_t offline_mask;
    uint8_t hot_mask;
    uint8_t reason;
    float motor_temp_c[6];
} ArmSafetyDiag_t;

extern volatile ArmSafetyDiag_t g_safety_diag;

uint8_t Safety_CheckArm(ArmState_t *arm);

#endif
