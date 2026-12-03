#ifndef SAFETY_H
#define SAFETY_H

#include "arm_state.h"

/* reason: 0 ready, 1 startup, 2 部分轴掉线（只停该轴）, 3 overtemperature, 4 recovery wait. */
typedef struct {
    uint32_t rx_age_ms[6];
    uint8_t offline_mask;
    uint8_t hot_mask;
    uint8_t reason;
} ArmSafetyDiag_t;

extern volatile ArmSafetyDiag_t g_safety_diag;

uint8_t Safety_CheckArm(ArmState_t *arm);

#endif
