#ifndef SAFETY_H
#define SAFETY_H

#include "arm_state.h"

/* 取 max(t_mos, t_rotor) 判定。DM J4310 静止吊 3.2 N·m 时转子约 0.9°C/s 上升，
   18 s 就从 69°C 到 85°C，80~85°C 属于正常作业带而不是异常。
   原 85/80 会让整臂在 86°C 锁存急停（需六轴全降到 80 以下才恢复），
   同时把重力前馈抽走最多 40%，反而让手臂失去支撑。改为 105/95：
   95~105 是降额提示带，超过 105 才急停。 */
#define OVERTEMP_TRIP_C       105.0f
#define OVERTEMP_RELEASE_C    95.0f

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
