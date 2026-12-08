#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H

#include <stdint.h>

typedef struct {
    uint32_t count;
    uint32_t tick_ms;
    uint8_t reason;
    uint8_t offline_mask;
    uint8_t hot_mask;
    uint32_t rx_age_ms[6];
    uint8_t drive_status[6];
    float q[6];
    float v[6];
    float previous_ff[6];
    float feedback[6];
} ArmFaultSnapshot_t;

/* Fault snapshot stays available after communication recovers, until the next trip. */
extern volatile ArmFaultSnapshot_t g_fault_snapshot;
/* Index 0 = J2, 1 = J3. Tracking is feedback minus the current MIT torque command. */
extern volatile float g_dbg_comp_scaled[2];
/* 降额前减降额后的重力前馈，单位 N·m，沿关节正方向带符号。下标 0=J2，1=J3。 */
extern volatile float g_dbg_thermal_torque_removed[2];
extern volatile float g_dbg_hold_torque[2];
extern volatile float g_dbg_comp_target[2];
extern volatile float g_dbg_torque_tracking[2];

void Arm_Control_Init(void);
void Arm_Control_Loop(void);

extern volatile uint16_t g_dbg_sag_cnt;
extern volatile float g_dbg_err_j2;
extern volatile float g_dbg_err_j3;
extern volatile float g_dbg_err_j5;
extern volatile float g_dbg_tau_cmd_j2;
extern volatile float g_dbg_tau_cmd_j3;
extern volatile float g_dbg_tau_cmd_j5;
extern volatile float g_thermal_derate_start;
extern volatile float g_thermal_derate_end;
extern volatile float g_thermal_scale;
extern volatile float g_thermal_scale_j2;
extern volatile float g_thermal_scale_j3;
extern volatile float g_dbg_ff_j2;
extern volatile float g_dbg_ff_j3;
extern volatile float g_dbg_damp_j2;
extern volatile float g_dbg_damp_j3;
extern volatile float g_dbg_out_j2;
extern volatile float g_dbg_out_j3;

#endif
