#ifndef DM_J4310_H
#define DM_J4310_H

#include "main.h"

#define DM_P_MIN   -12.56637f
#define DM_P_MAX    12.56637f
#define DM_V_MIN   -30.0f
#define DM_V_MAX    30.0f
#define DM_KP_MIN   0.0f
#define DM_KP_MAX   500.0f
#define DM_KD_MIN   0.0f
#define DM_KD_MAX   5.0f
#define DM_T_MIN   -10.0f
#define DM_T_MAX    10.0f

typedef struct {
    uint16_t id;
    uint16_t master_id;
    float pos_raw;
    float pos;
    float vel;
    float tor;
    float t_mos;
    float t_rotor;
    volatile uint32_t last_update_time;
    float zero_offset;
    int8_t dir;
    float p_des;
    float v_des;
    float kp;
    float kd;
    float t_ff;
} DM_J4310_t;

void DM_J4310_Init(DM_J4310_t *motor, uint16_t can_id, uint16_t master_id, int8_t dir);
void DM_J4310_Enable(uint16_t can_id);
void DM_J4310_ClearError(uint16_t can_id);
void DM_J4310_SendMIT(DM_J4310_t *motor);
void DM_J4310_DecodeByMasterId(DM_J4310_t *motors, uint8_t motor_num, uint32_t std_id, uint8_t *rx_data);

#endif
