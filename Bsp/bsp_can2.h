#ifndef BSP_CAN2_H
#define BSP_CAN2_H

#include "main.h"
#include "can.h"

extern volatile uint32_t can2_rx_frame_cnt;
extern volatile uint32_t can2_rx_arm_id_cnt;
extern volatile uint32_t can2_mit_tx_enqueued[6];
extern volatile uint32_t can2_mit_tx_missed[6];
extern volatile uint32_t can2_motor_rx_valid[6];
extern volatile uint8_t can2_motor_rx_status[6];
extern volatile uint32_t can2_tx_mailbox_timeout_cnt;
extern volatile uint32_t can2_tx_hal_error_cnt;
extern volatile uint32_t can2_tx_last_hal_error;
extern volatile uint32_t can2_tx_safety_abort_req_cnt;

void BSP_CAN2_Init(void);
uint8_t BSP_CAN2_SendMsg(uint32_t std_id, uint8_t *data, uint8_t len);
uint8_t BSP_CAN2_SendMotorMIT(uint32_t std_id, uint8_t data[8]);
void BSP_CAN2_AbortPendingOnSafetyStop(void);

#endif
