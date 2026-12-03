#include "bsp_can2.h"
#include "dm_j4310.h"
#include "arm_state.h"

extern CAN_HandleTypeDef hcan2;

volatile uint32_t can2_rx_frame_cnt = 0;
volatile uint32_t can2_rx_arm_id_cnt = 0;
volatile uint32_t can2_mit_tx_enqueued[6];
volatile uint32_t can2_mit_tx_missed[6];
volatile uint32_t can2_motor_rx_valid[6];
volatile uint8_t can2_motor_rx_status[6];
volatile uint32_t can2_tx_mailbox_timeout_cnt;
volatile uint32_t can2_tx_hal_error_cnt;
volatile uint32_t can2_tx_last_hal_error;
volatile uint32_t can2_tx_safety_abort_req_cnt;

/* TIM7 is the 1 MHz HAL timebase and rolls over every millisecond. */
#define TX_MAILBOX_WAIT_US 300u

void BSP_CAN2_Init(void)
{
    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_CAN2_CLK_ENABLE();

    CAN_FilterTypeDef can_filter = {0};
    can_filter.FilterBank = 14;
    can_filter.FilterMode = CAN_FILTERMODE_IDMASK;
    can_filter.FilterScale = CAN_FILTERSCALE_32BIT;
    can_filter.FilterFIFOAssignment = CAN_RX_FIFO0;
    can_filter.FilterActivation = ENABLE;
    can_filter.SlaveStartFilterBank = 14;

    HAL_CAN_ConfigFilter(&hcan2, &can_filter);
    HAL_CAN_Start(&hcan2);
    HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING);
}

uint8_t BSP_CAN2_SendMsg(uint32_t std_id, uint8_t *data, uint8_t len)
{
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox;

    if (hcan2.State != HAL_CAN_STATE_LISTENING && hcan2.State != HAL_CAN_STATE_READY) {
        can2_tx_hal_error_cnt++;
        can2_tx_last_hal_error = HAL_CAN_GetError(&hcan2);
        return 0;
    }

    tx_header.StdId = std_id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = len;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0u) {
        const uint32_t start_ms = HAL_GetTick();
        const uint32_t start_us = TIM7->CNT;
        do {
            const uint32_t now_us = TIM7->CNT;
            const uint32_t elapsed_us = (now_us >= start_us)
                ? now_us - start_us : 1000u - start_us + now_us;
            if (elapsed_us >= TX_MAILBOX_WAIT_US || HAL_GetTick() - start_ms >= 2u) {
                can2_tx_mailbox_timeout_cnt++;
                return 0;
            }
        } while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan2) == 0u);
    }

    if (HAL_CAN_AddTxMessage(&hcan2, &tx_header, data, &tx_mailbox) != HAL_OK) {
        can2_tx_hal_error_cnt++;
        can2_tx_last_hal_error = HAL_CAN_GetError(&hcan2);
        return 0;
    }
    return 1;
}

uint8_t BSP_CAN2_SendMotorMIT(uint32_t std_id, uint8_t data[8])
{
    const uint8_t enqueued = BSP_CAN2_SendMsg(std_id, data, 8u);
    for (int i = 0; i < 6; i++) {
        if (g_arm.motors[i].id != std_id) continue;
        if (enqueued) can2_mit_tx_enqueued[i]++;
        else can2_mit_tx_missed[i]++;
        break;
    }
    return enqueued;
}

void BSP_CAN2_AbortPendingOnSafetyStop(void)
{
    can2_tx_safety_abort_req_cnt++;
    if (HAL_CAN_AbortTxRequest(&hcan2, CAN_TX_MAILBOX0 | CAN_TX_MAILBOX1 | CAN_TX_MAILBOX2) != HAL_OK) {
        can2_tx_hal_error_cnt++;
        can2_tx_last_hal_error = HAL_CAN_GetError(&hcan2);
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN2) return;

    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) != HAL_OK) return;

    can2_rx_frame_cnt++;
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8u)
        return;
    for (int i = 0; i < 6; i++) {
        if (g_arm.motors[i].master_id == rx_header.StdId) {
            can2_rx_arm_id_cnt++;
            can2_motor_rx_valid[i]++;
            can2_motor_rx_status[i] = rx_data[0] >> 4;
            DM_J4310_DecodeByMasterId(g_arm.motors, 6, rx_header.StdId, rx_data);
            break;
        }
    }
}
