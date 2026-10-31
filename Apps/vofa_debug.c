#include "vofa_debug.h"
#include "arm_state.h"
#include "gravity_model.h"
#include "zigbee.h"
#include "bsp_can2.h"
#include "custom_ctrl.h"
#include <stdio.h>
#include <math.h>

extern UART_HandleTypeDef huart3;
extern UART_HandleTypeDef huart6;
extern UART_HandleTypeDef huart7;

/* 调试口选择，Watch 里实时改，不用重烧：
     0 = USART3 (PD8)   默认
     1 = UART7  (PE8)   备用。工程里 UART7 配好了但没被任何模块使用。
     2 = USART6 (PG14)  Zigbee 口，仅调试用。设成 2 时 Zigbee_SendJoints
                        会自动停发，否则两路数据会互相穿插成乱码。
   三个口都是 115200 / 8N1。 */
volatile uint8_t g_vofa_port = 0;

/* 发送计数：判断"MCU 到底有没有在发"。
   串口收不到数据时先看这两个：
     vofa_tx_cnt 在涨、PC 收不到 -> 100% 接线问题（PD8 没接到 TTL 的 RX）
     vofa_tx_cnt 不涨             -> 软件问题（任务没跑 / UART 忙）
   注意：HAL_UART_Transmit 是阻塞的，一行 268B@115200 约 23ms，
   超时给 30ms 才不会被截断。 */
volatile uint32_t vofa_tx_cnt = 0;      /* 成功发送的行数 */
volatile uint32_t vofa_tx_err = 0;      /* 超时/失败次数 */

void VOFA_SendData(void)
{
    /*
     * 输出：q1..q6（主手实测关节角）、tor1..tor6（电机实测力矩）、
     *       链路状态及最近 15 个 USART6 原始字节。
     * 第 7~12 个浮点原来是控制器目标角，现改为电机力矩 —— 重力辨识要用它，
     * 且字段数不变，不必加大 buf（CommTask 栈只有 2KB）。
     */
    uint8_t online_mask = 0;
    for (int i = 0; i < 6; i++)
        if (g_arm.is_online[i]) online_mask |= (uint8_t)(1u << i);

    Custom_Ctrl_t ctrl_snapshot;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    for (int i = 0; i < CUSTOM_FRAME_ANGLES; i++)
        ctrl_snapshot.target_joint[i] = custom_ctrl.target_joint[i];
    ctrl_snapshot.active = custom_ctrl.active;
    ctrl_snapshot.last_update_time = custom_ctrl.last_update_time;
    ctrl_snapshot.online = custom_ctrl.online;
    __set_PRIMASK(primask);

    uint32_t now = HAL_GetTick();
    uint32_t ctrl_age_ms = ctrl_snapshot.online ? now - ctrl_snapshot.last_update_time : 0xFFFFFFFFu;
    /* 一整行最坏约 268 字符（12 个 %.3f + 24 个整数 + 15 个原始字节），
       留到 320 够用。别再加到 448——那是放在 CommTask 栈上的。 */
    char buf[320];
    int len = snprintf(buf, sizeof(buf),
        "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%u,%u,%u,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u\n",
        g_arm.q[0], g_arm.q[1], g_arm.q[2],
        g_arm.q[3], g_arm.q[4], g_arm.q[5],
        g_arm.motors[0].tor, g_arm.motors[1].tor,
        g_arm.motors[2].tor, g_arm.motors[3].tor,
        g_arm.motors[4].tor, g_arm.motors[5].tor,
        (unsigned)g_arm.mode,
        (unsigned)online_mask,
        (unsigned)((ctrl_snapshot.online ? 1u : 0u) | (ctrl_snapshot.active ? 2u : 0u)),
        (unsigned long)zigbee_send_cnt,
        (unsigned long)zigbee_tx_ok_cnt,
        (unsigned long)zigbee_tx_err_cnt,
        (unsigned long)custom_ctrl_rx_byte_cnt,
        (unsigned long)custom_ctrl_valid_frame_cnt,
        (unsigned long)zigbee_frame_err_cnt,
        (unsigned long)zigbee_rx_err_cnt,
        (unsigned long)ctrl_age_ms,
        (unsigned long)can2_rx_frame_cnt,
        (unsigned long)can2_rx_arm_id_cnt,
        (unsigned)custom_ctrl_rx_raw[0],
        (unsigned)custom_ctrl_rx_raw[1],
        (unsigned)custom_ctrl_rx_raw[2],
        (unsigned)custom_ctrl_rx_raw[3],
        (unsigned)custom_ctrl_rx_raw[4],
        (unsigned)custom_ctrl_rx_raw[5],
        (unsigned)custom_ctrl_rx_raw[6],
        (unsigned)custom_ctrl_rx_raw[7],
        (unsigned)custom_ctrl_rx_raw[8],
        (unsigned)custom_ctrl_rx_raw[9],
        (unsigned)custom_ctrl_rx_raw[10],
        (unsigned)custom_ctrl_rx_raw[11],
        (unsigned)custom_ctrl_rx_raw[12],
        (unsigned)custom_ctrl_rx_raw[13],
        (unsigned)custom_ctrl_rx_raw[14]);

    if (len > 0 && len < (int)sizeof(buf))
    {
        /* 一行约 268 字节 @115200 = 23.3ms，超时必须大于它，否则每帧都被截断 */
        UART_HandleTypeDef *hp = (g_vofa_port == 2) ? &huart6
                                : (g_vofa_port == 1) ? &huart7
                                                     : &huart3;
        if (HAL_UART_Transmit(hp, (uint8_t *)buf, (uint16_t)len, 30) == HAL_OK)
            vofa_tx_cnt++;
        else
            vofa_tx_err++;
    }
}
