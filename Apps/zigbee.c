#include "zigbee.h"
#include "usart.h"
#include "arm_state.h"
#include "custom_ctrl.h"
#include "vofa_debug.h"

/* Zigbee 链路（USART6）
 *   TX PG14：把主手 6 关节角 + 夹爪命令发给从手，10ms 一帧
 *   RX PG9 ：备用有线控制器，解析进 custom_ctrl，不参与发送
 *
 * 帧格式（18 字节，与从手 27_rm_arm/Modules/arm.c 严格一致）
 *   [0]      0xAA
 *   [1..12]  q0..q5，int16，单位 0.001 rad
 *   [13]     active  1=主手已使能
 *   [14]     grip    0=张开 1=闭合
 *   [15]     seq     帧序号，用于统计丢包
 *   [16]     crc8    CRC-8/ATM(0x07)，覆盖 [0..15]
 *   [17]     0x55
 */

extern UART_HandleTypeDef huart6;

#define CUSTOM_CTRL_TIMEOUT_MS 200u

static uint8_t rx_buf[CUSTOM_FRAME_LEN];
static uint8_t rx_byte = 0;
static uint8_t rx_idx = 0;
static volatile uint8_t tx_busy = 0;
static uint32_t last_tx_tick = 0;

volatile uint8_t zigbee_tx_buf[19] = {0};
static uint8_t zigbee_tx_seq = 0;

volatile uint32_t zigbee_send_cnt = 0;
volatile uint32_t zigbee_tx_ok_cnt = 0;
volatile uint32_t zigbee_tx_err_cnt = 0;
volatile uint32_t zigbee_rx_err_cnt = 0;
volatile uint32_t zigbee_frame_err_cnt = 0;
volatile uint32_t custom_ctrl_rx_byte_cnt = 0;
volatile uint32_t custom_ctrl_valid_frame_cnt = 0;
volatile uint8_t custom_ctrl_rx_raw[15] = {0};
volatile uint32_t zb_tx_gap_max_ms = 0;

/* ---- 夹爪按键 PD14 ----
 * 硬件：CubeMX 里 PD14 = GPIO_Input / Pull-down / 标签 GRIP_BTN，
 *       按键另一端接 3V3，按下读到 1。下拉保证断线时读 0（张开），不会误合。
 */
#define GRIP_DEBOUNCE_MS 30u

volatile uint8_t  g_grip_cmd = 0;          // 发给从手：0=张开 1=闭合
volatile uint8_t  g_grip_raw = 0xFF;       // PD14 原始电平，排查接线用
volatile uint32_t g_grip_press_cnt = 0;    // 有效动作次数，排查接线用

// 0=点动(按住合/松开开)  1=点动按键翻转  2=自锁按键翻转
volatile uint8_t  g_grip_toggle_mode = 2;

static void Gripper_Scan(void)
{
    static uint8_t  stable   = 0;   // 已确认的电平
    static uint8_t  pending  = 0;   // 计时中的候选电平
    static uint32_t t_change = 0;

    uint8_t raw = (HAL_GPIO_ReadPin(GRIP_BTN_GPIO_Port, GRIP_BTN_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    g_grip_raw = raw;

    if (raw != pending)                          // 边沿：重新计时
    {
        pending  = raw;
        t_change = HAL_GetTick();
        return;
    }
    if (raw == stable) return;                   // 没变化
    if ((HAL_GetTick() - t_change) < GRIP_DEBOUNCE_MS) return;   // 未稳定

    stable = raw;
    g_grip_press_cnt++;

    if (g_grip_toggle_mode == 0)
        g_grip_cmd = stable;                     // 点动：直接跟随电平
    else if (g_grip_toggle_mode == 1)
    {
        if (stable) g_grip_cmd = (uint8_t)!g_grip_cmd;   // 只在按下沿翻转
    }
    else
        g_grip_cmd = (uint8_t)!g_grip_cmd;       // 每个边沿都翻转
}

static uint8_t Zigbee_Crc8(const uint8_t *d, uint8_t n)
{
    uint8_t crc = 0x00u;
    for (uint8_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8u; b++)
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x07u) : (uint8_t)(crc << 1);
    }
    return crc;
}

void Zigbee_Init(void)
{
    Custom_Ctrl_Init();
    rx_idx = 0;
    last_tx_tick = HAL_GetTick();
    if (HAL_UART_Receive_IT(&huart6, &rx_byte, 1) != HAL_OK)
        zigbee_rx_err_cnt++;
}

// 阻塞发送，仅用于调试，控制任务里不要调用
void Zigbee_Send(uint8_t *data, uint8_t len)
{
    if (HAL_UART_Transmit(&huart6, data, len, 20) == HAL_OK)
        zigbee_tx_ok_cnt++;
    else
        zigbee_tx_err_cnt++;
}

void Zigbee_SendJoints(void)
{
    /* 调试时若把 VOFA 输出切到 USART6（g_vofa_port==2），必须停发关节帧，
       否则两路数据在同一根线上交错，PC 端和从手端都解不出来。 */
    if (g_vofa_port == 2) return;

    Gripper_Scan();

    uint32_t now = HAL_GetTick();
    uint32_t gap = now - last_tx_tick;
    if (zigbee_send_cnt > 0 && gap > zb_tx_gap_max_ms)
        zb_tx_gap_max_ms = gap;
    last_tx_tick = now;
    zigbee_send_cnt++;

    if (tx_busy)
    {
        zigbee_tx_err_cnt++;
        return;
    }

    // 发的是本机实测关节角（已扣 zero_offset、已按 dir 定向），不是外部数据
    uint8_t active = (g_arm.mode == ARM_SYS_ZERO_FORCE) ? 1u : 0u;
    uint8_t idx = 0;

    zigbee_tx_buf[idx++] = 0xAA;

    for (int i = 0; i < 6; i++) {
        // 钳位兼挡 NaN：float→int16 的 NaN 转换是未定义行为
        float q = g_arm.q[i];
        if (!(q == q))        q =   0.0f;
        else if (q >  30.0f)  q =  30.0f;
        else if (q < -30.0f)  q = -30.0f;

        int16_t angle = (int16_t)(q * 1000.0f);
        zigbee_tx_buf[idx++] = (uint8_t)(angle & 0xFF);
        zigbee_tx_buf[idx++] = (uint8_t)((angle >> 8) & 0xFF);
    }

    zigbee_tx_buf[idx++] = active;
    zigbee_tx_buf[idx++] = g_grip_cmd;
    zigbee_tx_buf[idx++] = zigbee_tx_seq++;
    zigbee_tx_buf[idx++] = Zigbee_Crc8((const uint8_t *)zigbee_tx_buf, idx);
    zigbee_tx_buf[idx++] = 0x55;

    tx_busy = 1;
    if (HAL_UART_Transmit_IT(&huart6, (uint8_t *)zigbee_tx_buf, idx) != HAL_OK)
    {
        tx_busy = 0;
        zigbee_tx_err_cnt++;
    }
}

void Zigbee_OnRx(uint8_t byte)
{
    // 定长解析：先找帧头，之后严格吃满一帧，避免滑窗里的旧字节刷新在线状态
    if (rx_idx == 0)
    {
        if (byte == CUSTOM_FRAME_HEAD1) rx_buf[rx_idx++] = byte;
        return;
    }
    rx_buf[rx_idx++] = byte;
    if (rx_idx == CUSTOM_FRAME_LEN)
    {
        if (rx_buf[0] == CUSTOM_FRAME_HEAD1 &&
            rx_buf[CUSTOM_FRAME_LEN - 1] == CUSTOM_FRAME_TAIL)
        {
            Custom_Ctrl_Parse(rx_buf, rx_idx);
            custom_ctrl_valid_frame_cnt++;
            rx_idx = 0;
        }
        else
        {
            zigbee_frame_err_cnt++;
            if (rx_buf[CUSTOM_FRAME_LEN - 1] == CUSTOM_FRAME_HEAD1)
            {
                rx_buf[0] = CUSTOM_FRAME_HEAD1;
                rx_idx = 1;
            }
            else
            {
                rx_idx = 0;
            }
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6) {
        custom_ctrl_rx_byte_cnt++;
        for (uint8_t i = 0; i < 14; i++)
            custom_ctrl_rx_raw[i] = custom_ctrl_rx_raw[i + 1];
        custom_ctrl_rx_raw[14] = rx_byte;
        Zigbee_OnRx(rx_byte);
        if (HAL_UART_Receive_IT(&huart6, &rx_byte, 1) != HAL_OK)
            zigbee_rx_err_cnt++;
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        zigbee_rx_err_cnt++;
        rx_idx = 0;
#if defined(USART_SR_ORE)
        __HAL_UART_CLEAR_OREFLAG(huart);
        __HAL_UART_CLEAR_NEFLAG(huart);
        __HAL_UART_CLEAR_FEFLAG(huart);
#endif
        (void)HAL_UART_AbortReceive(huart);
        if (HAL_UART_Receive_IT(&huart6, &rx_byte, 1) != HAL_OK)
            zigbee_rx_err_cnt++;
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART6)
    {
        tx_busy = 0;
        zigbee_tx_ok_cnt++;
    }
}
