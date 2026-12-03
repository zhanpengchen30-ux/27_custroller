#include "zigbee.h"
#include "usart.h"
#include "arm_state.h"
#include "custom_ctrl.h"
#include "vofa_debug.h"

/* Zigbee 链路（USART6）
 *   TX PG14：把主手 6 关节角 + 按键事件发给从手，10ms 一帧
 *   RX PG9 ：自定义控制器（15 字节帧），解析进 custom_ctrl；
 *            默认不参与发送，按下 PH11 第二次后可切成发送源（见 Home_Press）
 *
 * 帧格式（19 字节，与从手 27_rm_arm 严格一致；旧 0xAA/18 字节帧从手会拒绝）
 *   [0]      0xAB
 *   [1..12]  q0..q5，int16 小端，单位 0.001 rad
 *   [13]     active   bit0 = deadman(1=主手已使能)  bit1~2 = g_deploy_step(Watch 调试命令码，正常 0)
 *   [14]     action   0=无事件 1=STOW 2=ORE 3=HOME 4=GRIP(翻转)
 *   [15]     event_id uint8，每次有效按下递增(1..255，跳过 0)；无事件帧填 0
 *   [16]     seq      帧序号，用于统计丢包
 *   [17]     crc8     CRC-8/ATM(0x07)，覆盖 [0..16]
 *   [18]     0x55
 * 事件在 100ms 窗口内随每帧重复发送(约 10 帧)，从手按 event_id 去重只执行一次。
 */

extern UART_HandleTypeDef huart6;

#define CUSTOM_CTRL_TIMEOUT_MS 300u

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

/* ---- 按键事件队列（单槽重复，不做 FIFO）----
 * 有效按下沿 push_event(action)：分配递增 event_id(跳过 0)，在 100ms 窗口内
 * 随每帧重复发送(约 10 帧)，从手按 event_id 去重只执行一次。
 * 新按下覆盖未发完的旧事件并换新 id（单操作手场景可接受）。
 */
#define EVENT_REPEAT_MS 100u

static uint8_t  pend_action   = 0;
static uint8_t  pend_id       = 0;
static uint32_t pend_expire   = 0;
static uint8_t  next_event_id = 0;

static void push_event(uint8_t action)
{
    next_event_id++;
    if (next_event_id == 0) next_event_id = 1;   // 跳过 0
    pend_action = action;
    pend_id     = next_event_id;
    pend_expire = HAL_GetTick() + EVENT_REPEAT_MS;
}

/* ---- 抽臂按键 PH11：两态切换 ----
 * 主手本身就是"自定义控制器"——6 个关节的实测角就是发给从手的内容。
 * 所以这里不需要换源，只控制发"实时角"还是发"冻结值"。
 *
 * 比赛流程：
 *   第1下 → 发送角冻结在当前主手姿态 + HOME：从手回工作位，到位后停在原地
 *   摆主手 → 操作手把主手摆到想要的开局姿态，这期间从手不动
 *   第2下 → 解除冻结 + HOME：从手在工作位按主手当前姿态重新吸合，开始跟随
 * 再按第3下又回到"回工作位停住"，如此循环。
 *
 * 为什么第1下必须冻结：从手到位后只要 deadman=1 就会自动吸合跟随，不冻结的话
 * 它会立刻跟着主手走（零力模式下随重力缓慢漂），等不到操作手摆姿态。
 *
 * 为什么第2下不会跳：主手在等待期间摆过姿态，直接切回实时角会有一个阶跃。
 * HOME 让从手按"当前实际位置 - 主手当前角"重算 offset，位置连续，
 * 之后跟随的是主手此刻往后的增量。
 */
#define ACTION_HOME 3u

volatile uint8_t  g_ctl_hold  = 0;       // 1=发送角冻结（停在工作位等主手摆位）
volatile uint8_t  g_ctl_reset = 0;       // Watch 写 1：强制解除冻结并 HOME 重新吸合
volatile uint32_t g_ctl_press_cnt = 0;   // 有效按键次数（排查用）
static float g_ctl_hold_q[6];

static void Home_Press(void)
{
    if (g_ctl_hold == 0u)               /* 第1下：冻结 + 回工作位，到位后停住 */
    {
        for (int i = 0; i < 6; i++) g_ctl_hold_q[i] = g_arm.q[i];
        g_ctl_hold = 1u;
    }
    else                                /* 第2下：解除冻结 + 重新吸合，开始跟随 */
    {
        g_ctl_hold = 0u;
    }
    g_ctl_press_cnt++;
    push_event(ACTION_HOME);
}

/* ---- 夹爪按键 PD14（保持原样，不要动）----
 * 硬件：CubeMX 里 PD14 = GPIO_Input / Pull-down / 标签 GRIP_BTN，
 *       按键另一端接 3V3，按下读到 1。下拉保证断线时读 0，不会误触发。
 * g_grip_cmd 现在只是本地镜像(供 Watch 观察)，不再进帧；每当它翻转(0↔1)
 * 就 push_event(4)，从手收到 action=4 自行翻转夹爪。
 */
#define GRIP_DEBOUNCE_MS 30u

volatile uint8_t  g_grip_cmd = 0;          // 本地镜像：0=张开 1=闭合（不进帧，Watch 观察用）
volatile uint8_t  g_grip_raw = 0xFF;       // PD14 原始电平，排查接线用
volatile uint32_t g_grip_press_cnt = 0;    // 有效动作次数，排查接线用

// 0=点动(按住合/松开开)  1=点动按键翻转  2=自锁按键翻转
volatile uint8_t  g_grip_toggle_mode = 2;

static void Gripper_Scan(void)
{
    static uint8_t  stable   = 0;   // 已确认的电平
    static uint8_t  pending  = 0;   // 计时中的候选电平
    static uint32_t t_change = 0;
    static uint8_t  inited   = 0;   // 上电首次扫描：锁定当前电平，不翻转不事件

    uint8_t raw = (HAL_GPIO_ReadPin(GRIP_BTN_GPIO_Port, GRIP_BTN_Pin) == GPIO_PIN_SET) ? 1u : 0u;
    g_grip_raw = raw;

    if (!inited)                                 // 防上电按住误触发
    {
        inited  = 1;
        stable  = raw;
        pending = raw;
        return;
    }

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

    uint8_t prev = g_grip_cmd;
    if (g_grip_toggle_mode == 0)
        g_grip_cmd = stable;                     // 点动：直接跟随电平
    else if (g_grip_toggle_mode == 1)
    {
        if (stable) g_grip_cmd = (uint8_t)!g_grip_cmd;   // 只在按下沿翻转
    }
    else
        g_grip_cmd = (uint8_t)!g_grip_cmd;       // 每个边沿都翻转

    if (g_grip_cmd != prev) push_event(4u);      // 镜像翻转 → 发 GRIP 事件
}

/* ---- 三键扫描：STOW(PH10) / HOME(PH11) / ORE(PD15) ----
 * 本机不生成轨迹：按下沿经消抖后 push_event(action)，从手收到事件自己跑动作。
 *   action：1=STOW(收纳/展开)  2=ORE(矿位作业)  3=HOME(归位/接管)  4=GRIP
 * 2026-11-11：PD15 改回 ORE（一次按键只做 g_slot_step 的当前这一步，放/取由从手自选）；
 *   收纳位 ↔ 工作位来回只剩 PH10 一个键；PD14 仍然是夹爪键，没动。
 * 极性：已改为"上电把当前电平记作松开"，只要电平变了就算按下，
 *   所以按下读 0 或读 1 都能一次触发，不再依赖 invert 纠正。
 *   g_stow_invert / g_home_invert / g_ore_invert 现仅影响 raw 的显示，便于排查接线。
 * raw=原始电平、press_cnt=有效按下次数，暴露供电平/接线排查。
 * g_deploy_step 保留为 Watch 调试命令码(进 active bit1~2)，按键不再写它。
 */
#define BTN_DEBOUNCE_MS 30u

volatile uint8_t  g_deploy_step = 0;      // 命令码：0 跟随 / 1 工作位 / 2 取矿位（仅 Watch 调试）

volatile uint8_t  g_stow_invert = 1;      // STOW 极性：1=按下读0(灯空闲亮/按下灭)
volatile uint8_t  g_home_invert = 0;      // HOME 极性：0=按下读1
volatile uint8_t  g_ore_invert  = 0;      // ORE  极性：0=按下读1

volatile uint8_t  g_stow_raw = 0xFF;      // 原始电平，排查接线用
volatile uint8_t  g_home_raw = 0xFF;
volatile uint8_t  g_ore_raw  = 0xFF;

volatile uint32_t g_stow_press_cnt = 0;   // 有效按下次数，排查接线用
volatile uint32_t g_home_press_cnt = 0;
volatile uint32_t g_ore_press_cnt  = 0;

/* 每个键的触发方式：0 = 点动（按下发一次，松开不发）
 *                   1 = 自锁（每次电平变化都发一次，按下/松开各算一次）
 * 带灯自锁按键（一按一锁、再按再锁）必须用 1；普通点动按钮必须用 0，
 * 否则一次按压会发两次事件：STOW 会去又回、HOME 会归位又接管。 */
volatile uint8_t g_stow_edge = 0;      /* PH10 */
volatile uint8_t g_home_edge = 0;      /* PH11 */
volatile uint8_t g_pd15_edge = 0;      /* PD15 */

typedef struct
{
    GPIO_TypeDef      *port;
    uint16_t           pin;
    volatile uint8_t  *invert;     // 保留：只影响 raw 的显示，不决定触发沿
    volatile uint8_t  *raw;        // 原始电平 Watch 变量
    volatile uint32_t *press_cnt;  // 按下计数 Watch 变量
    volatile uint8_t  *edge;       // 0=点动 1=自锁
    uint8_t            action;     // 触发时要发的 action 码
    uint8_t            inited;     // 上电首次扫描标志
    uint8_t            idle;       // 上电锁定的"松开"电平（自动适应极性）
    uint8_t            stable;     // 已确认的电平
    uint8_t            cnt;        // 连续偏离采样数
} btn_scan_t;

static btn_scan_t btn_stow = { STOW_BTN_GPIO_Port, STOW_BTN_Pin, &g_stow_invert, &g_stow_raw, &g_stow_press_cnt, &g_stow_edge, 1u, 0u, 0u, 0u, 0u };
static btn_scan_t btn_home = { HOME_BTN_GPIO_Port, HOME_BTN_Pin, &g_home_invert, &g_home_raw, &g_home_press_cnt, &g_home_edge, 3u, 0u, 0u, 0u, 0u };
/* PD15 = ORE（一键矿位作业：按 g_slot_step 自动决定这次是放还是取）。
   Watch 变量沿用 g_ore_* 这一组。收纳↔工作位来回只有 PH10 一个键。 */
static btn_scan_t btn_ore = { ORE_BTN_GPIO_Port, ORE_BTN_Pin, &g_ore_invert, &g_ore_raw, &g_ore_press_cnt, &g_pd15_edge, 2u, 0u, 0u, 0u, 0u };

/* 按键扫描：上电记"松开"电平；连续 2 帧确认电平变化后：
 *   点动模式（edge=0）：只在"离开松开电平"时发一次事件；
 *   自锁模式（edge=1）：两个方向的变化都发事件。
 * 不再使用 30ms 稳定窗口——短按不会因为"没等够时间"被丢掉。 */
#define BTN_CONFIRM_SAMPLES  2u

static void Btn_Scan(btn_scan_t *b)
{
    uint8_t pin_set = (HAL_GPIO_ReadPin(b->port, b->pin) == GPIO_PIN_SET) ? 1u : 0u;
    uint8_t raw = *b->invert ? (uint8_t)!pin_set : pin_set;
    *b->raw = raw;

    if (!b->inited)                              // 上电首次：锁定"松开"电平，防按住误触发
    {
        b->inited = 1;
        b->idle   = raw;
        b->stable = raw;
        b->cnt    = 0u;
        return;
    }

    if (raw == b->stable) { b->cnt = 0u; return; }        // 电平没变
    if (++b->cnt < BTN_CONFIRM_SAMPLES) return;           // 连续 2 帧才认，滤掉抖动

    b->stable = raw;
    b->cnt    = 0u;

    uint8_t trigger = (*b->edge != 0u) ? 1u : ((raw != b->idle) ? 1u : 0u);
    if (trigger)
    {
        (*b->press_cnt)++;
        /* HOME 要走控制源三态，不能直接发事件；STOW/ORE 仍然直接发 */
        if (b->action == ACTION_HOME) Home_Press();
        else                          push_event(b->action);
    }
}

static void ThreeKey_Scan(void)
{
    Btn_Scan(&btn_stow);
    Btn_Scan(&btn_home);
    Btn_Scan(&btn_ore);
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

    ThreeKey_Scan();
    Gripper_Scan();

    uint32_t now = HAL_GetTick();

    /* Watch 自救：g_ctl_reset 写 1 → 强制解除冻结并重发 HOME。
       必须连带 HOME，否则直接切回实时角会因为主手已摆过姿态而产生位置阶跃。 */
    if (g_ctl_reset)
    {
        g_ctl_reset = 0u;
        g_ctl_hold  = 0u;
        push_event(ACTION_HOME);
    }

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

    // 角度源：g_ctl_hold=1 时发冻结值（停在工作位等主手摆位），否则发主手实测角。
    // deadman：主手零力模式或 Watch 命令码非 0 时置 1；
    // active bit1~2 仍然放 g_deploy_step（Watch 调试命令码，正常 0），轨迹都在从手那边跑。
    uint8_t deadman = (g_arm.mode == ARM_SYS_ZERO_FORCE || g_deploy_step != 0u) ? 1u : 0u;
    uint8_t active  = (uint8_t)(deadman | (uint8_t)((g_deploy_step & 0x03u) << 1));

    // 事件：100ms 重复窗口内带 action/event_id，从手按 event_id 去重；否则填 0。
    uint8_t action   = 0;
    uint8_t event_id = 0;
    if ((int32_t)(pend_expire - now) > 0)
    {
        action   = pend_action;
        event_id = pend_id;
    }

    uint8_t idx = 0;
    zigbee_tx_buf[idx++] = 0xAB;                 // [0] 新帧头

    for (int i = 0; i < 6; i++) {
        float q = g_ctl_hold ? g_ctl_hold_q[i] : g_arm.q[i];   // 冻结值 或 主手实测角

        // 钳位兼挡 NaN：float→int16 的 NaN 转换是未定义行为
        if (!(q == q))        q =   0.0f;
        else if (q >  30.0f)  q =  30.0f;
        else if (q < -30.0f)  q = -30.0f;

        int16_t angle = (int16_t)(q * 1000.0f);
        zigbee_tx_buf[idx++] = (uint8_t)(angle & 0xFF);          // [1..12] 小端
        zigbee_tx_buf[idx++] = (uint8_t)((angle >> 8) & 0xFF);
    }

    zigbee_tx_buf[idx++] = active;               // [13]
    zigbee_tx_buf[idx++] = action;               // [14]
    zigbee_tx_buf[idx++] = event_id;             // [15]
    zigbee_tx_buf[idx++] = zigbee_tx_seq++;      // [16]
    uint8_t crc = Zigbee_Crc8((const uint8_t *)zigbee_tx_buf, idx);   // 覆盖 [0..16]
    zigbee_tx_buf[idx++] = crc;                  // [17]
    zigbee_tx_buf[idx++] = 0x55;                 // [18]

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
