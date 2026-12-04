#ifndef __ZIGBEE_H
#define __ZIGBEE_H

#include <stdint.h>

extern volatile uint32_t zigbee_send_cnt;
extern volatile uint32_t zigbee_tx_ok_cnt;
extern volatile uint32_t zigbee_tx_err_cnt;
extern volatile uint32_t zigbee_rx_err_cnt;
extern volatile uint32_t zigbee_frame_err_cnt;
extern volatile uint32_t zigbee_event_drop_cnt; /* 四槽事件队列已满，未入队的事件数。 */
extern volatile uint32_t zigbee_event_expired_cnt; /* 等待反馈恢复时超过 300 ms 的事件数。 */
extern volatile uint32_t custom_ctrl_rx_byte_cnt;
extern volatile uint32_t custom_ctrl_valid_frame_cnt;
extern volatile uint8_t custom_ctrl_rx_raw[15];
extern volatile uint32_t zb_tx_gap_max_ms;

/* 夹爪按键 PD14：g_grip_cmd 是已提交给 UART 的动作镜像(0=张开 1=闭合)，供 Watch 观察。
   从手收到 action=4 后自行翻转夹爪。
   g_grip_toggle_mode：2 = 自锁按键每个边沿翻转(默认)；
                       1 = 点动按键，只在按下沿翻转；
                       0 = 点动，按住合/松开开(镜像跟随电平，两个边沿各发一次事件)。
   g_grip_press_cnt：有效动作次数。按了不动时先看它涨不涨，能一眼分清
   是按键/接线的问题还是从手那边的问题。 */
extern volatile uint8_t  g_grip_cmd;
extern volatile uint8_t  g_grip_raw;       /* PD14 原始电平(0/1)，不经消抖：先看它动不动 */
extern volatile uint8_t  g_grip_toggle_mode;
extern volatile uint32_t g_grip_press_cnt;

/* 三键 STOW(PH10)/HOME(PH11)/ORE(PD15)：按下沿经消抖后发 action 事件
   (1=STOW 2=ORE 3=HOME)。极性 Watch 变量：1=按下读0，0=按下读1
   (STOW 默认 1，HOME/ORE 默认 0)。raw=原始电平，press_cnt=有效按下次数，
   供电平/接线排查。 */
extern volatile uint8_t  g_stow_invert;
extern volatile uint8_t  g_home_invert;
extern volatile uint8_t  g_ore_invert;
extern volatile uint8_t  g_stow_raw;
extern volatile uint8_t  g_home_raw;
extern volatile uint8_t  g_ore_raw;
extern volatile uint32_t g_stow_press_cnt;
extern volatile uint32_t g_home_press_cnt;
extern volatile uint32_t g_ore_press_cnt;

/* Watch 调试命令码：0 跟随 / 1 工作位 / 2 取矿位，放进帧 active 的 bit1~2。
   只有零力模式且全轴反馈有效时发送。 */
extern volatile uint8_t  g_deploy_step;

/* 默认开启。建立跟随后，单轴反馈失效时保持 deadman，冻结该轴的发送角。
   写 0 恢复全轴反馈门控。急停或多轴失效时释放跟随。 */
extern volatile uint8_t  g_match_force_enable;

/* 发帧周期（ms）。10 = 100Hz（默认）；20 = 50Hz，可显著降低无线链路负载。
   注意：改这里要同步从手 27_Level Four 的 Modules/arm.c 里两个宏：
   ARM_INTERP_TICKS 与 ARM_INTERP_COAST_TICKS 都把一帧摊到 N 个 2ms tick
   （4ms 帧周期对应 2），两者必须一起改，否则插值斜坡和滑行会在新帧到达前
   提前结束，重新出现空窗卡顿。
   当前设置：10ms = 100Hz（无线）。主手控制循环仍是 2ms，每 5 拍发一帧；
   USART6@115200 发 19 字节约 1.65ms，占空比 16.5%。
   有线 500Hz 用 2ms，但无线不能：115200 半双工 + 无 ACK，250Hz 就显著丢包。
   从手侧此刻必须同步：ARM_INTERP_TICKS / ARM_INTERP_COAST_TICKS = 5（10ms/2ms）。
   无线丢帧严重（zb_seq_lost 涨得快）就把这里改 20（50Hz），从手两个宏改 10。 */
#define ZIGBEE_TX_PERIOD_MS   10

/* ===== PH11 抽臂键：两态切换 =====
   主手本身就是"自定义控制器"，发出去的就是主手实测角，所以这里不换源，
   只切换"发实时角"和"发冻结值"：
     第1下 → 冻结当前主手角 + HOME：从手回工作位，到位后停在原地（等你摆主手）
     第2下 → 解除冻结 + HOME：从手按主手当前姿态重新吸合，开始跟随
   再按第3下又回到"回工作位停住"，循环。

   g_ctl_hold  1 = 发送角冻结，臂停在作业位等主手摆姿态
   g_ctl_press_cnt  有效按键次数（按了没反应时先看它涨不涨）
   g_ctl_reset Watch 写 1 = 强制解除冻结并重发 HOME（状态不符时自救） */
extern volatile uint8_t  g_ctl_hold;
extern volatile uint8_t  g_ctl_reset;
extern volatile uint32_t g_ctl_press_cnt;

/* USART6 RX on PG9 reads the custom controller; TX on PG14 forwards its pose. */
void Zigbee_Init(void);

/* 发送一帧数据到 Zigbee —— 阻塞版（HAL_UART_Transmit，最长 20ms）。
   只用于初始化/调试，不要在控制任务里调用；控制任务走 Zigbee_SendJoints（中断发送）。 */
void Zigbee_Send(uint8_t *data, uint8_t len);

/* 发送主手关节角和按键事件，并按比赛使能和安全状态处理反馈失效。 */
void Zigbee_SendJoints(void);

/* 收到的数据回调（在中断里调用） */
void Zigbee_OnRx(uint8_t byte);

#endif
