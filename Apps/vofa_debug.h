#ifndef VOFA_DEBUG_H
#define VOFA_DEBUG_H

#include <stdint.h>

/* 调试串口选择：0=USART3(PD8) 1=UART7(PE8) 2=USART6(PG14, 会停 Zigbee) */
extern volatile uint8_t g_vofa_port;

void VOFA_SendData(void);

#endif
