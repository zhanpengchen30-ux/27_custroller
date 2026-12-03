#include "task_arm_control.h"
#include "arm_control.h"
#include "arm_state.h"
#include "bsp_can2.h"
#include "cmsis_os.h"
#include "vofa_debug.h"
#include "zigbee.h"

volatile uint8_t g_boot_stage = 0;

void Task_ArmControl(void const *argument)
{
    BSP_CAN2_Init();
    Arm_Control_Init();
    g_boot_stage = 1;

    osDelay(2500);
    g_boot_stage = 2;

    for (int i = 0; i < 6; i++) {
        DM_J4310_Enable(g_arm.motors[i].id);
        osDelay(20);
    }

    g_arm.mode = ARM_SYS_ZERO_FORCE;
    g_boot_stage = 3;
    uint32_t zigbee_tick = HAL_GetTick();
    const uint32_t control_period_ms = 2u;
    const uint32_t control_period_ticks = osKernelSysTickMicroSec(control_period_ms * 1000u);
    uint32_t control_wake_tick = osKernelSysTick();

    for (;;) {
        Arm_Control_Loop();

        const uint32_t send_now = HAL_GetTick();
        if ((int32_t)(send_now - zigbee_tick) >= ZIGBEE_TX_PERIOD_MS) {
            zigbee_tick += ((send_now - zigbee_tick) / ZIGBEE_TX_PERIOD_MS) * ZIGBEE_TX_PERIOD_MS;
            Zigbee_SendJoints();
        }

        const uint32_t now_tick = osKernelSysTick();
        if (now_tick - control_wake_tick >= control_period_ticks) {
            /* Skip missed periods to avoid bursts of CAN commands. */
            control_wake_tick = now_tick;
        }
        osDelayUntil(&control_wake_tick, control_period_ms);
    }
}
