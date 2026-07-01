#include "main.h"

extern PCD_HandleTypeDef hpcd_USB_FS;

void NMI_Handler(void) {}

void HardFault_Handler(void)
{
    while (1) {}
}

void MemManage_Handler(void)
{
    while (1) {}
}

void BusFault_Handler(void)
{
    while (1) {}
}

void UsageFault_Handler(void)
{
    while (1) {}
}

void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

/* USB interrupt — low-priority USB FS events (bulk/control/isochronous) */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_FS);
}

/* EXTI9_5: edges on PB6 (SCL) and PB7 (SDA) are handled directly in main.c
 * to keep latency minimal — the handler is defined there. */
