#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"

/* LED on PC13 (active low, Blue Pill built-in) */
#define LED_PIN        GPIO_PIN_13
#define LED_PORT       GPIOC

/* I2C bus to sniff: I2C1 default pins */
#define SNIFF_SCL_PIN  GPIO_PIN_6   /* PB6 */
#define SNIFF_SDA_PIN  GPIO_PIN_7   /* PB7 */
#define SNIFF_PORT     GPIOB

void Error_Handler(void);

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
