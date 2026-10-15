#ifndef __CONFIG_H__
#define __CONFIG_H__

#include "main.h"

/*
 * OLED software-I2C configuration
 *
 * OLED module:
 *   SCL -> PC13
 *   SDA -> PE6
 *   VCC -> 3.3 V
 *   GND -> GND
 */
#define OLED_IIC_SCL_PORT              GPIOC
#define OLED_IIC_SCL_PIN               GPIO_Pin_13
#define OLED_IIC_SDA_PORT              GPIOE
#define OLED_IIC_SDA_PIN               GPIO_Pin_6

#define OLED_IIC_GPIO_CLOCK            (RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOE)
#define OLED_IIC_DELAY_CYCLES          120U

/*
 * Relay/MOSFET switch configuration
 *
 * Control -> PC12
 * High level: ON
 * Low level:  OFF
 */
#define MOSFET_GPIO_PORT                GPIOC
#define MOSFET_GPIO_PIN                 GPIO_Pin_12
#define MOSFET_GPIO_CLOCK               RCC_AHB1Periph_GPIOC

#define MOSFET_ON_LEVEL                 Bit_SET
#define MOSFET_OFF_LEVEL                Bit_RESET

/*
 * Emm_V5 stepper motor UART5 configuration
 *
 * MCU PC12 (UART5_TX) -> Emm_V5 RX
 * MCU PD2  (UART5_RX) <- Emm_V5 TX
 */
#define EMM_V5_USART                    UART5
#define EMM_V5_USART_CLOCK              RCC_APB1Periph_UART5
#define EMM_V5_USART_BAUD_RATE          115200U

#define EMM_V5_GPIO_CLOCK               (RCC_AHB1Periph_GPIOC | RCC_AHB1Periph_GPIOD)
#define EMM_V5_GPIO_AF                  GPIO_AF_UART5

#define EMM_V5_TX_GPIO_PORT             GPIOC
#define EMM_V5_TX_GPIO_PIN              GPIO_Pin_12
#define EMM_V5_TX_GPIO_PIN_SOURCE       GPIO_PinSource12

#define EMM_V5_RX_GPIO_PORT             GPIOD
#define EMM_V5_RX_GPIO_PIN              GPIO_Pin_2
#define EMM_V5_RX_GPIO_PIN_SOURCE       GPIO_PinSource2

/*
 * TIM5 periodic interrupt configuration
 */
#define TIM5_INTERRUPT_PERIOD_MS        10U

/*
 * Key configuration
 *
 * KEY1 -> PE0
 * KEY2 -> PE1
 * KEY3 -> PE3
 * KEY4 -> PE2
 *
 * Default: internal pull-up, low level means pressed.
 */
#define KEY_GPIO_CLOCK                  RCC_AHB1Periph_GPIOE

#define KEY1_GPIO_PORT                  GPIOE
#define KEY1_GPIO_PIN                   GPIO_Pin_0
#define KEY2_GPIO_PORT                  GPIOE
#define KEY2_GPIO_PIN                   GPIO_Pin_1
#define KEY3_GPIO_PORT                  GPIOE
#define KEY3_GPIO_PIN                   GPIO_Pin_3
#define KEY4_GPIO_PORT                  GPIOE
#define KEY4_GPIO_PIN                   GPIO_Pin_2

#define KEY_PRESSED_LEVEL               Bit_RESET
#define KEY_GPIO_PUPD                   GPIO_PuPd_UP

#define KEY_DEBOUNCE_TIME_MS            20U
#define KEY_LONG_PRESS_TIME_MS          1000U

#define KEY_DEBOUNCE_SCAN_COUNT         \
    ((KEY_DEBOUNCE_TIME_MS + TIM5_INTERRUPT_PERIOD_MS - 1U) / \
     TIM5_INTERRUPT_PERIOD_MS)

#define KEY_LONG_PRESS_SCAN_COUNT       \
    ((KEY_LONG_PRESS_TIME_MS + TIM5_INTERRUPT_PERIOD_MS - 1U) / \
     TIM5_INTERRUPT_PERIOD_MS)


#endif
