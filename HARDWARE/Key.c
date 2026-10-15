#include "Key.h"

typedef struct
{
    uint8_t raw_pressed;
    uint8_t stable_pressed;
    uint8_t debounce_count;
    uint8_t long_press_triggered;
    uint16_t press_count;
    key_event_enum event;
} key_control_t;

static GPIO_TypeDef * const key_gpio_ports[KEY_COUNT] =
{
    KEY1_GPIO_PORT,
    KEY2_GPIO_PORT,
    KEY3_GPIO_PORT,
    KEY4_GPIO_PORT
};

static const uint16_t key_gpio_pins[KEY_COUNT] =
{
    KEY1_GPIO_PIN,
    KEY2_GPIO_PIN,
    KEY3_GPIO_PIN,
    KEY4_GPIO_PIN
};

static volatile key_control_t key_controls[KEY_COUNT];

static uint8_t Key_ReadPressed(key_id_enum key)
{
    BitAction level;

    level = (BitAction)GPIO_ReadInputDataBit(key_gpio_ports[key],
                                             key_gpio_pins[key]);

    return (level == KEY_PRESSED_LEVEL) ? 1U : 0U;
}

static void Key_Update(key_id_enum key)
{
    volatile key_control_t *control;
    uint8_t pressed;

    control = &key_controls[key];
    pressed = Key_ReadPressed(key);

    if(pressed == control->raw_pressed)
    {
        if(control->debounce_count < KEY_DEBOUNCE_SCAN_COUNT)
        {
            control->debounce_count++;
        }
    }
    else
    {
        control->raw_pressed = pressed;
        control->debounce_count = 1U;
    }

    if((control->raw_pressed != control->stable_pressed) &&
       (control->debounce_count >= KEY_DEBOUNCE_SCAN_COUNT))
    {
        control->stable_pressed = control->raw_pressed;

        if(control->stable_pressed != 0U)
        {
            control->press_count = 0U;
            control->long_press_triggered = 0U;
        }
        else if(control->long_press_triggered == 0U)
        {
            control->event = KEY_EVENT_SHORT_PRESS;
        }
    }

    if((control->stable_pressed != 0U) &&
       (control->long_press_triggered == 0U))
    {
        if(control->press_count < KEY_LONG_PRESS_SCAN_COUNT)
        {
            control->press_count++;
        }

        if(control->press_count >= KEY_LONG_PRESS_SCAN_COUNT)
        {
            control->event = KEY_EVENT_LONG_PRESS;
            control->long_press_triggered = 1U;
        }
    }
}

void Key_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;
    uint8_t index;
    uint8_t pressed;

    RCC_AHB1PeriphClockCmd(KEY_GPIO_CLOCK, ENABLE);

    GPIO_InitStructure.GPIO_Pin = KEY1_GPIO_PIN |
                                  KEY2_GPIO_PIN |
                                  KEY3_GPIO_PIN |
                                  KEY4_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd = KEY_GPIO_PUPD;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(KEY1_GPIO_PORT, &GPIO_InitStructure);

    for(index = 0U; index < (uint8_t)KEY_COUNT; index++)
    {
        pressed = Key_ReadPressed((key_id_enum)index);
        key_controls[index].raw_pressed = pressed;
        key_controls[index].stable_pressed = pressed;
        key_controls[index].debounce_count = 0U;
        key_controls[index].long_press_triggered = 0U;
        key_controls[index].press_count = 0U;
        key_controls[index].event = KEY_EVENT_NONE;
    }
}

void Key_Scan(void)
{
    uint8_t index;

    for(index = 0U; index < (uint8_t)KEY_COUNT; index++)
    {
        Key_Update((key_id_enum)index);
    }
}

key_event_enum Key_GetEvent(key_id_enum key)
{
    key_event_enum event;
    uint32_t primask;

    if((uint32_t)key >= (uint32_t)KEY_COUNT)
    {
        return KEY_EVENT_NONE;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    event = key_controls[key].event;
    key_controls[key].event = KEY_EVENT_NONE;
    if(primask == 0U)
    {
        __enable_irq();
    }

    return event;
}
