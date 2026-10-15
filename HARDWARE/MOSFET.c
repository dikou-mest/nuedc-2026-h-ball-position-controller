#include "MOSFET.h"

void MOSFET_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_AHB1PeriphClockCmd(MOSFET_GPIO_CLOCK, ENABLE);

    GPIO_InitStructure.GPIO_Pin   = MOSFET_GPIO_PIN;
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_OUT;
    GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;
    GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_DOWN;
    GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOSFET_GPIO_PORT, &GPIO_InitStructure);

    MOSFET_Set(OFF);
}

void MOSFET_Set(mosfet_state_enum state)
{
    GPIO_WriteBit(MOSFET_GPIO_PORT,
                  MOSFET_GPIO_PIN,
                  (state == ON) ? MOSFET_ON_LEVEL : MOSFET_OFF_LEVEL);
}
