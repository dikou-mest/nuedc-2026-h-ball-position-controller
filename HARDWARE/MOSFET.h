#ifndef __MOSFET_H__
#define __MOSFET_H__

#include "main.h"

typedef enum
{
    OFF = 0,
    ON  = 1,
} mosfet_state_enum;

void MOSFET_Init(void);
void MOSFET_Set(mosfet_state_enum state);

#endif
