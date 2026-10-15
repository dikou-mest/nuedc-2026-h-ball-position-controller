#ifndef __KEY_H__
#define __KEY_H__

#include "main.h"

typedef enum
{
    KEY_1 = 0,
    KEY_2,
    KEY_3,
    KEY_4,
    KEY_COUNT
} key_id_enum;

typedef enum
{
    KEY_EVENT_NONE = 0,
    KEY_EVENT_SHORT_PRESS,
    KEY_EVENT_LONG_PRESS
} key_event_enum;

void Key_Init(void);
void Key_Scan(void);
key_event_enum Key_GetEvent(key_id_enum key);


#endif
