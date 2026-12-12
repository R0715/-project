#ifndef CAR_BLACKBOX_H
#define CAR_BLACKBOX_H

#include "control.h"
#include "stm32f1xx.h"

#if defined(PA6_AVOIDANCE) && PA6_AVOIDANCE && defined(FLASH)
void Blackbox_Reset(void);
void Blackbox_Dump(void);
void Blackbox_PollCommand(RunState state);
void Blackbox_Update(uint32_t now, const ControlStatus *status);
#endif

#endif
