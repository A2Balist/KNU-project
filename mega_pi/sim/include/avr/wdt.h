#pragma once
#include <stdint.h>
#define WDTO_500MS 5
extern uint8_t MCUSR;
void wdt_enable(int);
void wdt_disable(void);
void wdt_reset(void);
