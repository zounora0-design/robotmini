#ifndef __IBUS_H
#define __IBUS_H
#include <stdint.h>

extern uint16_t ibus_ch[14];
extern volatile uint8_t ibus_ok;

void ibus_feed(uint8_t b);

#endif
