#include "ibus.h"

uint16_t ibus_ch[14];
volatile uint8_t ibus_ok = 0;

void ibus_feed(uint8_t b)
{
    static uint8_t buf[32];
    static uint8_t idx = 0;

    if (idx == 0 && b != 0x20) return;
    if (idx == 1 && b != 0x40) { idx = 0; return; }

    buf[idx++] = b;
    if (idx < 32) return;
    idx = 0;

    uint16_t sum = 0;
    for (int i = 0; i < 30; i++) sum += buf[i];
    if ((uint8_t)(0xFFFF - sum) != buf[31]) return;

    for (int i = 0; i < 14; i++)
        ibus_ch[i] = buf[2 + i * 2] | (buf[3 + i * 2] << 8);

    ibus_ok = 1;
}/*
 * ibus.c
 *
 *  Created on: 2026年12月20日
 *      Author: 29694
 */


