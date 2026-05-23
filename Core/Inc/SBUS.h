#ifndef SBUS_H
#define SBUS_H

#include "main.h"

#define SBUS_FRAME_LEN   25
#define SBUS_CHAN_NUM    16

extern volatile uint16_t sbus_chan[SBUS_CHAN_NUM];

void sbus_init(void);
void sbus_process(void);
uint16_t sbus_get(uint8_t ch);

#endif
