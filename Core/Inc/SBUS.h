#ifndef SBUS_H
#define SBUS_H

#include "main.h"

#define SBUS_FRAME_LEN   25
#define SBUS_CHAN_NUM    16

typedef struct {
    uint16_t channel[10];
    uint8_t lost_frame;      // 丢失帧标志 1=丢失
    uint8_t failsafe;        // 失控保护标志 1=激活
} RemoteData_t;

extern volatile uint16_t sbus_chan[SBUS_CHAN_NUM];
extern volatile uint8_t sbus_lost_frame;
extern volatile uint8_t sbus_failsafe;

void sbus_init(void);
void sbus_process(void);
uint16_t sbus_get(uint8_t ch);
uint8_t sbus_is_lost(void);      
uint8_t sbus_is_failsafe(void);

#endif
