#include "sbus.h"
#include <string.h>
#include <stdio.h>

extern UART_HandleTypeDef huart2;

static uint8_t rx_buf[SBUS_FRAME_LEN];
static uint8_t idx = 0;
static uint8_t ready = 0;

volatile uint16_t sbus_chan[SBUS_CHAN_NUM];
volatile uint8_t sbus_lost_frame = 0;
volatile uint8_t sbus_failsafe = 0;

void sbus_init(void)
{
    HAL_UART_Receive_IT(&huart2, &rx_buf[0], 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != huart2.Instance) return;
    
    if (rx_buf[idx] == 0x0F && idx == 0) {
        // 帧头，继续接收
    }
    
    idx++;
    
    if (idx >= SBUS_FRAME_LEN) {
        ready = 1;
        idx = 0;
    }
    
    HAL_UART_Receive_IT(&huart2, &rx_buf[idx], 1);
}

void sbus_process(void)
{
    if (!ready) return;
    ready = 0;
    
    if (rx_buf[0] != 0x0F || rx_buf[24] != 0x00) return;
    
    // 解包通道数据
    sbus_chan[0]  = (rx_buf[1]      | rx_buf[2]  << 8) & 0x07FF;
    sbus_chan[1]  = (rx_buf[2] >> 3 | rx_buf[3]  << 5) & 0x07FF;
    sbus_chan[2]  = (rx_buf[3] >> 6 | rx_buf[4]  << 2 | rx_buf[5]  << 10) & 0x07FF;
    sbus_chan[3]  = (rx_buf[5] >> 1 | rx_buf[6]  << 7) & 0x07FF;
    sbus_chan[4]  = (rx_buf[6] >> 4 | rx_buf[7]  << 4) & 0x07FF;
    sbus_chan[5]  = (rx_buf[7] >> 7 | rx_buf[8]  << 1 | rx_buf[9]  << 9) & 0x07FF;
    sbus_chan[6]  = (rx_buf[9] >> 2 | rx_buf[10] << 6) & 0x07FF;
    sbus_chan[7]  = (rx_buf[10] >> 5 | rx_buf[11] << 3) & 0x07FF;
    sbus_chan[8]  = (rx_buf[12]     | rx_buf[13] << 8) & 0x07FF;
    sbus_chan[9]  = (rx_buf[13] >> 3 | rx_buf[14] << 5) & 0x07FF;
    sbus_chan[10] = (rx_buf[14] >> 6 | rx_buf[15] << 2 | rx_buf[16] << 10) & 0x07FF;
    sbus_chan[11] = (rx_buf[16] >> 1 | rx_buf[17] << 7) & 0x07FF;
    sbus_chan[12] = (rx_buf[17] >> 4 | rx_buf[18] << 4) & 0x07FF;
    sbus_chan[13] = (rx_buf[18] >> 7 | rx_buf[19] << 1 | rx_buf[20] << 9) & 0x07FF;
    sbus_chan[14] = (rx_buf[20] >> 2 | rx_buf[21] << 6) & 0x07FF;
    sbus_chan[15] = (rx_buf[21] >> 5 | rx_buf[22] << 3) & 0x07FF;
    
    // 标志位
    sbus_lost_frame = (rx_buf[23] & 0x08) ? 1 : 0;
    sbus_failsafe   = (rx_buf[23] & 0x04) ? 1 : 0;
}

uint16_t sbus_get(uint8_t ch)
{
    if (ch >= SBUS_CHAN_NUM) return 0;
    return sbus_chan[ch];
}

uint8_t sbus_is_lost(void)
{
    return sbus_lost_frame;
}

uint8_t sbus_is_failsafe(void)
{
    return sbus_failsafe;
}
