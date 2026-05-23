#include "sbus.h"
#include <string.h>

extern UART_HandleTypeDef huart2;
extern DMA_HandleTypeDef hdma_usart2_rx;

static uint8_t dma_buf[SBUS_FRAME_LEN];
static uint8_t rx_buf[SBUS_FRAME_LEN];
volatile uint16_t sbus_chan[SBUS_CHAN_NUM];

void sbus_init(void)
{
    HAL_UART_Receive_DMA(&huart2, dma_buf, SBUS_FRAME_LEN);
    __HAL_UART_ENABLE_IT(&huart2, UART_IT_IDLE);
}

static void unpack(uint8_t *data, uint16_t *chan)
{
    chan[0]  = (data[1]      | data[2]  << 8) & 0x07FF;
    chan[1]  = (data[2] >> 3 | data[3]  << 5) & 0x07FF;
    chan[2]  = (data[3] >> 6 | data[4]  << 2 | data[5]  << 10) & 0x07FF;
    chan[3]  = (data[5] >> 1 | data[6]  << 7) & 0x07FF;
    chan[4]  = (data[6] >> 4 | data[7]  << 4) & 0x07FF;
    chan[5]  = (data[7] >> 7 | data[8]  << 1 | data[9]  << 9) & 0x07FF;
    chan[6]  = (data[9] >> 2 | data[10] << 6) & 0x07FF;
    chan[7]  = (data[10] >> 5 | data[11] << 3) & 0x07FF;
    chan[8]  = (data[12]     | data[13] << 8) & 0x07FF;
    chan[9]  = (data[13] >> 3 | data[14] << 5) & 0x07FF;
    chan[10] = (data[14] >> 6 | data[15] << 2 | data[16] << 10) & 0x07FF;
    chan[11] = (data[16] >> 1 | data[17] << 7) & 0x07FF;
    chan[12] = (data[17] >> 4 | data[18] << 4) & 0x07FF;
    chan[13] = (data[18] >> 7 | data[19] << 1 | data[20] << 9) & 0x07FF;
    chan[14] = (data[20] >> 2 | data[21] << 6) & 0x07FF;
    chan[15] = (data[21] >> 5 | data[22] << 3) & 0x07FF;
}

void sbus_process(void)
{
    if ((__HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) == RESET)) return;
    
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    HAL_UART_DMAStop(&huart2);
    
    uint32_t remain = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);
    uint32_t len = SBUS_FRAME_LEN - remain;
    
    if (len == SBUS_FRAME_LEN) {
        memcpy(rx_buf, dma_buf, SBUS_FRAME_LEN);
        if (rx_buf[0] == 0x0F && rx_buf[24] == 0x00) {
            unpack(rx_buf, (uint16_t*)sbus_chan);
					
					sbus_lost_frame = (rx_buf[23] & 0x08) ? 1 : 0;   // 0x08 = bit3
          sbus_failsafe = (rx_buf[23] & 0x04) ? 1 : 0;     // 0x04 = bit2
        }
    }
    
    HAL_UART_Receive_DMA(&huart2, dma_buf, SBUS_FRAME_LEN);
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
