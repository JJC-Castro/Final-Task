#ifndef __6020_H__
#define __6020_H__

#include "main.h"

typedef struct
{
  int16_t speed;
  uint16_t angle;
  uint8_t temperature;
  int16_t current;
}Motor_GM6020_RX_t;

typedef struct
{
  int16_t speed;
  uint16_t angle;
  uint8_t temperature;
  int16_t current;
}Motor_Data_t;

extern Motor_GM6020_RX_t motor_gm6020_rx_1, motor_gm6020_rx_2;
void Motor_Read(Motor_GM6020_RX_t *motor,uint8_t *data);
HAL_StatusTypeDef Motor_Write(int16_t motor1,int16_t motor2,int16_t motor3,int16_t motor4);

#endif
