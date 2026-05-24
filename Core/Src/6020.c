#include "can.h"
#include "6020.h"

Motor_GM6020_RX_t motor_gm6020_rx_1, motor_gm6020_rx_2;
uint8_t tx_data[8] = {0};

void Motor_Read(Motor_GM6020_RX_t *motor,uint8_t *data)
{
  motor->angle=(data[0]<<8)|data[1];
  motor->speed=(data[2]<<8)|data[3];
  motor->current=(data[4]<<8)|data[5];
  motor->temperature=data[6];
}

HAL_StatusTypeDef Motor_Write(int16_t motor1,int16_t motor2,int16_t motor3,int16_t motor4)
{
	
    CAN_TxHeaderTypeDef tx_header = {0};
    uint8_t tx_data[8] = {0};
    uint32_t tx_mailbox = 0;

    /*
     * 检查发送邮箱是否有空位
     */
//    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U)
//    {
//        return HAL_BUSY;
//    }
	
  tx_header.StdId = 0x1FF;
  tx_header.IDE = CAN_ID_STD;
  tx_header.RTR = CAN_RTR_DATA;
  tx_header.DLC = 0x08;
  
  tx_data[0] = motor1>>8;
  tx_data[1] = motor1;
  tx_data[2] = motor2>>8;
  tx_data[3] = motor2;
  tx_data[4] = motor3>>8;
  tx_data[5] = motor3;
  tx_data[6] = motor4>>8;
  tx_data[7] = motor4;
	
 
  return HAL_CAN_AddTxMessage(&hcan1, &tx_header, tx_data, &tx_mailbox);
	
}
