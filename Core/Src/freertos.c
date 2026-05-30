/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "can.h"
#include "usart.h"
#include <string.h>
#include <stdio.h>
#include "6020.h"
#include "SBUS.h"
#include "mpu6050.h"
#include "mpu6050_DMP.h"
#include "queue.h"
#include "pid.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
Motor_Data_t motor_GM6020_1, motor_GM6020_2;
SimplePID angle_pid_1, speed_pid_1, angle_pid_2, speed_pid_2;

typedef struct {
    int16_t ax, ay, az;     
    int16_t gx, gy, gz;     
    float pitch, roll, yaw; 
} MPU6050_Data_t;

typedef struct {
    float target_angle_1, target_angle_2;
    int16_t current_angle_1, current_angle_2;
    float target_speed_1, target_speed_2;
    int16_t current1, current2, current_out1, current_out2;
}Data_t;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for MotorCtrlTask */
osThreadId_t MotorCtrlTaskHandle;
const osThreadAttr_t MotorCtrlTask_attributes = {
  .name = "MotorCtrlTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for SBUSTask */
osThreadId_t SBUSTaskHandle;
const osThreadAttr_t SBUSTask_attributes = {
  .name = "SBUSTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for IMUTask */
osThreadId_t IMUTaskHandle;
const osThreadAttr_t IMUTask_attributes = {
  .name = "IMUTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for SerialTask */
osThreadId_t SerialTaskHandle;
const osThreadAttr_t SerialTask_attributes = {
  .name = "SerialTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for SBUSQueue */
osMessageQueueId_t SBUSQueueHandle;
const osMessageQueueAttr_t SBUSQueue_attributes = {
  .name = "SBUSQueue"
};
/* Definitions for IMUQueue */
osMessageQueueId_t IMUQueueHandle;
const osMessageQueueAttr_t IMUQueue_attributes = {
  .name = "IMUQueue"
};
/* Definitions for SerialQueue */
osMessageQueueId_t SerialQueueHandle;
const osMessageQueueAttr_t SerialQueue_attributes = {
  .name = "SerialQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartMotorTask(void *argument);
void StartSBUSTask(void *argument);
void StartIMUTask(void *argument);
void StartSerialTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of SBUSQueue */
  SBUSQueueHandle = osMessageQueueNew (5, sizeof(RemoteData_t), &SBUSQueue_attributes);

  /* creation of IMUQueue */
  IMUQueueHandle = osMessageQueueNew (3, sizeof(MPU6050_Data_t), &IMUQueue_attributes);

  /* creation of SerialQueue */
  SerialQueueHandle = osMessageQueueNew (5, sizeof(Data_t), &SerialQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of MotorCtrlTask */
  MotorCtrlTaskHandle = osThreadNew(StartMotorTask, NULL, &MotorCtrlTask_attributes);

  /* creation of SBUSTask */
  SBUSTaskHandle = osThreadNew(StartSBUSTask, NULL, &SBUSTask_attributes);

  /* creation of IMUTask */
  IMUTaskHandle = osThreadNew(StartIMUTask, NULL, &IMUTask_attributes);

  /* creation of SerialTask */
  SerialTaskHandle = osThreadNew(StartSerialTask, NULL, &SerialTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartMotorTask */
/**
  * @brief  Function implementing the MotorCtrlTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartMotorTask */
void StartMotorTask(void *argument)
{
  /* USER CODE BEGIN StartMotorTask */
	CAN_StartInit();
	
	// pid参数：角度环/速度环, kp, ki, kd, i_max, out_max
	PID_Init(&angle_pid_1, 3.8f, 0.05f, 22.0f, 300.0f, 2000.0f);
	PID_Init(&speed_pid_1, 15.0f, 0.01f, 0.05f, 5000.0f, 10000.0f);
	PID_Init(&angle_pid_2, 4.3f, 0.05f, 8.0f, 300.0f, 2000.0f);
	PID_Init(&speed_pid_2, 15.0f, 0.01f, 0.05f, 5000.0f, 10000.0f);
	
	RemoteData_t remoteData = {0};
	Data_t data = {0};
//	typedef struct {float target_angle_1, target_angle_2, target_speed_1, target_speed_2;	int16_t current_angle_1, current_angle_2, current1, current2, current_out1, current_out2;}Data_t;
	data.target_angle_1 = 4186;
	data.target_angle_2 = 1148;
	float flag1 = 240;
	float flag2 = 240;
	float flag3 = 240;
	float flag4 = 240;
	
  /* Infinite loop */
  for(;;)
  {
    motor_GM6020_1.angle = motor_gm6020_rx_1.angle;				// current_angle_1
    motor_GM6020_1.current = motor_gm6020_rx_1.current;
    motor_GM6020_1.speed = motor_gm6020_rx_1.speed;				// current_speed_1
    motor_GM6020_1.temperature = motor_gm6020_rx_1.temperature;
		motor_GM6020_2.angle = motor_gm6020_rx_2.angle;				// current_angle_2
    motor_GM6020_2.current = motor_gm6020_rx_2.current;
    motor_GM6020_2.speed = motor_gm6020_rx_2.speed;				// current_speed_2
    motor_GM6020_2.temperature = motor_gm6020_rx_2.temperature;
		
		if (osMessageQueueGet(SBUSQueueHandle, &remoteData, 0, pdMS_TO_TICKS(10)) == osOK) {
			if (!remoteData.lost_frame && !remoteData.failsafe){
            data.current1 = -((remoteData.channel[0] - 240) * 60 / 1557 - 30);
						data.current2 = -((remoteData.channel[1] - 240) * 60 / 1557 - 30);
						data.target_angle_1 += data.current1;
						if(data.target_angle_1 >= 5360) data.target_angle_1 = 5360;
						if(data.target_angle_1 <= 1306) data.target_angle_1 = 1306;
						data.target_angle_2 += data.current2;
						if(data.target_angle_2 >= 3012) data.target_angle_2 = 3012;
						if(data.target_angle_2 <= 785) data.target_angle_2 = 785;
						
						if(remoteData.channel[4] != flag1) {
								data.target_angle_1 += 682.6666667f;
								flag1 = remoteData.channel[4];
						}
						if(remoteData.channel[5] != flag2) {
								data.target_angle_2 += 682.6666667f;
								flag2 = remoteData.channel[5];
						}
						
						if(remoteData.channel[8] != flag3) {
								data.target_angle_1 -= 682.6666667f;
								flag3 = remoteData.channel[8];
						}
						if(remoteData.channel[9] != flag4) {
								data.target_angle_2 -= 682.6666667f;
								flag4 = remoteData.channel[9];
						}
				
						data.target_speed_1 = PID_Calc(&angle_pid_1, data.target_angle_1, motor_GM6020_1.angle);
						data.current_out1 = (int16_t)PID_Calc(&speed_pid_1, data.target_speed_1, motor_GM6020_1.speed);
						data.target_speed_2 = PID_Calc(&angle_pid_2, data.target_angle_2, motor_GM6020_2.angle);
						data.current_out2 = (int16_t)PID_Calc(&speed_pid_2, data.target_speed_2, motor_GM6020_2.speed);
				
            Motor_Write(0, data.current_out1, 0, data.current_out2);
			}
			else{
				Motor_Write(0, 0, 0, 0);	// 遥控器断联保护
				data.target_angle_1 = motor_GM6020_1.angle;
				data.target_angle_2 = motor_GM6020_2.angle;
			}
		}
		else{
			Motor_Write(0, 0, 0, 0);	// 超时保护
			data.target_angle_1 = motor_GM6020_1.angle;
			data.target_angle_2 = motor_GM6020_2.angle;
		}

		osMessageQueuePut(SerialQueueHandle, &data, 0, pdMS_TO_TICKS(10));
		
    osDelay(5);
  }
  /* USER CODE END StartMotorTask */
}

/* USER CODE BEGIN Header_StartSBUSTask */
/**
* @brief Function implementing the SBUSTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSBUSTask */
void StartSBUSTask(void *argument)
{
  /* USER CODE BEGIN StartSBUSTask */
    RemoteData_t remoteData;
    
    sbus_init();
	
	  uint8_t first_frame = 0;
    while (!first_frame) {
        sbus_process();
        if (sbus_is_lost() == 0 && sbus_is_failsafe() == 0) {
            if (sbus_get(0) >= 172 && sbus_get(0) <= 1811) first_frame = 1;
        }
			}
        osDelay(2);
	
  /* Infinite loop */
  for(;;)
  {
        sbus_process();  // 处理SBUS数据
        
        for (int i = 0; i < 10; i++) {
            remoteData.channel[i] = sbus_get(i);
        }
				
				// 失联标志
				remoteData.lost_frame = sbus_is_lost();
        remoteData.failsafe = sbus_is_failsafe();
        
        osMessageQueuePut(SBUSQueueHandle, &remoteData, 0, pdMS_TO_TICKS(10));
        
        osDelay(2); 
    }
  /* USER CODE END StartSBUSTask */
}

/* USER CODE BEGIN Header_StartIMUTask */
/**
* @brief Function implementing the IMUTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartIMUTask */
void StartIMUTask(void *argument)
{
  /* USER CODE BEGIN StartIMUTask */
    MPU6050_Data_t data;
	
		MPU6050_Init();
		MPU6050_DMP_init(); 
	
  /* Infinite loop */
  for(;;)
  {
    MPU6050_DMP_Get_Data(&data.pitch, &data.roll, &data.yaw, &data.ax, &data.ay, &data.az, &data.gx, &data.gy, &data.gz);
		
//		printf("%.2f,%.2f,%.2f\n",data.pitch, data.roll, data.yaw);
		
		osMessageQueuePut(IMUQueueHandle, &data, 0, pdMS_TO_TICKS(10));

		osDelay(5);
  }
  /* USER CODE END StartIMUTask */
}

/* USER CODE BEGIN Header_StartSerialTask */
/**
* @brief Function implementing the SerialTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartSerialTask */
void StartSerialTask(void *argument)
{
  /* USER CODE BEGIN StartSerialTask */
	RemoteData_t remoteData = {0};
	Data_t data = {0};
	MPU6050_Data_t imuData;
	
  /* Infinite loop */
  for(;;)
  {
		if(osMessageQueueGet(SBUSQueueHandle, &remoteData, 0, pdMS_TO_TICKS(10)) == osOK){
//				printf("%d, %d\n",remoteData.channel[0], remoteData.channel[1]);
//				printf("%d, %d\n",remoteData.channel[4], remoteData.channel[5]);
		};

		if(osMessageQueueGet(IMUQueueHandle, &imuData, 0, pdMS_TO_TICKS(10)) == osOK){
//				printf("%.2f,%.2f,%.2f\n",imuData.pitch, imuData.roll, imuData.yaw);
		};
		
		if(osMessageQueueGet(SerialQueueHandle, &data, 0, pdMS_TO_TICKS(10)) == osOK){
//				printf("%d, %d\n",current1, current2);
				float d[4];
				d[0] = data.target_angle_1 / 8192 * 360;
				d[1] = data.target_angle_2 / 8192 * 360;
				d[2] = (float)motor_GM6020_1.angle / 8192 * 360;
				d[3] = (float)motor_GM6020_2.angle / 8192 * 360;
				printf("%f, %f, %f, %f\n",d[0], d[1], d[2], d[3]);
		};
		
//		printf("%d, %d\n",motor_GM6020_1.angle, motor_GM6020_2.angle);
//		printf("angle=%d,current=%d,speed=%d,temperature=%d\n",motor_gm6020_rx_1.angle,motor_gm6020_rx_1.current,motor_gm6020_rx_1.speed,motor_gm6020_rx_1.temperature);
  }
  /* USER CODE END StartSerialTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
//#if 1               
//struct __FILE 
//{ 
//	int handle; 
//}; 

//FILE __stdout;       
//void _sys_exit(int x) 
//{ 
//	x = x; 
//} 
//int fputc(int ch, FILE *f)
//{      
//	while((UART4->SR&0X40)==0); 
//	UART4->DR = (uint8_t) ch;      
//	return ch;
//}
//#endif
/* USER CODE END Application */

