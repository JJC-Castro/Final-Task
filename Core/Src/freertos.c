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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
Motor_Data_t motor_GM6020;

typedef struct {
    int16_t ax, ay, az;      // 加速度计
    int16_t gx, gy, gz;      // 陀螺仪
    float pitch, roll, yaw;  // DMP角度
} MPU6050_Data_t;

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
/* Definitions for SBUSQueue */
osMessageQueueId_t SBUSQueueHandle;
const osMessageQueueAttr_t SBUSQueue_attributes = {
  .name = "SBUSQueue"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartMotorTask(void *argument);
void StartSBUSTask(void *argument);
void StartIMUTask(void *argument);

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
	
	RemoteData_t remoteData;
	int16_t current1, current2;
	
  /* Infinite loop */
  for(;;)
  {
    motor_GM6020.angle = motor_gm6020_rx.angle;
    motor_GM6020.current = motor_gm6020_rx.current;
    motor_GM6020.speed = motor_gm6020_rx.speed;
    motor_GM6020.temperature = motor_gm6020_rx.temperature;
		
//    Motor_Write(0,0,0,3000);		// 测试
		
		if (osMessageQueueGet(SBUSQueueHandle, &remoteData, 0, pdMS_TO_TICKS(100)) == osOK) {
			if (!remoteData.lost_frame && !remoteData.failsafe){
            current1 = -((remoteData.channel[0] - 240) * 5000 / 1557 - 2500);
						current2 = -((remoteData.channel[1] - 240) * 5000 / 1557 - 2500);
            Motor_Write(0, current1, 0, current2);
			}
			else{
				Motor_Write(0, 0, 0, 0);	// 遥控器断联保护
			}
		}
		else{
			Motor_Write(0, 0, 0, 0);	// 超时保护
		}
			
			printf("%d\n",remoteData.channel[0]);
//		printf("angle=%d,current=%d,speed=%d,temperature=%d\n",motor_gm6020_rx.angle,motor_gm6020_rx.current,motor_gm6020_rx.speed,motor_gm6020_rx.temperature);
		//printf("%d\n",motor_gm6020_rx.angle);
		
    osDelay(100);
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
    
    sbus_init();  // 初始化 SBUS
	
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
        
        // 发送到队列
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
    MPU6050_DMP_Get_Data(&data.pitch, &data.roll, &data.yaw);
		
		printf("%.2f,%.2f,%.2f\n",data.pitch, data.roll, data.yaw);

		osDelay(5);
  }
  /* USER CODE END StartIMUTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#if 1               
struct __FILE 
{ 
	int handle; 
}; 

FILE __stdout;       
void _sys_exit(int x) 
{ 
	x = x; 
} 
int fputc(int ch, FILE *f)
{      
	while((UART4->SR&0X40)==0); 
	UART4->DR = (uint8_t) ch;      
	return ch;
}
#endif

/* USER CODE END Application */

