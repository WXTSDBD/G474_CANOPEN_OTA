/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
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

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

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
osThreadId defaultTaskHandle;
osThreadId OTA_TASKHandle;
osThreadId FDCAN1_SendHandle;
osThreadId FDCAN1_RecieveHandle;
osThreadId FDCAN2_SendHandle;
osThreadId FDCAN2_RecieveHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void OTA_Task_Entry(void const * argument);
void FDCAN1_Send_Thread(void const * argument);
void FDCAN1_Recieve_Thread(void const * argument);
void FDCAN2_Send_Thread(void const * argument);
void FDCAN2_Recieve_Thread(void const * argument);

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

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 128);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of OTA_TASK */
  osThreadDef(OTA_TASK, OTA_Task_Entry, osPriorityIdle, 0, 1024);
  OTA_TASKHandle = osThreadCreate(osThread(OTA_TASK), NULL);

  /* definition and creation of FDCAN1_Send */
  osThreadDef(FDCAN1_Send, FDCAN1_Send_Thread, osPriorityHigh, 0, 512);
  FDCAN1_SendHandle = osThreadCreate(osThread(FDCAN1_Send), NULL);

  /* definition and creation of FDCAN1_Recieve */
  osThreadDef(FDCAN1_Recieve, FDCAN1_Recieve_Thread, osPriorityNormal, 0, 512);
  FDCAN1_RecieveHandle = osThreadCreate(osThread(FDCAN1_Recieve), NULL);

  /* definition and creation of FDCAN2_Send */
  osThreadDef(FDCAN2_Send, FDCAN2_Send_Thread, osPriorityIdle, 0, 128);
  FDCAN2_SendHandle = osThreadCreate(osThread(FDCAN2_Send), NULL);

  /* definition and creation of FDCAN2_Recieve */
  osThreadDef(FDCAN2_Recieve, FDCAN2_Recieve_Thread, osPriorityIdle, 0, 128);
  FDCAN2_RecieveHandle = osThreadCreate(osThread(FDCAN2_Recieve), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_OTA_Task_Entry */
/**
* @brief Function implementing the OTA_TASK thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_OTA_Task_Entry */
__weak void OTA_Task_Entry(void const * argument)
{
  /* USER CODE BEGIN OTA_Task_Entry */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END OTA_Task_Entry */
}

/* USER CODE BEGIN Header_FDCAN1_Send_Thread */
/**
* @brief Function implementing the FDCAN1_Send thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FDCAN1_Send_Thread */
__weak void FDCAN1_Send_Thread(void const * argument)
{
  /* USER CODE BEGIN FDCAN1_Send_Thread */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END FDCAN1_Send_Thread */
}

/* USER CODE BEGIN Header_FDCAN1_Recieve_Thread */
/**
* @brief Function implementing the FDCAN1_Recieve thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FDCAN1_Recieve_Thread */
__weak void FDCAN1_Recieve_Thread(void const * argument)
{
  /* USER CODE BEGIN FDCAN1_Recieve_Thread */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END FDCAN1_Recieve_Thread */
}

/* USER CODE BEGIN Header_FDCAN2_Send_Thread */
/**
* @brief Function implementing the FDCAN2_Send thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FDCAN2_Send_Thread */
__weak void FDCAN2_Send_Thread(void const * argument)
{
  /* USER CODE BEGIN FDCAN2_Send_Thread */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END FDCAN2_Send_Thread */
}

/* USER CODE BEGIN Header_FDCAN2_Recieve_Thread */
/**
* @brief Function implementing the FDCAN2_Recieve thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_FDCAN2_Recieve_Thread */
__weak void FDCAN2_Recieve_Thread(void const * argument)
{
  /* USER CODE BEGIN FDCAN2_Recieve_Thread */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END FDCAN2_Recieve_Thread */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

