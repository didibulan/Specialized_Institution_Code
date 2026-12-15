/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "fdcan.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/*
 * FDCAN 透传桥接：两路 FDCAN 之间逐帧双向转发，不解析也不修改任何报文。
 *
 *   BRIDGE_MASTER_CAN : 连接主控（上位机）的总线
 *   BRIDGE_MOTOR_CAN  : 连接大疆 / 达妙电机的总线
 *
 * 如果实际接线相反，只需交换下面两个宏即可。
 */
#define BRIDGE_MASTER_CAN       (&hfdcan1)
#define BRIDGE_MOTOR_CAN        (&hfdcan2)
#define BRIDGE_RX_FIFO          FDCAN_RX_FIFO0
#define BRIDGE_TX_RETRY_MAX     (1000U)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void Bridge_Init(void);
static void Bridge_Forward(FDCAN_HandleTypeDef *src, FDCAN_HandleTypeDef *dst);
static bool Bridge_Transmit(FDCAN_HandleTypeDef *hfdcan,
                            const FDCAN_TxHeaderTypeDef *header,
                            uint8_t *data);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  /* USER CODE BEGIN 2 */
  Bridge_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV8;
  RCC_OscInitStruct.PLL.PLLN = 32;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
/**
  * @brief  配置两路 FDCAN 为“全接收 + FIFO0 中断”，并启动总线。
  * @retval None
  */
static void Bridge_Init(void)
{
  FDCAN_FilterTypeDef filter = {0};

  /* 标准 ID：FilterID2(mask)=0 -> 不过滤任何 ID，全部接收进 FIFO0 */
  filter.IdType       = FDCAN_STANDARD_ID;
  filter.FilterIndex  = 0U;
  filter.FilterType   = FDCAN_FILTER_MASK;
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1    = 0x000U;
  filter.FilterID2    = 0x000U;

  if (HAL_FDCAN_ConfigFilter(BRIDGE_MASTER_CAN, &filter) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ConfigFilter(BRIDGE_MOTOR_CAN, &filter) != HAL_OK)
  {
    Error_Handler();
  }

  /* 未匹配的标准/扩展帧同样进 FIFO0，并允许远程帧，实现完整透传 */
  if (HAL_FDCAN_ConfigGlobalFilter(BRIDGE_MASTER_CAN,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE,
                                   FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ConfigGlobalFilter(BRIDGE_MOTOR_CAN,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_ACCEPT_IN_RX_FIFO0,
                                   FDCAN_FILTER_REMOTE,
                                   FDCAN_FILTER_REMOTE) != HAL_OK)
  {
    Error_Handler();
  }

  /* 突发时覆盖最旧帧，避免 FIFO 满导致新帧被丢弃或阻塞 */
  (void)HAL_FDCAN_ConfigRxFifoOverwrite(BRIDGE_MASTER_CAN, BRIDGE_RX_FIFO,
                                        FDCAN_RX_FIFO_OVERWRITE);
  (void)HAL_FDCAN_ConfigRxFifoOverwrite(BRIDGE_MOTOR_CAN, BRIDGE_RX_FIFO,
                                        FDCAN_RX_FIFO_OVERWRITE);

  if (HAL_FDCAN_Start(BRIDGE_MASTER_CAN) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_Start(BRIDGE_MOTOR_CAN) != HAL_OK)
  {
    Error_Handler();
  }

  if (HAL_FDCAN_ActivateNotification(BRIDGE_MASTER_CAN,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ActivateNotification(BRIDGE_MOTOR_CAN,
                                     FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0U) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  把 src 的接收 FIFO0 全部取出，原样转发到 dst。
  * @retval None
  */
static void Bridge_Forward(FDCAN_HandleTypeDef *src, FDCAN_HandleTypeDef *dst)
{
  FDCAN_RxHeaderTypeDef rx_header;
  FDCAN_TxHeaderTypeDef tx_header;
  uint8_t data[64];

  while (HAL_FDCAN_GetRxMessage(src, BRIDGE_RX_FIFO, &rx_header, data) == HAL_OK)
  {
    memset(&tx_header, 0, sizeof(tx_header));
    tx_header.Identifier          = rx_header.Identifier;
    tx_header.IdType              = rx_header.IdType;
    tx_header.TxFrameType         = rx_header.RxFrameType;
    tx_header.DataLength          = rx_header.DataLength;
    tx_header.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx_header.BitRateSwitch       = rx_header.BitRateSwitch;
    tx_header.FDFormat            = rx_header.FDFormat;
    tx_header.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
    tx_header.MessageMarker       = 0U;

    (void)Bridge_Transmit(dst, &tx_header, data);
  }
}

/**
  * @brief  发送一帧；TX FIFO 满时短暂等待，仍失败则丢弃并清理挂起请求。
  * @retval true 发送成功，false 发送失败（已丢弃）
  */
static bool Bridge_Transmit(FDCAN_HandleTypeDef *hfdcan,
                            const FDCAN_TxHeaderTypeDef *header,
                            uint8_t *data)
{
  uint32_t retry = 0U;

  while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0U)
  {
    if (++retry >= BRIDGE_TX_RETRY_MAX)
    {
      uint32_t pending = hfdcan->Instance->TXBRP;
      if (pending != 0U)
      {
        (void)HAL_FDCAN_AbortTxRequest(hfdcan, pending);
      }
      return false;
    }
  }

  return (HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, header, data) == HAL_OK);
}

/**
  * @brief  RX FIFO0 新报文回调：双向透传。
  * @param  hfdcan    触发中断的 FDCAN 句柄
  * @param  RxFifo0ITs 中断标志
  * @retval None
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U)
  {
    return;
  }

  if (hfdcan == BRIDGE_MASTER_CAN)
  {
    Bridge_Forward(BRIDGE_MASTER_CAN, BRIDGE_MOTOR_CAN);
  }
  else if (hfdcan == BRIDGE_MOTOR_CAN)
  {
    Bridge_Forward(BRIDGE_MOTOR_CAN, BRIDGE_MASTER_CAN);
  }
}
/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM2 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM2)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
