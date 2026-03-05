/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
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
#include "adc.h"
#include "dma.h"
#include "sdio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <string.h>
#include <stdio.h>

extern DMA_HandleTypeDef hdma_sdio; // SDIO DMA句柄
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADC_BUFFER_SIZE 8184 * 2   // 8184 bytes for 682 samples * 6 channels * 2 bytes
#define SD_BUFFER_SIZE 8192        // 8184 bytes ADC data + 4 bytes frame counter + 4 bytes footer
#define ADC_SAMPLES_PER_BUFFER 682 // 170 samples per buffer
#define ADC_CHANNELS 6
#define MAX_FRAME_COUNT 236030 // User-defined total frame count
#define SD_WRITE_RETRY_COUNT 3
#define SEL_LOW() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_RESET)
#define SEL_HIGH() HAL_GPIO_WritePin(GPIOB, GPIO_PIN_12, GPIO_PIN_SET)

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// ADC ping-pong buffers
static __attribute__((aligned(4))) uint16_t adc_buffer[ADC_BUFFER_SIZE / 2];

// SD card data buffer (32-bit aligned)
static __attribute__((aligned(4))) uint32_t sd_buffer[SD_BUFFER_SIZE / 4];

// Control variables
static volatile uint8_t adc_data_ready = 0;
static volatile uint8_t current_adc_buffer = 0; // 0 for buffer1, 1 for buffer2
static volatile uint32_t frame_counter = 0;
static volatile uint32_t total_frame_count = MAX_FRAME_COUNT;
static __attribute__((aligned(4))) uint16_t Rx_buffer[512];

// 速度测量变量
static volatile uint32_t write_start_tick = 0;  // 写入开始时间
static volatile uint32_t total_dma_time = 0;    // 累计DMA传输时间
static volatile uint32_t total_write_bytes = 0; // 累计写入字节数

// UART transmit buffer
// static char uart_tx_buffer[50];
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
void Start_ADC_Acquisition(void);
void Process_SD_Data(void);
void UART_Print_Status(uint32_t frame_count);
void UART_Print_Finished(void);
HAL_StatusTypeDef SD_Write_With_Retry(uint32_t block_address, uint32_t *data, uint32_t block_size, uint8_t retry_count);
void SDCard_ShowInfo(void);
void SDCard_EraseBlocks(void);
uint8_t SEL_SELECT(uint16_t time);
uint8_t SDCard_ReadBlocks(uint32_t Blockaddr, uint32_t NumberOfBlocks, uint16_t *Rx_buffer);
void SDCard_Erase(void);
void system_stop(void);
void system_delay(uint8_t time);
void GetADC_Value(void);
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
  MX_DMA_Init();
  MX_ADC1_Init();
  MX_SDIO_SD_Init();
  MX_TIM3_Init();
  MX_USART1_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  //  HAL_Delay(1000);
  if (SEL_SELECT(3))
  {
    // printf("\r============SEL============\r\n");
    while (1)
    {
      LED1_TOGGLE();
      HAL_Delay(1000);
    }
  }
  printf("\r============SD Erase============\r\n");
  SDCard_ShowInfo();
  SDCard_Erase();
  //  system_delay(10);
  //	SDCard_EraseBlocks();
  // Start ADC acquisition with timer trigger
  hdma_sdio.Init.Direction = DMA_MEMORY_TO_PERIPH;
  HAL_DMA_Init(&hdma_sdio);
  HAL_ADCEx_Calibration_Start(&hadc1);
  Start_ADC_Acquisition();

  // Start timer to trigger ADC conversions
  HAL_TIM_Base_Start(&htim3);
  printf("\r============SD starts recording============\r\n");

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  //  uint8_t count = 0;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // Check if SD data is ready
    if (adc_data_ready == 1)
    {
      Process_SD_Data();
      //			printf("%d",adc_buffer[1]);
    }
    //    count++;
    //    if (count % 100 == 0)
    //    {
    //      GetADC_Value();
    //    }

    //    // Check if we've reached the total frame count
    if (frame_counter >= total_frame_count)
    {
      UART_Print_Finished();
      system_stop();
    }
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
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection = RCC_ADCPCLK2_DIV6;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/**
 * @brief  Start ADC acquisition with DMA in circular mode
 */
static void Start_ADC_Acquisition(void)
{
  // Start ADC with DMA in circular mode
  if (HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buffer, ADC_BUFFER_SIZE / 2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief  Process SD data when ready flag is set
 */
static void Process_SD_Data(void)
{
  static uint8_t current_adc_buffer = 0;

  // Determine which buffer to use
  if (current_adc_buffer == 0)
  {
    uint32_t *sd_ptr = sd_buffer;
    uint16_t *adc_ptr = adc_buffer;
    for (int i = 0; i < 2048; i++)
    {
      *sd_ptr++ = ((uint32_t)adc_ptr[1] << 16) | adc_ptr[0];
      adc_ptr += 2;
    }
  }
  else
  {
    uint32_t *sd_ptr = sd_buffer;
    uint16_t *adc_ptr = &adc_buffer[ADC_BUFFER_SIZE / 4];
    for (int i = 0; i < 2048; i++)
    {
      *sd_ptr++ = ((uint32_t)adc_ptr[1] << 16) | adc_ptr[0];
      adc_ptr += 2;
    }
  }
  current_adc_buffer = !current_adc_buffer;

  sd_buffer[SD_BUFFER_SIZE / 4 - 2] = frame_counter;
  sd_buffer[SD_BUFFER_SIZE / 4 - 1] = 0x0D0A0000;

  // 写入SD卡
  uint32_t block_address = 1 + frame_counter * (SD_BUFFER_SIZE / 512);
  HAL_StatusTypeDef write_status = SD_Write_With_Retry(block_address, sd_buffer, SD_BUFFER_SIZE / 512, SD_WRITE_RETRY_COUNT);

  if (write_status == HAL_OK)
  {
    // 每100帧打印一次真实DMA写入速度（数据在回调中累计）
    if (frame_counter % 100 == 0 && frame_counter > 0)
    {
      if (total_dma_time > 0)
      {
        // 先除后乘，避免uint32_t溢出
        // 速度 = (总字节数/1024) * 1000 / 时间 = KB/s
        uint32_t speed_kbps = (total_write_bytes / 1024) * 1000 / total_dma_time;
        printf("Frame=%lu, DMA_Time=%lu ms, Speed=%lu KB/s\r\n",
               frame_counter, total_dma_time, speed_kbps);
      }
    }
  }

  adc_data_ready = 0;
}

/**
 * @brief  SD write with retry mechanism
 */
static HAL_StatusTypeDef SD_Write_With_Retry(uint32_t block_address, uint32_t *data, uint32_t block_size, uint8_t retry_count)
{
  HAL_StatusTypeDef status;
  uint32_t timeout = 100;

  // 等待SD卡进入传输就绪状态
  while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER)
  {
    timeout--;
    HAL_Delay(1);
    if (timeout == 0)
    {
      Error_Handler();
    }
  }

  // 切换DMA方向为写入模式（Memory to Peripheral）
  HAL_DMA_DeInit(&hdma_sdio);
  hdma_sdio.Init.Direction = DMA_MEMORY_TO_PERIPH;
  HAL_DMA_Init(&hdma_sdio);
  // 重新链接DMA到SD句柄
  __HAL_LINKDMA(&hsd, hdmatx, hdma_sdio);

  // 记录DMA写入开始时间
  write_start_tick = HAL_GetTick();

  status = HAL_SD_WriteBlocks_DMA(&hsd, (uint8_t *)data, block_address, block_size);

  if (status == HAL_OK)
  {
    // 先等待HAL SD句柄状态变为就绪（DMA传输完成）
    uint32_t wait_timeout = 5000;
    while (hsd.State != HAL_SD_STATE_READY)
    {
      HAL_Delay(1);
      if (--wait_timeout == 0)
      {
        printf("SD DMA timeout! State=%d\r\n", hsd.State);
        return HAL_TIMEOUT;
      }
    }

    // 再等待SD卡完成内部写入操作
    wait_timeout = 5000;
    while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER)
    {
      HAL_Delay(1);
      if (--wait_timeout == 0)
      {
        printf("SD card timeout!\r\n");
        return HAL_TIMEOUT;
      }
    }
  }
  else
  {
    printf("status = %d\r\n", status);
    return HAL_ERROR;
  }

  return status;
}

/**
 * @brief  Print status via UART
 */
void UART_Print_Status(uint32_t frame_count)
{
  printf("Write %d blocks now\r\n", frame_count);
}

/**
 * @brief  Print finished message via UART
 */
void UART_Print_Finished(void)
{
  printf("All finished now.\r\n");
  LED1_ON();
  LED2_ON();
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_10, GPIO_PIN_RESET);
}
void HAL_SD_TxCpltCallback(SD_HandleTypeDef *hsd)
{
  // 计算本次DMA传输时间（更准确）
  uint32_t dma_time = HAL_GetTick() - write_start_tick;
  total_dma_time += dma_time;
  total_write_bytes += SD_BUFFER_SIZE;

  frame_counter++;
  if (frame_counter % 40 == 0)
  {
    LED1_TOGGLE();
    LED2_TOGGLE();
  }
}

/* SDIO����ص����� */
void HAL_SD_ErrorCallback(SD_HandleTypeDef *hsd)
{
  /* �����������DMA */
  //  HAL_SD_Abort(hsd);
  //  HAL_DMA_Abort(&hdma_sdio);
}
/**
 * @brief  ADC DMA half transfer complete callback
 */
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
  // Half transfer complete - switch to buffer2
  adc_data_ready = 1;
  // 注意：中断回调中不要使用printf，会影响实时性
}

/**
 * @brief  ADC DMA transfer complete callback
 */
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
  // Full transfer complete - switch to buffer1
  adc_data_ready = 1;
  // 注意：中断回调中不要使用printf，会影响实时性
}

/*SD����Ϣ��ʾ*/
static void SDCard_ShowInfo(void)
{
  printf("\r============SD card information============\r\n");
  HAL_SD_CardInfoTypeDef cardInfo;
  HAL_StatusTypeDef res = HAL_SD_GetCardInfo(&hsd, &cardInfo);
  if (res != HAL_OK)
  {
    printf("SD GetCardInfo Faided\r\n");
    return;
  }

  printf("Card Type: %d\r\n", cardInfo.CardType);

  printf("Card Version: %d\r\n", cardInfo.CardVersion);

  // printf("Card Class:%d\r\n",cardInfo.Class);

  // printf("Card RelCardAdd:%d\r\n",cardInfo.RelCardAdd);

  // printf("Card BlockNbr:%d\r\n",cardInfo.BlockNbr);

  // printf("Card BlockSize:%d\r\n",cardInfo.BlockSize);

  printf("Card LogBlockNbr: %d\r\n", cardInfo.LogBlockNbr);

  printf("Card LogBlockSize: %d\r\n", cardInfo.LogBlockSize);

  // printf("Card Capacity(Byte)=%d\r\n",cardInfo.LogBlockNbr * cardInfo.LogBlockSize);

  printf("Card Capacity= %d(MB)\r\n", cardInfo.LogBlockNbr / 1024 * cardInfo.LogBlockSize / 1024);
}

/*SD����*/
static void SDCard_EraseBlocks(void)
{
  printf("\r============SD card erasure============\r\n");
  uint32_t BlockStartAdd = 1;
  uint32_t BlockEndAdd = 3776510;

  HAL_SD_CardStateTypeDef CardState = HAL_SD_GetCardState(&hsd);
  if (CardState != HAL_SD_CARD_TRANSFER)
  {
    printf("The status of the SD card is abnormal\r\n");
    return;
  }

  HAL_StatusTypeDef res = HAL_SD_Erase(&hsd, BlockStartAdd, BlockEndAdd);
  ///////////////////////////
  if (res == HAL_OK)
  {
    printf("The SD card was erased successfully!\r\n");
  }
  else
  {
    if (hsd.ErrorCode & HAL_SD_ERROR_PARAM)
    {
      printf("Parameter error\r\n");
    }
    else if (hsd.ErrorCode & HAL_SD_ERROR_ADDR_OUT_OF_RANGE)
    {
      printf("The address is out of range\r\n");
    }
    else if (hsd.ErrorCode & HAL_SD_ERROR_REQUEST_NOT_APPLICABLE)
    {
      printf("The SD card does not support the erase command\r\n");
    }
    else if (hsd.ErrorCode & HAL_SD_ERROR_LOCK_UNLOCK_FAILED)
    {
      printf("The SD card is locked\r\n");
    }
    else
    {
      printf("Other errors\r\n");
    }
  }
  CardState = HAL_SD_GetCardState(&hsd);
  printf("CardState is (%d)\r\n", CardState);

  while (CardState != HAL_SD_CARD_TRANSFER)
  {
    HAL_Delay(10);
    CardState = HAL_SD_GetCardState(&hsd);
  }
  printf("CardState is (%d)\r\n", CardState);
}

static uint8_t SEL_SELECT(uint16_t time)
{
  LED1_ON();
  LED2_ON();
  for (uint16_t i = 0; i < time; i++)
  {
    GPIO_PinState bitstatus = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12);
    if (bitstatus == GPIO_PIN_SET)
    {
      printf("Backreading Mode\r\n");
      LED1_OFF();
      LED2_OFF();
      return 1;
    }
    printf("Starting collection in %d seconds...\r\n", time - i);
    HAL_Delay(1000);
    LED1_TOGGLE();
    LED2_TOGGLE();
  }
  LED1_OFF();
  LED2_OFF();
  return 0;
}

static void SDCard_Erase(void)
{
  uint8_t count = 0;
  uint8_t res = SDCard_ReadBlocks(1, 1, Rx_buffer);
  if (res == 0)
  {
    printf("SD card empty\n Ready to collect\r\n");
    //   SDCard_EraseBlocks();
  }
  else
  {
    printf("SD card contains data\n Erase before starting collection\r\n");
    LED1_OFF();
    LED2_OFF();
    while (1)
    {
      if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_RESET)
      {
        HAL_Delay(20);
        if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_RESET)
        {
          printf("Erase key pressed, executing erase operation.\r\n");
          SDCard_EraseBlocks();
          break;
        }
      }
      count++;
      HAL_Delay(100);
      if (count > 10)
      {
        LED2_TOGGLE();
        count = 0;
      }
    }
    LED1_ON();
    LED2_OFF();
  }
}

static uint8_t SDCard_ReadBlocks(uint32_t Blockaddr, uint32_t NumberOfBlocks, uint16_t *Rx_buffer)
{
  // 等待SD卡进入传输就绪状态
  uint32_t timeout = 100;
  while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER)
  {
    timeout--;
    HAL_Delay(1);
    if (timeout == 0)
    {
      printf("SD card not ready for transfer!\r\n");
      return 1;
    }
  }

  // 切换DMA方向为读取模式（Peripheral to Memory）
  HAL_DMA_DeInit(&hdma_sdio);
  hdma_sdio.Init.Direction = DMA_PERIPH_TO_MEMORY;
  HAL_DMA_Init(&hdma_sdio);
  // 重新链接DMA到SD句柄
  __HAL_LINKDMA(&hsd, hdmarx, hdma_sdio);

  // 使用DMA方式读取，避免RX_OVERRUN错误
  HAL_StatusTypeDef res = HAL_SD_ReadBlocks_DMA(&hsd, (uint8_t *)Rx_buffer, Blockaddr, NumberOfBlocks);
  if (res == HAL_OK)
  {
    // 先等待HAL SD句柄状态变为就绪
    uint32_t wait_timeout = 5000;
    while (hsd.State != HAL_SD_STATE_READY)
    {
      HAL_Delay(1);
      if (--wait_timeout == 0)
      {
        printf("Wait for DMA transfer timeout!\r\n");
        return 1;
      }
    }

    // 再等待SD卡状态
    wait_timeout = 5000;
    while (HAL_SD_GetCardState(&hsd) != HAL_SD_CARD_TRANSFER)
    {
      HAL_Delay(1);
      if (--wait_timeout == 0)
      {
        printf("Wait for SD card timeout!\r\n");
        return 1;
      }
    }

    printf("\r\nThe SD card was read successfully!\r\n");
    // 每个块512字节 = 256个uint16_t
    uint32_t total_words = NumberOfBlocks * 256;
    for (uint32_t i = 0; i < total_words; i++)
    {
      if (Rx_buffer[i] != 0x00)
      {
        return 1;
      }
    }
    return 0;
  }
  else
  {
    printf("The SD card failed to read! Error: %d, ErrorCode: 0x%08lX\r\n", res, hsd.ErrorCode);
    Error_Handler();
  }
  return 1;
}

void system_stop(void)
{
  HAL_TIM_Base_Stop(&htim3);
  HAL_ADC_Stop_DMA(&hadc1);
  printf("System stopped\r\n");
  while (1)
    ;
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == GPIO_PIN_11)
  {
    HAL_TIM_Base_Start_IT(&htim2);
  }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM2)
  {
    HAL_TIM_Base_Stop_IT(htim);

    if (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_11) == 0)
    {
      LED1_OFF();
      LED2_OFF();
      system_stop();
    }
  }
}

void system_delay(uint8_t time)
{
  for (uint8_t i = 0; i < time * 4; i++)
  {
    if (i % 4 == 0)
    {
      printf("Recording starts in %d seconds...\r\n", time - (i / 4));
    }
    LED2_TOGGLE();
    HAL_Delay(250);
  }
  LED1_ON();
  LED2_OFF();
  printf("Recording started!\r\n");
}

void GetADC_Value(void)
{
  uint32_t value = adc_buffer[0];
  float voltage = (value * 3.3f) / 4095.0f;
  printf("voltage: %f\r\n", voltage);
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  LED1_OFF();
  LED2_OFF();
  while (1)
  {
    LED1_TOGGLE();
    LED2_TOGGLE();
    HAL_Delay(1000);
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
