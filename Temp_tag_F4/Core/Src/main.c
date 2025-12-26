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
#include <string.h>
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define DT160_I2C_ADDR   (0x48 << 1)   

#define CMD_GET_TEMP     0xC0
#define TEMP_EW_ADDR     0x00
#define CMD_OP_MODE_CHK  0xCF
#define CMD_READ_MEM     0xB1
#define CMD_WRITE_MEM    0xB3

// CMD_CFG
#define TEMP_START_CFG   0x04   // 0000 0100
#define TEMP_READ_CFG    0x84   // 1000 0100

/* USER CODE END PD */
uint8_t rx_dbug[100];
/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint16_t FM13DT160_CRC16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (uint8_t j = 0; j < 8; j++)
        {
            if (crc & 1)
                crc = (crc >> 1) ^ 0xA001;
            else
                crc >>= 1;
        }
    }
    return crc;
}

HAL_StatusTypeDef FM13DT160_SendTempCmd(uint8_t cmd_cfg)
{
    uint8_t frame[5];

    frame[0] = CMD_GET_TEMP;
    frame[1] = cmd_cfg;
    frame[2] = TEMP_EW_ADDR;

    uint16_t crc = FM13DT160_CRC16(frame, 3);
    frame[3] = crc & 0xFF;        // LSB
    frame[4] = crc >> 8;          // MSB

    return HAL_I2C_Master_Transmit(
        &hi2c1,
        DT160_I2C_ADDR,
        frame,
        sizeof(frame),
        HAL_MAX_DELAY
    );
}

HAL_StatusTypeDef FM13DT160_ReadTempRaw(uint16_t *raw)
{
    uint8_t rx1[5]; // right_flag + 2 data + 2 crc

    HAL_StatusTypeDef ret = HAL_I2C_Master_Receive(
        &hi2c1,
        DT160_I2C_ADDR,
        rx1,
        sizeof(rx1),
        HAL_MAX_DELAY
    );

    if (ret != HAL_OK)
        return ret;

    *raw = ((uint16_t)rx1[1] << 8) | rx1[2];
    return HAL_OK;
}

float FM13DT160_DecodeTemp(uint16_t raw)
{
    int16_t val = raw & 0x01FF;   // bit8:0

    if (raw & (1 << 9))          // sign bit
        val = -val;

    return val / 10.0f;
}

HAL_StatusTypeDef FM13_Write_EEPROM(uint16_t addr, uint8_t *pData, uint16_t size) {
    uint8_t buffer[64]; // Ensure buffer is large enough for Cmd + Addr + Data + CRC
    buffer[0] = CMD_WRITE_MEM;
    buffer[1] = (uint8_t)(addr >> 8);
    buffer[2] = (uint8_t)(addr & 0xFF);
    buffer[3] = size;
    memcpy(&buffer[4], pData, size);
    
    uint16_t crc = FM13DT160_CRC16(buffer, size + 3);
    buffer[size + 4] = (uint8_t)(crc & 0xFF);        // CRC Low
    buffer[size + 5] = (uint8_t)((crc >> 8) & 0xFF); // CRC High

    HAL_I2C_Master_Transmit(&hi2c1, DT160_I2C_ADDR, buffer, 10, 100);
    HAL_I2C_Master_Receive(&hi2c1, DT160_I2C_ADDR, rx_dbug, 100, 100);  
    
    return HAL_OK;
}

HAL_StatusTypeDef FM13_Read_EEPROM(uint16_t addr, uint8_t *pData, uint16_t size) {
    uint8_t cmd_buf[7];
    cmd_buf[0] = CMD_READ_MEM;
    cmd_buf[1] = (uint8_t)(addr >> 8);
    cmd_buf[2] = (uint8_t)(addr & 0xFF);
    cmd_buf[3] = size >> 8;
    cmd_buf[4] = size & 0xFF;
    
    uint16_t crc = FM13DT160_CRC16(cmd_buf, 5);
    cmd_buf[5] = (uint8_t)(crc & 0xFF);
    cmd_buf[6] = (uint8_t)((crc >> 8) & 0xFF);

    if (HAL_I2C_Master_Transmit(&hi2c1, DT160_I2C_ADDR, cmd_buf, 7, 100) != HAL_OK) return HAL_ERROR;
    HAL_Delay(100);

    HAL_I2C_Master_Receive(&hi2c1, DT160_I2C_ADDR, pData, size, 100);    
    return HAL_OK;
}

void DT160_PowerOn(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
    HAL_Delay(15);   // c?c k? quan tr?ng
}

void DT160_PowerOff(void)
{
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_Delay(500);
}

/* USER CODE END 0 */
uint16_t raw;
float temperature;
float temperature1;

uint8_t rx[5]  = {0};   // right_flag + result(2) + crc(2)
uint8_t rx1[5] = {0};   // right_flag + result(2) + crc(2)
uint8_t buf[6];

int counter = 0;

uint8_t wdata[4] = {0x48, 0x55, 0x59, 0x45};    // H U Y 
uint8_t rdata[10];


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
    MX_I2C1_Init();
    /* USER CODE BEGIN 2 */
    DT160_PowerOn();
    //HAL_Delay(10);

    if (FM13_Write_EEPROM(33, wdata, 3) == HAL_OK) {
        // Write Success
    }
    DT160_PowerOff();
    HAL_Delay(100);
    DT160_PowerOn();
    HAL_Delay(100);
    // 3. Read back 4 bytes from Address 0x0010
    // Address and length must be multiples of 4 for the 0xB1 command
    if (FM13_Read_EEPROM(30, rdata, 10) == HAL_OK) {
        // read_buffer now contains {0xAA, 0xBB, 0xCC, 0xDD}
    }
    DT160_PowerOff();
    /* USER CODE END 2 */
    /* Infinite loop */
    /* USER CODE BEGIN WHILE */
    while (1)
    {
        /* USER CODE END WHILE */
        DT160_PowerOn();
        memset(rx,  0, sizeof(rx));
        memset(rx1, 0, sizeof(rx1));
        // CMD 1: start measurement
        FM13DT160_SendTempCmd(TEMP_START_CFG);
        HAL_I2C_Master_Receive(&hi2c1, DT160_I2C_ADDR, rx, 5, 100);
        HAL_Delay(320);   // >=300ms
        // CMD 2: get result
        HAL_Delay(2);
        FM13DT160_SendTempCmd(TEMP_READ_CFG);

        HAL_Delay(2);
        HAL_I2C_Master_Receive(&hi2c1, DT160_I2C_ADDR, rx1, 5, 100);

        uint16_t raw_s = ((uint16_t)rx[1] << 8) | rx[2];
        temperature = FM13DT160_DecodeTemp(raw_s);

        raw_s = ((uint16_t)rx1[1] << 8) | rx1[2];
        temperature1 = FM13DT160_DecodeTemp(raw_s);
        HAL_Delay(1000);

        DT160_PowerOff();
        counter++;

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_RESET);

  /*Configure GPIO pin : PB5 */
  GPIO_InitStruct.Pin = GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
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
  while (1)
  {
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
