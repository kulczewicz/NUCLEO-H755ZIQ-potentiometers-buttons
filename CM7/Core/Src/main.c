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
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdlib.h>
#include <string.h>
#include <stdio.h>
#include <stdbool.h>
#include "usart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
    GPIO_TypeDef* port;
    uint16_t pin;
} ButtonPin;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* DUAL_CORE_BOOT_SYNC_SEQUENCE: Define for dual core boot synchronization    */
/*                             demonstration code based on hardware semaphore */
/* This define is present in both CM7/CM4 projects                            */
/* To comment when developping/debugging on a single core                     */
// #define DUAL_CORE_BOOT_SYNC_SEQUENCE

#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
#ifndef HSEM_ID_0
#define HSEM_ID_0 (0U) /* HW semaphore 0*/
#endif
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */

#define NUM_SLIDERS 10
#define NUM_ROTARIES 10
#define NUM_BUTTONS 10
#define SEND_RATE_MS 10
#define ADC_AVERAGING 4
#define NOISE_THRESHOLD 8
#define DEBOUNCE_DELAY_MS 50

// Binary protocol: [0xAA 0x55] [10×uint16 sliders] [10×uint16 rotaries] [uint16 buttons] [checksum]
#define PACKET_HEADER_0 0xAA
#define PACKET_HEADER_1 0x55
#define PACKET_SIZE 45  // 2 header + 20 sliders + 20 rotaries + 2 buttons + 1 checksum
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

// Control values
uint16_t slider_values[NUM_SLIDERS] = {0};
uint16_t rotary_values[NUM_ROTARIES] = {0};
uint8_t button_states[NUM_BUTTONS] = {0};

// Previous values
uint16_t slider_prev[NUM_SLIDERS] = {0};
uint16_t rotary_prev[NUM_ROTARIES] = {0};
uint8_t button_prev[NUM_BUTTONS] = {0};

// Averaging buffers
uint16_t slider_buffer[NUM_SLIDERS][ADC_AVERAGING] = {0};
uint16_t rotary_buffer[NUM_ROTARIES][ADC_AVERAGING] = {0};
uint8_t buffer_index = 0;

// Button GPIO pins
ButtonPin button_pins[NUM_BUTTONS] = {
    {GPIOD, GPIO_PIN_14},  // Button 0 - PD11 -> PD14
    {GPIOE, GPIO_PIN_7},   // Button 1 - PD12 -> PE7
    {GPIOE, GPIO_PIN_3},   // Button 2 - PG7 -> PE3
    {GPIOE, GPIO_PIN_9},   // Button 3 - PE9
    {GPIOD, GPIO_PIN_15},  // Button 4 - PE10 -> PD15
    {GPIOE, GPIO_PIN_11},  // Button 5 - PE11
    {GPIOD, GPIO_PIN_5},   // Button 6 - PD5
    {GPIOD, GPIO_PIN_6},   // Button 7 - PD6
    {GPIOD, GPIO_PIN_7},   // Button 8 - PD7
    {GPIOE, GPIO_PIN_8}    // Button 9 - PE15 -> PE8
};

// Debounce timing
uint32_t button_debounce_time[NUM_BUTTONS] = {0};

// UART receive buffer
uint8_t rx_buffer[64];
uint8_t rx_index = 0;

// Statistics
uint32_t packet_count = 0;
uint32_t last_stats_time = 0;

// Double buffer for non-blocking UART TX
uint8_t tx_buf[2][PACKET_SIZE];
uint8_t tx_active = 0;  // which buffer is being sent
volatile uint8_t tx_busy = 0;  // 1 = UART TX in progress

// Diagnostics - watch these in debugger
volatile uint32_t adc_ok_count = 0;
volatile uint32_t adc_fail_count = 0;
volatile uint16_t adc_last_raw = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
/* USER CODE BEGIN PFP */
void ADC_Init_All(void);
void Button_GPIO_Init(void);
void ADC_Select_Channel(ADC_HandleTypeDef* hadc, uint32_t channel);
void Read_Sliders(void);
void Read_Rotaries(void);
void Read_All_Controls(void);
void Process_ADC_Values(void);
void Read_Buttons(void);
void Send_Data(void);
void Process_UART_Command(char* command);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void ADC_Init_All(void) {
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc2, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
    HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

    HAL_Delay(10);

    memset(slider_values, 0, sizeof(slider_values));
    memset(rotary_values, 0, sizeof(rotary_values));
    memset(button_states, 0, sizeof(button_states));
}

// Reconfigure button GPIOs with internal pull-up
void Button_GPIO_Init(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    // GPIOE buttons: PE3, PE7, PE8, PE9, PE11
    GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_7 | GPIO_PIN_8 | GPIO_PIN_9 | GPIO_PIN_11;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    // GPIOD buttons: PD5, PD6, PD7, PD14, PD15
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7 | GPIO_PIN_14 | GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);
}

// Configure ADC channel
void ADC_Select_Channel(ADC_HandleTypeDef* hadc, uint32_t channel) {
    ADC_ChannelConfTypeDef sConfig = {0};

    sConfig.Channel = channel;
    sConfig.Rank = ADC_REGULAR_RANK_1;
    sConfig.SamplingTime = ADC_SAMPLETIME_64CYCLES_5;
    sConfig.SingleDiff = ADC_SINGLE_ENDED;
    sConfig.OffsetNumber = ADC_OFFSET_NONE;
    sConfig.Offset = 0;

    HAL_ADC_ConfigChannel(hadc, &sConfig);
}

// Read a single ADC channel, returns the value or 0 on failure
uint16_t ADC_Read_Channel(ADC_HandleTypeDef* hadc, uint32_t channel) {
    uint16_t value = 0;
    ADC_Select_Channel(hadc, channel);
    if (HAL_ADC_Start(hadc) != HAL_OK) {
        adc_fail_count++;
        return 0;
    }
    if (HAL_ADC_PollForConversion(hadc, 100) == HAL_OK) {
        value = HAL_ADC_GetValue(hadc);
        adc_ok_count++;
    } else {
        adc_fail_count++;
    }
    HAL_ADC_Stop(hadc);
    adc_last_raw = value;
    return value;
}

// Read all slider potentiometers (ADC1)
void Read_Sliders(void) {
    slider_buffer[0][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_2);   // PF11
    slider_buffer[1][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_3);   // PA6
    slider_buffer[2][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_4);   // PC4
    slider_buffer[3][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_7);   // PA7
    slider_buffer[4][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_8);   // PC5
    slider_buffer[5][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_9);   // PB0
    slider_buffer[6][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_14);  // PA2
    slider_buffer[7][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_15);  // PA3
    slider_buffer[8][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_18);  // PA4
    slider_buffer[9][buffer_index] = ADC_Read_Channel(&hadc1, ADC_CHANNEL_19);  // PA5
}

// Read all rotary potentiometers (ADC3 + ADC2)
void Read_Rotaries(void) {
    rotary_buffer[0][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_0);   // PC2_C
    rotary_buffer[1][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_1);   // PC3_C
    rotary_buffer[2][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_2);   // PF9
    rotary_buffer[3][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_3);   // PF7
    rotary_buffer[4][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_6);   // PF10
    rotary_buffer[5][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_7);   // PF8
    rotary_buffer[6][buffer_index] = ADC_Read_Channel(&hadc3, ADC_CHANNEL_8);   // PF6
    rotary_buffer[7][buffer_index] = ADC_Read_Channel(&hadc2, ADC_CHANNEL_5);   // PB1
    rotary_buffer[8][buffer_index] = ADC_Read_Channel(&hadc2, ADC_CHANNEL_6);   // PF14
    rotary_buffer[9][buffer_index] = ADC_Read_Channel(&hadc2, ADC_CHANNEL_10);  // PC0
}

// Read all controls
void Read_All_Controls(void) {
    Read_Sliders();
    Read_Rotaries();
    Read_Buttons();

    buffer_index = (buffer_index + 1) % ADC_AVERAGING;
}

// Process ADC values with averaging and noise filtering
void Process_ADC_Values(void) {
    // Process sliders
    for (int i = 0; i < NUM_SLIDERS; i++) {
        uint32_t sum = 0;
        for (int j = 0; j < ADC_AVERAGING; j++) {
            sum += slider_buffer[i][j];
        }
        uint16_t avg = sum / ADC_AVERAGING;

        if (abs((int16_t)avg - (int16_t)slider_values[i]) > NOISE_THRESHOLD) {
            slider_values[i] = avg;
        }
    }

    // Process rotaries
    for (int i = 0; i < NUM_ROTARIES; i++) {
        uint32_t sum = 0;
        for (int j = 0; j < ADC_AVERAGING; j++) {
            sum += rotary_buffer[i][j];
        }
        uint16_t avg = sum / ADC_AVERAGING;

        if (abs((int16_t)avg - (int16_t)rotary_values[i]) > NOISE_THRESHOLD) {
            rotary_values[i] = avg;
        }
    }
}

// Read all buttons with debouncing
void Read_Buttons(void) {
    uint32_t current_time = HAL_GetTick();

    for (int i = 0; i < NUM_BUTTONS; i++) {
        GPIO_PinState pin_state = HAL_GPIO_ReadPin(button_pins[i].port,
                                                    button_pins[i].pin);

        if ((current_time - button_debounce_time[i]) > DEBOUNCE_DELAY_MS) {
            uint8_t new_state = (pin_state == GPIO_PIN_SET) ? 1 : 0;

            if (new_state != button_states[i]) {
                button_states[i] = new_state;
                button_debounce_time[i] = current_time;
            }
        }
    }
}

// Send data as binary packet (non-blocking)
void Send_Data(void) {
    if (tx_busy) return;  // previous TX still in progress, skip

    uint8_t build = 1 - tx_active;  // build into inactive buffer
    uint8_t *buf = tx_buf[build];
    uint8_t pos = 0;

    // Header
    buf[pos++] = PACKET_HEADER_0;
    buf[pos++] = PACKET_HEADER_1;

    // 10 slider values (uint16_t little-endian)
    for (int i = 0; i < NUM_SLIDERS; i++) {
        buf[pos++] = slider_values[i] & 0xFF;
        buf[pos++] = (slider_values[i] >> 8) & 0xFF;
    }

    // 10 rotary values (uint16_t little-endian)
    for (int i = 0; i < NUM_ROTARIES; i++) {
        buf[pos++] = rotary_values[i] & 0xFF;
        buf[pos++] = (rotary_values[i] >> 8) & 0xFF;
    }

    // 10 buttons packed into uint16_t (bit per button)
    uint16_t btn_packed = 0;
    for (int i = 0; i < NUM_BUTTONS; i++) {
        if (button_states[i]) btn_packed |= (1 << i);
    }
    buf[pos++] = btn_packed & 0xFF;
    buf[pos++] = (btn_packed >> 8) & 0xFF;

    // XOR checksum over data bytes (skip header)
    uint8_t checksum = 0;
    for (int i = 2; i < pos; i++) {
        checksum ^= buf[i];
    }
    buf[pos++] = checksum;

    // Swap and send non-blocking
    tx_active = build;
    tx_busy = 1;
    HAL_UART_Transmit_IT(&huart3, buf, PACKET_SIZE);
    packet_count++;
}

// Process incoming UART commands
void Process_UART_Command(char* command) {
    char tx_buffer[64];

    if (strncmp(command, "STATUS", 6) == 0) {
        sprintf(tx_buffer, "OK,CONTROLS,S:%d,R:%d,B:%d\n",
                NUM_SLIDERS, NUM_ROTARIES, NUM_BUTTONS);
        HAL_UART_Transmit(&huart3, (uint8_t*)tx_buffer, strlen(tx_buffer), 100);
    }
    else if (strncmp(command, "STATS", 5) == 0) {
        uint32_t uptime = HAL_GetTick() / 1000;
        sprintf(tx_buffer, "STATS,packets:%lu,uptime:%lu\n",
                packet_count, uptime);
        HAL_UART_Transmit(&huart3, (uint8_t*)tx_buffer, strlen(tx_buffer), 100);
    }
    else if (strncmp(command, "GET", 3) == 0) {
        Send_Data();
    }
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */
/* USER CODE BEGIN Boot_Mode_Sequence_0 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  int32_t timeout;
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_0 */

/* USER CODE BEGIN Boot_Mode_Sequence_1 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
  /* Wait until CPU2 boots and enters in stop mode or timeout*/
  timeout = 0xFFFF;
  while((__HAL_RCC_GET_FLAG(RCC_FLAG_D2CKRDY) != RESET) && (timeout-- > 0));
  /* Continue even if CM4 didn't enter stop mode (single-core debug) */
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_1 */
  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();
/* USER CODE BEGIN Boot_Mode_Sequence_2 */
#if defined(DUAL_CORE_BOOT_SYNC_SEQUENCE)
/* Single-core debug: enable HSEM clock but do NOT release the semaphore.
   Releasing HSEM would wake CM4 (with stale firmware), destabilizing D2 domain.
   Keep CM4 in STOP mode for stable single-core operation. */
__HAL_RCC_HSEM_CLK_ENABLE();
#endif /* DUAL_CORE_BOOT_SYNC_SEQUENCE */
/* USER CODE END Boot_Mode_Sequence_2 */

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_ADC3_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */

  // Initialize ADCs
  ADC_Init_All();
  Button_GPIO_Init();

  // Start UART receive interrupt
  HAL_UART_Receive_IT(&huart3, &rx_buffer[0], 1);

  // Send ready message
  char init_msg[] = "CONTROLLER_READY,S:10,R:10,B:10\n";
  HAL_UART_Transmit(&huart3, (uint8_t*)init_msg, strlen(init_msg), 100);

  uint32_t last_send_time = 0;

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    // Read all controls
    Read_All_Controls();
    Process_ADC_Values();

    uint32_t current_time = HAL_GetTick();

    // Send data at regular intervals
    if ((current_time - last_send_time) >= SEND_RATE_MS) {
        Send_Data();
        last_send_time = current_time;
    }

    HAL_Delay(1);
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

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE3);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Macro to configure the PLL clock source
  */
  __HAL_RCC_PLL_PLLSOURCE_CONFIG(RCC_PLLSOURCE_HSI);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  /** Initializes the peripherals clock
  */
  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInitStruct.PLL2.PLL2M = 4;
  PeriphClkInitStruct.PLL2.PLL2N = 10;
  PeriphClkInitStruct.PLL2.PLL2P = 2;
  PeriphClkInitStruct.PLL2.PLL2Q = 2;
  PeriphClkInitStruct.PLL2.PLL2R = 2;
  PeriphClkInitStruct.PLL2.PLL2RGE = RCC_PLL2VCIRANGE_3;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN = 0;
  PeriphClkInitStruct.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        tx_busy = 0;
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART3) {
        if (rx_buffer[rx_index] == '\n') {
            rx_buffer[rx_index] = '\0';
            Process_UART_Command((char*)rx_buffer);
            rx_index = 0;
        } else {
            rx_index++;
            if (rx_index >= 63) rx_index = 0;
        }
        HAL_UART_Receive_IT(&huart3, &rx_buffer[rx_index], 1);
    }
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
  while (1)
  {
    __NOP();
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
