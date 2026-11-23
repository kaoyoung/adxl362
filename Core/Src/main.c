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
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stm32l4xx_ll_rcc.h>
#include <stdio.h>
#include <stdlib.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define FIFO_CONTROL 0x28
#define FIFO_SAMPLES 0x29
#define INTMAP1 0x2A
#define FILTER_CTL 0x2C
#define POWER_CTL 0x2D
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile uint32_t exti0_count = 0;
volatile uint32_t tim2_clock = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void my_SPI_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *pData, uint16_t Size, uint32_t Timeout){

}


void my_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState){
	if(PinState == GPIO_PIN_SET){
		GPIOx->BSRR = GPIO_Pin;
	}
	else if(PinState == GPIO_PIN_RESET){
		GPIOx->BRR = GPIO_Pin;
	}
}

void my_GPIO_Toggle(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin){
	uint32_t odr_state = GPIOx->ODR;
	uint16_t set_pin = odr_state & GPIO_Pin;
	uint16_t reset_pin = ~odr_state & GPIO_Pin;

	GPIOx->BSRR = (set_pin << 16) | reset_pin ;
}

int __io_putchar(int ch){
	HAL_UART_Transmit(&huart2, (uint8_t*)&ch, 1, 10);
	return 0;
}

void writeADXLRegister(int register_location, int register_value){
	uint8_t pbufer[3] = {0x0A,register_location, register_value};
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi2, (const uint8_t *)pbufer, 3, 10);
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
}

void set_ADXL_FIFO(){
	writeADXLRegister(POWER_CTL, 0x00);	// make the device standby
	writeADXLRegister(FILTER_CTL, 0x04);	// set FILTER_CTL: +-2g, 200hz
	writeADXLRegister(INTMAP1, 0x04);	// set INTMAP1: set FIFO_WATERMARK
	writeADXLRegister(FIFO_SAMPLES, 0x2C);	// set FIFO SAMPLES: 44(32 + 12), need to plus 256 in  FIFO_CONTROL
	writeADXLRegister(FIFO_CONTROL, 0x0A);	// set FIFO_CONTROL: AH + no record temp + stream mode
	writeADXLRegister(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_INT1_dataReady(){
	writeADXLRegister(POWER_CTL, 0x00);	// make the device standby
	writeADXLRegister(FILTER_CTL, 0x04);	// set FILTER_CTL: +-2g, 200hz
	writeADXLRegister(INTMAP1, 0x01);	// set INTMAP1
	writeADXLRegister(POWER_CTL, 0x02);	// make the device measure
}


void EXTI0_IRQHandler(void)
{
    EXTI->PR1 = EXTI_PR1_PIF0; // clear the pending
    exti0_count++;
    tim2_clock = TIM2->CNT;
}

void set_EXTI_Interupt(){
	__HAL_RCC_SYSCFG_CLK_ENABLE();	// need to open the clock, why I initail it in CubeMx
	SYSCFG->EXTICR[0] &= ~SYSCFG_EXTICR1_EXTI0_Msk;
	SYSCFG->EXTICR[0] |= SYSCFG_EXTICR1_EXTI0_PB;
	EXTI->RTSR1 |= EXTI_RTSR1_RT0;
	EXTI->PR1 = EXTI_PR1_PIF0_Msk;
	EXTI->IMR1 |= EXTI_IMR1_IM0;
	NVIC_EnableIRQ(EXTI0_IRQn); // must add
	// NVIC_SetPriority(EXTI0_IRQn, 5);
}


void get_sensor_all_axes_raw_data(uint16_t xyz_raw_data[3]){
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	uint8_t spiCommand = 0x0B;
	HAL_SPI_Transmit(&hspi2, &spiCommand, 1, 10);

	uint8_t axis_register = 0x0E; 	// the address of XDATA_L
	uint8_t axis_raw[6];
	HAL_SPI_Transmit(&hspi2, &axis_register, 1, 10);
	HAL_SPI_Receive(&hspi2, axis_raw, 6, 10);	// burst read
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);

	for(int i=0; i<3; ++i){
		xyz_raw_data[i] = ((uint16_t)axis_raw[2*i+1] << 8) | axis_raw[2*i];
	}
	// printf("x raw data: %04X, y raw data: %04X, z raw data: %04X\r\n", xyz_raw_data[0], xyz_raw_data[1], xyz_raw_data[2]);
}

/*
uint8_t get_sensor_IDRegister(){
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	uint8_t spiCommand = 0x0B;
	uint8_t register_addr = 0x00;
	uint8_t returnValue;
	HAL_StatusTypeDef s1, s2, s3;

	s1 = HAL_SPI_Transmit(&hspi2, (const uint8_t*) &spiCommand, 1, 10);
	s2 = HAL_SPI_Transmit(&hspi2, (const uint8_t*) &register_addr, 1, 10);
	s3 = HAL_SPI_Receive(&hspi2, &returnValue, 1, 10);
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
	return returnValue;
}
*/



float convert_to_SI(int16_t register_data){
	return register_data * 0.001f * 9.8;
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
  MX_USART2_UART_Init();
  MX_SPI2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */


  /* USER CODE END 2 */

  /* USER CODE BEGIN BSP */

  /* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  writeADXLRegister(0x1F,  0x52);	// reset the ADXL362
  HAL_Delay(1);						// reset needs at lest 0.5ms

  set_ADXL_INT1_dataReady();		// set_ADXL_INT1_dataReady();
  // set_ADXL_FIFO();

  set_EXTI_Interupt();

  uint32_t old_exti0_count = exti0_count;
  uint16_t acceleration_raw[3];
  get_sensor_all_axes_raw_data(acceleration_raw);


  uint32_t old_tim2_time = tim2_clock;
  HAL_TIM_Base_Start(&htim2);

  uint32_t last_tick = 0;
  uint32_t previous_interrupt_count = 0;
  uint32_t current_interrupt_count = 0;
  uint32_t dt_max = 0;
  uint32_t dt_min = 0xFFFFFFFF;
  uint32_t gap_count = 0;
  uint8_t first_time = 1;
  while (1)
  {
	  if(HAL_GetTick() - last_tick > 1000){
	  	printf("dt_max  is: %lu, dt_min  is: %lu, interupt_count is: %lu\r\n",dt_max, dt_min, current_interrupt_count - previous_interrupt_count);
		dt_max = 0;
	  	dt_min = 0xFFFFFFFF;
	  	previous_interrupt_count = current_interrupt_count;
	  	last_tick = HAL_GetTick();
	  }

	  // EXTI->SWIER1 |= EXTI_SWIER1_SWI0;
	  if(exti0_count != old_exti0_count){
		  // EXTI->IMR1 &= ~EXTI_IMR1_IM0; can i use this approach
		  __asm__ __volatile__ ("CPSID i");
		  uint32_t current_tim2_clock = tim2_clock;   // why tim2_clock should in ISR
		  uint32_t current_extio_count = exti0_count;
		  __asm__ __volatile__ ("CPSIE i");
		  // EXTI->IMR1 |= EXTI_IMR1_IM0; can i use this approach

		  uint16_t acceleration_raw[3];
		  get_sensor_all_axes_raw_data(acceleration_raw);
		  float x_acceleration_si = convert_to_SI(acceleration_raw[0]);
		  float y_acceleration_si = convert_to_SI(acceleration_raw[1]);
		  float z_acceleration_si = convert_to_SI(acceleration_raw[2]);


		  if(first_time){
			  first_time = 0;
			  last_tick = HAL_GetTick();
		  }
		  else{
			  uint32_t current_dt = current_tim2_clock - old_tim2_time;
			  dt_max = (current_dt > dt_max)? current_dt: dt_max;
			  dt_min = (current_dt > dt_min)? dt_min: current_dt;
			  current_interrupt_count += 1;
			  if((float)current_dt / 16000000 >= 0.1){
				  ++gap_count;
			  }
		  }

		  old_exti0_count = current_extio_count;
		  old_tim2_time = current_tim2_clock;

		  // think about why the cnt should in ISR not in here.
		  // previous_clock = TIM2->CNT;
	  }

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
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV8;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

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
