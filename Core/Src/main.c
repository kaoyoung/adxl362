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
#include "ringbuffer.h"
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stm32l4xx_ll_rcc.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>
#include <stdbool.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// adxl
#define STATUS 0x0B
#define XDATA_L 0x0E
#define SOFT_RESET 0x1F
#define FIFO_CONTROL 0x28
#define FIFO_SAMPLES 0x29
#define INTMAP1 0x2A
#define FILTER_CTL 0x2C
#define POWER_CTL 0x2D
#define FIFO_WATERMARK_SAMPLES  150
#define DMA_TRANSFER_LEN	(1 + FIFO_WATERMARK_SAMPLES * 2)


// sample data
typedef struct {
    int16_t x_axis;
    int16_t y_axis;
    int16_t z_axis;
} three_axis_data;

// measure
#define MEASURE_WINDOW_MS 60000U
#define BUSY_MS 5U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/

/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// adxl
uint8_t spi_tx_buf[DMA_TRANSFER_LEN] = {0x0D};
uint8_t spi_rx_buf[DMA_TRANSFER_LEN] = {0};
volatile uint8_t spi_dma_busy = 0;

// interupt related
volatile uint32_t exti0_count = 0;
volatile uint32_t tim2_clock = 0;

// SPI related
volatile uint32_t SPI_Count = 0;

// ring buffer
RingBuffer_t fifo_rb = {0};
uint32_t sw_rb_overflow_cnt = 0;

// while variable
three_axis_data fifo_latest_data = {0};
volatile uint32_t axis_sync_err_cnt = 0;
volatile uint32_t fifo_overflow_cnt = 0;


// debug
volatile HAL_StatusTypeDef last_hal_status;
volatile HAL_SPI_StateTypeDef last_spi_state;
volatile uint32_t last_spi_error;

// measure
volatile uint32_t total_samples_cnt = 0;
uint64_t poll_idle_cycle = 0;
uint64_t poll_read_cycle = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* debug */
static uint8_t SPI_TransferByte(SPI_HandleTypeDef *hspi, uint8_t data){

	(hspi->Instance)->CR1 |= SPI_CR1_SPE;	// enable SPI
	SPI2->CR2 |=  SPI_CR2_FRXTH;  // since 8 bit

	// wait for TXE (transmit buffer empty)
	while(!((hspi->Instance)->SR & SPI_SR_TXE));

	// write to DR (data register)
	*((volatile uint8_t *)&(hspi->Instance)->DR) = data;

	// wait for RXNE
	while(!((hspi->Instance)->SR & SPI_SR_RXNE));

	return (uint8_t)((hspi->Instance)->DR);
}

void my_SPI_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *pData, uint16_t Size, uint32_t Timeout){
	for(uint16_t i =0; i< Size; ++i){
		SPI_TransferByte(hspi, pData[i]);
	}

	while((hspi->Instance)->SR & SPI_SR_BSY);
}

void my_SPI_Receive(SPI_HandleTypeDef *hspi, uint8_t *pData, uint16_t Size, uint32_t Timeout){
	for(uint16_t i = 0; i < Size; i++){
	        pData[i] = SPI_TransferByte(hspi, 0xFF); // send dummy bit to get the data
	}

	// wait for the transmission complete
	while (SPI2->SR & SPI_SR_BSY);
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

void DWT_Init(){
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void mimicCPUBusy(uint32_t ms){
	uint64_t target_clock = (uint64_t)SystemCoreClock * ms / 1000U;
	uint32_t t0 = DWT->CYCCNT;
	while(DWT->CYCCNT - t0 < target_clock) ;
}

void writeADXLRegister(int register_location, int register_value){
	uint8_t pbufer[3] = {0x0A,register_location, register_value};
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi2, (const uint8_t *)pbufer, 3, 10);
	my_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
}

uint8_t readADXLRegister(uint8_t reg_addr){
    uint8_t tx[3] = {0x0B, reg_addr, 0x00};
    uint8_t rx[3] = {0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 3, 10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);

    return rx[2];
}

void burstRead_six_ADXLRegister(uint8_t reg_addr, uint8_t *raw_data){
    uint8_t tx[8] = {0x0B, reg_addr, 0, 0, 0, 0, 0, 0};
    uint8_t rx[8] = {0};

    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
    HAL_SPI_TransmitReceive(&hspi2, tx, rx, 8, 10);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);

	for(int i=2; i<8; ++i){
		raw_data[i-2] = rx[i];
	}
}

void set_ADXL_polling(){
	writeADXLRegister(POWER_CTL, 0x00);	// make the device standby
	writeADXLRegister(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	writeADXLRegister(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_INT1_dataReady(){
	writeADXLRegister(POWER_CTL, 0x00);	// make the device standby
	writeADXLRegister(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	writeADXLRegister(INTMAP1, 0x01);	// set INTMAP1
	writeADXLRegister(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_FIFO(){
	writeADXLRegister(POWER_CTL, 0x00);	// make the device standby
	writeADXLRegister(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	writeADXLRegister(INTMAP1, 0x04);	// set INTMAP1: set FIFO_WATERMARK
	writeADXLRegister(FIFO_SAMPLES, 0x2C);	// set FIFO SAMPLES: ~60(32+16+8+4)~ , 300(256+(32+8+4))
	writeADXLRegister(FIFO_CONTROL, 0x0A);	// set FIFO_CONTROL: AH + no record temp + stream mode
	writeADXLRegister(POWER_CTL, 0x02);	// make the device measure
}



void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if(GPIO_Pin == GPIO_PIN_0){
		++exti0_count;
		tim2_clock = TIM2->CNT;
		if(!spi_dma_busy){
			spi_dma_busy = 1;
			// HAL_Delay(1);
			uint32_t start = TIM2->CNT;
			while((TIM2->CNT - start) < 50*16) {
				__NOP();
			}


			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
			uint32_t t = TIM2->CNT;
			while((TIM2->CNT - t) < 50*16) {
				__NOP();
			}
			HAL_StatusTypeDef ret = HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx_buf, spi_rx_buf, DMA_TRANSFER_LEN);
			if (ret != HAL_OK) {
			    last_hal_status = ret;
			    last_spi_state  = hspi2.State;
			    last_spi_error  = hspi2.ErrorCode;

			    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
				spi_dma_busy = 0;
			}
		 }
	}
}

/*
void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){
    if(hspi->Instance == SPI2){
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);


        uint32_t pushed = RB_WriteBatch(&fifo_rb, &spi_rx_buf[1], FIFO_WATERMARK_SAMPLES);
        if(pushed < FIFO_WATERMARK_SAMPLES){
            sw_rb_overflow_cnt++;
        }
        ++SPI_Count;
    	spi_dma_busy = 0;
    }
}
*/

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){
    if(hspi->Instance == SPI2){
    	uint32_t t = TIM2->CNT;
    	while ((TIM2->CNT - t) < 50*16) { }
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        uint32_t pushed = RB_WriteBatch(&fifo_rb, &spi_rx_buf[1], FIFO_WATERMARK_SAMPLES);
        if(pushed < FIFO_WATERMARK_SAMPLES){
        	sw_rb_overflow_cnt++;

        }
        ++SPI_Count;
        spi_dma_busy = 0;
    }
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
  MX_DMA_Init();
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

  set_ADXL_polling();
  // set_ADXL_INT1_dataReady();		// set_ADXL_INT1_dataReady();
  // set_ADXL_FIFO();


  uint32_t old_exti0_count = exti0_count;
  uint16_t acceleration_raw[3];
  get_sensor_all_axes_raw_data(acceleration_raw);


  uint32_t old_tim2_time = tim2_clock;
  HAL_TIM_Base_Start(&htim2);


  uint32_t previous_interrupt_count = 0;
  uint32_t current_interrupt_count = 0;
  uint32_t dt_max = 0;
  uint32_t dt_min = 0xFFFFFFFF;
  uint32_t gap_count = 0;
  uint8_t first_time = 1;

  uint8_t expected_axis = 0; // x: 0, y: 1, z: 2
  uint32_t last_print_tick = HAL_GetTick();
  uint32_t prev_exti_cnt = 0;
  uint16_t debug_prev_value = 0;

  DWT_Init();
  uint32_t last_tick = HAL_GetTick();
  while (1)
  {
	  // polling
	  uint32_t t0 = DWT->CYCCNT;
	  uint8_t state = readADXLRegister(STATUS);

	  if(state & (uint8_t)1U){
		  // burst read
		  uint8_t raw_data[6];
		  burstRead_six_ADXLRegister(XDATA_L, raw_data);
		  fifo_latest_data.x_axis = ((uint16_t)(raw_data[0])) | ((uint16_t)(raw_data[1]) << 8);
		  fifo_latest_data.y_axis = ((uint16_t)(raw_data[2])) | ((uint16_t)(raw_data[3]) << 8);
		  fifo_latest_data.z_axis = ((uint16_t)(raw_data[4])) | ((uint16_t)(raw_data[5]) << 8);
		  // printf("x: %f, y: %f, z: %f \r\n", convert_to_SI(fifo_latest_data.x_axis) , convert_to_SI(fifo_latest_data.y_axis), convert_to_SI(fifo_latest_data.z_axis));
		  total_samples_cnt++;

		  uint32_t dt = DWT->CYCCNT - t0;
		  poll_read_cycle += dt;
	  }
	  else{
		  uint32_t dt = DWT->CYCCNT - t0;
		  poll_idle_cycle += dt;
	  }


	  if(HAL_GetTick() - last_tick >= MEASURE_WINDOW_MS){
	  	uint32_t tot = total_samples_cnt;
		uint64_t idle_cycle = poll_idle_cycle;
		uint64_t read_cycle = poll_read_cycle;
		total_samples_cnt = 0; poll_idle_cycle = 0; poll_read_cycle = 0;

		uint64_t total_cyc = (uint64_t)SystemCoreClock * MEASURE_WINDOW_MS / 1000U;
		uint32_t load  = (uint32_t)((uint64_t)read_cycle * 10000U / total_cyc);   // with two digit accurate
        uint32_t waste = (uint32_t)((uint64_t)idle_cycle * 10000U / total_cyc);
	  	last_tick += MEASURE_WINDOW_MS;
	  	printf("%lu, %lu, %lu\r\n", tot, load, waste );
	  }

	  mimicCPUBusy(BUSY_MS);

	  /*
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
	  */

	  /* read data from the Ring Buffer in adxl362 */
	  /*
	  uint16_t raw_data;
	  uint32_t tail_index;
	  while (RB_Pop(&fifo_rb, &raw_data)){
		  uint8_t axis = (raw_data >> 14) & 0x03;          //	axis  bit
		  int16_t accel_raw = (int16_t)(raw_data << 2) >> 2; // sign extend to 16bit


		  if (axis != expected_axis){
			  // printf("expected_axis: %hu, axis: %hu, raw_data: %hu, tail_index: %lu\r\n", expected_axis, axis, raw_data, tail_index);
			  axis_sync_err_cnt++;
			  expected_axis = (axis + 1U) % 3U;
		  }
		  else{
			  expected_axis = (expected_axis + 1U) % 3U;
		  }
		  debug_prev_value = raw_data;


		  // update three axis data
		  if (axis == 0U)      fifo_latest_data.x_axis = accel_raw;
		  else if (axis == 1U) fifo_latest_data.y_axis = accel_raw;
		  else if (axis == 2U) fifo_latest_data.z_axis = accel_raw;
		  total_samples_cnt++;
	  }
	  */

	  // handle FIFO_OVERRUN
	  /*
	  if(readADXLRegister(INTMAP1) & (uint8_t)(1U << 3)){
			printf("The FIFO of adxl is full\r\n");
			set_ADXL_FIFO();
	  }
	  */


	  /* print state every second */
	  /*
	  if(HAL_GetTick() - last_print_tick >= 1000U){
		  last_print_tick = HAL_GetTick();
		  // printf("last_hal_status: %d, last_spi_state: %d, last_spi_error: %lu\r\n", last_hal_status, last_spi_state, last_spi_error);
		  printf("Total: %lu | SyncErr: %lu | HW_Ovf: %lu | SW_Ovf: %lu | SPI_Count: %lu | exit_count: %lu | X:%d Y:%d Z:%d\r\n",
				  total_samples_cnt,
	              axis_sync_err_cnt,
	              fifo_overflow_cnt,
	              sw_rb_overflow_cnt,
				  SPI_Count,
				  exti0_count,
	              (int16_t)fifo_latest_data.x_axis,
	              (int16_t)fifo_latest_data.y_axis,
	              (int16_t)fifo_latest_data.z_axis);
	  }
	  */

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
