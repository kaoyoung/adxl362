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
#include "task.h"
#include "queue.h"
#include "usart.h"
#include "ringbuffer.h"
#include "semphr.h"
#include "adxl362.h"
#include <stdio.h>
#include <string.h>
#include <stdio.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
// FreeRTOS
void vSensorTask(void *);
void vProcessTask(void *);
void vUartTask(void *);
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern SPI_HandleTypeDef hspi2;

TaskHandle_t xSensorTaskHandle  = NULL;
TaskHandle_t xProcessTaskHandle = NULL;
QueueHandle_t xSampleQueue      = NULL;
RingBuffer_t fifo_rb = {0};
ThreeAxisData_t fifo_latest_data = {0};
volatile uint8_t spi_dma_busy;
volatile uint32_t total_samples_cnt = 0;
volatile uint32_t queue_drop_cnt = 0;
volatile uint32_t exti_cnt = 0;

// debug
static uint8_t dumped = 0;
static volatile uint8_t dbg_raw[19];
volatile uint8_t fifo_reset_cnt = 0;
/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* Hook prototypes */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 4 */
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName)
{
   /* Run time stack overflow checking is performed if
   configCHECK_FOR_STACK_OVERFLOW is defined to 1 or 2. This hook function is
   called if a stack overflow is detected. */
	__disable_irq();
	while(1) ;
}
/* USER CODE END 4 */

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
  xSampleQueue = xQueueCreate(256, sizeof(ThreeAxisData_t));
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  BaseType_t ret1 = xTaskCreate(vSensorTask, "Sensor",  256, NULL, osPriorityHigh, &xSensorTaskHandle);
  BaseType_t ret2 = xTaskCreate(vProcessTask, "Process", 512, NULL, osPriorityNormal, &xProcessTaskHandle);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1000);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void spi_link_test(uint32_t loops){
    static uint8_t tx[2 + 0x2F] = {0x0B, 0x00};
    static uint8_t rx[sizeof tx], ref[sizeof tx];
    uint32_t err = 0;

    HAL_NVIC_DisableIRQ(EXTI0_IRQn);
    for (uint32_t n = 0; n <= loops; n++) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
        HAL_SPI_TransmitReceive(&hspi2, tx, rx, sizeof tx, 10);
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        if (n == 0) { memcpy(ref, rx, sizeof rx); continue; }
        // 只比對不會變的：0x00~0x03（ID）、0x20~0x2E（設定）
        if (memcmp(&rx[2], &ref[2], 4) != 0 ||
            memcmp(&rx[2 + 0x20], &ref[2 + 0x20], 0x0F) != 0) err++;
    }
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    printf("ID=%02X %02X %02X  link errors: %lu / %lu\r\n",
           ref[2], ref[3], ref[4], err, loops);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	if(GPIO_Pin == GPIO_PIN_0){		
		exti_cnt++;
		if(!spi_dma_busy){
			spi_dma_busy = 1;
			delay_us_dwt(900);
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
			if(HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx_buf, spi_rx_buf, DMA_TRANSFER_LEN) != HAL_OK) {
			    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
				spi_dma_busy = 0;
				++spi_start_fail_cnt;
			}			
		}
		else{
			++exit_busy_skip_cnt;
		}
	}    
}

void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi){
    if(hspi->Instance == SPI2){
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        memcpy((void *)dbg_raw, spi_rx_buf, sizeof dbg_raw);
        RB_WriteState st = RB_WriteBatch(&fifo_rb, &spi_rx_buf[1], FIFO_WATERMARK_SAMPLES);

        misalign_drop_entries += st.misaligned;
        rb_overflow_entries   += st.overflow;
        spi_dma_busy = 0;


        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        if(xSensorTaskHandle != NULL){
            vTaskNotifyGiveFromISR(xSensorTaskHandle, &xHigherPriorityTaskWoken);
            portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
        }
    }
}


void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi){
    if (hspi->Instance == SPI2) {
        HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
        spi_dma_busy = 0;
        spi_error_cnt++;
    }
}

void vSensorTask(void *pvParameters){
	write_ADXL_Register(0x1F,  0x52);	// reset the ADXL362
    vTaskDelay(pdMS_TO_TICKS(5));   // reset needs at lest 0.5ms

    set_ADXL_FIFO();

    /*
    spi_link_test(20000);
    write_ADXL_Register(FIFO_CONTROL, 0x08);
    write_ADXL_Register(FIFO_CONTROL, 0x0A);
    */

    DWT_Init();
    if(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET) {
      __HAL_GPIO_EXTI_GENERATE_SWIT(GPIO_PIN_0);    
    }
    uint32_t last_tick = HAL_GetTick();

    ThreeAxisData_t smaple = {0};
    for (;;) {
    	if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000)) == 0) {
    	    HAL_NVIC_DisableIRQ(EXTI0_IRQn);
    	    if (!spi_dma_busy) {
    	        write_ADXL_Register(FIFO_CONTROL, 0x08);
    	        write_ADXL_Register(FIFO_CONTROL, 0x0A);
    	        fifo_reset_cnt++;
    	    }
    	    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
    	    continue;
    	}

        uint16_t raw_data;
	    while(RB_Pop(&fifo_rb, &raw_data)){
		    uint8_t axis = (raw_data >> 14) & 0x03;          //	axis  bit
		    int16_t accel_raw = (int16_t)(raw_data << 2) >> 2; // sign extend to 16bit

		    // update three axis data
		    if (axis == 0U)      smaple.x_axis = accel_raw;
		    else if (axis == 1U) smaple.y_axis = accel_raw;
		    else if (axis == 2U){
                smaple.z_axis = accel_raw; 
                smaple.timestamp_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
                total_samples_cnt += 1;
              
                if(xQueueSend(xSampleQueue, &smaple, 0) != pdPASS){
            	    queue_drop_cnt++;
               }
            }
	      }
    }
}

void vProcessTask(void *pvParameters){
	ThreeAxisData_t rx_sample = {0};

	TickType_t window_start_tick = xTaskGetTickCount();

	double   sum_sq_dyn  = 0.0;
	float    window_peak_mg = 0.0f;
	uint32_t window_samples = 0;  

    for (;;) {
    	if(xQueueReceive(xSampleQueue, &rx_sample, pdMS_TO_TICKS(20)) == pdPASS){    	    
    	    float fx = (float)rx_sample.x_axis;
    	    float fy = (float)rx_sample.y_axis;
    	    float fz = (float)rx_sample.z_axis;

    	   
    	    float mag_mg = sqrtf(fx*fx + fy*fy + fz*fz);
    	    float dyn_mg = fabsf(mag_mg - 1000.0f);

    	    sum_sq_dyn += (double)(dyn_mg * dyn_mg);
    	    window_peak_mg = (window_peak_mg > dyn_mg)? window_peak_mg: dyn_mg;
    	    window_samples += 1;           
    	}
    	
    	TickType_t now_tick = xTaskGetTickCount();
    	if((now_tick - window_start_tick) >= pdMS_TO_TICKS(1000)){
            float rms_mg = 0.0f;
            if(window_samples != 0){
                rms_mg = sqrtf((float)(sum_sq_dyn / window_samples));
            }
        
    	    printf("[1s] N=%lu | RMS=%.1f mg | Peak=%.1f mg | Total=%lu | Drops=%lu | sf=%lu | eb: %lu | md: %lu | ro: %lu | se: %lu | ec: %lu | fr: %lu\r\n",
                window_samples, rms_mg, window_peak_mg, total_samples_cnt, queue_drop_cnt, spi_start_fail_cnt, exit_busy_skip_cnt, misalign_drop_entries, rb_overflow_entries, spi_error_cnt, exti_cnt, fifo_reset_cnt);

    	    printf("raw:");
    	    for (int i = 0; i < 19; i++) printf(" %02X", dbg_raw[i]);
    	    printf("\r\n");

    	    if (window_samples == 0 && !dumped) {
    	        dumped = 1;
    	        printf("PB0=%d busy=%d\r\n", HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0), spi_dma_busy);
    	        adxl_dump("stall");
    	    }
    	   

    	    window_start_tick = now_tick;
    	    sum_sq_dyn = 0; window_peak_mg = 0; window_samples = 0;
    	}
    }
}
/* USER CODE END Application */

