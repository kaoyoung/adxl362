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
#include "stm32l476xx.h"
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
void vMonitorTask(void *);
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define VIB_HPF_ALPHA   0.01f
#define SENSOR_STALL_TIMEOUT_MS   500U

// ringbuffer info
#define FIFO_WATERMARK_SAMPLES  300
#define DMA_TRANSFER_LEN	(1 + FIFO_WATERMARK_SAMPLES * 2)
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
extern SPI_HandleTypeDef hspi2;
extern TIM_HandleTypeDef htim2;

TaskHandle_t xSensorTaskHandle  = NULL;
TaskHandle_t xProcessTaskHandle = NULL;
TaskHandle_t xMonitorTaskHandle = NULL;
QueueHandle_t xSampleQueue      = NULL;
RingBuffer_t fifo_rb = {0};


uint8_t spi_tx_buf[DMA_TRANSFER_LEN] = {ADXL362_CMD_READ_FIFO};
uint8_t spi_rx_buf[DMA_TRANSFER_LEN];
volatile uint8_t spi_dma_busy;
volatile uint32_t total_samples_cnt = 0;
volatile uint32_t exti_cnt = 0;
volatile uint32_t queue_drop_cnt = 0;
volatile uint32_t spi_start_fail_cnt = 0;
volatile uint32_t exit_busy_skip_cnt = 0;
volatile uint32_t misalign_drop_cnt = 0;
volatile uint32_t rb_overflow_cnt = 0;
volatile uint32_t woverflow_cnt = 0;
volatile uint32_t spi_error_cnt = 0;
volatile uint32_t int1_retrigger_cnt = 0;   // stall recovered by re-triggering EXTI (INT1 still high)
volatile uint32_t sensor_reinit_cnt = 0;    // stall recovered by soft reset + reconfigure

// debug
static uint8_t dumped = 0;
static volatile uint8_t dbg_raw[19];

// system test
typedef struct {
    // time and state
    uint32_t uptime_sec;             
    uint8_t  snapshot_locked;        

    // CPU Load
    float    cpu_load_percent;           
    float    cpu_load_max_percent;         

    // free memory 
    uint32_t min_free_heap_bytes;    
    uint16_t sensor_stack_free_w;    
    uint16_t process_stack_free_w;   
    uint16_t monitor_stack_free_w;   
    uint16_t idle_stack_free_w;     

    // data transfer type count
    uint32_t total_samples_cnt;          
    uint32_t exti_cnt;              
    uint32_t queue_drop_cnt;             
    uint32_t spi_start_fail_cnt;        
    uint32_t exit_busy_skip_cnt;         
    uint32_t misalign_drop_cnt;          
    uint32_t rb_overflow_cnt;           
    uint32_t spi_error_cnt;
    uint32_t int1_retrigger_cnt;
    uint32_t sensor_reinit_cnt;         
} PerfStats_t;
volatile PerfStats_t g_perf = {0};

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
void configureTimerForRunTimeStats(void);
unsigned long getRunTimeCounterValue(void);
void vApplicationStackOverflowHook(xTaskHandle xTask, signed char *pcTaskName);

/* USER CODE BEGIN 1 */
/* Functions needed when configGENERATE_RUN_TIME_STATS is on */
void configureTimerForRunTimeStats(void)
{
    HAL_TIM_Base_Start(&htim2);
}

unsigned long getRunTimeCounterValue(void)
{
    return (unsigned long)__HAL_TIM_GET_COUNTER(&htim2);
}
/* USER CODE END 1 */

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
  xTaskCreate(vSensorTask, "Sensor",  256, NULL, osPriorityHigh, &xSensorTaskHandle);
  xTaskCreate(vProcessTask, "Process", 512, NULL, osPriorityNormal, &xProcessTaskHandle);
  xTaskCreate(vMonitorTask, "Monitor", 256, NULL, osPriorityLow, &xMonitorTaskHandle);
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
    static uint8_t tx[2 + 0x2F] = {ADXL362_CMD_READ_REG, 0x00};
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
		++exti_cnt;
		if(!spi_dma_busy){
			spi_dma_busy = 1;
			HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
			if(HAL_SPI_TransmitReceive_DMA(&hspi2, spi_tx_buf, spi_rx_buf, DMA_TRANSFER_LEN) != HAL_OK) {
			    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
				spi_dma_busy = 0;
				++(spi_start_fail_cnt);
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
        RB_WriteState st = RB_WriteBatch(&fifo_rb, &spi_rx_buf[1], FIFO_WATERMARK_SAMPLES);

        misalign_drop_cnt += st.misaligned;
        rb_overflow_cnt  += st.overflow;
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
        ++(spi_error_cnt);
    }
}

// INT1 still high: didn't detect rising edge； INT1 still low: lose setting
static void sensor_recover_from_stall(void){
    HAL_NVIC_DisableIRQ(EXTI0_IRQn);
    if (!spi_dma_busy) {
        if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_0) == GPIO_PIN_SET) {
            ++int1_retrigger_cnt;
            EXTI->SWIER1 |= EXTI_SWIER1_SWI0;  
        } else {
            ++sensor_reinit_cnt;
            write_ADXL_Register(ADXL362_REG_SOFT_RESET, 0x52);
            vTaskDelay(pdMS_TO_TICKS(2));
            set_ADXL_FIFO();
            RB_Clear(&fifo_rb);
        }
    }
    HAL_NVIC_EnableIRQ(EXTI0_IRQn);
}

void vSensorTask(void *pvParameters){
	write_ADXL_Register(0x1F,  0x52);	// reset the ADXL362
    vTaskDelay(pdMS_TO_TICKS(2));   // reset needs at lest 0.5ms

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
    // uint32_t last_tick = HAL_GetTick();

    ThreeAxisData_t smaple = {0};
    for (;;) {
    	if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SENSOR_STALL_TIMEOUT_MS)) == 0) {
    	    sensor_recover_from_stall();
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
                ++total_samples_cnt;
              
                if(xQueueSend(xSampleQueue, &smaple, 0) != pdPASS){
            	    ++queue_drop_cnt;
               }
            }
	      }
    }
}


void vProcessTask(void *pvParameters){
	ThreeAxisData_t rx_sample = {0};

	TickType_t window_start_tick = xTaskGetTickCount();

    // predict dc value on each axis (gravity + zero offset)
    float    dc_x = 0.0f, dc_y = 0.0f, dc_z = 0.0f;
	uint8_t  hpf_initialized = 0U;


	double   sum_sq_x = 0.0, sum_sq_y = 0.0, sum_sq_z = 0.0;
	float    window_peak_mg = 0.0f;
	uint32_t window_samples = 0;  

    for (;;) {
    	if(xQueueReceive(xSampleQueue, &rx_sample, pdMS_TO_TICKS(20)) == pdPASS){    	    
    	    float fx = (float)rx_sample.x_axis;
    	    float fy = (float)rx_sample.y_axis;
    	    float fz = (float)rx_sample.z_axis;

            // first data 
            if (!hpf_initialized) {
    	        dc_x = fx; dc_y = fy; dc_z = fz;
    	        hpf_initialized = 1U;
    	    }
            else{
                dc_x += VIB_HPF_ALPHA * (fx - dc_x);
    	        dc_y += VIB_HPF_ALPHA * (fy - dc_y);
    	        dc_z += VIB_HPF_ALPHA * (fz - dc_z);
            }

            float ax = fx - dc_x;
    	    float ay = fy - dc_y;
    	    float az = fz - dc_z;

            sum_sq_x += (double)(ax * ax);
    	    sum_sq_y += (double)(ay * ay);
    	    sum_sq_z += (double)(az * az);

    	    float mag_mg = sqrtf(ax*ax + ay*ay + az*az);
    	    window_peak_mg = (window_peak_mg > mag_mg) ? window_peak_mg : mag_mg;
    	    window_samples += 1;          
    	}
    	
    	TickType_t now_tick = xTaskGetTickCount();
    	if((now_tick - window_start_tick) >= pdMS_TO_TICKS(1000)){
            float rms_mg = 0.0f;
            if(window_samples != 0){
                rms_mg = sqrtf((float)(sum_sq_x/window_samples) + (float)(sum_sq_y/window_samples) + (float)(sum_sq_z/window_samples));
            }
        
    	    printf("[1s] N=%lu | RMS=%.1f mg | Peak=%.1f mg | Total=%lu | qd=%lu | sf=%lu | se: %lu | eb: %lu | md: %lu | ro: %lu | ec: %lu | rt: %lu | ri: %lu\r\n",
                    window_samples, rms_mg, window_peak_mg,
                    total_samples_cnt, queue_drop_cnt, spi_start_fail_cnt,
                    spi_error_cnt, exit_busy_skip_cnt, misalign_drop_cnt, 
                    rb_overflow_cnt, exti_cnt, int1_retrigger_cnt, sensor_reinit_cnt);
    	   

    	    window_start_tick = now_tick;
            sum_sq_x = 0.0; sum_sq_y = 0.0;  sum_sq_z = 0.0; 
            window_peak_mg = 0.0f; window_samples = 0;
    	}
    }
}

void UpdatePerfStats(void) {
    // get the snapshot after an hour
    if (g_perf.snapshot_locked) {
        return;
    }

    static uint32_t prev_total_time = 0;
    static uint32_t prev_idle_time  = 0;

    TaskStatus_t status_arr[10];
    uint32_t total_time = 0;
    UBaseType_t task_cnt = uxTaskGetSystemState(status_arr, 10, &total_time);

    uint32_t idle_time = 0;
    for (UBaseType_t i = 0; i < task_cnt; i++) {
        if (strcmp(status_arr[i].pcTaskName, "IDLE") == 0) {
            idle_time = status_arr[i].ulRunTimeCounter;
            g_perf.idle_stack_free_w = status_arr[i].usStackHighWaterMark;
        } else if (status_arr[i].xHandle == xSensorTaskHandle) {
            g_perf.sensor_stack_free_w = status_arr[i].usStackHighWaterMark;
        } else if (status_arr[i].xHandle == xProcessTaskHandle) {
            g_perf.process_stack_free_w = status_arr[i].usStackHighWaterMark;
        } else if (status_arr[i].xHandle == xMonitorTaskHandle) {
            g_perf.monitor_stack_free_w = status_arr[i].usStackHighWaterMark;
        }
    }

    // ignore first sample to avoid initiazation make max_percent high
    if (prev_total_time > 0U) {
        uint32_t delta_total = total_time - prev_total_time;
        uint32_t delta_idle  = idle_time  - prev_idle_time;

        if (delta_total > 0U) {
            float idle_pct = ((float)delta_idle / (float)delta_total) * 100.0f;
            float load = 100.0f - idle_pct;
            if (load < 0.0f) load = 0.0f;

            g_perf.cpu_load_percent = load;
            if (load > g_perf.cpu_load_max_percent) {
                g_perf.cpu_load_max_percent = load;
            }
        }
    }

    prev_total_time = total_time;
    prev_idle_time  = idle_time;

    // updata information in g_perf
    g_perf.min_free_heap_bytes = (uint32_t)xPortGetMinimumEverFreeHeapSize();
    g_perf.total_samples_cnt   = total_samples_cnt;
    g_perf.exti_cnt            = exti_cnt;
    g_perf.queue_drop_cnt      = queue_drop_cnt;
    g_perf.spi_start_fail_cnt  = spi_start_fail_cnt;
    g_perf.exit_busy_skip_cnt  = exit_busy_skip_cnt;
    g_perf.misalign_drop_cnt   = misalign_drop_cnt;
    g_perf.rb_overflow_cnt     = rb_overflow_cnt;
    g_perf.spi_error_cnt       = spi_error_cnt;
    g_perf.int1_retrigger_cnt  = int1_retrigger_cnt;
    g_perf.sensor_reinit_cnt   = sensor_reinit_cnt;

    g_perf.uptime_sec = (uint32_t)(xTaskGetTickCount() / configTICK_RATE_HZ);
    if (g_perf.uptime_sec >= 3600U) {
        g_perf.snapshot_locked = 1U;
    }
}

void vMonitorTask(void *pvParameters){
    for(;;){
    	UpdatePerfStats();
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}
/* USER CODE END Application */

