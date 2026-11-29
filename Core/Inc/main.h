/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32l4xx_hal.h"

#include "stm32l4xx_nucleo.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */
typedef struct {
    volatile int16_t x_axis;
    volatile int16_t y_axis;
    volatile int16_t z_axis;    
    volatile uint32_t timestamp_ms;
} ThreeAxisData_t;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */
// adxl
extern uint8_t spi_tx_buf[];
extern uint8_t spi_rx_buf[];

// SPI related
extern volatile uint32_t SPI_Count;
extern volatile uint8_t spi_dma_busy;

// sample_data
extern ThreeAxisData_t fifo_latest_data;

// meauser
extern volatile uint32_t total_samples_cnt;
/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */
void DWT_Init(void);
void writeADXLRegister(int, int);
void set_ADXL_FIFO(void);
void set_ADXL_MOTION_FIFO(void);
/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define B1_Pin GPIO_PIN_13
#define B1_GPIO_Port GPIOC
#define USART_TX_Pin GPIO_PIN_2
#define USART_TX_GPIO_Port GPIOA
#define USART_RX_Pin GPIO_PIN_3
#define USART_RX_GPIO_Port GPIOA
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define TMS_Pin GPIO_PIN_13
#define TMS_GPIO_Port GPIOA
#define TCK_Pin GPIO_PIN_14
#define TCK_GPIO_Port GPIOA
#define SWO_Pin GPIO_PIN_3
#define SWO_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */
#define DEVID_AD 0x00
#define STATUS 0x0B
#define XDATA_L 0x0E
#define SOFT_RESET 0x1F
#define THRESH_ACT_L 0x20
#define THRESH_ACT_H 0x21
#define TIME_ACT 0x22
#define THRESH_INACT_L 0X23
#define THRESH_INACT_H 0x24
#define TIME_INACT_L 0x25
#define TIME_INACT_H 0x26
#define ACT_INACT_CTL 0x27
#define FIFO_CONTROL 0x28
#define FIFO_SAMPLES 0x29
#define INTMAP1 0x2A
#define INTMAP2 0X2B
#define FILTER_CTL 0x2C
#define POWER_CTL 0x2D
#define FIFO_WATERMARK_SAMPLES  150
#define DMA_TRANSFER_LEN	(1 + FIFO_WATERMARK_SAMPLES * 2)
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
