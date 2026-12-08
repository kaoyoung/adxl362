#include "main.h"
#include "adxl362.h"
#include "spi.h"

static HAL_StatusTypeDef spi_wait(SPI_TypeDef *spi_instance, uint32_t mask, uint32_t want, uint32_t start, uint32_t Timeout){
	while ((spi_instance->SR & mask) != want) {
        if (Timeout != HAL_MAX_DELAY && (HAL_GetTick() - start) >= Timeout)
            return HAL_TIMEOUT;
    }
    return HAL_OK;
}

static HAL_StatusTypeDef my_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData,  uint16_t Size, uint32_t Timeout){
	if(!hspi || !pTxData){
		return HAL_ERROR;
	}
	SPI_TypeDef  *spi_instance = hspi->Instance;
	uint32_t start = HAL_GetTick();

	if(spi_instance->SR & SPI_SR_BSY){
		return HAL_BUSY;
	}

	if (!(spi_instance->CR1 & SPI_CR1_SPE)) {
    	spi_instance->CR2 |= SPI_CR2_FRXTH; // since its 8-bit
    	spi_instance->CR1 |= SPI_CR1_SPE;   // enable the spi
	}

	// clear the rx
	while(spi_instance->SR & SPI_SR_RXNE_Msk){
		if(Timeout != HAL_MAX_DELAY && HAL_GetTick() - start >= Timeout) return HAL_TIMEOUT;
		*(volatile uint8_t*)&spi_instance->DR;
	}
	
	for(uint16_t i=0; i<Size; ++i){
		if (spi_wait(spi_instance, SPI_SR_TXE, SPI_SR_TXE, start, Timeout) != HAL_OK) return HAL_TIMEOUT;
        *(volatile uint8_t *)&spi_instance->DR = pTxData[i];

        if (spi_wait(spi_instance, SPI_SR_RXNE, SPI_SR_RXNE, start, Timeout) != HAL_OK) return HAL_TIMEOUT;
        uint8_t b = *(volatile uint8_t *)&spi_instance->DR;
        if (pRxData) pRxData[i] = b;
	}

	return spi_wait(spi_instance, SPI_SR_BSY, 0, start, Timeout);
}



static HAL_StatusTypeDef my_SPI_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *pData, uint16_t Size, uint32_t Timeout){
	return my_SPI_TransmitReceive(hspi, pData, NULL, Size, Timeout);
}


static void cs_low(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin){
	GPIOx->BSRR = ((uint32_t)GPIO_Pin << 16); 
}
static void cs_high(GPIO_TypeDef* GPIOx, uint16_t GPIO_Pin){
	GPIOx->BSRR = ((uint32_t)GPIO_Pin); 
}
static HAL_StatusTypeDef spi_tx(SPI_HandleTypeDef *hspi, const uint8_t *pData, uint16_t Size, uint32_t Timeout){
	return my_SPI_Transmit(hspi, pData, Size, Timeout);
}
static HAL_StatusTypeDef spi_txrx(SPI_HandleTypeDef *hspi, const uint8_t *pTxData, uint8_t *pRxData, uint16_t Size, uint32_t Timeout){
	return my_SPI_TransmitReceive(hspi, pTxData, pRxData, Size, Timeout);
}


Return_State_t write_ADXL_Register(uint8_t reg_addr, uint8_t register_value){
	if(reg_addr > 0x2E){
		return ADXL362_INPUT_INVALID_ADXL362_REG_ADDR;
	}
	uint8_t pbufer[3] = {ADXL362_CMD_WRITE_REG, reg_addr, register_value};
	cs_low(GPIOB, GPIO_PIN_6);
	if(spi_tx(&hspi2, (const uint8_t *)pbufer, 3, 10) != HAL_OK){
		cs_high(GPIOB, GPIO_PIN_6);
		return ADXL362_SPI_TransmitReceive_FAIL;
	}
	cs_high(GPIOB, GPIO_PIN_6);

	return ADXL362_SUCCESS;
}

int16_t read_ADXL_Register(uint8_t reg_addr){
	if(reg_addr > 0x2E){
		return -1;
	}
    uint8_t tx[3] = {ADXL362_CMD_READ_REG, reg_addr, 0x00};
    uint8_t rx[3] = {0};

    cs_low(GPIOB, GPIO_PIN_6);
	if(spi_txrx(&hspi2, tx, rx, 3, 10) != HAL_OK){
		cs_high(GPIOB, GPIO_PIN_6);
		return -1;
	}    
    cs_high(GPIOB, GPIO_PIN_6);

    return rx[2];
}

Return_State_t burstRead_six_ADXLRegister(uint8_t reg_addr, uint8_t *raw_data){
	if(reg_addr > 0x2E){
		return ADXL362_INPUT_INVALID_ADXL362_REG_ADDR;
	}
	if(raw_data == NULL){
		return ADXL362_INPUT_NULL_POINTER;
	}
    uint8_t tx[8] = {ADXL362_CMD_READ_REG, reg_addr, 0, 0, 0, 0, 0, 0};
    uint8_t rx[8] = {0};

    cs_low(GPIOB, GPIO_PIN_6);
	if(spi_txrx(&hspi2, tx, rx, 8, 10) != HAL_OK){
		cs_high(GPIOB, GPIO_PIN_6);
		return ADXL362_SPI_TransmitReceive_FAIL;
	}
    cs_high(GPIOB, GPIO_PIN_6);

	for(int i=2; i<8; ++i){
		raw_data[i-2] = rx[i];
	}
	return ADXL362_SUCCESS;
}

Return_State_t set_ADXL_polling(void){	
	Return_State_t state;

	// make the device standby
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x00);
	if(state != ADXL362_SUCCESS){
		return state;
	}	

	// set FILTER_CTL: +-2g, 400hz
	state = write_ADXL_Register(ADXL362_REG_FILTER_CTL, 0x15);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
		
	// make the device measure
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x02);
	if(state != ADXL362_SUCCESS){
		return state;
	}	

	return ADXL362_SUCCESS;
}

Return_State_t set_ADXL_INT1_dataReady(void){
	Return_State_t state;

	// make the device standby
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x00);
	if(state != ADXL362_SUCCESS){
		return state;
	}	

	// set FILTER_CTL: +-2g, 400hz
	state = write_ADXL_Register(ADXL362_REG_FILTER_CTL, 0x15);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
	
	// set INTMAP1
	state = write_ADXL_Register(ADXL362_REG_INTMAP1, 0x01);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
	
	// make the device measure
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x02);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
		
	return ADXL362_SUCCESS;
}

Return_State_t set_ADXL_FIFO(void){
	Return_State_t state;

	// make the device standby
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x00);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
	
	// set FILTER_CTL: +-2g, 400hz
	state = write_ADXL_Register(ADXL362_REG_FILTER_CTL, 0x15);
	if(state != ADXL362_SUCCESS){
		return state;
	}	
	
	// set INTMAP1: set FIFO_WATERMARK
	state = write_ADXL_Register(ADXL362_REG_INTMAP1, 0x04);	
	if(state != ADXL362_SUCCESS){
		return state;
	}	

	// set FIFO SAMPLES: ~60(32+16+8+4)~ , 300(256+(32+8+4))
	state = write_ADXL_Register(ADXL362_REG_FIFO_SAMPLES, 0x2C);	
	if(state != ADXL362_SUCCESS){
		return state;
	}

	// set FIFO_CONTROL: AH + no record temp + stream mode
	state = write_ADXL_Register(ADXL362_REG_FIFO_CONTROL, ADXL362_CMD_WRITE_REG);	
	if(state != ADXL362_SUCCESS){
		return state;
	}

	// make the device measure
	state = write_ADXL_Register(ADXL362_REG_POWER_CTL, 0x02);	
	if(state != ADXL362_SUCCESS){
		return state;
	}

	return ADXL362_SUCCESS;
}
