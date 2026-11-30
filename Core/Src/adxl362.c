#include "main.h"
#include "adxl362.h"
#include "spi.h"


void write_ADXL_Register(int register_location, int register_value){
	uint8_t pbufer[3] = {0x0A,register_location, register_value};
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET);
	HAL_SPI_Transmit(&hspi2, (const uint8_t *)pbufer, 3, 10);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET);
}

uint8_t read_ADXL_Register(uint8_t reg_addr){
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

void set_ADXL_polling(void){
	write_ADXL_Register(POWER_CTL, 0x00);	// make the device standby
	write_ADXL_Register(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	write_ADXL_Register(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_INT1_dataReady(void){
	write_ADXL_Register(POWER_CTL, 0x00);	// make the device standby
	write_ADXL_Register(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	write_ADXL_Register(INTMAP1, 0x01);	// set INTMAP1
	write_ADXL_Register(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_FIFO(void){
	write_ADXL_Register(POWER_CTL, 0x00);	// make the device standby
	write_ADXL_Register(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz
	write_ADXL_Register(INTMAP1, 0x04);	// set INTMAP1: set FIFO_WATERMARK
	write_ADXL_Register(FIFO_SAMPLES, 0x2C);	// set FIFO SAMPLES: ~60(32+16+8+4)~ , 300(256+(32+8+4))
	write_ADXL_Register(FIFO_CONTROL, 0x0A);	// set FIFO_CONTROL: AH + no record temp + stream mode
	write_ADXL_Register(POWER_CTL, 0x02);	// make the device measure
}

void set_ADXL_MOTION_FIFO(void)
{
	write_ADXL_Register(POWER_CTL, 0x00);	// make the device standby
	write_ADXL_Register(FILTER_CTL, 0x15);	// set FILTER_CTL: +-2g, 400hz

    // Activity: 500mg, 100ms(40/400hz)
	write_ADXL_Register(THRESH_ACT_L, 0xF4);
	write_ADXL_Register(THRESH_ACT_H, 0x01);
	write_ADXL_Register(TIME_ACT, 0x28);

    // Inactivity: 100mg, 2s(800/400hz)
	write_ADXL_Register(THRESH_INACT_L, 0x64);
	write_ADXL_Register(THRESH_INACT_H, 0x00);
	write_ADXL_Register(TIME_INACT_L, 0x20);
	write_ADXL_Register(TIME_INACT_H, 0x03);

    
	write_ADXL_Register(ACT_INACT_CTL, 0x3F); // loop mode + act/inac en and ref

	write_ADXL_Register(FIFO_SAMPLES, 0x2C);	// set FIFO SAMPLES: ~60(32+16+8+4)~ , 300(256+(32+8+4))
	write_ADXL_Register(FIFO_CONTROL, 0x0A);	// set FIFO_CONTROL: AH + no record temp + stream mode
    
	
	write_ADXL_Register(INTMAP1, 0x04);	// set INTMAP1: set FIFO_WATERMARK
	write_ADXL_Register(INTMAP2, 0x40);   // set INTMAP2: set awake

	write_ADXL_Register(POWER_CTL, 0x06); // make the device measure and autosleep
}
