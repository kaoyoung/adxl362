#ifndef ADXL362_HEADER_H
#define ADXL362_HEADER_H
#include <stdint.h>

typedef enum Return_State_t{
	ADXL362_SUCCESS,
	ADXL362_INPUT_INVALID_ADXL362_REG_ADDR,
	ADXL362_INPUT_NULL_POINTER,
	ADXL362_SPI_TransmitReceive_FAIL
}Return_State_t;

// SPI command bytes 
#define ADXL362_CMD_WRITE_REG   0x0A
#define ADXL362_CMD_READ_REG    0x0B
#define ADXL362_CMD_READ_FIFO   0x0D

// register address
#define ADXL362_REG_DEVID_AD 0x00
#define ADXL362_REG_STATUS 0x0B
#define ADXL362_REG_XDATA_L 0x0E
#define ADXL362_REG_SOFT_RESET 0x1F
#define ADXL362_REG_THRESH_ACT_L 0x20
#define ADXL362_REG_THRESH_ACT_H 0x21
#define ADXL362_REG_TIME_ACT 0x22
#define ADXL362_REG_THRESH_INACT_L 0X23
#define ADXL362_REG_THRESH_INACT_H 0x24
#define ADXL362_REG_TIME_INACT_L 0x25
#define ADXL362_REG_TIME_INACT_H 0x26
#define ADXL362_REG_ACT_INACT_CTL 0x27
#define ADXL362_REG_FIFO_CONTROL 0x28
#define ADXL362_REG_FIFO_SAMPLES 0x29
#define ADXL362_REG_INTMAP1 0x2A
#define ADXL362_REG_INTMAP2 0X2B
#define ADXL362_REG_FILTER_CTL 0x2C
#define ADXL362_REG_POWER_CTL 0x2D



Return_State_t write_ADXL_Register(uint8_t, uint8_t);
int16_t read_ADXL_Register(uint8_t);
Return_State_t burstRead_six_ADXLRegister(uint8_t, uint8_t *);
Return_State_t set_ADXL_polling(void);
Return_State_t set_ADXL_INT1_dataReady(void);
Return_State_t set_ADXL_FIFO(void);

#endif
