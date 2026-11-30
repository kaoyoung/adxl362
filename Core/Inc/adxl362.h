#include <stdint.h>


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

#define FIFO_WATERMARK_SAMPLES  (300-3)
#define DMA_TRANSFER_LEN	(1 + FIFO_WATERMARK_SAMPLES * 2)



void write_ADXL_Register(int, int );
uint8_t read_ADXL_Register(uint8_t);
void burstRead_six_ADXLRegister(uint8_t, uint8_t *);
void set_ADXL_polling(void);
void set_ADXL_INT1_dataReady(void);
void set_ADXL_FIFO(void);
void set_ADXL_MOTION_FIFO(void);
