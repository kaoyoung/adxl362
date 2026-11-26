/*
 * ringbuffer.h
 *
 *  Created on: 2026年11月24日
 *      Author: kaoyoung
 */

#ifndef RINGBUFFER_H_
#define RINGBUFFER_H_

#include <stdint.h>
#include <stdbool.h>

#define RingBufferSize 512U
#define RingBufferMask (RingBufferSize - 1U)

typedef struct {
    uint16_t buffer[RingBufferSize];
    volatile uint32_t head;
    volatile uint32_t tail;
} RingBuffer_t;

typedef struct{
    uint32_t written;
    uint32_t misaligned;
    uint32_t overflow;
} RB_WriteState;

RB_WriteState RB_WriteBatch(RingBuffer_t *rb, const uint8_t *raw_bytes, uint32_t sample_count);
bool RB_Pop(RingBuffer_t *rb, uint16_t *out_sample);
void RB_Clear(RingBuffer_t *rb); // Consumer only


#endif /* RINGBUFFER_H_ */
