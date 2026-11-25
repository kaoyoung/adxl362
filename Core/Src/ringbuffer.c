/*
 * ringbuffer.c
 *
 *  Created on: 2026年11月24日
 *      Author: kaoyoung
 */
#include "cmsis_compiler.h"
#include "ringbuffer.h"
uint32_t RB_WriteBatch(RingBuffer_t *rb, const uint8_t *raw_bytes, uint32_t sample_count){
	uint32_t head = rb->head;
	uint32_t tail = rb->tail;
	__DMB();

	uint32_t free_space = RingBufferSize - (head - tail);
	uint32_t write_count = free_space > sample_count? sample_count: free_space;

	uint32_t start_index = 0;
	for(;start_index < write_count; start_index += 3){
		if((raw_bytes[2*start_index + 1] >> 6) == 0){
			break;
		}
	}
	for(uint32_t i=start_index; i<write_count; ++i){
		rb->buffer[(head + i) & RingBufferMask] = (uint16_t)raw_bytes[2*i] | ((uint16_t)(raw_bytes[2*i + 1]) << 8);
	}

	__DMB();
	rb->head = head + (write_count - start_index);
	return (write_count - start_index);
}



bool RB_Pop(RingBuffer_t *rb, uint16_t *out_sample){
	uint32_t head = rb->head;
	uint32_t tail = rb->tail;
	__DMB();
	if(head == tail){
		return false;
	}

	*out_sample = rb->buffer[tail & RingBufferMask];
	__DMB();
	rb->tail = tail + 1;
	return true;
}




void RB_Clear(RingBuffer_t *rb){
	uint32_t head = rb->head;
	__DMB();
	rb->tail = head;
}

