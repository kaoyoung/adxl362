/*
 * ringbuffer.c
 *
 *  Created on: 2026年11月24日
 *      Author: kaoyoung
 */
#include "cmsis_compiler.h"
#include "ringbuffer.h"
RB_WriteState RB_WriteBatch(RingBuffer_t *rb, const uint8_t *raw_bytes, uint32_t sample_count){
	RB_WriteState st = {0, 0, 0};
	uint32_t head = rb->head;
	uint32_t tail = rb->tail;
	__DMB();

	uint32_t free_space = RingBufferSize - (head - tail);
	uint32_t write_count = free_space > sample_count? sample_count: free_space;
	uint16_t x_data, y_data, z_data;
	for(uint32_t i=0; i<write_count; i+=3){
		bool isValidTuple = (write_count - i) >= 3;
		for(int j=i; j<i+3 && isValidTuple; ++j){
			switch (j % 3){
				case 0:
					if(((uint8_t)raw_bytes[2*j + 1] >> 6) != 0U)	isValidTuple = false;
					else x_data = (uint16_t)raw_bytes[2*j] | ((uint16_t)(raw_bytes[2*j + 1]) << 8);
					break;
				case 1:
					if(((uint8_t)raw_bytes[2*j + 1] >> 6) != 1U)	isValidTuple = false;
					else y_data = (uint16_t)raw_bytes[2*j] | ((uint16_t)(raw_bytes[2*j + 1]) << 8);
					break;
					break;
				case 2:
					if(((uint8_t)raw_bytes[2*j + 1] >> 6) != 2U)	isValidTuple = false;
					else z_data = (uint16_t)raw_bytes[2*j] | ((uint16_t)(raw_bytes[2*j + 1]) << 8);
					break;
					break;
				default:
					break;
			}
		}
		if(isValidTuple){	
			rb->buffer[(head + st.written) & RingBufferMask] = x_data;
			rb->buffer[(head + st.written + 1U) & RingBufferMask] = y_data;
			rb->buffer[(head + st.written + 2U) & RingBufferMask] = z_data;
			st.written += 3;
		}
		else	st.misaligned += 3;
	}
	st.overflow = sample_count - write_count;

	__DMB();
	rb->head = head + st.written;
	return st;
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

