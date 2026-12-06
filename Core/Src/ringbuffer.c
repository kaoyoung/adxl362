#include "cmsis_compiler.h"
#include "ringbuffer.h"
RB_WriteState RB_WriteBatch(RingBuffer_t *rb, const uint8_t *raw_bytes, uint32_t sample_count){
	RB_WriteState st = {0, 0, 0};
	uint32_t head = rb->head;
	uint32_t tail = rb->tail;
	__DMB();

	uint32_t free_space = RingBufferSize - (head - tail);
	for(uint32_t i=0; i<sample_count;){
		// find x axis
		uint32_t start = i;
		while(start < sample_count && ((raw_bytes[2*start + 1] >> 6) != 0U)){
			++start;
		}
		st.misaligned += start - i;                       

		// can't make a tuple
		if(start + 3 > sample_count){                     
			st.misaligned += sample_count - start;
			break;
		}

		if(((raw_bytes[2*(start+1) + 1] >> 6) == 1U) && ((raw_bytes[2*(start+2) + 1] >> 6) == 2U)){
			if(free_space >= 3U){                         
				for(uint32_t k = 0; k < 3U; ++k){
					uint32_t j = start + k;
					rb->buffer[(head + st.written + k) & RingBufferMask] = (uint16_t)raw_bytes[2*j] | ((uint16_t)raw_bytes[2*j + 1] << 8);
				}
				st.written += 3U;
				free_space -= 3U;
			}
			else{
				st.overflow += 3U;
			}
			i = start + 3;                                
		}
		else{
			st.misaligned += 1U;                          
			i = start + 1;                               
		}
	}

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
