#ifndef RING_BUFFER_H
#define RING_BUFFER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Must be a power of 2 for lock-free mask wrapping. */
#define RX_RING_BUFFER_SIZE 64U
#define RX_RING_BUFFER_MASK (RX_RING_BUFFER_SIZE - 1U)

typedef struct
{
    uint8_t buf[RX_RING_BUFFER_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t overflow_count;
} RingBuffer_t;

void RingBuffer_Init(RingBuffer_t *rb);
bool RingBuffer_Push(RingBuffer_t *rb, uint8_t byte);
bool RingBuffer_Pop(RingBuffer_t *rb, uint8_t *byte_out);
uint16_t RingBuffer_Count(const RingBuffer_t *rb);
uint32_t RingBuffer_OverflowCount(const RingBuffer_t *rb);

#ifdef __cplusplus
}
#endif

#endif /* RING_BUFFER_H */
