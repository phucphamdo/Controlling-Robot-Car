#include "ring_buffer.h"

#include <stddef.h>

void RingBuffer_Init(RingBuffer_t *rb)
{
    if (rb == NULL)
    {
        return;
    }

    rb->head = 0U;
    rb->tail = 0U;
    rb->overflow_count = 0U;
}

bool RingBuffer_Push(RingBuffer_t *rb, uint8_t byte)
{
    if (rb == NULL)
    {
        return false;
    }

    uint16_t head = rb->head;
    uint16_t next = (uint16_t)((head + 1U) & RX_RING_BUFFER_MASK);

    if (next == rb->tail)
    {
        rb->overflow_count++;
        return false;
    }

    rb->buf[head] = byte;
    rb->head = next;
    return true;
}

bool RingBuffer_Pop(RingBuffer_t *rb, uint8_t *byte_out)
{
    if (rb == NULL || byte_out == NULL)
    {
        return false;
    }

    uint16_t tail = rb->tail;
    if (tail == rb->head)
    {
        return false;
    }

    *byte_out = rb->buf[tail];
    rb->tail = (uint16_t)((tail + 1U) & RX_RING_BUFFER_MASK);
    return true;
}

uint16_t RingBuffer_Count(const RingBuffer_t *rb)
{
    if (rb == NULL)
    {
        return 0U;
    }

    return (uint16_t)((rb->head - rb->tail) & RX_RING_BUFFER_MASK);
}

uint32_t RingBuffer_OverflowCount(const RingBuffer_t *rb)
{
    if (rb == NULL)
    {
        return 0U;
    }

    return rb->overflow_count;
}
