/*
 * Software-in-the-Loop (SIL) Verification Suite for RX UART Protocol Parser & Fuzz Recovery
 * =========================================================================================
 * Directly links and tests production STM32 Receiver C module:
 *   - Rx_car/Core/Src/protocol.c (ProtocolRx_Init, ProtocolRx_PushByte)
 *
 * Verifies:
 *   1. Streaming byte-by-byte decoding of formatted "F:<int> T:<int>\n" & "\r\n" frames
 *   2. All 11 immediate single-byte Bluetooth RC commands ('F','B','L','R','G','I','H','J','S','D','0')
 *   3. 'F' disambiguation (standalone Forward command vs prefix of "F:..." framed packet)
 *   4. Buffer overflow fuzz resilience (128 garbage bytes followed by a valid telemetry frame)
 */

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "protocol.h"
#include "ring_buffer.h"

static bool feed_string(ProtocolRx_t *rx, const char *s, int16_t *f, int16_t *t)
{
    bool got_packet = false;
    for (size_t i = 0; s[i] != '\0'; ++i) {
        if (ProtocolRx_PushByte(rx, (uint8_t)s[i], f, t)) {
            got_packet = true;
        }
    }
    return got_packet;
}

static void test_formatted_telemetry_packets(void)
{
    ProtocolRx_t rx;
    ProtocolRx_Init(&rx);

    int16_t f = 999, t = 999;

    /* 1. Null pointer guards */
    assert(!ProtocolRx_PushByte(NULL, 'F', &f, &t));
    assert(!ProtocolRx_PushByte(&rx, 'F', NULL, &t));
    assert(!ProtocolRx_PushByte(&rx, 'F', &f, NULL));

    /* 2. CRLF-terminated positive/negative frame */
    assert(feed_string(&rx, "F:80 T:-20\r\n", &f, &t));
    assert(f == 80 && t == -20);

    /* 3. LF-terminated reverse/turn frame */
    assert(feed_string(&rx, "F:-65 T:45\n", &f, &t));
    assert(f == -65 && t == 45);

    /* 4. Zero stop frame */
    assert(feed_string(&rx, "F:0 T:0\n", &f, &t));
    assert(f == 0 && t == 0);

    printf("[OK] RX Formatted Packets: CRLF/LF streaming 'F:80 T:-20', 'F:-65 T:45', 'F:0 T:0' passed\n");
}

static void test_single_byte_rc_commands(void)
{
    ProtocolRx_t rx;
    ProtocolRx_Init(&rx);
    int16_t f = 0, t = 0;

    struct { char cmd; int16_t exp_f; int16_t exp_t; } cases[] = {
        { 'B', -80,   0 },
        { 'L',   0, -80 },
        { 'R',   0,  80 },
        { 'G',  80, -48 },
        { 'I',  80,  48 },
        { 'H', -80, -48 },
        { 'J', -80,  48 },
        { 'S',   0,   0 },
        { 'D',   0,   0 },
        { '0',   0,   0 },
    };

    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); ++i) {
        assert(ProtocolRx_PushByte(&rx, (uint8_t)cases[i].cmd, &f, &t));
        assert(f == cases[i].exp_f && t == cases[i].exp_t);
    }

    /* Disambiguation: standalone 'F' followed by '\n' */
    assert(!ProtocolRx_PushByte(&rx, 'F', &f, &t));
    assert(ProtocolRx_PushByte(&rx, '\n', &f, &t));
    assert(f == 80 && t == 0);

    /* Disambiguation: standalone 'F' followed by 'S' emits Forward (+80, 0) */
    assert(!ProtocolRx_PushByte(&rx, 'F', &f, &t));
    assert(ProtocolRx_PushByte(&rx, 'S', &f, &t));
    assert(f == 80 && t == 0);

    /* Disambiguation: 'F' followed by ':' continues framed packet */
    ProtocolRx_Init(&rx);
    assert(feed_string(&rx, "F:42 T:17\n", &f, &t));
    assert(f == 42 && t == 17);

    printf("[OK] RX Single-Byte Commands: all 11 RC commands + 'F' prefix disambiguation passed\n");
}

static void test_overflow_fuzz_recovery(void)
{
    ProtocolRx_t rx;
    ProtocolRx_Init(&rx);
    int16_t f = -1, t = -1;

    /* Feed 128 garbage bytes with no newline delimiter */
    for (int i = 0; i < 128; ++i) {
        (void)ProtocolRx_PushByte(&rx, (uint8_t)'X', &f, &t);
    }
    /* Flush partial buffer with newline (invalid packet must be rejected) */
    assert(!ProtocolRx_PushByte(&rx, '\n', &f, &t));

    /* Next valid packet must decode cleanly without state corruption */
    assert(feed_string(&rx, "F:40 T:-10\n", &f, &t));
    assert(f == 40 && t == -10);

    printf("[OK] RX Fuzz Recovery: survived 128-byte overflow stream & decoded 'F:40 T:-10'\n");
}

static void test_ring_buffer_and_burst_stream(void)
{
    RingBuffer_t rb;
    RingBuffer_Init(&rb);
    uint8_t byte = 0U;

    /* Empty pop & NULL guards */
    assert(!RingBuffer_Pop(&rb, &byte));
    assert(RingBuffer_Count(&rb) == 0U);
    assert(RingBuffer_OverflowCount(&rb) == 0U);
    assert(!RingBuffer_Push(NULL, 0xAAU));
    assert(!RingBuffer_Pop(NULL, &byte));
    assert(!RingBuffer_Pop(&rb, NULL));

    /* Fill to exact capacity (RX_RING_BUFFER_SIZE - 1) and verify overflow accounting */
    for (uint16_t i = 0; i < RX_RING_BUFFER_SIZE - 1U; ++i) {
        assert(RingBuffer_Push(&rb, (uint8_t)i));
    }
    assert(RingBuffer_Count(&rb) == RX_RING_BUFFER_SIZE - 1U);
    assert(!RingBuffer_Push(&rb, 0xFFU));
    assert(RingBuffer_OverflowCount(&rb) == 1U);

    /* Drain half & wrap around across boundary */
    for (uint16_t i = 0; i < 32U; ++i) {
        assert(RingBuffer_Pop(&rb, &byte));
        assert(byte == (uint8_t)i);
    }
    const char *burst = "F:55 T:-25\r\n";
    for (size_t i = 0; burst[i] != '\0'; ++i) {
        assert(RingBuffer_Push(&rb, (uint8_t)burst[i]));
    }
    for (uint16_t i = 32U; i < RX_RING_BUFFER_SIZE - 1U; ++i) {
        assert(RingBuffer_Pop(&rb, &byte));
        assert(byte == (uint8_t)i);
    }

    /* Stream burst packet from SPSC ring buffer into ProtocolRx parser */
    ProtocolRx_t rx;
    ProtocolRx_Init(&rx);
    int16_t f = 0, t = 0;
    bool decoded = false;
    while (RingBuffer_Pop(&rb, &byte)) {
        if (ProtocolRx_PushByte(&rx, byte, &f, &t)) {
            decoded = true;
        }
    }
    assert(decoded && f == 55 && t == -25);
    assert(RingBuffer_Count(&rb) == 0U);

    printf("[OK] RX RingBuffer: wrap-around, overflow=1 accounting & burst decode 'F:55 T:-25' passed\n");
}

int main(void)
{
    printf("=== Running Controlling-Robot-Car RX Protocol, RingBuffer & Fuzz SIL Suite ===\n");
    test_formatted_telemetry_packets();
    test_single_byte_rc_commands();
    test_overflow_fuzz_recovery();
    test_ring_buffer_and_burst_stream();
    printf("PASS: All RX UART protocol parser, SPSC ring buffer & robustness tests succeeded.\n");
    return 0;
}
