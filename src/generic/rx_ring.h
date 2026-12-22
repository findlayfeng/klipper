#ifndef __GENERIC_RX_RING_H
#define __GENERIC_RX_RING_H

// Copy a run of bytes into a power-of-two ring, wrapping at most once.
//
// The ring receive paths (generic/serial_irq.c, generic/usb_cdc.c,
// generic/canserial.c) all need this, and one of them got it wrong in a way no
// compiler and no build could catch: a hand-rolled
//
//     memcpy(&ring[pos], src, run);
//     memcpy(ring, &src[run], ret - run);
//
// underflows when the producer hands over **fewer** bytes than the distance to
// the wrap (`ret < run`) - a short USB packet at the end of a transfer is legal,
// `ret - run` wraps to about SIZE_MAX, and the write takes the board down. The
// form below cannot express that: `first` is clamped to `len`, so nothing is
// ever copied twice and nothing is copied past `len`.
//
// `size` must be a power of two and `pos < size`; `len` may be anything up to
// `size` (more than that would overwrite the tail the consumer still owns - the
// callers check the free room before calling, and the C-level test in
// test/c/ring_window_test.c pins both halves of that contract).

#include <string.h> // memcpy

// How much of the ring is linearised for the parser at a time: one **unit**, not
// one frame. `mux_input` hands a unit over only when all of it is in the buffer
// (its PARTIAL rule), and the longest unit is a tunnel block - the header plus
// MUX_TUNNEL_FRAME_MAX. A window sized for a bare frame leaves every tunnel unit
// of 17 words or more PARTIAL forever: nothing consumed, the ring filling, the
// console stalled with no way back. Every carrier uses this number, and
// test/c/ring_window_test.c pins both it and the failure a smaller one causes.
#if CONFIG_MUX_SERIAL || CONFIG_MUX_CAN
#define RX_WINDOW_MAX (MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX)
#else
#define RX_WINDOW_MAX (MESSAGE_MAX + 8)
#endif

// The ring's size, one definition for every carrier (CONFIG_SERIAL_RX_RING_SIZE,
// src/Kconfig): the wrap is a mask, so it is a power of two, and it must hold one
// whole receive window or the console can never make progress.
#if CONFIG_SERIAL_RX_RING || defined(__DOXYGEN__)
#define RX_RING_SIZE CONFIG_SERIAL_RX_RING_SIZE
_Static_assert((RX_RING_SIZE & (RX_RING_SIZE - 1)) == 0
               , "the receive ring size must be a power of two");
// The window must fit too (`RX_RING_SIZE >= RX_WINDOW_MAX`); that one is
// asserted by each carrier, where mux.h is already in scope for the window's
// own definition.
#endif

static inline void
rx_ring_store(uint8_t *ring, size_t size, size_t pos, const uint8_t *src
              , size_t len)
{
    size_t first = size - pos;
    if (first > len)
        first = len;
    memcpy(&ring[pos], src, first);
    if (len > first)
        memcpy(ring, &src[first], len - first);
}

#endif // rx_ring.h
