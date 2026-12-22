// Generic interrupt based serial uart helper code
//
// Copyright (C) 2016-2018  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy, memmove
#include "autoconf.h" // CONFIG_SERIAL_BAUD, CONFIG_MUX_SERIAL
#include "board/io.h" // readb
#include "board/irq.h" // irq_save
#include "board/misc.h" // console_sendf
#include "board/pgm.h" // READP
#include "command.h" // DECL_CONSTANT
#include "mux.h" // mux_input, mux_send, mux_out_header, mux_out_header_len
#include "sched.h" // sched_wake_tasks
#include "serial_irq.h" // serial_enable_tx_irq

#define RX_BUFFER_SIZE 192

// Ring receive (CONFIG_SERIAL_RX_RING): the interrupt appends at rx_head, the
// task consumes at rx_tail, so neither index is rewritten by the other and no
// critical section has to move bytes. A power of two makes the wrap a mask.
//
// What the task hands the parser is one **window** of the ring, linearised: a
// frame - a block plus its header, crc and sync - always fits it, so a frame
// that straddles the ring's end still arrives whole. That copy is bounded by
// the window, not by what has piled up.
// The size is CONFIG_SERIAL_RX_RING_SIZE, defined with its invariants in
// generic/rx_ring.h (one definition for every carrier).
// A **unit**, not a frame: `mux_input` hands one over only when all of it is in
// the window (its PARTIAL rule, mux.c), and the longest is a tunnel block - the
// mux header plus MUX_TUNNEL_FRAME_MAX. A window sized for a bare frame would
// leave every tunnel unit PARTIAL forever: nothing consumed, the ring filling,
// the console stalled with no way back. The assertion below keeps that an
// invariant rather than a comment.
// The window size is rx_ring.h's, shared with the C-level test: a window that
// cannot hold one whole unit stalls the console for good.
#include "generic/rx_ring.h" // RX_WINDOW_MAX, rx_ring_store
_Static_assert(RX_WINDOW_MAX >= MESSAGE_MAX
               , "the receive window must hold a whole block");
#if CONFIG_MUX_SERIAL
_Static_assert(RX_WINDOW_MAX >= MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX
               , "the receive window must hold the longest mux unit");
#endif
#if CONFIG_SERIAL_RX_RING
_Static_assert(RX_RING_SIZE >= RX_WINDOW_MAX
               , "the receive ring must hold one whole window");
#endif

#if CONFIG_SERIAL_RX_RING
static uint8_t rx_ring[RX_RING_SIZE];
static volatile uint16_t rx_head, rx_tail;
static uint8_t rx_window[RX_WINDOW_MAX];
#else
static uint8_t receive_buf[RX_BUFFER_SIZE], receive_pos;
#endif
static uint8_t transmit_buf[96], transmit_pos, transmit_max;

DECL_CONSTANT("SERIAL_BAUD", CONFIG_SERIAL_BAUD);
// What the host may have in flight: the room the console actually has.
#if CONFIG_SERIAL_RX_RING
DECL_CONSTANT("RECEIVE_WINDOW", RX_RING_SIZE);
#else
DECL_CONSTANT("RECEIVE_WINDOW", RX_BUFFER_SIZE);
#endif

// Bench probe, off in a product build: count the two ways this console can lose
// a byte and, once it has lost any, shut the machine down with a fixed string -
// a shutdown reason is the one message a host always prints, and which of the
// two strings appears says where the byte went: the USART's one-byte register
// (the interrupt came too late) or the ring (the task could not keep up).
#if CONSOLE_RX_PROBE
uint32_t console_rx_overruns, console_rx_dropped;
/// Bytes taken out of the register, and interrupts that took at least one: a
/// ratio near 1 says the interrupt keeps up; a high interrupt count next to few
/// bytes says it is spending its time entering and leaving.
uint32_t console_rx_bytes, console_rx_irqs;
static uint8_t console_rx_reported;

void
serial_rx_overrun(void)
{
    console_rx_overruns++;
}

/// `taken` is 1 for each byte read out of the register, 0 once per interrupt
/// that finds work.
void
serial_rx_irq_taken(uint32_t taken)
{
    if (taken)
        console_rx_bytes += taken;
    else
        console_rx_irqs++;
}

static void
console_rx_check(void)
{
    if (console_rx_reported || !(console_rx_overruns + console_rx_dropped))
        return;
    console_rx_reported = 1;
    if (console_rx_overruns)
        shutdown("console rx overrun");
    else
        shutdown("console rx ring full");
}
#else
#define console_rx_check() do { } while (0)
#endif

// Rx interrupt - store read data
void
serial_rx_byte(uint_fast8_t data)
{
    if (data == MESSAGE_SYNC)
        sched_wake_tasks();
#if CONFIG_SERIAL_RX_RING
    uint16_t head = rx_head;
    if ((uint16_t)(head - rx_tail) >= RX_RING_SIZE) {
#if CONSOLE_RX_PROBE
        console_rx_dropped++;
#endif
        // The ring is full - ignore it as crc error will force retransmit
        return;
    }
    rx_ring[head & (RX_RING_SIZE - 1)] = data;
    rx_head = head + 1;
#else
    if (receive_pos >= sizeof(receive_buf)) {
#if CONSOLE_RX_PROBE
        console_rx_dropped++;
#endif
        // Serial overflow - ignore it as crc error will force retransmit
        return;
    }
    receive_buf[receive_pos++] = data;
#endif
}

// Tx interrupt - get next byte to transmit
int
serial_get_tx_byte(uint8_t *pdata)
{
    if (transmit_pos >= transmit_max)
        return -1;
    *pdata = transmit_buf[transmit_pos++];
    return 0;
}

// Remove from the receive buffer the given number of bytes. The ring path
// consumes by moving its tail, so this compaction - and the second whole-buffer
// move per pass it was - does not exist there.
#if !CONFIG_SERIAL_RX_RING
static void
console_pop_input(uint_fast8_t len)
{
    // A caller can ask to drop more than the buffer holds:
    // command_find_block's error path, finding no SYNC left to resynchronise
    // on, reports the whole block it was handed (command.c). Clamp to what has
    // actually arrived, or `rpos - len` below wraps around and the memmove runs
    // off the end of the buffer.
    uint_fast8_t buffered = readb(&receive_pos);
    if (len > buffered)
        len = buffered;
    uint_fast8_t copied = 0;
    for (;;) {
        uint_fast8_t rpos = readb(&receive_pos);
        uint_fast8_t needcopy = rpos - len;
        if (needcopy) {
            memmove(&receive_buf[copied], &receive_buf[copied + len]
                    , needcopy - copied);
            copied = needcopy;
            sched_wake_tasks();
        }
        irqstatus_t flag = irq_save();
        if (rpos != readb(&receive_pos)) {
            // Raced with irq handler - retry
            irq_restore(flag);
            continue;
        }
        receive_pos = needcopy;
        irq_restore(flag);
        break;
    }
}
#endif // !CONFIG_SERIAL_RX_RING

// Process any incoming commands
void
console_task(void)
{
    uint_fast8_t pop_count;
    // command_find_block()/command_dispatch() take a non-const buffer; the ring
    // path passes its linearised window, the linear path the receive buffer.
    uint8_t *buf;
    int_fast8_t ret;
#if CONFIG_SERIAL_RX_RING
    // One window of the ring, linearised. `consumed` is what leaves the ring
    // this pass: the units the mux resolved (and the junk it dropped), then the
    // block the parser took.
    size_t consumed = 0;
    irqstatus_t ring_flag = irq_save();
    uint16_t base = rx_tail, head = rx_head;
    irq_restore(ring_flag);
    size_t avail = (uint16_t)(head - base);
    if (!avail)
        return;
    size_t copied = avail < sizeof(rx_window) ? avail : sizeof(rx_window);
    for (size_t i = 0; i < copied; i++)
        rx_window[i] = rx_ring[(base + i) & (RX_RING_SIZE - 1)];
    buf = rx_window;
    size_t rpos = copied;
#if CONFIG_MUX_SERIAL
    // Resolve the units at the front before the frame parser reads the window,
    // exactly as the linear path does: mux_input answers the admin channel and
    // leaves one of our own frames at the front with its header stripped. It
    // answers 0 when nothing may be parsed yet - a handled unit, a unit still
    // arriving, or an incomplete frame - and has consumed `copied - count`
    // bytes off the front in the first of those cases.
    size_t count = copied;
    if (!mux_input(rx_window, &count)) {
        // A stall here (a unit the window cannot hold) must still be visible to
        // the bench probe; the check is cheap and a no-op in a product build.
        console_rx_check();
        if (copied != count)
            writew((void *)&rx_tail, base + (copied - count));
        return;
    }
    consumed = copied - count;
    rpos = count;
#endif
    console_rx_check();
    ret = command_find_block(buf, rpos, &pop_count);
    if (ret > 0)
        command_dispatch(buf, pop_count);
    if (ret) {
        if (CONFIG_HAVE_BOOTLOADER_REQUEST && ret < 0 && pop_count == 32
            && !memcmp(buf, " \x1c Request Serial Bootloader!! ~", 32))
            bootloader_request();
        consumed += pop_count;
        if (ret > 0)
            command_send_ack();
    }
    // `writew` rather than a plain store: the copy above is ordinary memory
    // work, and the tail must not become visible to the interrupt before it
    // lands (the interrupt would then write over bytes still being copied).
    if (consumed) {
        writew((void *)&rx_tail, base + consumed);
        // One pass consumes one frame, and the only other wake is the next
        // MESSAGE_SYNC. A burst that arrived inside this pass would otherwise
        // drain one frame per periodic wake (100 ms) instead of at once, which
        // the host sees as a stalled window and answers with retransmits. The
        // linear path wakes for the same reason.
        if ((uint16_t)(readw((const void *)&rx_head) - (base + consumed)))
            sched_wake_tasks();
    }
    return;
#else
    uint_fast8_t rpos;
    buf = receive_buf;
#if CONFIG_MUX_SERIAL
    // Resolve the units at the front before the frame parser reads the buffer,
    // exactly as the host library does (host/console.c). mux_input answers the
    // admin channel there - the scan reply, adopting the node id it is handed,
    // the id-collision shutdown - and leaves one of our own frames at the front
    // with its header stripped, which is what the parser then reads. A raw
    // frame (a path with one device on it) is left alone, so the old wire
    // format still works. A unit that has not arrived whole stops the parser
    // here: its leading bytes are not a frame.
    //
    // The receive interrupt appends at receive_pos, so it must not run while
    // mux_input rewrites the buffer; the position is read, and set back to the
    // mux's count, inside that section. The section is one memmove over at most
    // RX_BUFFER_SIZE bytes - the same one console_pop_input holds - and
    // mux_input writes only below the position the interrupt appends at. Should
    // it shut down (an id collision), the shutdown's own longjmp leaves the
    // interrupts disabled, which is what run_shutdown() expects.
    //
    // The parser reads exactly the mux's count, never the position we started
    // from: mux_input consumes the units it resolves (and the junk it drops)
    // off the front, so that count is the length of what may be parsed. The
    // buffer's position is set to the same count, keeping the two in step - the
    // count equals the start position when no unit was resolved at all.
    irqstatus_t flag = irq_save();
    rpos = readb(&receive_pos);
    size_t count = rpos;
    int ready = mux_input(receive_buf, &count);
    receive_pos = count;
    rpos = count;
    irq_restore(flag);
    if (!ready)
        // Nothing the parser may read: the front is a handled unit (already
        // dropped), a unit still arriving whole, or the buffer is empty.
        return;
#else
    rpos = readb(&receive_pos);
#endif
    console_rx_check();
    ret = command_find_block(buf, rpos, &pop_count);
    if (ret > 0)
        command_dispatch(buf, pop_count);
    if (ret) {
        if (CONFIG_HAVE_BOOTLOADER_REQUEST && ret < 0 && pop_count == 32
            && !memcmp(buf, " \x1c Request Serial Bootloader!! ~", 32))
            bootloader_request();
        console_pop_input(pop_count);
        if (ret > 0)
            command_send_ack();
    }
#endif // CONFIG_SERIAL_RX_RING
}
DECL_TASK(console_task);

// Make room at the end of the transmit buffer for a message of
// min_len..max_len bytes and return the offset to write it at, or -1 when not
// even min_len fits. Compacting the already-sent prefix and reporting a full
// buffer are the console's own rules, shared by the responses below and by the
// mux's own units (mux_send): both drain through the one transmit buffer.
static int
transmit_room(uint_fast8_t max_len, uint_fast8_t min_len)
{
    uint_fast8_t tpos = readb(&transmit_pos), tmax = readb(&transmit_max);
    if (tpos >= tmax) {
        tpos = tmax = 0;
        writeb(&transmit_max, 0);
        writeb(&transmit_pos, 0);
    }
    if (tmax + max_len > sizeof(transmit_buf)) {
        if (tmax - tpos + min_len > sizeof(transmit_buf))
            // Not enough space for message
            return -1;
        // Disable TX irq and move buffer
        writeb(&transmit_max, 0);
        tpos = readb(&transmit_pos);
        tmax -= tpos;
        memmove(&transmit_buf[0], &transmit_buf[tpos], tmax);
        writeb(&transmit_pos, 0);
        writeb(&transmit_max, tmax);
        serial_enable_tx_irq();
    }
    return tmax;
}

// Encode and transmit a "response" message
void
console_sendf(const struct command_encoder *ce, va_list args)
{
#if CONFIG_MUX_SERIAL
    // In mux mode our own frames go out as units, the reply header naming
    // us the way the incoming unit named us. The header's check bits cover
    // the frame's first byte, so only the room it takes is known up front
    // (mux_out_header_len answers 0 while this device has no node id, which
    // keeps the old wire format: bare frames, the kind a path with one
    // device on it carries) and the header itself is written below, once the
    // frame is there.
    uint_fast8_t offset = mux_out_header_len();
#else
    uint_fast8_t offset = 0;
#endif

    // Verify space for message
    int tmax = transmit_room(READP(ce->max_size) + offset
                             , READP(ce->min_size) + offset);
    if (tmax < 0)
        return;

    // Generate message, behind the header our own frames go out with
    uint_fast8_t msglen = command_encode_and_frame(
        &transmit_buf[tmax + offset], sizeof(transmit_buf) - tmax - offset
        , ce, args);
    if (!msglen)
        return;
#if CONFIG_MUX_SERIAL
    // The header goes in now that the last input to its check bits - the
    // frame's first byte - is there. A node id assigned in between would make
    // the room this frame left wrong, so such a frame is dropped rather than
    // sent under a header that does not fit it (a command is resent when it
    // goes unanswered).
    if (mux_out_header(&transmit_buf[tmax], transmit_buf[tmax + offset])
        != offset)
        return;
#endif

    // Start message transmit
    writeb(&transmit_max, tmax + offset + msglen);
    serial_enable_tx_irq();
}

#if CONFIG_MUX_SERIAL
// Bytes the mux sends upward: its answers on the admin channel and the units a
// bridge forwards, whole units already (mux.h mux_send). They share the one
// transmit buffer the responses drain, and are queued whole so that units never
// interleave on the wire.
void
mux_send(const uint8_t *bytes, uint_fast8_t len)
{
    int tmax = transmit_room(len, len);
    if (tmax < 0)
        return;
    memcpy(&transmit_buf[tmax], bytes, len);
    writeb(&transmit_max, tmax + len);
    serial_enable_tx_irq();
}
#endif // CONFIG_MUX_SERIAL
