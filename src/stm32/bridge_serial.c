// STM32 bridge port backend: hardware USARTs handed to the bridge
//
// A bridge build has one console - here USB CDC, or the console USART - and
// downstream ports beside it; this file is the arch's USART backend for them:
// the USARTs a board wires to the devices the host reaches through the bridge.
// The arch's seam itself (port.h) is the dispatcher's,
// bridge_port.c, which is where a slot is resolved to a backend; this file is
// what that dispatcher calls for the USART slots: bridge_serial_open() brings a
// port's USART up at the rate the host asks for in config_uart,
// bridge_serial_port_ops() gives the router the hook that writes a whole blob to
// it, and bridge_serial_set_port() records the router's port index so bytes read
// back can be fed to bridge_port_input() under that port.
//
// Which USARTs a build offers is a build-time fact: CONFIG_STM32_BRIDGE_SERIAL
// comes with the mux (CONFIG_MUX_SERIAL) and turns the backend on; each of the
// chip's USARTs it can carry
// (CONFIG_STM32_BRIDGE_SERIAL_USART1/2/3/6, _UART4/_UART5) adds one port with a
// fixed pair of pins (the table below). They are all on by default - a bridge
// build offers every port the chip has, the console's own excluded - so which of
// them carry a device is the host's to decide (config_uart, one slot each). A
// port's slot - the number the host names it by, and the order the host lists
// the ports in - is its USART's place among these, counted by USART number:
// USART1, then USART2, USART3, UART4, UART5, USART6. The table below is written
// in that order, so a port's slot is its index in it, and these are the slots
// the dispatcher (bridge_port.c) hands out first: 0..bridge_serial_slot_count()-1,
// ahead of any other backend's. The table is also what the host reads as
// BRIDGE_UART_PORTS (below), so there is one list and not two. A USART left out
// of the build simply is not there: no slot, no buffer, no interrupt, and the
// host cannot open it.
//
// A port is never the console's USART, and the console is never a port's: one
// USART has one register block and one interrupt vector, so it cannot carry
// both at the same time. Each USART's Kconfig option excludes the console's
// choices for that USART.
//
// The rate is the port's own baud, and it is not a build-time fact: config_uart
// carries it, so the BRR is computed here while the host is configuring the
// object - never CONFIG_SERIAL_BAUD, which belongs to the console's fixed
// carrier. (A CAN port takes the same seam, but its 'rate' is the bus bitrate -
// generic/bridge_can.c.)
//
// Receive is push, the way it is on every arch: the interrupt appends to a ring
// and a task drains it into bridge_port_input() (the router has no poll hook,
// and the host library's poll lives on irq_wait(), which is the host's alone).
// Transmit needs no task - a queued blob is drained by the port's own TX
// interrupt. Every open port has its own ring, its own queue and its own
// interrupt, so ports never share bytes or block each other, and one task
// drains all of them.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stddef.h> // NULL
#include <string.h> // memcpy, memmove
#include "autoconf.h" // CONFIG_BRIDGE_PORT_SERIAL, CONFIG_STM32_BRIDGE_SERIAL_USART1
#include "board/armcm_boot.h" // armcm_enable_irq
#include "board/irq.h" // irq_save, irq_restore
#include "bridge.h" // bridge_port_input, struct bridge_port_ops
#include "command.h" // DECL_CONSTANT_STR, MESSAGE_MAX
#include "compiler.h" // ARRAY_SIZE, DIV_ROUND_CLOSEST
#include "internal.h" // enable_pclock, get_pclock_frequency, gpio_peripheral, GPIO
#include "mux.h" // MUX_HEADER_BYTES, MUX_TUNNEL_FRAME_MAX
#include "sched.h" // DECL_TASK, sched_wake_tasks, sched_add_timer
#include "generic/misc.h" // timer_read_time, timer_from_us
#include "bridge_port.h" // bridge_serial_open, bridge_serial_slot_count

// 8N1, receiver and transmitter on, receive interrupt on. The transmit
// interrupt is not here: it is turned on only while a blob is queued.
#define CR1_FLAGS (USART_CR1_UE | USART_CR1_RE | USART_CR1_TE   \
                   | USART_CR1_RXNEIE)

// The pins of every port below are their USART's alternate function, and that
// number is a property of the port: USART1/2/3 are mode 7, while UART4, UART5
// and USART6 are mode 8 on the F2/F4/F7. The F1 has no alternate function
// numbers at all - the number a pin's mode carries is the remap code
// gpio_peripheral reads there (internal.h's GPIO_FUNCTION,
// stm32/stm32f1.c:gpio_peripheral), and 7 is the value that leaves USART1/2/3
// and UART4/UART5 where they are - which is why UART4/UART5 keep mode 7 on that
// family and no port there is mode 8.
#if CONFIG_MACH_STM32F1
#define BRIDGE_SERIAL_AF_UART45 7
#else
#define BRIDGE_SERIAL_AF_UART45 8
#endif

// The receive and transmit buffers hold the largest things that can be in
// flight back to back - a whole katapult block (MUX_TUNNEL_FRAME_MAX, 128 bytes,
// the bootloader stream of a degraded port's flashing session) plus a klipper
// unit (MUX_HEADER_BYTES + MESSAGE_MAX, 66 bytes) - with room for a burst. A power
// of two, so the receive ring's indices can be masked into the buffer.
#define BUF_SIZE 1024
// How many unit boundaries can be waiting in front of the wire, and how long the
// interrupt rests between two units. The gap has to be long enough for the
// device's own receive task to run and drain what it has (its ring is a few
// hundred bytes at most, so one unit never fills it), and short enough not to
// cost throughput: one unit is <= 67 bytes, 67 bytes at 500 kbaud is 1.3 ms, so
// a gap of this order is a few percent.
#define BRIDGE_TX_ENDS 16
// The pause between units is **off** while the throughput question is open: it
// was tuned as an empirical 300 us, and keeping it on while measuring hides
// whether the downstream device's service cost is the limit at all (the bench
// comparison is one build without it). The pacing code below stays - setting
// this back to 300 restores it byte for byte.
#define BRIDGE_UNIT_GAP_US 0

// How many bytes the task takes out of a ring per pass. It is a bound on two
// things at once: the scratch buffer a pass copies into (below), and how long
// that copy holds interrupts off. The copy is all that runs masked - the router
// is handed the copy with interrupts back on - so this is the only place the
// port's own receive interrupt waits for the task.
#define DRAIN_CHUNK 64

// What a port is at build time: the USART it comes out on, the call that arms
// that USART's vector, the pins it is wired to, and the port's run-time state.
// Constant, so it costs flash and no RAM.
struct bridge_serial_hw {
    struct bridge_serial_port *state;
    USART_TypeDef *regs;      // the register block, which is also the clock's
                              // key (enable_pclock, get_pclock_frequency)
    void (*enable_irq)(void); // arms this port's vector. The name and number of
                              // an interrupt are compile-time requests
                              // (armcm_enable_irq), so each port brings its own
                              // call rather than a number this code could pass in
    uint8_t rx_pin, tx_pin;   // the pins this port's USART comes out on, RX
                              // first
    uint8_t af;               // the alternate function number those pins take,
                              // which differs by USART and by family
                              // (BRIDGE_SERIAL_AF_UART45 above)
};

// What a port is at run time: everything that belongs to it alone, so nothing
// but its own interrupt writes it. A USART compiled in as a port gets one static
// instance of this, all zero - hence in .bss rather than in the binary the way a
// struct with a pointer in its initialiser would be.
struct bridge_serial_port {
    // The receive ring: the interrupt appends at rx_head, the task consumes up
    // to rx_tail, and the ring is full exactly when the two would meet, so it
    // holds BUF_SIZE-1 bytes - still more than the largest pair above. 1024 and
    // not 256: a device's answer to identify is a burst of 64-byte blocks sent
    // back to back with no gap, and at 500 kbaud a 1 KiB burst is 20 ms of
    // continuous bytes - a 256-byte ring left the task only 5 ms to come round
    // before the overflow started dropping bytes out of the middle of it (the
    // 250k link gave it 10 ms and kept working, which is why the smaller ring
    // only failed at the higher rate).
    uint8_t rx_buf[BUF_SIZE];
    volatile uint16_t rx_head, rx_tail;
    // The bytes the ring had no room for: each one dropped above makes a frame
    // the router cannot reassemble on its own side, which is a lost burst rather
    // than a report, so the count is the only trace there is on a micro-
    // controller (no stderr, and no host-visible channel in this backend). Kept
    // as a diagnostic beside the ring it belongs to.
    uint32_t rx_dropped;
    // And the bytes the USART had no room for: its receive register is one byte
    // deep and the next byte to arrive over it is lost (SR's ORE, which the
    // interrupt clears and counts here). Beside rx_dropped it splits a lost byte
    // off the wire from a lost byte inside the firmware - the two readings of a
    // frame that came up short - and like that one it is a diagnostic the
    // firmware keeps and this backend has no channel to report.
    uint32_t rx_overruns;
    // What a pass of the task takes out of the ring (DRAIN_CHUNK bytes), so the
    // bytes are off the ring before the router scans them - a static buffer and
    // not the task's stack: the stack is 512 bytes for everything, and the
    // router's own scan already brings its buffers into the task's frame.
    uint8_t rx_burst[DRAIN_CHUNK];

    // The queued output: the router hands each unit over as one blob and this
    // holds it until the USART can take it, so a later blob never cuts in front
    // of a queued one. This is a ring: the task appends at tx_head (wrapping),
    // the interrupt sends from tx_tail. A ring and not "append at the end, then
    // move the unsent bytes to the front": that move ran inside an
    // interrupts-off section and grew with the buffer, so at 1 KiB it held the
    // port's receive interrupt off for tens of microseconds - longer than a
    // byte takes at 500 kbaud, which overran the USART's one-byte register
    // ("bridge port rx overrun"). Appending now copies at most one unit.
    uint8_t tx_buf[BUF_SIZE];
    volatile uint16_t tx_head, tx_tail;

    // Pacing: the wire may carry several units back to back, but the device
    // behind it may have a small receive ring (upstream klipper's console ring
    // is 192 bytes), so a burst of whole blocks overruns it and the blocks that
    // vanish look like a dead device. These are the offsets in tx_buf at which
    // a unit ends: the interrupt stops after one unit and waits BRIDGE_UNIT_GAP_US
    // before starting the next, which keeps the device's ring to one unit at a
    // time instead of a burst of them.
    uint16_t tx_ends[BRIDGE_TX_ENDS];
    volatile uint8_t tx_end_head, tx_end_tail;
    // When the pause after the last unit ends (0: no pause). The interrupt only
    // records this deadline - adding a timer manipulates the scheduler's list
    // and must not run in an interrupt - and wakes the task, which arms the
    // timer below.
    volatile uint32_t tx_gap_at;
    uint8_t tx_gap_armed;
    struct timer tx_gap;

    // Bench diagnostic (BRIDGE_RX_LOST_REPORT): set by the interrupt when this
    // port starts losing bytes, so the task can say so on the console with the
    // counts. The interrupt cannot send - command_sendf is not safe there - and
    // a report is the only thing a micro-controller can offer.
    uint8_t lost_report;

    // The port object that opened the port (NULL until bridge_serial_open), and
    // the router's index for it, recorded one past itself so that an untouched
    // port means "no index yet" - 0 is a real slot (the same encoding
    // bridge.c's bridge_id_port uses). The index is what received bytes are fed
    // under.
    struct port_s *owner;
    int port;
};

// Whether this build carries any USART at all - a preprocessor-level copy of
// "the table below is not empty". #if runs before the compiler could read the
// table's size, so the same six options are listed again here, and the two lists
// have to keep naming the same USARTs.
#if CONFIG_STM32_BRIDGE_SERIAL_USART1 || CONFIG_STM32_BRIDGE_SERIAL_USART2 \
    || CONFIG_STM32_BRIDGE_SERIAL_USART3 || CONFIG_STM32_BRIDGE_SERIAL_UART4 \
    || CONFIG_STM32_BRIDGE_SERIAL_UART5 || CONFIG_STM32_BRIDGE_SERIAL_USART6
#define BRIDGE_SERIAL_ANY_PORT 1
#else
#define BRIDGE_SERIAL_ANY_PORT 0
#endif

// No port, no interrupt: a build that turns the backend on and leaves every
// USART out has no vector to serve and nothing to hand on.
#if BRIDGE_SERIAL_ANY_PORT
static void bridge_serial_irq(const struct bridge_serial_hw *hw);
#endif

// One USART this build offers, as a port: its state, the call that arms its
// vector, the handler that vector calls, and its entry in the table below. 'id'
// names the state (bridge_serial_usart1); 'usart' is the register block the way
// the CMSIS header spells it (USART1, UART4), so its vector is <usart>_IRQn and
// its handler <usart>_IRQHandler; 'rx'/'tx' are its pins, RX first; 'af' is the
// alternate function number those pins take ('afnum' rather than 'af': a macro
// parameter's name is substituted everywhere it appears, so it must differ from
// the field it initialises).
//
// No RESERVE_PINS_* constant: the pins of a candidate are not the pins of a port
// in use - the host picks which candidates it opens, and checks the wire of the
// ones it does - so reserving every candidate's pins would cut PA3/PA2, PB11/
// PB10 and the rest out of the board's general-purpose pins for nothing. The
// console's own pins (RESERVE_PINS_serial*) are still reserved.
#define DECL_BRIDGE_SERIAL_UART(id, usart, rx, tx, afnum)                 \
    static struct bridge_serial_port bridge_serial_##id;                  \
    static void bridge_serial_##id##_enable_irq(void)                     \
    {                                                                     \
        armcm_enable_irq(usart##_IRQHandler, usart##_IRQn, 0);            \
    }                                                                     \
    static const struct bridge_serial_hw bridge_serial_##id##_hw = {      \
        .state = &bridge_serial_##id,                                     \
        .regs = usart,                                                    \
        .enable_irq = bridge_serial_##id##_enable_irq,                    \
        .rx_pin = rx,                                                     \
        .tx_pin = tx,                                                     \
        .af = afnum,                                                      \
    };                                                                    \
    void usart##_IRQHandler(void)                                         \
    {                                                                     \
        bridge_serial_irq(&bridge_serial_##id##_hw);                      \
    }

// The USARTs this build offers, in the order the slots number them: the first
// one below is slot 0, the next slot 1, and so on - USART1, USART2, USART3,
// UART4, UART5, USART6. Each port writes its entry in the reported table
// (BRIDGE_SERIAL_DESC_*, read together below) right beside the port it
// describes, so the pins the host reads and the pins the USART is opened on are
// one line. A port the build does not carry writes nothing at all: no
// declaration, no table entry, and no word in BRIDGE_UART_PORTS - its name is
// defined empty.
#if CONFIG_STM32_BRIDGE_SERIAL_USART1
DECL_BRIDGE_SERIAL_UART(usart1, USART1, GPIO('A', 10), GPIO('A', 9), 7)
#define BRIDGE_SERIAL_DESC_USART1 "USART1:PA10/PA9;"
#else
#define BRIDGE_SERIAL_DESC_USART1 ""
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART2
DECL_BRIDGE_SERIAL_UART(usart2, USART2, GPIO('A', 3), GPIO('A', 2), 7)
#define BRIDGE_SERIAL_DESC_USART2 "USART2:PA3/PA2;"
#else
#define BRIDGE_SERIAL_DESC_USART2 ""
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART3
DECL_BRIDGE_SERIAL_UART(usart3, USART3, GPIO('B', 11), GPIO('B', 10), 7)
#define BRIDGE_SERIAL_DESC_USART3 "USART3:PB11/PB10;"
#else
#define BRIDGE_SERIAL_DESC_USART3 ""
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_UART4
DECL_BRIDGE_SERIAL_UART(uart4, UART4, GPIO('C', 11), GPIO('C', 10),
                        BRIDGE_SERIAL_AF_UART45)
#define BRIDGE_SERIAL_DESC_UART4 "UART4:PC11/PC10;"
#else
#define BRIDGE_SERIAL_DESC_UART4 ""
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_UART5
DECL_BRIDGE_SERIAL_UART(uart5, UART5, GPIO('D', 2), GPIO('C', 12),
                        BRIDGE_SERIAL_AF_UART45)
#define BRIDGE_SERIAL_DESC_UART5 "UART5:PD2/PC12;"
#else
#define BRIDGE_SERIAL_DESC_UART5 ""
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART6
DECL_BRIDGE_SERIAL_UART(usart6, USART6, GPIO('C', 7), GPIO('C', 6), 8)
#define BRIDGE_SERIAL_DESC_USART6 "USART6:PC7/PC6;"
#else
#define BRIDGE_SERIAL_DESC_USART6 ""
#endif

// The ports in slot order. This list is what numbers the slots: a port's slot is
// its index here, and the list's size is the count below - so the order it is
// written in is the contract, not an accident of the declarations above. It
// names the same USARTs, in the same order, as the blocks above and the guard
// before them; a build that carries none of them has an empty table: it offers
// no slot, and says so.
static const struct bridge_serial_hw *const bridge_serial_hw[] = {
#if CONFIG_STM32_BRIDGE_SERIAL_USART1
    &bridge_serial_usart1_hw,
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART2
    &bridge_serial_usart2_hw,
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART3
    &bridge_serial_usart3_hw,
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_UART4
    &bridge_serial_uart4_hw,
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_UART5
    &bridge_serial_uart5_hw,
#endif
#if CONFIG_STM32_BRIDGE_SERIAL_USART6
    &bridge_serial_usart6_hw,
#endif
};

// The port table the host reads, in the table's order - so a port's place in it
// is the slot config_uart names. Each entry is written beside its port above;
// each carries its own ';' separator, so the value ends in one when the last
// USART this build carries is USART6, which leaves an empty last segment for a
// reader that splits on ';'. Entries are 'NAME:RX/TX' with no spaces and no
// newline (the dictionary is a set of lines). A build that carries no USART has
// no table to report - an empty value is not a value the dictionary can hold -
// so it reports none, and the host counts its ports from BRIDGE_UART_COUNT.
#if BRIDGE_SERIAL_ANY_PORT
DECL_CONSTANT_STR("BRIDGE_UART_PORTS",
                  BRIDGE_SERIAL_DESC_USART1 BRIDGE_SERIAL_DESC_USART2
                  BRIDGE_SERIAL_DESC_USART3 BRIDGE_SERIAL_DESC_UART4
                  BRIDGE_SERIAL_DESC_UART5 BRIDGE_SERIAL_DESC_USART6);
#endif

// How many UART slots this board can give the bridge: one per USART compiled in,
// because each is a USART wired to a port and bridge_serial_open() refuses every
// slot but those. The count is the backend's fact - the same table it enforces -
// and it is what the dispatcher (bridge_port.c) counts the first slots with.
int
bridge_serial_slot_count(void)
{
    return ARRAY_SIZE(bridge_serial_hw);
}

// Bench diagnostic, off in a product build: the number of lost bytes at which a
// port reports its counts (0 disables the report entirely).
#ifndef BRIDGE_RX_LOST_REPORT
#define BRIDGE_RX_LOST_REPORT 0
#endif

// Bench probe, off in a product build: a port that loses bytes shuts the machine
// down with a fixed string, because a shutdown reason is the one message the
// host always prints. Two strings, so the reading says *where* the byte went:
// the USART's one-byte register (a latency problem on this end) or the ring
// (the task could not keep up).
#ifndef BRIDGE_RX_SHUTDOWN_PROBE
#define BRIDGE_RX_SHUTDOWN_PROBE 0
#endif

static void
bridge_serial_reported(struct bridge_serial_port *port)
{
#if BRIDGE_RX_LOST_REPORT
    if (port->lost_report)
        return;
    if (port->rx_overruns + port->rx_dropped < BRIDGE_RX_LOST_REPORT)
        return;
    port->lost_report = 1;
    sched_wake_tasks();
#else
    (void)port;
#endif
}

// Receive side of a port's interrupt: append the byte to that port's ring.
#if BRIDGE_SERIAL_ANY_PORT
static void
bridge_serial_rx_byte(const struct bridge_serial_hw *hw, uint8_t data)
{
    struct bridge_serial_port *port = hw->state;
    uint16_t next = (port->rx_head + 1) & (BUF_SIZE - 1);
    if (next == port->rx_tail) {
        // Full: drop the newest byte rather than an older one, so what is
        // already queued stays a contiguous, in-order prefix. The byte is
        // gone, and the device's next frame fails its CRC (or the bootloader's
        // own retry notices) - the same trade the console's serial_rx_byte makes.
        port->rx_dropped++;
        bridge_serial_reported(port);
        return;
    }
    port->rx_buf[port->rx_head] = data;
    port->rx_head = next;
    // Wake the task on every byte, not only on MESSAGE_SYNC the way the
    // console's serial_rx_byte does: a port can carry a bootloader's katapult
    // stream, which has no klipper sync byte, and the bytes must reach the
    // router as they come - tasks are only dispatched when something wakes
    // them.
    sched_wake_tasks();
}

// The pause between two units is over: let the transmitter continue. The timer
// carries no port index, so the port is found by the state each USART table
// entry points at - the same pairing every other hook here relies on.
static uint_fast8_t
bridge_serial_tx_gap(struct timer *t)
{
    struct bridge_serial_port *port = container_of(t
        , struct bridge_serial_port, tx_gap);
    int i;
    for (i = 0; i < bridge_serial_slot_count(); i++) {
        const struct bridge_serial_hw *hw = bridge_serial_hw[i];
        if (hw->state != port)
            continue;
        irqstatus_t flag = irq_save();
        port->tx_gap_at = 0;
        port->tx_gap_armed = 0;
        // A gap that outlived its queue (a reset emptied it) has nothing to
        // restart: only turn the transmitter on for bytes still waiting.
        if (port->tx_tail != port->tx_head)
            hw->regs->CR1 = CR1_FLAGS | USART_CR1_TXEIE;
        irq_restore(flag);
        break;
    }
    return SF_DONE;
}

// Receive interrupt for 'hw'. Called directly from its USARTx_IRQHandler above,
// where the interrupt's shared status register is read.
static void
bridge_serial_irq(const struct bridge_serial_hw *hw)
{
    struct bridge_serial_port *port = hw->state;
    USART_TypeDef *regs = hw->regs;
    uint32_t sr = regs->SR;
    if (sr & USART_SR_ORE) {
        // The receive register was still holding the byte before this one when
        // this one arrived: at least one byte never reached the ring. Counted
        // here, where nothing else can see it.
        port->rx_overruns++;
        bridge_serial_reported(port);
    }
    if (sr & (USART_SR_RXNE | USART_SR_ORE)) {
        // The ORE flag is automatically cleared by reading SR, followed
        // by reading DR.
        bridge_serial_rx_byte(hw, regs->DR);
    }
    if (sr & USART_SR_TXE && regs->CR1 & USART_CR1_TXEIE) {
        uint16_t pos = port->tx_tail;
        uint8_t tail = port->tx_end_tail;
        uint8_t head = port->tx_end_head;
        // BRIDGE_UNIT_GAP_US == 0 turns the pacing off entirely (a bench
        // comparison): no boundary, so the wire never rests between units.
        int at_boundary = (BRIDGE_UNIT_GAP_US > 0 && tail != head
                           && pos == port->tx_ends[tail]);
        if (pos != port->tx_head && !at_boundary) {
            regs->DR = port->tx_buf[pos];
            port->tx_tail = (pos + 1) & (BUF_SIZE - 1);
        } else if (at_boundary && pos != port->tx_head) {
            // One unit is on the wire and another waits behind it: rest before
            // starting it, so the device drains its ring in between. The timer
            // turns the transmitter back on; the interrupt stays off so the
            // wire is really idle for that long.
            port->tx_end_tail = (tail + 1) % BRIDGE_TX_ENDS;
            // Only a deadline and a wake here: sched_add_timer touches the
            // scheduler's timer list, which an interrupt must not do - doing it
            // from here wedged the whole bridge (no console answer at all).
            port->tx_gap_at = timer_read_time()
                + timer_from_us(BRIDGE_UNIT_GAP_US);
            sched_wake_tasks();
            regs->CR1 = CR1_FLAGS;
        } else {
            // Nothing queued: turn the transmit interrupt off until the next
            // blob, so an idle port costs nothing. Any boundary the queue has
            // reached is consumed here too, or the boundary ring would fill up
            // and start refusing units on an idle port.
            while (port->tx_end_tail != port->tx_end_head
                   && port->tx_ends[port->tx_end_tail] == pos)
                port->tx_end_tail = (port->tx_end_tail + 1) % BRIDGE_TX_ENDS;
            if (pos == port->tx_head)
                port->tx_end_tail = port->tx_end_head;
            regs->CR1 = CR1_FLAGS;
        }
    }
}
#endif // BRIDGE_SERIAL_ANY_PORT

// Hand the bytes 'hw' received to the router. They cannot be fed from the
// interrupt itself (bridge_port_input buffers and scans a whole unit, and the
// router's work must not nest in an interrupt), so they wait in the port's ring
// for the task.
//
// The pass is split so that the port's receive interrupt is held off for the
// short part only. Masked: read the ring's two indices, copy at most DRAIN_CHUNK
// bytes out of the ring into the port's scratch buffer, advance rx_tail - a copy
// of bytes already waiting, so a byte arriving meanwhile waits in the USART's
// one-byte register for at most that. Unmasked: hand the copy to the router,
// which scans it and may relay a whole unit up the console - work whose length
// depends on what the bytes are, and which must not be paid for by a 500 kbaud
// line that has 20 us per byte (a masked scan of a unit that then relays is
// several of those, and the bytes it cost are bytes of the frame being read).
// The interrupt never touches the copy: it writes at rx_head only, and the
// advanced rx_tail is what it reads as full.
static void
bridge_serial_drain(const struct bridge_serial_hw *hw)
{
    struct bridge_serial_port *port = hw->state;
    int index = port->port - 1;
    // The port has not been handed to the router yet: the bytes keep waiting in
    // the ring (config_bridge_port follows config_uart closely enough for that).
    if (index < 0)
        return;
    for (;;) {
        size_t n = 0;
        irqstatus_t flag = irq_save();
        uint16_t head = port->rx_head, tail = port->rx_tail;
        if (tail != head) {
            // The contiguous run: up to the ring's end (the bytes past it wait
            // for the next pass) and up to the chunk bound.
            n = head > tail ? (size_t)(head - tail) : (size_t)(BUF_SIZE - tail);
            if (n > DRAIN_CHUNK)
                n = DRAIN_CHUNK;
            memcpy(port->rx_burst, &port->rx_buf[tail], n);
            port->rx_tail = (tail + n) & (BUF_SIZE - 1);
        }
        irq_restore(flag);
        if (!n)
            return;
        bridge_port_input(index, port->rx_burst, n);
    }
}

// One task for every port: each port's bytes have their own ring, so a pass over
// the table hands all of them over before the scheduler sleeps.
void
bridge_serial_task(void)
{
    int i;
    for (i = 0; i < bridge_serial_slot_count(); i++) {
        struct bridge_serial_port *port = bridge_serial_hw[i]->state;
        // The interrupt rested the transmitter behind a unit: arm the deadline
        // from here, where touching the scheduler is safe.
        if (port && port->tx_gap_at && !port->tx_gap_armed) {
            // The deadline may already have passed by the time the task gets
            // here (the scheduler does not promise it runs at once): arming a
            // timer for a past time is a shutdown, so in that case the pause is
            // simply over and the transmitter resumes here.
            if (timer_is_before(timer_read_time(), port->tx_gap_at)) {
                port->tx_gap_armed = 1;
                port->tx_gap.func = bridge_serial_tx_gap;
                port->tx_gap.waketime = port->tx_gap_at;
                sched_add_timer(&port->tx_gap);
            } else {
                port->tx_gap_at = 0;
                irqstatus_t flag = irq_save();
                if (port->tx_tail != port->tx_head)
                    bridge_serial_hw[i]->regs->CR1
                        = CR1_FLAGS | USART_CR1_TXEIE;
                irq_restore(flag);
            }
        }
#if BRIDGE_RX_SHUTDOWN_PROBE
        if (port && port->lost_report) {
            port->lost_report = 0;
            if (port->rx_overruns)
                shutdown("bridge port rx overrun");
            else
                shutdown("bridge port rx ring full");
        }
#endif
        if (port && port->lost_report) {
            port->lost_report = 0;
            sendf("bridge_rx_lost port=%u overruns=%u dropped=%u"
                  , port->port - 1, port->rx_overruns, port->rx_dropped);
        }
        bridge_serial_drain(bridge_serial_hw[i]);
    }
}
DECL_TASK(bridge_serial_task);

// Open the USART behind 'slot' at 'baud'. Called once per UART object, from the
// dispatcher (bridge_port.c), which resolved the slot to this backend - so a
// slot this build does not offer, or a rate this USART cannot be set to, fails
// the host's configuration with its own message instead of leaving a port that
// never speaks.
//
// The line rate is the one the host asked for; which USART a slot is stays a
// build-time fact (the table above), so the slot is looked up here.
// Write 'rate' into 'hw''s BRR: the divisor of the port's peripheral clock, 16
// bits wide (12-bit mantissa, 4-bit fraction), so a rate whose divisor does not
// fit is a rate this UART cannot be set to. The clock is enabled first - a USART
// with no clock has no register to write - and nothing else about the port is
// touched, so the same call serves both the open and a later re-timing. Returns
// 0 when the rate is on the wire, -1 when it has no divisor here.
static int
bridge_serial_apply_rate(const struct bridge_serial_hw *hw, uint32_t rate)
{
    USART_TypeDef *regs = hw->regs;
    enable_pclock((uint32_t)regs);
    if (!rate)
        return -1;
    uint32_t pclk = get_pclock_frequency((uint32_t)regs);
    uint32_t div = DIV_ROUND_CLOSEST(pclk, rate);
    if (!div || div > 0xffff)
        return -1;
    regs->BRR = (((div / 16) << USART_BRR_DIV_Mantissa_Pos)
                 | ((div % 16) << USART_BRR_DIV_Fraction_Pos));
    return 0;
}

enum port_open_result
bridge_serial_open(struct port_s *p, uint32_t rate, int slot)
{
    if (slot < 0 || slot >= bridge_serial_slot_count())
        return PORT_OPEN_NO_DEVICE;
    const struct bridge_serial_hw *hw = bridge_serial_hw[slot];
    struct bridge_serial_port *port = hw->state;
    // One UART, one open: a second object on the same USART is refused rather
    // than sharing the register block with the first.
    if (port->owner)
        return PORT_OPEN_BUSY;

    if (bridge_serial_apply_rate(hw, rate) < 0)
        return PORT_OPEN_BAD_BAUD;

    USART_TypeDef *regs = hw->regs;
    port->rx_head = port->rx_tail = 0;
    port->tx_head = port->tx_tail = 0;
    port->tx_end_head = port->tx_end_tail = 0;
    port->tx_gap_at = 0;
    port->tx_gap_armed = 0;
    port->tx_head = port->tx_tail = 0;
    regs->CR1 = CR1_FLAGS;
    hw->enable_irq();

    gpio_peripheral(hw->rx_pin, GPIO_FUNCTION(hw->af), 1);
    gpio_peripheral(hw->tx_pin, GPIO_FUNCTION(hw->af), 0);

    // Both the clock and the pins are up, and only now does the slot have an
    // owner; an earlier failure leaves it exactly as it was.
    port->owner = p;
    return PORT_OPEN_OK;
}

#if CONFIG_BRIDGE
// The port a UART object opened: the router hands the object back as each port's
// ctx, so the object is what says which USART and which buffers a blob belongs
// to. NULL for an object that opened no port (it cannot have been attached to
// the bridge, then).
static const struct bridge_serial_hw *
bridge_serial_hw_of(const void *ctx)
{
    int i;
    for (i = 0; i < bridge_serial_slot_count(); i++)
        if (bridge_serial_hw[i]->state->owner == ctx)
            return bridge_serial_hw[i];
    return NULL;
}

// The router's rate hook (bridge.h set_rate): the port's USART is re-timed on the
// wire it already carries - no pin, clock or interrupt is set up again. Both
// buffers are flushed with the change: what is in them was clocked at the old rate
// and can only be read as junk at the new one. The router has no caller for it any
// more (the port-level command family is gone), so this is the retained seam.
static int
bridge_serial_set_rate(void *ctx, uint32_t rate)
{
    const struct bridge_serial_hw *hw = bridge_serial_hw_of(ctx);
    if (!hw)
        return -1;
    struct bridge_serial_port *port = hw->state;
    irqstatus_t flag = irq_save();
    if (bridge_serial_apply_rate(hw, rate) < 0) {
        irq_restore(flag);
        return -1;
    }
    port->rx_head = port->rx_tail = 0;
    port->tx_head = port->tx_tail = 0;
    port->tx_end_head = port->tx_end_tail = 0;
    port->tx_gap_at = 0;
    port->tx_gap_armed = 0;
    port->tx_head = port->tx_tail = 0;
    hw->regs->CR1 = CR1_FLAGS;
    irq_restore(flag);
    return 0;
}

// The router's write hook: queue one whole unit on the port, then let its
// transmit interrupt send it. Nothing here blocks or waits for the wire - the
// unit is bounded by BUF_SIZE, and one that does not fit is refused (-1) rather
// than cutting a queued unit short, the same way the host's backend refuses it.
static int
bridge_serial_write(void *ctx, const uint8_t *data, size_t len)
{
    const struct bridge_serial_hw *hw = bridge_serial_hw_of(ctx);
    if (!hw)
        return -1;
    struct bridge_serial_port *port = hw->state;
    irqstatus_t flag = irq_save();
    uint16_t head = port->tx_head;
    // Free space in the ring, one slot kept empty so full and empty differ.
    uint16_t used = (head + BUF_SIZE - port->tx_tail) & (BUF_SIZE - 1);
    if (len > sizeof(port->tx_buf) - 1 - used) {
        irq_restore(flag);
        return -1;
    }
    uint8_t next = (port->tx_end_head + 1) % BRIDGE_TX_ENDS;
    if (next == port->tx_end_tail) {
        // No room to remember where this unit ends: refuse it, and the router's
        // ack hold turns that into backpressure on the host rather than a drop.
        irq_restore(flag);
        return -1;
    }
    for (size_t left = len; left; ) {
        size_t first = BUF_SIZE - head;
        if (first > left)
            first = left;
        memcpy(&port->tx_buf[head], data, first);
        head = (head + first) & (BUF_SIZE - 1);
        data += first;
        left -= first;
    }
    port->tx_head = head;
    port->tx_ends[port->tx_end_head] = head;
    port->tx_end_head = next;
    // While a gap is pending the transmitter stays off: the unit after it is
    // the timer's to start, or a write arriving inside the pause would cut the
    // pause short and hand the device a burst after all.
    if (!port->tx_gap_at)
        hw->regs->CR1 = CR1_FLAGS | USART_CR1_TXEIE;
    irq_restore(flag);
    return 0;
}

// How many bytes are queued on the wire but not yet out of the USART: the
// router holds the ack to the host while this is non-zero, so the host cannot
// put a block on a 500k wire faster than the wire carries it.
static size_t
bridge_serial_pending(void *ctx)
{
    const struct bridge_serial_hw *hw = bridge_serial_hw_of(ctx);
    if (!hw)
        return 0;
    struct bridge_serial_port *port = hw->state;
    uint16_t head = port->tx_head, tail = port->tx_tail;
    return (head + BUF_SIZE - tail) & (BUF_SIZE - 1);
}

static const struct bridge_port_ops bridge_serial_ops = {
    .write = bridge_serial_write,
    .pending = bridge_serial_pending,
    // No modem lines: a USART has none, and the router has no reset command of its
    // own any more either (the port-level family is gone), so this stays NULL and
    // nothing calls it.
    .reset = NULL,
    .set_rate = bridge_serial_set_rate,
};

// The one pair of hooks above serves every port this build carries; which port a
// blob goes to is the object the router hands back as the ctx (checked against
// the owner in the hook), so there is nothing per-object to return here.
const struct bridge_port_ops *
bridge_serial_port_ops(struct port_s *p)
{
    (void)p;
    return &bridge_serial_ops;
}

// Whether 'p' opened one of this backend's USARTs. A bridge build can carry more
// than one kind of port (a CAN port beside these), so the dispatcher asks here
// before handing an object the USART ops.
int
bridge_serial_owns(const struct port_s *p)
{
    return bridge_serial_hw_of(p) != NULL;
}

// The router took this port as the port with this index; the task feeds the
// bytes it reads under it. The index belongs to the port the object opened, and
// it is recorded before the host can send anything to the port.
void
bridge_serial_set_port(struct port_s *p, int index)
{
    const struct bridge_serial_hw *hw = bridge_serial_hw_of(p);
    if (hw)
        hw->state->port = index + 1;
}
#endif // CONFIG_BRIDGE
