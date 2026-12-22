// STM32 bridge port dispatcher: the seam port.h describes, answered per backend
//
// A bridge build's ports are not all drawn from the same kind of wire. This arch
// hands USARTs to the bridge (bridge_serial.c, CONFIG_BRIDGE_PORT_SERIAL), and
// CAN interfaces follow (bridge_can.c, CONFIG_BRIDGE_PORT_CAN). src/port.c names
// one seam for all of them - port_backend_open(), port_backend_can_open(),
// port_backend_port_ops(), port_backend_set_port() (port.h) - so this file is
// where that seam is answered, and this file alone defines those symbols.
//
// Only the UART call names a USART, and only USARTs are numbered among
// themselves: the UART candidates are 0..bridge_serial_slot_count()-1, in
// bridge_serial.c's table order. CAN candidates come after them (CAN1's pin
// variants, then CAN2's), one number space for both kinds, so port_backend_open()
// refuses a CAN candidate and port_backend_can_open() refuses a UART one instead
// of opening something the host did not name. BRIDGE_UART_COUNT is that whole
// candidate count - the number of port objects this build can be asked to create
// (klipperx's `admin bridge config` lists them) - and the name is the one the host
// has always read, so it stays even though it now counts CAN candidates too.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_BRIDGE, CONFIG_BRIDGE_PORT_CAN
#include "bridge_port.h" // bridge_serial_slot_count, bridge_serial_open
#include "command.h" // DECL_CONSTANT
#include "port.h" // port_backend_*, enum port_open_result

// The CAN backend's half of the seam (bridge_can.c, CONFIG_BRIDGE_PORT_CAN):
// generic/bridge_can.h declares what this file calls - opening the port, the
// ops of the object that opened it, and the port index it feeds bytes under.
// One CAN controller is one port and carries no slot number.
#if CONFIG_BRIDGE_PORT_CAN
#include "generic/bridge_can.h" // bridge_can_open, bridge_can_owns
#endif

// Every port this build can give the bridge. The UART part is a preprocessor
// sum of the options bridge_serial.c's table is built from (bridge_port.h), not
// bridge_serial_slot_count(): the value goes into a compile_time_request, which
// only folds constant expressions. The CAN candidates follow, counted by their
// own backend (bridge_can.h).
#if CONFIG_BRIDGE_PORT_CAN
#define BRIDGE_CAN_PORT_COUNT BRIDGE_CAN_CANDIDATES
#else
#define BRIDGE_CAN_PORT_COUNT 0
#endif
#define BRIDGE_UART_COUNT (BRIDGE_SERIAL_SLOT_COUNT + BRIDGE_CAN_PORT_COUNT)
DECL_CONSTANT("BRIDGE_UART_COUNT", BRIDGE_UART_COUNT);

// Open the USART behind 'slot'. Called once per UART port object, from
// config_uart (src/port.c), so a slot this build does not offer, or a rate the
// backend cannot set, fails the host's configuration with its own message
// instead of leaving a port that never speaks. The slot is the UART one and
// nothing else: a slot no USART covers names no wire.
enum port_open_result
port_backend_open(struct port_s *p, uint32_t rate, int slot)
{
#if CONFIG_BRIDGE_PORT_SERIAL
    // The UART slots, in the order bridge_serial.c numbers them.
    if (slot >= 0 && slot < bridge_serial_slot_count())
        return bridge_serial_open(p, rate, slot);
#else
    (void)p;
    (void)rate;
    (void)slot;
#endif
    return PORT_OPEN_NO_DEVICE;
}

// Open the CAN candidate 'slot' for 'p'. Called once per CAN port object, from
// config_can (src/port.c). The slot is a candidate of this build's CAN list
// (generic/bridge_can.h BRIDGE_CAN_CANDIDATES entries), numbered after every UART
// candidate - so anything below that base is a UART port the host named on the
// CAN command, and it is refused rather than opened as a CAN bus.
enum port_open_result
port_backend_can_open(struct port_s *p, uint32_t bitrate, int slot)
{
#if CONFIG_BRIDGE_PORT_CAN
    int base = 0;
#if CONFIG_BRIDGE_PORT_SERIAL
    base = bridge_serial_slot_count();
#endif
    if (slot < base)
        return PORT_OPEN_NO_DEVICE;
    return bridge_can_open(p, bitrate, slot - base);
#else
    (void)p;
    (void)bitrate;
    (void)slot;
    return PORT_OPEN_NO_DEVICE;
#endif
}

#if CONFIG_BRIDGE
// The router's ops for the port 'p' opened. A build can carry more than one kind
// of port, so the object is asked which backend opened it (bridge_serial_owns /
// bridge_can_owns) and gets that backend's ops - an object no backend claims
// falls through to the USART one, the behaviour every build before the CAN port
// had.
const struct bridge_port_ops *
port_backend_port_ops(struct port_s *p)
{
#if CONFIG_BRIDGE_PORT_CAN
    if (bridge_can_owns(p))
        return bridge_can_port_ops(p);
#endif
#if CONFIG_BRIDGE_PORT_SERIAL
    return bridge_serial_port_ops(p);
#else
    // No USART backend in this build (a CAN-only port): every object that
    // opened a port is the CAN backend's, so its ops are the answer.
    return bridge_can_port_ops(p);
#endif
}

// The router took 'p' as the port with this index; the backend that opened it
// records it so the bytes it reads can be fed under that port.
void
port_backend_set_port(struct port_s *p, int index)
{
#if CONFIG_BRIDGE_PORT_CAN
    if (bridge_can_owns(p)) {
        bridge_can_set_port(p, index);
        return;
    }
#endif
#if CONFIG_BRIDGE_PORT_SERIAL
    bridge_serial_set_port(p, index);
#else
    (void)p;
    (void)index;
#endif
}
#endif // CONFIG_BRIDGE
