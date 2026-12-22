#ifndef __PORT_H
#define __PORT_H

#include <stdint.h> // uint32_t

// A bridge port object (CONFIG_UART): the oid a host creates at configuration
// time, the rate it asked for, and the seam below. It is the object a bridge
// port is made of, not a UART as such - the wire behind it is whichever backend
// the arch offers for the slot it was created on, and the two commands that
// create one differ only in the rate they carry: config_uart for a UART port (a
// baud), config_can for a CAN port (a bitrate) - both in src/port.c.
//
// The object is the transport-neutral half - the oid, the rate, and the seam
// below. Which wires a build can offer is the arch's (CONFIG_SERIAL_UART): the
// host library's backend is src/host/bridge.c, which opens the tty the host
// named for that slot (klipper_host_port, src/host/host.c) - or
// CONFIG_HOST_BRIDGE_SERIAL_PATH when it named none - and polls it from the
// task loop; a micro-controller arch would wire its serial task here instead.
//
// The rate and the port's wire are configuration facts, not build-time ones:
// config_uart carries the rate and the candidate whose wire it opens, config_can
// the bitrate and the candidate CAN port, so a rate the build cannot offer, a
// wire it cannot open, a candidate of the wrong kind, or a second object on a
// port (or controller) already open is reported while the host is configuring -
// not left behind as a dead port later.
//
// A candidate is one entry of the table the arch reports in the dictionary
// (BRIDGE_UART_PORTS / BRIDGE_CAN_PORTS): a USART with its pins, or a CAN
// controller with its pins. Every candidate the build compiles in is offered;
// the host attaches the ones its configuration names, up to BRIDGE_MAX_PORTS.
// UART candidates are numbered first, CAN candidates after them, one number
// space for both - so 'slot' means the same thing in config_uart and config_can,
// and an id of the other kind is refused rather than opened.

struct port_s;

// How opening the wire behind a port object went.
enum port_open_result {
    PORT_OPEN_OK = 0,
    PORT_OPEN_NO_DEVICE,   // the wire could not be opened at all (or the
                           // candidate is not a port of this kind)
    PORT_OPEN_BAD_BAUD,    // opened, but the rate could not be set on it
    PORT_OPEN_BUSY,        // the port, or the controller behind it, already
                           // carries a port object
};

// Open the wire behind 'p' at 'rate' for the UART candidate 'slot' - one entry
// of BRIDGE_UART_PORTS, which is also the wire the host named a tty for on the
// host library (klipper_host_port). 'rate' is the baud the host asked for when
// it created the object (config_uart). The slot selects the candidate among the
// ones this build offers; a slot that is out of the build's range, names a CAN
// candidate, or names a USART another object already opened is refused instead
// of served. The result names why a failure failed; the caller reports it
// (shutdown()) with a message of its own.
enum port_open_result port_backend_open(struct port_s *p, uint32_t rate,
                                        int slot);

// Open the wire behind 'p' at 'bitrate' for the CAN candidate 'slot' - one entry
// of BRIDGE_CAN_PORTS (a controller and its pins). A build can offer several
// candidates over one controller (its pin variants) and several controllers
// (CAN1/CAN2): the slot picks one, and a second object on a candidate whose
// controller is already open is refused (PORT_OPEN_BUSY) - one controller
// drives one bus. A slot of the UART kind is PORT_OPEN_NO_DEVICE. Same contract
// otherwise as port_backend_open().
enum port_open_result port_backend_can_open(struct port_s *p, uint32_t bitrate,
                                            int slot);

#if CONFIG_BRIDGE
// The router's ops for 'p' as a downstream port: write() queues a whole blob on
// the object's wire, and the hooks the router has no command for any more (a
// line-level reset, a rate change) are the backend's, NULL when it has none.
// 'ctx' is the object, so each port's bytes go to its own wire.
const struct bridge_port_ops *port_backend_port_ops(struct port_s *p);

// The bridge took 'p' as a downstream port with this index. A backend that
// polls its own wire (the host library) records it, so a byte it read can be
// fed to bridge_port_input() under the port it belongs to.
void port_backend_set_port(struct port_s *p, int index);
#endif

#endif // __PORT_H
