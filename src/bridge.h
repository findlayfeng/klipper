#ifndef __BRIDGE_H
#define __BRIDGE_H

#include <stddef.h> // size_t
#include <stdint.h> // uint8_t, uint32_t

// The bridge: the router that gives the console more than one port.
//
// A bridge owns downstream ports and forwards units between them. It is an
// ordinary device of the tree - its own klipper instance is one more device, the
// device half in mux.c, holding a node id from the segment the protocol reserves
// for bridges (mux.h) and answering on the channels every device has - and
// every other port is a path the arch provides. This header is the seam between
// the transport-neutral router (bridge.c) and those ports: the arch registers one
// struct bridge_port_ops per port and feeds the bytes it reads into
// bridge_port_input(); the router writes a port's bytes through the ops' write().
//
// The upstream side is the console byte stream, and mux.c's mux_input() is the
// loop that reads it: it hands every unit it resolves to the routing funnel below,
// which fans out what is addressed to the tree, routes what names a port and hands
// back what names this instance. A build without CONFIG_BRIDGE has neither the
// router nor the hook, and mux_input() drops those units exactly as it did before.
//
// The wire format is the klipperx checkout's developer manual
// (docs/klippy/developer-manual/mux-protocol.md).

// What the router needs from one downstream port.
struct bridge_port_ops {
    // Write one whole blob - a unit (header + frame) to a default port, a bare
    // frame to a degraded one - to the port. The blob is queued whole: the
    // backend buffers what the device cannot take right now, so units never
    // interleave on a port. Returns 0 when the bytes were queued, -1 on an error
    // the backend reports itself.
    int (*write)(void *ctx, const uint8_t *data, size_t len);
    // How many bytes this port has taken from the router but not yet put on the
    // wire. The router holds a block's ack while the ports it went to still owe
    // bytes, which is what keeps a host from filling an unflow-controlled wire
    // faster than it drains (an ack means "there is room again", not merely
    // "this instance received it"). Optional: NULL for a backend that cannot
    // report it, which is read as "nothing outstanding" - such a port never
    // holds an ack.
    size_t (*pending)(void *ctx);
    // Pulse the electrical lines that reset whatever sits behind this port.
    // Optional: NULL for a port with no line-level reset (a pty, a CAN bus), and
    // no backend has to provide one. It is retained unused - the port-level
    // command family that drove it (RESET_PORT) is gone, and a degraded port's
    // device is reset by re-declaring the port in the configuration phase, not by
    // a command - so the router never calls it today; it is the seam a line-level
    // reset would be wired through, kept here rather than re-invented per backend.
    int (*reset)(void *ctx);
    // Set the rate of the wire this port already has open - a UART baud, a CAN bus
    // bitrate. This is what a port re-declared at another rate calls
    // (config_uart/config_can, src/port.c config_port_rate): the wire is not
    // opened again by a call, only re-timed, and returns 0 when the rate is on
    // the wire and -1 when this clock has no such rate. Optional: NULL for a
    // backend that cannot re-time an open port, which the caller reports rather
    // than ignoring.
    int (*set_rate)(void *ctx, uint32_t rate);
    void *ctx;
};

// Register a downstream port with the id its configuration gives it: 0 makes it a
// **default** port (its device speaks units - whole units both ways), anything
// else a **degraded** port (bare frames: a unit going down is stripped to its
// frame, and the bytes coming up are headed with this id's reply header, and the
// port takes no part in the fan-out). The shape is fixed at registration; the
// configuration can give it another one later (bridge_port_set_node_id below).
// 'ctx' is the pointer the port's ops receive (the object whose stream the port
// carries). A non-zero id also enters the id -> port table here, which is what a
// device with no admin channel of its own is reachable by. Returns a
// non-negative port index, or -1 when there is no room.
//
// One object is one port: an object that is already registered - a configuration
// that arrives again and names the port it already carries - answers the index it
// already has instead of taking a second slot.
//
// A port makes this instance a bridge, so its id has to come from the segment the
// protocol reserves for bridges (mux.h MUX_BRIDGE_ID_MAX): a port registered while
// the id is outside it shuts the instance down rather than leave a bridge
// answering where its own table expects a downstream device.
int bridge_add_port(const struct bridge_port_ops *ops, void *ctx
                    , uint32_t node_id);

// Give the port at 'index' the id 'node_id' - its **shape**, 0 for a default port
// and anything else for a degraded one - and move the id -> port table's entry
// with it: the id it had is dropped, the one it gets is recorded. This is a
// configuration re-declaring a port it already registered
// (config_bridge_port, src/port.c); a partial unit read under the old shape is
// dropped with it, since the bytes of one shape are not frames of the other.
// An index that holds no port is ignored.
void bridge_port_set_node_id(int index, uint32_t node_id);

// Whether this instance carries downstream ports, and so is a bridge of the
// protocol's tree rather than a device behind one. mux.c asks it before adopting a
// node id (mux_adopt_id): the segment an id may come from follows from this role,
// not from the build, because every mux build carries the router (CONFIG_BRIDGE
// comes with the mux half, src/Kconfig) and the same build runs a named device
// behind someone else's bridge. Not present on a build without CONFIG_BRIDGE.
int bridge_carries_ports(void);

// Feed bytes read from downstream port 'port' into the router. Whole units and
// frames are forwarded upstream as they arrive; a partial one is buffered until
// the rest of it shows up.
void bridge_port_input(int port, const uint8_t *data, size_t len);

// The point where the upstream loop consults the router: every unit the device
// half reads is handed here first, and the routing funnel decides what happens to
// it (bridge.c bridge_admin_unit - the two admin channels, then the id -> port
// table, then the fan-out of an id no port claims). Answers 1 when the unit was
// consumed here - it was routed to a port, or it was fanned out - and 0 when the
// caller still owns the frame: an admin unit, whose own copy the device half
// executes after the fan-out, and a frame for this instance, which the parser
// reads. Not present on a build without CONFIG_BRIDGE.
int bridge_admin_unit(uint32_t arb, uint8_t *frame, uint_fast8_t frame_len);

// Whether the last block handed to a port still owes bytes to its wire. The
// console asks this before acking the host: while it holds, the host's in-flight
// window - not a timer - is what paces the next block, so a 500k port behind the
// bridge is never written faster than it drains. Returns 0 once every port that
// took bytes has drained, or once the hold has waited longer than it may (the
// ack then goes out anyway, and the counter below records it).
int bridge_ack_hold(void);
// The ack this hold was waiting for has been sent: forget the ports it named.
void bridge_ack_released(void);

#endif // __BRIDGE_H
