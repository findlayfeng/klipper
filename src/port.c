// Port objects: the ports a host creates at configuration time.
//
// Bridge mode gives the console more ports than the one it comes up with, and
// which wire each of those ports carries is a configuration fact, not a build
// one: the host creates a port object with config_uart (an oid it allocates, the
// line rate it wants, and the port slot whose tty it named with
// klipper_host_port), and then hands it to the bridge as a downstream port with
// config_bridge_port - whose `id` is the whole of the port's shape: 0 for a
// default port (a device that speaks units), a node id for a degraded one (a
// device that speaks bare frames, reached at that id). So a bridge build opens no
// device on its own - a port it cannot bring up, a rate it cannot set, or a
// shape its wire cannot have is reported while the host is still configuring,
// instead of surfacing later as a port that never speaks.
//
// The commands are **repeatable**: a host declares the ports it wants once per
// connection, naming the same oids every time, so the second declaration meets
// the objects the first one made. That second one is a re-configuration - the port
// keeps its wire and gets the rate (and, through config_bridge_port, the shape)
// this declaration names - which is why a bridge is reconfigured by declaring it
// again rather than by restarting it. What cannot be served (another slot for an
// open port, a rate the wire refuses, more oids than the table holds) is named and
// shuts the bridge down; nothing is silently ignored.
//
// The object itself is the transport-neutral half (port.h): the oid, the rate,
// the kind of wire, and the seam the arch fills (CONFIG_SERIAL_UART). Everything
// arch-shaped - opening the wire, writing queued blobs, pulsing reset lines - is
// the backend's; src/host/bridge.c is the host library's.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_BRIDGE, CONFIG_UART
#include "basecmd.h" // oid_alloc, oid_lookup
#include "bridge.h" // bridge_add_port
#include "command.h" // DECL_COMMAND, shutdown
#include "sched.h" // sched_shutdown (used by shutdown())
#include "port.h" // the object layer's seam

// One port object. The rate is what the host asked for (a baud for a UART port,
// a bitrate for a CAN port); 'is_can' is which of the two commands created it,
// because the two kinds of wire do not have the same configuration (a CAN port has
// no degraded shape); 'slot' is the candidate its wire was opened on, which is
// what tells a re-declaration of the same port from one that names another wire;
// the wire behind it is the backend's, kept in 'ctx' when a backend needs
// per-object state.
struct port_s {
    uint32_t rate;
    uint8_t is_can;
    int slot;
    void *ctx;
};

// The commands that create the two objects below are the type tags the oid table
// records for them (oid_alloc's 'type'), so the walks that look an object up name
// them before the commands themselves are defined.
void command_config_uart(uint32_t *args);

// The port object that already holds 'oid', or NULL when the oid is still free or
// holds an object of another kind.
//
// oid_alloc() refuses an oid that is taken, and a host that declares its ports
// once per connection names the same oids every time (an oid per port, in the
// order it declares them), so a second configuration meets the objects the first
// one made. That is a re-configuration of those ports, not an error: the port is
// already open, and what changes is the rate (and possibly the shape) it is
// declared with.
//
// oid_next() walks the table by type from 'oid' on, so asking it to start one past
// 'oid' - it steps before it looks - answers the first port object at or after
// 'oid', and its own index says whether that is this oid (uint8_t wraps to 0, so
// oid 0 starts there too).
static struct port_s *
port_object_at(uint8_t oid)
{
    uint8_t i = oid - 1;
    struct port_s *p = oid_next(&i, command_config_uart);
    return p && i == oid ? p : NULL;
}

// How re-configuring a port object that is already open went.
enum port_reconfigure {
    PORT_RECONFIGURED = 0,  // the object, and the wire under it, carry 'rate'
    PORT_RECONFIG_KIND,     // the oid holds a port of the other kind
    PORT_RECONFIG_SLOT,     // the object is open on another candidate
    PORT_RECONFIG_NO_RATE,  // this build cannot re-time an open port
    PORT_RECONFIG_FAILED,   // the wire refused the rate
};

// Give the open port 'p' the rate 'rate' on the candidate 'slot', for a host that
// declares the port it already declared once more. The wire is not opened again -
// the port keeps its stream, its pins and its buffers - only its rate is set, so
// a declaration that changes nothing (the same rate twice) leaves the line exactly
// as it was.
static enum port_reconfigure
port_reconfigure(struct port_s *p, uint32_t rate, int slot, int is_can)
{
    if (p->is_can != (is_can != 0))
        return PORT_RECONFIG_KIND;
    // A port is its slot's wire: moving the object to another candidate would mean
    // closing the wire it has and opening one it never named, which is a reset of
    // the bridge's configuration rather than a re-declaration of this port.
    if (p->slot != slot)
        return PORT_RECONFIG_SLOT;
    if (p->rate == rate)
        return PORT_RECONFIGURED;
#if CONFIG_BRIDGE
    const struct bridge_port_ops *ops = port_backend_port_ops(p);
    if (!ops->set_rate)
        return PORT_RECONFIG_NO_RATE;
    if (ops->set_rate(p, rate) < 0)
        return PORT_RECONFIG_FAILED;
    p->rate = rate;
    return PORT_RECONFIGURED;
#else
    return PORT_RECONFIG_NO_RATE;
#endif
}

// Create a port object at the rate the host asks for, on the bridge port (the
// "slot" on the wire) the object belongs to. A duplicate oid is refused by
// oid_alloc; everything else that can go wrong is opening the wire, and each
// outcome gets its own message so the host learns why.
//
// The same command arriving again for an oid this port already holds is the host
// re-declaring the port: the object is kept and its wire re-timed (a rate it
// cannot be set to is named, never ignored).
//
// The slot is the port's index on the bridge, the same number the host named the
// port's tty with before the device came up (klipper_host_port), so the backend
// opens exactly the wire that port was given.
void
command_config_uart(uint32_t *args)
{
    uint8_t oid = args[0];
    uint32_t baud = args[1];
    int slot = args[2];
    if (!baud)
        shutdown("config_uart: baud must be nonzero");
    struct port_s *open = port_object_at(oid);
    if (open) {
        switch (port_reconfigure(open, baud, slot, 0)) {
        case PORT_RECONFIGURED:
            return;
        case PORT_RECONFIG_KIND:
            shutdown("config_uart: this oid already carries a CAN port");
        case PORT_RECONFIG_SLOT:
            shutdown("config_uart: this port object is open on another slot");
        case PORT_RECONFIG_NO_RATE:
            shutdown("config_uart: this build cannot re-time an open port");
        case PORT_RECONFIG_FAILED:
        default:
            shutdown("config_uart: the open port cannot be re-timed to the"
                     " requested baud");
        }
    }
    struct port_s *p = oid_alloc(oid, command_config_uart, sizeof(*p));
    p->rate = baud;
    p->is_can = 0;
    p->slot = slot;
    p->ctx = NULL;
    switch (port_backend_open(p, baud, slot)) {
    case PORT_OPEN_OK:
        break;
    case PORT_OPEN_BAD_BAUD:
        shutdown("config_uart: the UART cannot be set to the requested baud");
    case PORT_OPEN_BUSY:
        shutdown("config_uart: the port slot is already in use");
    case PORT_OPEN_NO_DEVICE:
    default:
        shutdown("config_uart: the UART device could not be opened");
    }
}
DECL_COMMAND(command_config_uart, "config_uart oid=%c baud=%u slot=%c");

// Create a CAN port object at the bitrate the host asks for, on the CAN
// candidate 'slot' (one entry of BRIDGE_CAN_PORTS). The same object as the UART
// command above - only the rate is a bus bitrate instead of a line baud, and the
// slot names a CAN candidate (a controller and its pins) instead of a USART.
// The two commands share one candidate number space: UART candidates first, CAN
// candidates after them, so a slot of the other kind is refused here rather
// than opened as something it is not.
//
// Declaring the port again re-times the bus the port already carries, exactly as
// the UART command re-times a line (port_reconfigure above).
void
command_config_can(uint32_t *args)
{
    uint8_t oid = args[0];
    uint32_t bitrate = args[1];
    int slot = args[2];
    if (!bitrate)
        shutdown("config_can: bitrate must be nonzero");
    // A CAN port is a port object like the UART one, so both commands allocate
    // it under config_uart's tag - the way config_spi_without_cs uses
    // config_spi's (src/spicmds.c). config_bridge_port looks an oid up by that
    // one tag, so it takes either command's object and does not care which made
    // it.
    struct port_s *open = port_object_at(oid);
    if (open) {
        switch (port_reconfigure(open, bitrate, slot, 1)) {
        case PORT_RECONFIGURED:
            return;
        case PORT_RECONFIG_KIND:
            shutdown("config_can: this oid already carries a UART port");
        case PORT_RECONFIG_SLOT:
            shutdown("config_can: this port object is open on another slot");
        case PORT_RECONFIG_NO_RATE:
            shutdown("config_can: this build cannot re-time an open port");
        case PORT_RECONFIG_FAILED:
        default:
            shutdown("config_can: the open bus cannot be re-timed to the"
                     " requested bitrate");
        }
    }
    struct port_s *p = oid_alloc(oid, command_config_uart, sizeof(*p));
    p->rate = bitrate;
    p->is_can = 1;
    p->slot = slot;
    p->ctx = NULL;
#if CONFIG_BRIDGE_PORT_CAN
    switch (port_backend_can_open(p, bitrate, slot)) {
    case PORT_OPEN_OK:
        break;
    case PORT_OPEN_BAD_BAUD:
        shutdown("config_can: the CAN port cannot be set to the requested"
                 " bitrate");
    case PORT_OPEN_BUSY:
        shutdown("config_can: the CAN port is already in use");
    case PORT_OPEN_NO_DEVICE:
    default:
        shutdown("config_can: the CAN controller could not be opened");
    }
#else
    (void)slot;
    shutdown("config_can: this build has no CAN downstream port");
#endif
}
DECL_COMMAND(command_config_can, "config_can oid=%c bitrate=%u slot=%c");

#if CONFIG_BRIDGE
// A bridge port object: the oid the host names the port by, and the port object
// it carries. The router owns the port itself (bridge.c); this keeps the oid's
// identity only so a second config_bridge_port on the same oid re-shapes the port
// it already carries instead of leaving a second copy of it.
struct bridge_port_s {
    struct port_s *port;
    int index;
};

// The command that creates the object above is the tag the oid table records for
// it, so bridge_port_at below names it before it is defined (config_uart's
// declaration carries the reason in full).
void command_config_bridge_port(uint32_t *args);

// The bridge port object that already holds 'oid', or NULL when the oid is free
// or holds an object of another kind (port_object_at above, the same walk under
// this command's tag).
static struct bridge_port_s *
bridge_port_at(uint8_t oid)
{
    uint8_t i = oid - 1;
    struct bridge_port_s *p = oid_next(&i, command_config_bridge_port);
    return p && i == oid ? p : NULL;
}

// Hand 'port' to the bridge as a downstream port, with the id the host gives it.
// The port's index is the order the bridge took it in - the same order the host
// declared the port sections - and the id is the port's whole shape (bridge.c
// bridge_add_port): 0 is a default port, whose device speaks units; anything else
// is a degraded port, whose device speaks bare frames and is reached at this id.
//
// Declaring a port object again - the host's second configuration of it, naming the
// same oid and the same stream - gives the port the shape this declaration says
// (bridge.c bridge_port_set_node_id) and changes nothing else: the port keeps its
// index and its wire, and the rate its stream was re-timed to arrived with
// config_uart/config_can above.
//
// A CAN port has no degraded shape: the address on a bus is the frame's
// arbitration id, so a device behind a CAN port always speaks units and the port
// is always a default one. Asking for the other shape is a configuration error
// and is named here, where the host can still fix its configuration.
void
command_config_bridge_port(uint32_t *args)
{
    uint8_t oid = args[0];
    uint8_t port_oid = args[1];
    uint8_t id = args[2];
    struct port_s *port = oid_lookup(port_oid, command_config_uart);
    if (port->is_can && id)
        shutdown("config_bridge_port: a CAN port has no degraded shape"
                 " (id must be 0)");
    struct bridge_port_s *open = bridge_port_at(oid);
    if (open) {
        // The port is the bridge's already, and one oid carries one port: a
        // declaration that points this oid at another stream would leave the
        // bridge writing to a port nobody declared.
        if (open->port != port)
            shutdown("config_bridge_port: this oid already carries another"
                     " port object");
        bridge_port_set_node_id(open->index, id);
        return;
    }
    struct bridge_port_s *p = oid_alloc(oid, command_config_bridge_port
                                        , sizeof(*p));
    int index = bridge_add_port(port_backend_port_ops(port), port, id);
    if (index < 0)
        shutdown("config_bridge_port: no room for another bridge port");
    p->port = port;
    p->index = index;
    port_backend_set_port(port, index);
}
DECL_COMMAND(command_config_bridge_port
             , "config_bridge_port oid=%c port=%c id=%c");
#endif // CONFIG_BRIDGE
