// The bridge: routing units between the ports a bridge build carries (CONFIG_BRIDGE)
//
// A bridge gives the console more than one port and relays addressed units
// between them. It is an ordinary device of the tree: its own klipper instance is
// the device half in mux.c, it holds a node id from the segment the protocol
// reserves for bridges (mux.h MUX_BRIDGE_ID_MAX), and it has no channel of its
// own - whatever reaches it reaches it on the channels every device has, the data
// one and the two admin ones. The other ports are downstream paths the
// arch provides (host/bridge.c is the serial one). This file is the
// transport-neutral router: the port table, the one route an id can have, and the
// fan-out. The seam to a port is struct bridge_port_ops in bridge.h; the seam to
// the upstream byte stream is the pair of hooks mux.c calls from mux_input().
//
// A port is built once, in the configuration phase (port.c config_bridge_port),
// and the id that configuration carries is what shapes it: without one it is a
// **default** port, whose device speaks units - a unit goes down headed and comes
// up headed, byte for byte; with one it is a **degraded** port, whose device
// speaks the raw wire format that predates the mux - a unit going down loses its
// header, and the bytes coming up are decided by their first byte
// (bridge_port_scan) and headed with that id's reply header. No command names a
// port and nothing turns one shape into the other at run time: the port-level
// command family is gone (mux.h).
//
// One table does the routing: id -> port. Two things fill it, and neither of them
// is a uuid: the id a port's configuration carries (a degraded port's own - the
// route a device with no admin channel gets, because it answers no scan and
// speaks no units, so the host is the only one who can say where it sits), and a
// unit that came *up* a port carrying an id's header says that id is behind that
// port. One port may hold many ids, and an id has one port: the last one heard
// owns it.
//
// A device's admin traffic is not the bridge's to read: an admin frame (mux.h) is
// one CAN admin frame's data behind a marker byte, and which command it names is
// the device's to understand. The bridge reads the arbitration id a unit is
// addressed on and forwards the bytes as they are. Both admin channels are **fanned
// out** to every default port in use, header and all, and nothing is routed by
// them: a broadcast names its device by uuid, a unicast one names it by node id,
// and both reach every device behind every port so that the one a frame names is
// the one that acts - whichever bridge and port it came through. A bridge's own
// device half reads its copy of the same unit (mux.c mux_broadcast_unit /
// mux_unicast_unit) and stays silent for a device that is not it.
//
// A downstream unit carrying the admin reply id is forwarded upstream exactly as
// it arrived, one at a time: the host deduplicates scan answers, so the bridge
// must not merge or drop them. A headed unit coming up is forwarded unchanged:
// the port it arrived on is what a unit is attributed to, never a guess from the
// id in its header. A degraded port's bytes are cut out of the stream where they
// lie and each goes up as one unit under the port's own reply id - a klipper
// frame and a katapult block of a flashing session alike, since the wire is the
// same one either way. A raw frame on a default port is dropped: that wire is the
// unit wire.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy, memmove
#include "autoconf.h" // CONFIG_BRIDGE, CONFIG_MACH_HOST
#include "bridge.h" // struct bridge_port_ops
#include "command.h" // MESSAGE_MIN, MESSAGE_MAX
#include "mux.h" // the mux unit format
#include "sched.h" // shutdown
#include "generic/misc.h" // timer_read_time
#if CONFIG_MACH_HOST
#include "host/klipper_host.h" // KLIPPER_HOST_PORT_SLOTS
#endif

// Downstream ports are the port objects the host creates at configuration
// time (port.c hands each one here); the table is a small fixed array
// because nothing adds and removes ports at run time. The size is the build's
// choice (CONFIG_BRIDGE_MAX_PORTS, src/Kconfig, default 2) and is what the
// host checks its configuration against - the firmware reports it as the
// BRIDGE_MAX_PORTS constant, so a host does not assume a number. How many
// ports the arch can *offer* is a different count (BRIDGE_UART_COUNT and the
// BRIDGE_UART_PORTS / BRIDGE_CAN_PORTS lists): the host attaches the ones its
// configuration names, up to this many.
#define BRIDGE_MAX_PORTS CONFIG_BRIDGE_MAX_PORTS
DECL_CONSTANT("BRIDGE_MAX_PORTS", BRIDGE_MAX_PORTS);

// On the host library the host names a tty per bridge port before klipper comes
// up (klipper_host_port, host/host.c), and its table has one slot per port
// (KLIPPER_HOST_PORT_SLOTS, host/klipper_host.h): a bridge with more ports than
// that would leave the extra ports with no tty the host could name, and they
// would open the path the library was built with instead. Only the host library
// has the constraint - a micro-controller's bridge never sees the host's table -
// so the header is read only in that build, and the two counts are otherwise
// unrelated. Keep them from drifting apart silently.
#if CONFIG_MACH_HOST
#if BRIDGE_MAX_PORTS > KLIPPER_HOST_PORT_SLOTS
#error "BRIDGE_MAX_PORTS exceeds KLIPPER_HOST_PORT_SLOTS: not every bridge port could be named a tty"
#endif
#endif

// Every unit that came up a port is attributed to it by appending the port index
// to a scan answer's port path (bridge_port_relay_nodeid), one byte whose low
// seven bits are the index (mux.h MUX_PATH_FLAG) - so a port index has to fit
// there.
#if BRIDGE_MAX_PORTS > (0xff & ~MUX_PATH_FLAG)
#error "BRIDGE_MAX_PORTS does not fit the port index of a port path byte"
#endif

// One port, and the bytes read from it that do not form a whole unit or frame
// yet. The buffer holds the largest unit (header plus the largest frame) with
// room to spare, so a partial one always fits.
struct bridge_port {
    struct bridge_port_ops ops;
    // The port's id, from its configuration (port.c config_bridge_port's `id`
    // argument): 0 is a **default** port, whose device speaks units - whole
    // units go both ways untouched; anything else is a **degraded** port, whose
    // device speaks bare frames - a unit going down loses its header, the bytes
    // coming up are headed with this id's reply header, and the port stays out of
    // the fan-out. Written once, when the host hands the port to the bridge.
    uint32_t node_id;
    int in_use;
    // The bytes read from the port that do not form a whole unit or frame yet.
    // Capped at two maximum-size katapult blocks (256): one block is at most
    // MUX_TUNNEL_FRAME_MAX (128) bytes and always fits, and the cap is the bound
    // the degraded read side flushes fragments at.
    uint8_t in[2 * MUX_TUNNEL_FRAME_MAX];
    // The bytes that still have to be parsed are in[in_start..in_len): the start
    // is an offset rather than a memmove on every unit, because a port that reads
    // junk drops it a byte at a time and moving the whole tail for each of those
    // bytes is what that loop used to cost. The buffer is compacted back onto 0
    // when the offset has grown past half of it or when the room at the end is
    // gone (bridge_port_drop, bridge_port_input), so `in_len == sizeof(p->in)`
    // still means the buffer is full.
    size_t in_start;
    size_t in_len;
};

static struct bridge_port bridge_ports[BRIDGE_MAX_PORTS];

// Ack-timing flow control. A block that goes to a downstream port is acked not
// when this instance received it but when the port has drained it: the host's
// in-flight window then paces the next block, so a wire with no flow control of
// its own (a 500k USART) is never handed bytes faster than it carries them. The
// hold is bounded - a port whose wire is dead must not starve the host - and it
// names the ports that took bytes of this block, so a block for this instance's
// own console is acked at once.
#define BRIDGE_ACK_HOLD_MAX_US 4000
static uint8_t bridge_ack_hold_ports;
static uint32_t bridge_ack_hold_start;

#if BRIDGE_MAX_PORTS > 8
#error "BRIDGE_MAX_PORTS exceeds the ack hold's port mask: a port beyond 8 could not hold an ack"
#endif

static void
bridge_mark_pending(struct bridge_port *p)
{
    int index = p - bridge_ports;
    if (index < 0 || index >= BRIDGE_MAX_PORTS || !p->ops.pending)
        return;
    if (!bridge_ack_hold_ports)
        bridge_ack_hold_start = timer_read_time();
    bridge_ack_hold_ports |= 1 << index;
}

int
bridge_ack_hold(void)
{
    if (!bridge_ack_hold_ports)
        return 0;
    if (timer_read_time() - bridge_ack_hold_start > BRIDGE_ACK_HOLD_MAX_US) {
        // The wire is not draining: say so by acking anyway, rather than let a
        // dead port hold the host's window shut forever.
        bridge_ack_hold_ports = 0;
        return 0;
    }
    for (int i = 0; i < BRIDGE_MAX_PORTS; i++) {
        if (!(bridge_ack_hold_ports & (1 << i)))
            continue;
        struct bridge_port *p = &bridge_ports[i];
        if (!p->ops.pending || !p->ops.pending(p->ops.ctx))
            bridge_ack_hold_ports &= ~(1 << i);
    }
    return bridge_ack_hold_ports != 0;
}

void
bridge_ack_released(void)
{
    bridge_ack_hold_ports = 0;
}

// The node id's port, one past the index so 0 means "no port owns it".
static uint8_t bridge_id_port[MUX_MAX_NODE_ID + 1];


/****************************************************************
 * The routing table
 ****************************************************************/

// Record that the id sits behind the port: the routing table. A unit the host
// writes for that id goes down this port (bridge_admin_unit), whichever of the
// table's two sources named it.
static void
bridge_set_id_port(uint32_t nodeid, int port)
{
    bridge_id_port[nodeid] = port + 1;
}

// The id a unit said out of its own header, on its way up the port it arrived
// on: that is where the device is. Nothing but the table is written - the id is
// not the port's name, which only the port's configuration can give it.
//
// The latest port heard wins, unconditionally: a device that moved (a cable, a
// board swapped between ports) is reachable where it last spoke, while a kept
// first answer would send its commands to a port it has left.
static void
bridge_learn_id_port(uint32_t nodeid, int port)
{
    if (nodeid < 1 || nodeid > MUX_MAX_NODE_ID)
        return;
    bridge_set_id_port(nodeid, port);
}


/****************************************************************
 * Writing to a port
 ****************************************************************/

// Write a whole unit (header naming `arb`, then `frame`) to one port in a
// single call, so the port's blob is never interleaved with a later one.
//
// The body is either a klipper frame (at most MESSAGE_MAX) or an admin frame,
// which is one byte longer: its marker plus MUX_ADMIN_DATA_MAX data bytes. The
// buffer is sized for the longer of the two, and a `frame_len` past it is
// refused here rather than truncated - a unit whose length does not match what
// it carries is one no reader can follow.
static void
bridge_write_unit(struct bridge_port *p, uint32_t arb, const uint8_t *frame
                  , uint_fast8_t frame_len)
{
    if (!frame_len)
        return;
    uint8_t header_bytes[MUX_HEADER_BYTES];
    uint_fast8_t header = mux_encode_header(header_bytes, arb, frame[0]);
    if (!header)
        return;
    // Hold the acks to the host while this port drains - a refused blob too: a
    // full queue must slow the host, not quietly drop.
    uint8_t unit[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
    if (frame_len > sizeof(unit) - MUX_HEADER_BYTES)
        return;
    memcpy(unit, header_bytes, header);
    memcpy(&unit[header], frame, frame_len);
    p->ops.write(p->ops.ctx, unit, header + frame_len);
    bridge_mark_pending(p);
}

// Forward one whole unit to a single port: headed for a default port, stripped
// to its bare frame for a degraded one. The arb is the one the unit arrived on,
// so the device behind a default port sees the command on the channel it listens
// on.
static void
bridge_forward_to_port(int index, uint32_t arb, const uint8_t *frame
                       , uint_fast8_t frame_len)
{
    struct bridge_port *p = &bridge_ports[index];
    if (p->node_id) {
        // A degraded device predates the mux: its frame goes out without the
        // header, and an admin frame's marker byte is no klipper length either -
        // which is exactly right.
        // Held whether the blob was queued or refused: a refused blob means the
        // queue is full, and emptying it is exactly what the ack must wait for.
        p->ops.write(p->ops.ctx, frame, frame_len);
        bridge_mark_pending(p);
        return;
    }
    bridge_write_unit(p, arb, frame, frame_len);
}


/****************************************************************
 * Reading from a port
 ****************************************************************/

// Move the bytes still buffered to the front of the buffer, so the whole of it is
// room for the next read again. The scan reads through in_start instead of moving
// the tail on every drop; this is the one place bytes move, and it happens once
// per half buffer of consumed input (or when a full buffer has to make room), not
// once per dropped byte.
static void
bridge_port_compact(struct bridge_port *p)
{
    if (!p->in_start)
        return;
    memmove(p->in, &p->in[p->in_start], p->in_len - p->in_start);
    p->in_len -= p->in_start;
    p->in_start = 0;
}

// Drop `n` bytes off the front of a port's input: the read start moves, and the
// bytes are only moved when the offset has grown past half the buffer.
static void
bridge_port_drop(struct bridge_port *p, size_t n)
{
    p->in_start += n;
    if (p->in_start == p->in_len)
        p->in_start = p->in_len = 0;
    else if (p->in_start > sizeof(p->in) / 2)
        bridge_port_compact(p);
}

// The bytes at the front of the buffered input that no piece of this wire can
// begin on, so dropping them is dropping one byte at a time over and over: what
// bridge_port_scan does with anything it cannot start a unit or a frame on. A
// byte with the framing bit set is a unit header candidate and ends the run (the
// header has to be checked where it lies); a byte in MESSAGE_MIN..MESSAGE_MAX is
// a klipper length and may open a frame; MUX_TUNNEL_TAG0 may open a katapult
// block. Every other byte is only ever dropped, so the run is dropped whole.
static size_t
bridge_port_junk_run(const uint8_t *buf, size_t len)
{
    size_t n = 0;
    while (n < len && !(buf[n] & 0x80)
           && (buf[n] < MESSAGE_MIN || buf[n] > MESSAGE_MAX)
           && buf[n] != MUX_TUNNEL_TAG0)
        n++;
    return n;
}

// Drop the junk at the front of the input: the run of bytes nothing can begin on.
// The scan calls this where the front byte is itself one of those bytes, so the run
// is what the byte-at-a-time loop would have dropped; the one byte is the floor
// for the single value the run refuses that a default port has no use for either
// (MUX_TUNNEL_TAG0 opens no block on a wire that carries no blocks, but the run
// cannot tell the two wires apart and stops at it).
static void
bridge_port_drop_junk(struct bridge_port *p)
{
    size_t run = bridge_port_junk_run(&p->in[p->in_start]
                                      , p->in_len - p->in_start);
    bridge_port_drop(p, run ? run : 1);
}

// One piece of a degraded port's wire (a klipper frame or a whole katapult block -
// the bytes say which, bridge_port_scan), sent up as one unit under the port's own
// reply id: the id its configuration gave it, which is the only address this wire
// has. Every piece of a flashing session and of an ordinary one goes up here, so
// the host reads a degraded device's answers at one address whether it is running
// its firmware or its bootloader.
static void
bridge_port_degraded_up(struct bridge_port *p, size_t frame_len)
{
    uint8_t unit[MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX];
    memcpy(&unit[MUX_HEADER_BYTES], &p->in[p->in_start], frame_len);
    uint_fast8_t header = mux_encode_header(unit, mux_reply_arb_id(p->node_id)
                                            , unit[MUX_HEADER_BYTES]);
    if (!header)
        return;
    mux_send(unit, header + frame_len);
}

// An admin answer from a downstream port, sent up with this port's index
// appended to its port path: the port byte goes on the end of the frame's data
// and the marker grows by one (mux.h). The header is the one thing rewritten:
// its check bits cover the frame's first byte, and that byte is exactly the
// marker this grew - so the header is written again over the same `arb` once the
// new marker is in place, and everything behind it goes as it arrived.
//
// Which byte of the frame says it is a NEED_NODEID answer follows the channel: a
// broadcast answer names no device, so the response comes first (args[0]); a
// unicast answer carries the answering device's node id ahead of it (args[1],
// mux.h). Both are answers a host has to be able to place, so both grow a path.
//
// The port's own buffer is only read. Building the answer in a buffer of its own
// is what keeps the byte **behind** the unit intact: that byte is the next one
// the port read - the first byte of whatever followed the answer on the wire -
// and writing the path there would corrupt it, leaving the stream behind every
// relayed answer desynchronised (a frame's length byte, or the next answer's
// header). One write, so the path cannot be queued without its unit.
//
// Answers 1 when it sent one. 0 when the unit is not a NEED_NODEID answer -
// everything else is forwarded byte for byte - or when the frame cannot grow
// (its marker at the longest length it can name), in which case the original
// goes up unchanged and the device reads as one answered directly.
static int
bridge_port_relay_nodeid(struct bridge_port *p, int index, uint32_t arb
                         , size_t unit_len)
{
    struct mux_admin admin;
    if (!mux_parse_admin(&p->in[p->in_start + MUX_HEADER_BYTES]
                         , unit_len - MUX_HEADER_BYTES, &admin))
        return 0;
    uint_fast8_t pos = arb == MUX_ADMIN_UNICAST_REPLY ? 1 : 0;
    if (admin.args_len <= pos || admin.args[pos] != MUX_RESP_NEED_NODEID)
        return 0;
    if (admin.args_len >= MUX_ADMIN_DATA_MAX)
        return 0;
    uint8_t unit[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX + 1];
    if (unit_len + 1 > sizeof(unit))
        return 0;
    memcpy(unit, &p->in[p->in_start], unit_len);
    uint8_t marker = MUX_ADMIN_FLAG | (admin.args_len + 1);
    if (!mux_encode_header(unit, arb, marker))
        return 0;
    unit[MUX_HEADER_BYTES] = marker;
    unit[unit_len] = MUX_PATH_FLAG | index;
    mux_send(unit, unit_len + 1);
    return 1;
}

// One headed unit arrived whole. Report it upward one at a time and unchanged:
// the host does the matching and deduplication, so the bridge merges nothing.
//
// Its header does say where it came from, which is the routing table's other
// source: an id that speaks out of a port is behind that port
// (bridge_learn_id_port). The admin reply channels teach it nothing, and that is
// not a loss: 0x3f1 and 0x3f3 are not in the node band, so there is no id in the
// header to learn - a device's route comes from its own **data** stream, and a
// scan does not need the table either, because the unicast request is fanned out
// (bridge_admin_unit).
//
// The one unit that does change is a NEED_NODEID answer on either admin reply
// channel: the bridge appends its port index to the answer's port path before it
// goes up (bridge_port_relay_nodeid), which is the only record of where a device
// sits once the host reads the answer at the top of the chain. Nothing else is
// read: whether a frame carries that answer is the one byte the bridge looks at,
// and every other unit - any command, any payload - goes up as it arrived.
static void
bridge_port_unit_up(struct bridge_port *p, int index, uint32_t arb
                    , size_t unit_len)
{
    uint32_t nodeid = mux_node_id_from_arb(arb);
    if (nodeid)
        bridge_learn_id_port(nodeid, index);
    if ((arb == MUX_ADMIN_REPLY || arb == MUX_ADMIN_UNICAST_REPLY)
        && bridge_port_relay_nodeid(p, index, arb, unit_len))
        return;
    mux_send(&p->in[p->in_start], unit_len);
}

// Split whatever a port has buffered into whole units and frames, in arrival
// order, and act on each. Anything that cannot begin one (a framing bit that is
// not a header, a length no frame has, an admin marker naming no data) is dropped,
// which is the resynchronisation the frame parser uses too: the bytes nothing can
// begin on go in one drop (bridge_port_junk_run), and a candidate that turns out
// not to be one goes a byte at a time.
//
// A default port carries one thing: units. A degraded port carries bare bytes, and
// their first byte says which (mux.h): a klipper frame (its own length), a katapult
// block of a flashing session (its tag pair and word count - MUX_TUNNEL_*), or a
// unit, which is what a device that was flashed with a unit-speaking build sends
// back. A raw frame on a default port is dropped: that wire is a unit wire, so a
// bare frame on it is a desynchronised stream.
//
// The buffer is read through the port's start offset, so `avail` is what is left
// to parse and `head` where it begins; both are read again at the top of every
// iteration, because a drop may compact the buffer onto 0.
static void
bridge_port_scan(int index)
{
    struct bridge_port *p = &bridge_ports[index];
    for (;;) {
        size_t avail = p->in_len - p->in_start;
        const uint8_t *head = &p->in[p->in_start];
        if (!avail)
            return;
        if (head[0] & 0x80) {
            uint32_t arb;
            uint_fast8_t consumed;
            enum mux_header_scan scan = mux_decode_header(head, avail
                                                          , &arb, &consumed);
            if (scan == MUX_HEADER_NEED_MORE)
                return;
            if (scan == MUX_HEADER_INVALID) {
                bridge_port_drop(p, 1);
                continue;
            }
            if (avail < (size_t)consumed + 1)
                return;                // the length byte is still coming
            uint_fast8_t msglen = head[consumed];
            if (msglen & MUX_ADMIN_FLAG) {
                // An admin frame: the marker names its own length, and says no
                // data at all for 0x80 alone - no frame starts that way.
                msglen = mux_admin_frame_len(msglen);
                if (!msglen) {
                    bridge_port_drop(p, consumed);
                    continue;
                }
            } else if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX) {
                bridge_port_drop(p, consumed);
                continue;
            }
            size_t unit_len = (size_t)consumed + msglen;
            if (avail < unit_len)
                return;                // the frame is still arriving
            bridge_port_unit_up(p, index, arb, unit_len);
            bridge_port_drop(p, unit_len);
            continue;
        }
        // No framing bit: the bare wire of a degraded port. A default port has no
        // bare wire - its device speaks units - but an **unassigned** device
        // behind one still frames its answers the old way: with no node id it has
        // no header to write (mux.c mux_out_header), so its frames arrive bare.
        // Such a frame is dropped, and dropped **whole**, by its own length byte:
        // scanning into its payload a byte at a time would read a payload byte
        // with the framing bit as a unit header and send up a unit the device
        // never built - which desynchronises the host's unit stream and takes the
        // answers behind it with it.
        //
        // A frame, though, is only that long if it ends where one ends - on the
        // sync byte (command.h MESSAGE_SYNC), the same anchor the frame parser
        // resynchronises on. A port is opened into a stream the device has been
        // writing since before, so the first byte read is usually the middle of a
        // frame: one payload byte then reads as a length, and the span it names
        // can hold the answer to a scan. Dropping it whole would take that answer
        // with it, so a length whose span does not end on the sync gives up **one**
        // byte instead - what is still buffered stays there for the scan to find a
        // unit header in, which is how an answer under a misaligned stretch is
        // relayed at all. That byte cannot be part of a longer skip either: the
        // byte behind it may be a unit header, so the parse looks at it.
        if (!p->node_id) {
            uint_fast8_t msglen = head[0];
            if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX) {
                bridge_port_drop_junk(p);
                continue;
            }
            if (avail < msglen)
                return;                // the frame is still arriving
            if (head[msglen - 1] != MESSAGE_SYNC) {
                bridge_port_drop(p, 1);    // no frame ends here
                continue;
            }
            bridge_port_drop(p, msglen);
            continue;
        }
        if (head[0] == MUX_TUNNEL_TAG0) {
            // A katapult block opens with two tag bytes: until the second arrives,
            // a block and junk that merely starts with 0x01 cannot be told apart,
            // so a lone 0x01 waits.
            if (avail < 2)
                return;                // the second tag byte is still coming
            if (head[1] != MUX_TUNNEL_TAG1) {
                bridge_port_drop(p, 1);
                continue;
            }
            if (avail <= MUX_TUNNEL_POS_WORDCNT)
                return;                // the word count is still coming
            size_t frame_len = mux_tunnel_frame_len(head[MUX_TUNNEL_POS_WORDCNT]);
            if (!frame_len) {
                bridge_port_drop(p, 1);    // a word count past the limit: junk
                continue;
            }
            if (avail < frame_len) {
                if (avail < sizeof(p->in))
                    return;            // the block is still arriving
                // The buffer is full with the block unfinished, so it cannot
                // complete in it: up it goes cut at the largest frame size, and the
                // host resynchronises on the fragment (serial.rs `UnitStream`). A
                // block always fits - `sizeof p->in` is twice MUX_TUNNEL_FRAME_MAX -
                // so this is the bound the buffer is capped at, not a path the
                // stream takes.
                frame_len = MUX_TUNNEL_FRAME_MAX;
            }
            bridge_port_degraded_up(p, frame_len);
            bridge_port_drop(p, frame_len);
            continue;
        }
        uint_fast8_t msglen = head[0];
        if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX) {
            bridge_port_drop_junk(p);
            continue;
        }
        if (avail < msglen)
            return;
        bridge_port_degraded_up(p, msglen);
        bridge_port_drop(p, msglen);
    }
}


/****************************************************************
 * The router's public surface
 ****************************************************************/

// Whether this instance carries downstream ports, and so is a bridge of the
// protocol's tree rather than a device behind one. The role is the port table's:
// it is what the segment this instance's own id may come from follows (mux.h
// MUX_BRIDGE_ID_MAX), because every mux build carries the router (CONFIG_BRIDGE
// comes with the mux half, src/Kconfig) and so a build flag cannot tell a bridge
// from a downstream device - the same build runs both. mux.c's adoption of a node
// id asks this (mux_adopt_id); bridge_add_port asks it the other way round.
int
bridge_carries_ports(void)
{
    int i;
    for (i = 0; i < BRIDGE_MAX_PORTS; i++)
        if (bridge_ports[i].in_use)
            return 1;
    return 0;
}

int
bridge_add_port(const struct bridge_port_ops *ops, void *ctx
                , uint32_t node_id)
{
    // A port makes this instance a bridge, so its own id has to come from the
    // segment the protocol reserves for bridges: a downstream device's automatic
    // id starts above it (mux.h), and a bridge answering on one of those would be
    // the bridge itself where its own table expects the device to be. Refused
    // here, with the configuration that asks for the port, so the host learns
    // why; an instance whose id is not adopted yet (0) has nothing to violate.
    uint32_t own = mux_node_id();
    int i;
    if (own > MUX_BRIDGE_ID_MAX)
        shutdown("bridge: a bridge's node id must be 1..=4"
                 " (the bridge segment)");
    for (i = 0; i < BRIDGE_MAX_PORTS; i++)
        if (bridge_ports[i].in_use
            // One object is one port: a configuration that arrives again names
            // the object an earlier one registered, and that port is the one it
            // gets - a second slot would be a second port on one wire.
            && bridge_ports[i].ops.ctx == ctx)
            return i;
    for (i = 0; i < BRIDGE_MAX_PORTS; i++) {
        if (bridge_ports[i].in_use)
            continue;
        bridge_ports[i].ops = *ops;
        bridge_ports[i].ops.ctx = ctx;
        // The id the host's configuration gave the port, and the whole of the
        // port's shape: 0 is a default port (units both ways), anything else a
        // degraded one, whose route the table records here - the device behind it
        // answers no scan, so the host's configuration is the only one who can say
        // where it sits.
        bridge_ports[i].node_id = node_id;
        bridge_ports[i].in_use = 1;
        if (node_id)
            bridge_set_id_port(node_id, i);
        return i;
    }
    return -1;
}

void
bridge_port_set_node_id(int index, uint32_t node_id)
{
    if (index < 0 || index >= BRIDGE_MAX_PORTS || !bridge_ports[index].in_use)
        return;
    struct bridge_port *p = &bridge_ports[index];
    // The id this port was reached by is no longer its: the table entry goes with
    // the shape it belonged to, so a unit for the id the port just left is not
    // routed to it any more. An entry another port has since claimed is left
    // alone (the latest port heard wins, bridge_learn_id_port).
    uint32_t old = p->node_id;
    if (old && bridge_id_port[old] == index + 1)
        bridge_id_port[old] = 0;
    p->node_id = node_id;
    // Half of a unit was read under the old shape: its bytes are not frames of
    // the new one, so it is dropped rather than finished under another framing.
    p->in_start = p->in_len = 0;
    if (node_id)
        bridge_set_id_port(node_id, index);
}

void
bridge_port_input(int port, const uint8_t *data, size_t len)
{
    if (port < 0 || port >= BRIDGE_MAX_PORTS || !bridge_ports[port].in_use)
        return;
    struct bridge_port *p = &bridge_ports[port];
    while (len) {
        size_t room = sizeof(p->in) - p->in_len;
        if (!room) {
            // The buffer is full: the consumed bytes are dropped for good, the
            // tail moves to the front so the whole buffer is room again.
            bridge_port_compact(p);
            room = sizeof(p->in) - p->in_len;
        }
        if (!room) {
            // Unreachable while every partial form fits, but a desynchronised
            // stream must not spin: start the buffer over.
            p->in_start = p->in_len = 0;
            room = sizeof(p->in);
        }
        size_t take = len < room ? len : room;
        memcpy(&p->in[p->in_len], data, take);
        p->in_len += take;
        data += take;
        len -= take;
        bridge_port_scan(port);
    }
}

// Hand one unit to every **default** port in use. This is what an admin broadcast
// becomes downstream, and what an ordinary frame for an id the table has not
// learned is fanned out with - the unit is written whole to each port in one call,
// so no port's copy is interleaved with another's.
//
// A **degraded** port is skipped: its device speaks bare frames, so no unit -
// neither a broadcast nor an admin frame - is addressed to it, and its line may be
// carrying a bootloader's katapult stream, which a headed unit written into it
// would corrupt in the middle of a flash. It does not need the fan-out to be found
// either: its address is the id its configuration gave it, and the device command
// that names that id is routed to it.
static void
bridge_fan_out(uint32_t arb, const uint8_t *frame, uint_fast8_t frame_len)
{
    int i;
    for (i = 0; i < BRIDGE_MAX_PORTS; i++) {
        if (!bridge_ports[i].in_use || bridge_ports[i].node_id)
            continue;
        bridge_write_unit(&bridge_ports[i], arb, frame, frame_len);
    }
}

// The routing funnel: every unit the device half reads passes through here, and
// the rules below are applied in order. Answers 1 when the unit is consumed here
// (it was routed, or nothing here could take it), 0 when the caller still owns the
// frame: an admin unit, whose own copy the device half runs after the fan-out, or
// a frame for this instance, which the parser reads.
//
// Nothing here reads a device's payload - not one byte of it. An admin frame
// travels the tree as the bytes it arrived as, and what a command means, and what
// its arguments are, is the device's to understand (mux.h).
int
bridge_admin_unit(uint32_t arb, uint8_t *frame, uint_fast8_t frame_len)
{
    // 1. The two admin channels are one rule: every default port in use gets the
    // unit, header and all, and the caller's own copy of any command it carries
    // follows (mux.c mux_broadcast_unit, mux_unicast_unit). Naming the device is
    // the frame's job - the uuid the broadcast form carries, the node id the
    // unicast one does - so nothing here has to know which device is meant, and
    // nothing is routed by these arbs: both sit outside the node band, so the table
    // below would answer 0 for them anyway. The fan-out comes first because a
    // restart leaves no later call to do it.
    if (arb == MUX_ADMIN_LISTEN || arb == MUX_ADMIN_UNICAST) {
        bridge_fan_out(arb, frame, frame_len);
        return 0;
    }
    uint32_t nodeid = mux_node_id_from_arb(arb);
    if (!nodeid)
        return 0;                  // no arb of the node band names a device
    // 1b. This instance's **own** id is the device half's, whatever a port taught
    // the table. A bridge is a device of the tree as well, and the table can hold
    // a route for its id: a device that answered on it once (a naming pass that
    // reached the wrong board, a board configured with the bridge's id) puts that
    // id behind a port, and from then on the bridge would forward its own frames
    // down that port - the commands its device half executes, a bootloader request
    // among them, would never arrive. The own id wins, always.
    if (nodeid == mux_node_id())
        return 0;
    // 2. The port the table puts that node id behind: the route its configuration
    // wrote, or the one its own traffic taught (a degraded port is only ever the
    // first).
    uint8_t slot = bridge_id_port[nodeid];
    if (slot) {
        bridge_forward_to_port(slot - 1, arb, frame, frame_len);
        return 1;
    }
    // 3. No route: the fan-out that reaches a device nothing has heard from yet,
    // which is what the host's first frames after naming it travel on. Nothing
    // keeps a copy: the arb names a device, and this instance is not it (rule 1b
    // took that case).
    bridge_fan_out(arb, frame, frame_len);
    return 1;
}
