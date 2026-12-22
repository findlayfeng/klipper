// A bridge build's CAN downstream ports: CAN controllers handed to the bridge
//
// A bridge build has ports beside its console, and not all of them are USARTs
// (stm32/bridge_serial.c): a CAN controller wired to a bus of downstream devices
// is one port too, and this file is that backend. It answers the dispatcher's
// seam (stm32/bridge_port.c, port.h): bridge_can_open() takes the candidate the
// host named, bridge_can_port_ops() gives the router the hook that writes a blob
// to the bus, bridge_can_set_port() records the router's port index, and
// bridge_can_owns() tells the dispatcher which objects are this backend's - the
// CAN candidates come after every UART slot. A candidate is one controller on one
// pair of pins, and the dictionary's BRIDGE_CAN_PORTS lists them in slot order
// (stm32/can.c builds that list and the table a slot resolves through, side by
// side). A candidate's pins are not reserved anywhere (the design's rule for
// every candidate kind): the host checks the configuration it writes against the
// rest of the board's pins.
//
// The wire is CAN's, not a byte stream's. A blob the router hands over - a whole
// mux unit - is queued whole and carried in frames of at most 8 bytes, so it is
// never cut short and a later blob never cuts in front of it. The frames heard
// back are reassembled per node id into whole units before the router sees them,
// because several devices share this one port and their streams interleave frame
// by frame on it.
//
// Which address a blob goes out on: the header's own arbitration id, which is the
// address the host put in it. An admin frame there loses its marker byte on the
// way out - the bus carries a CAN admin frame's data alone, and that is exactly
// what the marker wrapped (mux.h). A blob with no header that decodes is not this
// port's at all: a CAN port is always a default one (no degraded shape - the
// address on a bus is the arb, so a device behind a CAN port always speaks units,
// and asking for a degraded CAN port is a configuration error port.c names), so
// the router never strips a header on the way here. Such a blob is dropped and
// counted (tx_unaddressed): nothing here may block or shut the build down over
// one unroutable blob.
//
// The rate is not a config_uart baud: a CAN bus runs at one rate for every device
// on it, and which rate that is belongs to the port - config_can carries it
// (src/port.c) and bridge_can_open() sets the controller to it before any filter
// is armed. A bridge build reports no CANBUS_FREQUENCY of its own (canbus.c): the
// port's rate is the answer, and a build-wide one would be a second, misleading
// one.
//
// Listening: the bus is what carries the ids of the devices behind this port, so
// the port has to hear all of them at once and demultiplex by the arb each frame
// arrived under (bridge_can_process_data) - the id -> port table is learned from
// exactly that traffic (bridge.c bridge_learn_id_port), and a filter armed only
// for an id the table already holds would never hear the first frame that teaches
// it one. What it arms when it opens is therefore the whole **device** band: the
// reply arb of every node id, 0x101..0x1ff and 0x201..0x2ff in two banks (a mask
// matches the band and bit 0 together, so the reply id is in and the command id is
// not). Devices transmit on their reply arb, so a master on the same bus writing
// to them is not this port's traffic - it is the demultiplexer of its own bus, not
// a listener of the other side of it.
//
// The capability is CONFIG_CANBUS_FILTER_MULTI (generic/canbus.h
// canhw_add_filter_ctrl); a build without it, or with no filter bank left, says
// so with shutdown() - a port that cannot hear the devices behind it is worse than
// one that refuses the configuration.
//
// The admin channels are two more ids, and neither is inside a band above: an
// unassigned device answers on MUX_ADMIN_REPLY (0x3f1), and any device answers a
// request that named it on MUX_ADMIN_UNICAST_REPLY (0x3f3) - one id each for every
// device on the bus, so the port arms those filters too when it opens. A bridge
// that cannot hear an answer can never be told which device is on its bus, could
// never assign it an id, and would lose a scan that named one by id.
//
// Those channels are not this port's unit framing either, but the port knows no
// command of them: an admin unit is one CAN admin frame's data behind a marker
// (mux.h), so what goes down is that data alone on the arb the unit named, and what
// comes up on 0x3f1 or 0x3f3 is wrapped in a marker again, under the arb it was
// heard on. Which command a frame carries is the device's business, never the
// port's - there is no command table on this side of the wire at all. A frame
// longer than one CAN frame is dropped and counted (the bus carries 8 data bytes,
// so nothing on it can carry more), and an answer is one frame, so it needs no
// reassembly. Every other blob keeps the framing described above.
//
// Receive is push, like the USART backend's: the CAN interrupt appends a node's
// frame payload to that node's own buffer and marks how much of it is whole
// pieces, and a task wraps each whole piece in the header the bus does not carry
// and hands that on to bridge_port_input(). The header names the reply arb of the
// node the frames came up under - the same header a device behind a USART port
// writes for itself (mux.c mux_out_header) - because to the router this is a
// **default** port like any other: one wire whose bytes are units. The router's
// work must not nest in an interrupt, and its input buffer is one per port - so
// per-node reassembly is also what keeps two devices' streams apart.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <stddef.h> // NULL
#include <string.h> // memcpy, memmove
#include "autoconf.h" // CONFIG_CANBUS_FILTER_MULTI
#include "board/irq.h" // irq_save, irq_restore
#include "bridge.h" // bridge_port_input, struct bridge_port_ops
#include "bridge_can.h" // bridge_can_open, bridge_can_process_data
#include "canbus.h" // canhw_set_rate_ctrl, canhw_add_filter_ctrl, canbus_send
#include "command.h" // MESSAGE_MIN, MESSAGE_MAX, shutdown
#include "mux.h" // mux_decode_header, mux_admin_frame_len, mux_admin_unit
#include "sched.h" // DECL_TASK, sched_wake_tasks
#include "port.h" // struct port_s, enum port_open_result

// The most blobs this port keeps queued for the wire, in frames: a unit is at
// most MUX_HEADER_BYTES + MESSAGE_MAX bytes (9 frames), so this holds several and
// the router never has to wait for the bus.
#define BRIDGE_CAN_TX_FRAMES 32

// How many admin answers this port holds for its task at once: one bus carries one
// unassigned device in practice, and the few that a bus of them would answer with
// still fit. Past that an answer is dropped and counted, like every other
// overrun here.
#define BRIDGE_CAN_ADMIN_FRAMES 4

// A reassembly buffer per downstream node id: two maximum-size pieces, the largest
// partial form this port can be handed (bridge.c's per-port buffer is the same size
// for the same reason). One buffer per node, so two devices' frames never splice
// into one unit.
#define BRIDGE_CAN_NODE_BUF (2 * MUX_TUNNEL_FRAME_MAX)

// How many downstream ids this port reassembles at once
// (CONFIG_BRIDGE_CAN_NODE_MAX, src/Kconfig): one buffer per id, so a bus that
// carries more devices than this loses the ones past the table - a frame for an
// id with no room is dropped and counted, and nothing on the wire says so. The
// build's value is in the dictionary (BRIDGE_CAN_NODE_MAX), which is where a
// configuration carrying more devices than its bridge can hear is caught.
#define BRIDGE_CAN_NODE_MAX CONFIG_BRIDGE_CAN_NODE_MAX
DECL_CONSTANT("BRIDGE_CAN_NODE_MAX", BRIDGE_CAN_NODE_MAX);

// One frame waiting for the wire: the address it goes out on and its bytes (a
// blob's tail slice is shorter than 8). Kept as frames rather than as a byte
// queue so that a blob which arrives while another is queued goes out afterwards
// whole, even when the two are addressed differently.
struct bridge_can_frame {
    uint32_t arb;
    uint8_t len;
    uint8_t data[8];
};

// One downstream node's reassembly: the bytes of its stream, and how much of the
// front is whole pieces the task may hand to the router. Written by the CAN
// interrupt, drained by the task (both under irq_save).
struct bridge_can_node {
    uint8_t node_id;      // 0: the entry is free
    uint16_t len;         // bytes in buf
    uint16_t ready;       // bytes at the front that are whole pieces
    uint8_t buf[BRIDGE_CAN_NODE_BUF];
};

// The bytes a task is handing to the router, one node's worth at a time. The
// router's entry (bridge_port_input) is not a copy: it scans the piece into the
// port's buffer, routes it, and may write another port - work that must not run
// inside an interrupts-off section. So the task copies the whole pieces out of
// the node's buffer under irq_save, hands the node's space back to the
// interrupt, and only then calls the router with the copy. Written by the task
// alone; the interrupt never touches it. One buffer serves every controller: the
// task is a single thread and hands one node's pieces over before it looks at
// the next.
static uint8_t bridge_can_handover[BRIDGE_CAN_NODE_BUF];

// One controller as a port: the object that opened it, the router's index for
// it, the queue, and what it reassembles. Indexed by the driver's controller
// number (canhw_port_ctrl()), because that is the numbering the driver's
// callbacks carry: a frame heard on one controller is not the other's to hand on.
// Two candidates of one controller are one bus, so they share this entry - the
// second one is refused while the first is open.
struct bridge_can_port {
    struct port_s *owner;
    // The driver's number for this controller, as its callbacks name it.
    uint8_t ctrl;
    // The router's port index, recorded one past itself, so 0 means "not handed
    // to the bridge yet" (the encoding bridge_serial.c uses too).
    int port;

    // The queue: head is the frame the wire takes next, tail where the next blob
    // appends. A frame is taken off only once the mailboxes accepted it, so a
    // blob that does not fit in them stays queued in order.
    struct bridge_can_frame tx_frames[BRIDGE_CAN_TX_FRAMES];
    volatile uint8_t tx_head, tx_tail;
    // Set while a frame is being handed to the driver, so a nested call (the
    // driver enables its transmit interrupt from inside canbus_send, which is
    // called from an interrupt here) cannot send the same frame twice.
    volatile uint8_t tx_busy;

    // Frames and blobs this port could not take, kept as the diagnostic a
    // micro-controller has (no stderr, no host-visible channel in this backend).
    uint32_t tx_unaddressed;  // no header and no id named: nowhere to send it
    uint32_t tx_too_long;     // an admin frame longer than one CAN frame carries
    uint32_t tx_overrun;      // the queue was full
    uint32_t rx_ignored;      // another id's traffic, not this port's
    uint32_t rx_overrun;      // a node's buffer was full

    // A reassembly buffer per downstream node id of this bus.
    struct bridge_can_node nodes[BRIDGE_CAN_NODE_MAX];

    // The admin answers waiting for the task: the frames heard on MUX_ADMIN_REPLY
    // and MUX_ADMIN_UNICAST_REPLY, copied here by the interrupt. An answer is one
    // frame, so nothing has to be reassembled - but the unit built around it has
    // to reach the router from a task (bridge.c), so this is a handover buffer and
    // not a stream. Written by the interrupt under irq_save, drained by the task
    // the same way.
    struct {
        volatile uint8_t head, tail;
        uint8_t len[BRIDGE_CAN_ADMIN_FRAMES];
        uint8_t data[BRIDGE_CAN_ADMIN_FRAMES][8];
        // The arb the frame was heard on, 0x3f1 or 0x3f3: the unit the task builds
        // around it goes up on the same channel, because that is what tells the
        // host whether the answer names its device or not (mux.h).
        uint32_t arb[BRIDGE_CAN_ADMIN_FRAMES];
    } admin;
};

// The port of each controller the build offers. A controller nobody opened has
// no owner and is skipped everywhere below.
static struct bridge_can_port bridge_can[BRIDGE_CAN_CONTROLLERS];

// The port 'p' opened, or NULL when it opened none - how the router's hooks get
// from an object back to the controller it belongs to (the hooks are called with
// the object as their context, src/port.c).
static struct bridge_can_port *
bridge_can_of(const struct port_s *p)
{
    int ctrl;
    for (ctrl = 0; ctrl < BRIDGE_CAN_CONTROLLERS; ctrl++)
        if (bridge_can[ctrl].owner == p)
            return &bridge_can[ctrl];
    return NULL;
}


/****************************************************************
 * Sending: a queued blob, in frames of at most 8 bytes
 ****************************************************************/

// Hand the queued frames to the driver, stopping at the first one the mailboxes
// cannot take - the driver has armed its transmit interrupt then, and its
// canbus_notify_tx() comes back here (canbus.c). Called from a task (a blob was
// just queued) and from that interrupt.
static void
bridge_can_tx_drain(struct bridge_can_port *c)
{
    for (;;) {
        irqstatus_t flag = irq_save();
        uint8_t head = c->tx_head;
        if (c->tx_busy || head == c->tx_tail) {
            irq_restore(flag);
            return;
        }
        const struct bridge_can_frame *f = &c->tx_frames[head];
        struct canbus_msg msg;
        // The driver writes both data words whole, so the bytes past 'len' are
        // cleared rather than left over from an earlier frame.
        msg.id = f->arb;
        msg.dlc = f->len;
        msg.data32[0] = msg.data32[1] = 0;
        memcpy(msg.data, f->data, f->len);
        c->tx_busy = 1;
        irq_restore(flag);

        // Nothing is held across this call: the driver may enable interrupts to
        // be told when a mailbox frees up, and that interrupt re-enters here.
        int ret = canbus_send_ctrl(c->ctrl, &msg);

        flag = irq_save();
        c->tx_busy = 0;
        if (ret <= 0) {
            // No mailbox: the frame stays at the head of the queue, and the
            // driver's transmit interrupt retries it.
            irq_restore(flag);
            return;
        }
        c->tx_head = (head + 1) % BRIDGE_CAN_TX_FRAMES;
        irq_restore(flag);
    }
}

// Queue one whole blob on 'arb' and start the wire. The blob is taken whole or
// not at all: a queue with no room for all of its frames refuses it (-1) rather
// than sending a prefix, and the frames already queued go out first, so blobs
// never interleave.
static int
bridge_can_tx_blob(struct bridge_can_port *c, uint32_t arb,
                   const uint8_t *data, size_t len)
{
    size_t frames = (len + 7) / 8;
    if (!len)
        return 0;
    irqstatus_t flag = irq_save();
    uint8_t head = c->tx_head, tail = c->tx_tail;
    size_t used = (tail + BRIDGE_CAN_TX_FRAMES - head)
        % BRIDGE_CAN_TX_FRAMES;
    if (used + frames > BRIDGE_CAN_TX_FRAMES) {
        c->tx_overrun++;
        irq_restore(flag);
        return -1;
    }
    size_t i;
    for (i = 0; i < frames; i++) {
        size_t off = i * 8;
        size_t n = len - off < 8 ? len - off : 8;
        struct bridge_can_frame *f = &c->tx_frames[tail];
        f->arb = arb;
        f->len = n;
        memcpy(f->data, &data[off], n);
        tail = (tail + 1) % BRIDGE_CAN_TX_FRAMES;
    }
    c->tx_tail = tail;
    irq_restore(flag);
    bridge_can_tx_drain(c);
    return 0;
}

// The transmitter of 'ctrl' has room again (canbus.c, from the driver's
// interrupt).
void
bridge_can_notify_tx(int ctrl)
{
    if (ctrl < 0 || ctrl >= BRIDGE_CAN_CONTROLLERS)
        return;
    if (!bridge_can[ctrl].owner)
        return;
    bridge_can_tx_drain(&bridge_can[ctrl]);
}


/****************************************************************
 * Receiving: one stream per node id, whole units to the router
 ****************************************************************/

// The length of the whole piece at the front of a node's buffer: a mux unit
// (header + frame), a raw frame, or a katapult block. 0 while the piece is still
// arriving and 1 for a byte that cannot begin any of them - the caller drops that
// byte and resynchronises, which is bridge.c's bridge_port_scan policy applied one
// layer down, where the node boundary is known. The last two kinds are cut out here
// only so a stream that carries them never stalls: a CAN port is always a default
// port, whose line is a unit line, so bridge.c drops those pieces one layer up.
static size_t
bridge_can_piece_len(const uint8_t *buf, size_t len)
{
    if (!len)
        return 0;
    if (buf[0] & 0x80) {
        // A unit header. Anything that decodes into no address is junk.
        uint32_t arb;
        uint_fast8_t consumed;
        enum mux_header_scan scan = mux_decode_header(buf, len, &arb, &consumed);
        if (scan == MUX_HEADER_NEED_MORE)
            return 0;
        if (scan == MUX_HEADER_INVALID)
            return 1;
        if (len < (size_t)consumed + 1)
            return 0;                  // the frame's length byte is still coming
        uint_fast8_t msglen = buf[consumed];
        if (msglen & MUX_ADMIN_FLAG) {
            // An admin frame: its marker names its own length (marker + data),
            // and says no data at all for 0x80 alone - no frame starts that way.
            msglen = mux_admin_frame_len(msglen);
            if (!msglen)
                return 1;
        } else if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX) {
            return 1;
        }
        size_t unit_len = (size_t)consumed + msglen;
        return len < unit_len ? 0 : unit_len;
    }
    if (buf[0] == MUX_TUNNEL_TAG0) {
        // A katapult block: its tag pair and word count are the framing.
        if (len < 2)
            return 0;
        if (buf[1] != MUX_TUNNEL_TAG1)
            return 1;
        if (len <= MUX_TUNNEL_POS_WORDCNT)
            return 0;                  // the word count is still coming
        size_t frame_len = mux_tunnel_frame_len(buf[MUX_TUNNEL_POS_WORDCNT]);
        if (!frame_len)
            return 1;                  // a word count past the limit
        return len < frame_len ? 0 : frame_len;
    }
    // No framing bit: a raw frame, whose first byte is its own length.
    uint_fast8_t msglen = buf[0];
    if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX)
        return 1;
    return len < msglen ? 0 : msglen;
}

// Judge as much of a node's buffer as has arrived: advance 'ready' over the whole
// pieces at the front, dropping the bytes in between that begin nothing.
static void
bridge_can_judge(struct bridge_can_node *n)
{
    while (n->ready < n->len) {
        size_t piece = bridge_can_piece_len(&n->buf[n->ready]
                                            , n->len - n->ready);
        if (!piece)
            return;
        n->ready += piece;
    }
}

// The node entry for 'node_id', made if there is room. NULL when the table is
// full - a bus carries more ids than one bridge port is asked to reassemble.
static struct bridge_can_node *
bridge_can_node_get(struct bridge_can_port *c, uint32_t node_id)
{
    int i;
    for (i = 0; i < BRIDGE_CAN_NODE_MAX; i++)
        if (c->nodes[i].node_id == node_id)
            return &c->nodes[i];
    for (i = 0; i < BRIDGE_CAN_NODE_MAX; i++) {
        struct bridge_can_node *n = &c->nodes[i];
        if (n->node_id)
            continue;
        n->node_id = node_id;
        n->len = n->ready = 0;
        return n;
    }
    return NULL;
}

// An admin answer heard on the bus: whatever a device sent on one of the two admin
// reply channels, one frame and one frame only, which is how a scan answer comes
// back. Copied here for the task; the frame is not a node's stream and has no unit
// framing to reassemble. The command byte is not read: this port has no table of
// them (mux.h), so any frame on those channels goes up and the host reads it.
//
// A frame that names nothing (empty, a remote frame) or one heard before the port
// was handed to the bridge is dropped and counted, since the channel asks for no
// receipt. Consumed either way: the id is an admin channel of the whole bus, not
// another device's data.
static int
bridge_can_admin_answer(struct bridge_can_port *c, struct canbus_msg *msg)
{
    uint_fast8_t len = CANMSG_DATA_LEN(msg);
    if (c->port <= 0 || (msg->id & CANMSG_ID_RTR) || !len) {
        c->rx_ignored++;
        return 1;
    }
    irqstatus_t flag = irq_save();
    uint8_t tail = c->admin.tail;
    uint8_t next = (tail + 1) % BRIDGE_CAN_ADMIN_FRAMES;
    if (next == c->admin.head) {
        c->rx_overrun++;
        irq_restore(flag);
        return 1;
    }
    memcpy(c->admin.data[tail], msg->data, len);
    c->admin.len[tail] = len;
    c->admin.arb[tail] = msg->id;
    c->admin.tail = next;
    irq_restore(flag);
    sched_wake_tasks();
    return 1;
}

// A frame heard on the bus (canbus.c, from the driver's interrupt). A frame of a
// node behind this port is one more slice of that node's stream; every other id
// on the bus is somebody else's traffic and is not this port's to consume.
int
bridge_can_process_data(int ctrl, struct canbus_msg *msg)
{
    if (ctrl < 0 || ctrl >= BRIDGE_CAN_CONTROLLERS)
        return 0;
    struct bridge_can_port *c = &bridge_can[ctrl];
    // A controller this build offers but nobody opened: a candidate sits on no
    // bus until a port does, so nothing on it is this backend's.
    if (!c->owner)
        return 0;
    if (msg->id == MUX_ADMIN_REPLY || msg->id == MUX_ADMIN_UNICAST_REPLY)
        return bridge_can_admin_answer(c, msg);
    // A device behind the port answers on its **reply** arb (mux_reply_arb_id),
    // which is also the only half of the bus the port's filter lets in: an even
    // arb of the band is a master on the same bus writing to a device, and the
    // arb is the address, so it is not this port's traffic to reassemble.
    uint32_t node_id = mux_is_reply_arb(msg->id)
        ? mux_node_id_from_arb(msg->id) : 0;
    if (!node_id)
        return 0;
    // An id of this port's band, but with nobody to hand it to: not yet attached
    // to the bridge, no room in the table, or a remote frame (which carries no
    // data to reassemble). Consumed either way - it was addressed to a device of
    // this bus, not to this build's own node.
    if (c->port <= 0 || (msg->id & CANMSG_ID_RTR)) {
        c->rx_ignored++;
        return 1;
    }
    struct bridge_can_node *n = bridge_can_node_get(c, node_id);
    uint_fast8_t len = CANMSG_DATA_LEN(msg);
    if (!n) {
        // No buffer left to reassemble this id in: the frame is dropped and
        // counted (the table is sized for the devices a host names on one bus).
        c->rx_overrun++;
        return 1;
    }
    if (n->len + len > BRIDGE_CAN_NODE_BUF) {
        // A piece that cannot complete in the buffer it is being reassembled
        // in. There is no resynchronisation **inside** a piece, so the unfinished
        // tail goes and that node's stream starts over with the next frame - but
        // the whole pieces already judged stay: they are the task's to hand up,
        // and losing them would lose answers the host is waiting for.
        c->rx_overrun++;
        if (n->len > n->ready)
            n->len = n->ready;
        if (n->len + len > BRIDGE_CAN_NODE_BUF)
            return 1;
    }
    memcpy(&n->buf[n->len], msg->data, len);
    n->len += len;
    bridge_can_judge(n);
    if (n->ready)
        sched_wake_tasks();
    return 1;
}

// Hand the whole pieces one port's nodes have assembled to the router, one port
// at a time. Run from a task: the router buffers and scans a whole unit and must
// not nest in an interrupt, and it is handed one piece at a time so the
// interrupts-off section stays short.
static void
bridge_can_drain_port(struct bridge_can_port *c)
{
    int index = c->port - 1;
    if (index < 0)
        return;
    // The admin answers first, each as the one whole unit the router knows them
    // by (mux_admin_unit): the header naming the channel it was heard on, then the
    // marker and the bytes the device sent - the same shape an admin unit going
    // down has, so every device's answer reads as one CAN frame's data either way.
    // Built here rather than in the interrupt - framing is not the interrupt's work
    // - and handed over outside the lock, the way the nodes' units are.
    uint8_t unit[MUX_HEADER_BYTES + 1 + 8];
    // A node's piece, headed: the longest piece is a katapult block
    // (MUX_TUNNEL_FRAME_MAX), and the header is this port's framing.
    uint8_t node_unit[MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX];
    for (;;) {
        irqstatus_t flag = irq_save();
        uint8_t head = c->admin.head;
        if (head == c->admin.tail) {
            irq_restore(flag);
            break;
        }
        uint_fast8_t frame_len = c->admin.len[head];
        uint32_t arb = c->admin.arb[head];
        uint8_t frame[8];
        memcpy(frame, c->admin.data[head], frame_len);
        c->admin.head = (head + 1) % BRIDGE_CAN_ADMIN_FRAMES;
        irq_restore(flag);
        uint_fast8_t len = mux_admin_unit(unit, sizeof(unit), arb
                                          , frame, frame_len);
        if (len)
            bridge_port_input(index, unit, len);
        else
            c->rx_ignored++;   // cannot be framed: nothing to forward
    }
    int i;
    for (i = 0; i < BRIDGE_CAN_NODE_MAX; i++) {
        struct bridge_can_node *n = &c->nodes[i];
        if (!n->node_id || !n->ready)
            continue;
        // Take the whole pieces out and give the node's space back to the
        // interrupt; the router is called with the copy, outside the lock.
        irqstatus_t flag = irq_save();
        uint16_t ready = n->ready;
        memcpy(bridge_can_handover, n->buf, ready);
        memmove(n->buf, &n->buf[ready], n->len - ready);
        n->len -= ready;
        n->ready = 0;
        irq_restore(flag);
        // The bus carries no unit framing - the arb is the address, and
        // bridge_can_process_data has already taken it off - so a piece that is
        // a **bare frame** gets the header the router reads back: the reply arb
        // of the node the frames came up under, and the piece behind it, exactly
        // the unit a device behind a USART port writes for itself (mux.c
        // mux_out_header).
        //
        // A device that already writes units (CONFIG_MUX_CAN: canserial.c's
        // console_sendf heads its own frames) sends one that way, and there the
        // piece **is** the unit: handing it up unchanged is what keeps the router
        // from reading two headers as one frame.
        uint32_t arb = mux_reply_arb_id(n->node_id);
        size_t off = 0;
        while (off < ready) {
            size_t piece = bridge_can_piece_len(&bridge_can_handover[off]
                                                , ready - off);
            if (!piece) {
                // Unreachable: the copy ends on pieces the judge already cut. A
                // byte nobody can frame is counted, never skipped silently.
                c->rx_ignored++;
                break;
            }
            if (piece == 1) {
                // A byte that begins nothing: dropped here, where the node
                // boundary is known, rather than handed up as a frame.
                c->rx_ignored++;
                off++;
                continue;
            }
            if (bridge_can_handover[off] & 0x80) {
                // The device headed its own unit: pass it through whole.
                bridge_port_input(index, &bridge_can_handover[off], piece);
                off += piece;
                continue;
            }
            uint_fast8_t header = mux_encode_header(node_unit, arb
                                                    , bridge_can_handover[off]);
            if (!header) {
                c->rx_ignored++;
                off += piece;
                continue;
            }
            memcpy(&node_unit[header], &bridge_can_handover[off], piece);
            bridge_port_input(index, node_unit, header + piece);
            off += piece;
        }
    }
}

void
bridge_can_task(void)
{
    int ctrl;
    for (ctrl = 0; ctrl < BRIDGE_CAN_CONTROLLERS; ctrl++)
        bridge_can_drain_port(&bridge_can[ctrl]);
}
DECL_TASK(bridge_can_task);


/****************************************************************
 * The port's seam (port.h, answered for this backend by bridge_port.c)
 ****************************************************************/

// Open the CAN candidate 'slot' for 'p' at 'bitrate' bits per second. The rate
// is the port's own, not the build's: the host picks it when it creates the port
// (config_can), and the controller is set to it before the port's filters are
// armed - a filter armed first would be a filter on a bus this controller has no
// bit time for yet.
//
// The slot picks the candidate out of BRIDGE_CAN_PORTS (a controller and its
// pins); the dispatcher has already taken the UART candidates off the number.
// One controller is one bus, so a slot beyond this build's list names no wire,
// and a second candidate of a controller that is already open is busy - even
// when its own pins are free (the port takes the whole controller, not a pin
// pair).
enum port_open_result
bridge_can_open(struct port_s *p, uint32_t bitrate, int slot)
{
    int ctrl = canhw_port_ctrl(slot);
    if (ctrl < 0 || ctrl >= BRIDGE_CAN_CONTROLLERS)
        return PORT_OPEN_NO_DEVICE;
    struct bridge_can_port *c = &bridge_can[ctrl];
    if (c->owner)
        return PORT_OPEN_BUSY;
    // The pins, the clock and the vectors first: a controller with no clock has
    // no register to write a bit time into. A rate this clock cannot represent
    // leaves the candidate's pins muxed and the controller idle - the object is
    // not opened, so nothing on this bus is this port's yet.
    canhw_port_connect(slot);
    if (!bitrate || canhw_set_rate_ctrl(ctrl, bitrate) < 0)
        return PORT_OPEN_BAD_BAUD;
    c->owner = p;
    c->ctrl = ctrl;
    c->port = 0;
    c->tx_head = c->tx_tail = 0;
    c->tx_busy = 0;
    c->admin.head = c->admin.tail = 0;
    int i;
    for (i = 0; i < BRIDGE_CAN_NODE_MAX; i++) {
        c->nodes[i].node_id = 0;
        c->nodes[i].len = 0;
        c->nodes[i].ready = 0;
    }
#if CONFIG_CANBUS_FILTER_MULTI
    // The whole device band, reply ids only: two banks cover 0x101..0x1ff and
    // 0x201..0x2ff (the mask pins bits 10..8 and bit 0, so the command id of a
    // node is not heard and neither is anything off the band). The port is the
    // demultiplexer of this bus - every id it comes to hear is learned from the
    // traffic these banks let in - so the band is what it needs, not one id per
    // device: an id learned from the wire cannot be what the filter was waiting
    // for.
    if (canhw_add_filter_ctrl(ctrl, MUX_ARB_BASE + 1, 0x701) < 0
        || canhw_add_filter_ctrl(ctrl, 2 * MUX_ARB_BASE + 1, 0x701) < 0
        // The admin answer id: every unassigned device answers there, so it is
        // exactly one id and no mask, and a device that has no id yet is what
        // this port has to hear to be able to give it one. The unicast reply is
        // the same kind of id one channel over - the answer to a scan that named
        // a device by node id - so it is armed next to it.
        || canhw_add_filter_ctrl(ctrl, MUX_ADMIN_REPLY, 0x7FF) < 0
        || canhw_add_filter_ctrl(ctrl, MUX_ADMIN_UNICAST_REPLY, 0x7FF) < 0)
        shutdown("bridge CAN port: no filter bank for the device band");
#else
    // Without the capability the port cannot hear the devices behind it at all,
    // so it can neither be routed to nor scanned for: a configuration that reads
    // as working and never does, so refuse it here.
    shutdown("bridge CAN port: cannot listen to the devices on its bus"
             " (CONFIG_CANBUS_FILTER_MULTI is off)");
#endif
    return PORT_OPEN_OK;
}

int
bridge_can_owns(const struct port_s *p)
{
    return bridge_can_of(p) != NULL;
}

#if CONFIG_BRIDGE
// The router's write hook: one blob - a unit - sent whole on the address its
// header names. An admin frame behind the header is one CAN admin frame's data
// behind a marker (mux.h), so the marker is stripped and the data goes out on the
// arb the header named - the same address, the same bytes, and no command table
// read on the way.
static int
bridge_can_write(void *ctx, const uint8_t *data, size_t len)
{
    struct bridge_can_port *c = bridge_can_of(ctx);
    if (!c)
        return -1;
    uint32_t arb;
    uint_fast8_t consumed;
    if (!len)
        return 0;
    if (mux_decode_header(data, len, &arb, &consumed)
        != MUX_HEADER_COMPLETE) {
        // A blob with no header cannot be this port's: a CAN port is always a
        // default one, so the router writes header + frame here and never a bare
        // frame. Dropped, never blocked on.
        c->tx_unaddressed++;
        return -1;
    }
    // A unit: its header is this port's framing, so the frame after it is what
    // goes on the wire, under the address the header named.
    data += consumed;
    len -= consumed;
    if (len && (data[0] & MUX_ADMIN_FLAG)) {
        // An admin frame: the marker is the serial wire's, and the bus carries
        // the data alone. A frame longer than one CAN frame cannot travel here
        // (the bus has 8 data bytes) and is dropped and counted rather than cut
        // - a prefix would be a different command.
        uint_fast8_t frame_len = mux_admin_frame_len(data[0]);
        uint_fast8_t dlc = data[0] & MUX_ADMIN_LEN_MASK;
        if (!frame_len || frame_len != len || dlc > 8) {
            c->tx_too_long++;
            return -1;
        }
        return bridge_can_tx_blob(c, arb, data + 1, dlc);
    }
    return bridge_can_tx_blob(c, arb, data, len);
}

// The router's rate hook (bridge.h set_rate): the bus's bitrate is a port's rate
// too, and the controller can be re-timed in place (canhw_set_rate_ctrl, which
// enters initialisation mode and puts the filter banks it holds back afterwards),
// so a node id the port was already listening for is not lost to the change.
// Frames already queued go out at the new bit time, which is the only thing a
// bitrate change touches: the frames themselves are the same frames.
static int
bridge_can_set_rate(void *ctx, uint32_t rate)
{
    struct bridge_can_port *c = bridge_can_of(ctx);
    if (!c || !rate)
        return -1;
    return canhw_set_rate_ctrl(c->ctrl, rate) < 0 ? -1 : 0;
}

static const struct bridge_port_ops bridge_can_ops = {
    .write = bridge_can_write,
    // CAN has no electrical reset line, and the router has no reset command any
    // more either: the port-level family is gone, so this stays NULL.
    .reset = NULL,
    // No node_id hook: this port hears the whole device band from the moment it
    // opens (bridge_can_open), so an id learned about it changes the routing
    // table and nothing on the wire.
    .set_rate = bridge_can_set_rate,
};

const struct bridge_port_ops *
bridge_can_port_ops(struct port_s *p)
{
    (void)p;
    return &bridge_can_ops;
}

// The bridge took this object as the port with this index; the task feeds the
// units it assembles under it. The index belongs to the object that opened the
// controller.
void
bridge_can_set_port(struct port_s *p, int index)
{
    struct bridge_can_port *c = bridge_can_of(p);
    if (c)
        c->port = index + 1;
}
#endif // CONFIG_BRIDGE
