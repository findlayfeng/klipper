// The serial mux: unit headers, the admin frames, and the device half
//
// The device half of the serial mux (see mux.h for what a unit is and where the
// specification lives). This file owns the encoding and decoding - the checked
// two-byte header, the marked frame every admin command rides, and the units the
// admin channels carry - and the device half that uses them: the identity and
// node id a device answers with, the admin channels it replies on, the
// id-collision rule, and the in-place resolution of an incoming stream.
//
// Copyright (C) 2026  Feng Cheng <i@pfeng.top>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy, memcmp
#include "autoconf.h" // CONFIG_MUX_SERIAL, CONFIG_BRIDGE
#include "bridge.h" // bridge_admin_unit
#include "command.h" // MESSAGE_*, MESSAGE_SYNC
#include "generic/misc.h" // bootloader_request, mcu_restart
#include "mux.h" // the mux unit format
#include "sched.h" // shutdown

// How a console hands this function its bytes depends on the build. With
// CONFIG_SERIAL_RX_RING every carrier that can cross a wrap on its own - the
// byte-by-byte UART interrupt (generic/serial_irq.c), a short USB packet
// (generic/usb_cdc.c), a CAN frame (generic/canserial.c) - appends to a ring
// instead, and one whole unit (header plus the longest tunnel block,
// RX_WINDOW_MAX bytes) is linearised into a window before this function sees
// it. The moves below then no longer grow with what has piled up.
//
// The architectures that keep the linear buffer (the option is off there) still
// pay them, and the two rules that make that path safe hold for every caller:
//
//  - A raw frame is not a unit. mux_input() hands an unheaded frame straight to
//    the parser, so a frame of up to MESSAGE_MAX bytes may sit at the front of
//    the buffer beside an unfinished unit, and the buffer has to hold both.
//  - The critical section may not grow. The caller masks interrupts across the
//    moves that follow a partial unit, so nothing here may look past the unit
//    it resolves.

// The header is a shortened Hamming code: eighteen data bits and five check
// bits over twenty-three positions, the parity positions being the powers of
// two and the data bits sitting in every other position. Positions 24 to 31 -
// what a full thirty-one-bit code would add - are what the shortened code drops.
//
// The eighteen data bits are the unit's arbitration id (a0..a9) and the frame
// body's first byte (f0..f7). That byte is on the wire anyway - a klipper
// frame's length, a katapult block's tag, an admin frame's marker - so folding it
// into the codeword costs no byte, and "what this unit carries and how long it
// is" comes under the same check as the address.
//
// The point of it is detection, never correction: the columns of the
// parity-check matrix are the twenty-three positions, so they are distinct and
// non-zero, the minimum distance is three, and every one- or two-bit error
// changes the syndrome. The frame body's CRC does not cover the header, so a
// flipped bit that landed on another legal id would otherwise hand one MCU
// another's command - and a flipped length byte would cut the unit in the wrong
// place, ahead of the CRC that could have said so.
#define MUX_HEADER_CODE_BITS 23
#define MUX_HEADER_DATA_BITS 18
#define MUX_HEADER_CHECK_BITS 5
#define MUX_HEADER_ARB_BITS 10

// Where each data bit sits: the arbitration id's bits 0..9 in a0..a9, the frame
// body's first byte's bits 0..7 after them in f0..f7.
static const uint8_t mux_data_positions[MUX_HEADER_DATA_BITS] =
    { 3, 5, 6, 7, 9, 10, 11, 12, 13, 14, 15, 17, 18, 19, 20, 21, 22, 23 };
static const uint8_t mux_check_positions[MUX_HEADER_CHECK_BITS] =
    { 1, 2, 4, 8, 16 };

// The data bits as one value: the arbitration id, the frame body's first byte
// above it.
static uint32_t
mux_data_value(uint32_t arb, uint8_t first)
{
    return arb | ((uint32_t)first << MUX_HEADER_ARB_BITS);
}

// The codeword for those data bits: each one set at its position, plus the check
// bits that make every column of the parity-check matrix sum to even. A codeword
// is held one bit per position (`code & (1UL << position)`, positions 1..=23),
// which is the shape the syndrome reads.
static uint32_t
mux_codeword(uint32_t data)
{
    uint32_t code = 0;
    uint_fast8_t bit;
    for (bit = 0; bit < MUX_HEADER_DATA_BITS; bit++) {
        if (data & (1UL << bit))
            code |= 1UL << mux_data_positions[bit];
    }
    uint_fast8_t check;
    for (check = 0; check < MUX_HEADER_CHECK_BITS; check++) {
        // This check bit covers the positions whose own encoding has the bit
        // set; it is set to make that group, plus itself, even.
        int covered = 0;
        for (bit = 0; bit < MUX_HEADER_DATA_BITS; bit++) {
            if ((mux_data_positions[bit] >> check) & 1 && (data & (1UL << bit)))
                covered++;
        }
        if (covered % 2)
            code |= 1UL << mux_check_positions[check];
    }
    return code;
}

// The syndrome of a codeword: the exclusive-or of the positions of its set
// bits, zero exactly for a well-formed codeword. A one-bit error leaves the
// flipped position, a two-bit error the exclusive-or of the two; non-zero
// either way, because the positions are distinct and non-zero.
static uint8_t
mux_syndrome(uint32_t code)
{
    uint8_t syndrome = 0;
    uint_fast8_t position;
    for (position = 1; position <= MUX_HEADER_CODE_BITS; position++) {
        if (code & (1UL << position))
            syndrome ^= position;
    }
    return syndrome;
}

// The syndrome of a header as it came off the wire: the data bits the prefix
// bytes and the frame body's first byte hold, with the check bits as they
// arrived rather than as the data bits call for them. Zero exactly when the two
// agree.
static uint8_t
mux_wire_syndrome(const uint8_t *buf)
{
    uint32_t arb = ((uint32_t)(buf[0] & 0x7f) << 3) | (buf[1] & 7);
    uint32_t code = mux_codeword(mux_data_value(arb, buf[2]));
    uint_fast8_t check;
    for (check = 0; check < MUX_HEADER_CHECK_BITS; check++) {
        uint32_t position = 1UL << mux_check_positions[check];
        if (buf[1] & (0x80 >> check))
            code |= position;
        else
            code &= ~position;
    }
    return mux_syndrome(code);
}

// The check bits of a codeword as the second wire byte holds them: C0 highest,
// C4 lowest.
static uint8_t
mux_check_bits(uint32_t code)
{
    uint8_t checks = 0;
    uint_fast8_t check;
    for (check = 0; check < MUX_HEADER_CHECK_BITS; check++) {
        if (code & (1UL << mux_check_positions[check]))
            checks |= 1 << (MUX_HEADER_CHECK_BITS - 1 - check);
    }
    return checks;
}

// Encode an arbitration id and the frame body's first byte as the two bytes
// that go on the wire, answering how many were written (0 for an id in the
// reserved band, which names no address: a programming error, so nothing is put
// on the wire).
//
// The leading 0x80 is the framing kept from the variable-length encoding this
// replaces: it is what makes the two-byte boundary unambiguous on the stream,
// and it is also what tells a unit from a raw frame. Nothing on the second byte
// is a delimiter - every bit of it is a check bit or part of the id.
//
// `first` is the frame body's first byte, which the check bits cover: it has to
// be here, so a caller writes the frame first and the header over the bytes it
// reserved in front of it (mux_out_header, mux_admin_unit).
uint_fast8_t
mux_encode_header(uint8_t *buf, uint32_t arb, uint8_t first)
{
    if (arb >= MUX_HEADER_RESERVED_FIRST)
        return 0;
    uint32_t code = mux_codeword(mux_data_value(arb, first));
    buf[0] = 0x80 | ((arb >> 3) & 0x7f);
    buf[1] = (mux_check_bits(code) << 3) | (arb & 7);
    return MUX_HEADER_BYTES;
}

// Decode the frame header at the front of the buffer.
//
// A first byte without the framing bit is not a header whatever the bytes behind
// it hold: that keeps the two-byte boundary unambiguous, and the second byte has
// no framing bit left for the same reason - it is all check bits and id.
enum mux_header_scan
mux_decode_header(const uint8_t *buf, uint_fast8_t len
                  , uint32_t *arb, uint_fast8_t *consumed)
{
    if (len < MUX_HEADER_SCAN_BYTES)
        return MUX_HEADER_NEED_MORE;
    if (!(buf[0] & 0x80))
        return MUX_HEADER_INVALID;
    if (mux_wire_syndrome(buf))
        return MUX_HEADER_INVALID;
    uint32_t id = ((uint32_t)(buf[0] & 0x7f) << 3) | (buf[1] & 7);
    if (id >= MUX_HEADER_RESERVED_FIRST)
        return MUX_HEADER_INVALID;
    *arb = id;
    *consumed = MUX_HEADER_BYTES;
    return MUX_HEADER_COMPLETE;
}

// The arbitration ids of a node id, as CAN's can_get_nodeid/can_decode_nodeid
// spell them for its single-byte node id.
uint32_t
mux_arb_id(uint32_t nodeid)
{
    if (nodeid < 1 || nodeid > MUX_MAX_NODE_ID)
        return 0;
    return MUX_ARB_BASE + 2 * nodeid;
}

uint32_t
mux_reply_arb_id(uint32_t nodeid)
{
    uint32_t arb = mux_arb_id(nodeid);
    return arb ? arb + 1 : 0;
}

uint32_t
mux_node_id_from_arb(uint32_t arb)
{
    if (arb < MUX_ARB_BASE + 2
        || arb > MUX_ARB_BASE + 2 * MUX_MAX_NODE_ID + 1)
        return 0;
    return (arb - MUX_ARB_BASE) >> 1;
}

int
mux_is_reply_arb(uint32_t arb)
{
    return mux_node_id_from_arb(arb) && ((arb - MUX_ARB_BASE) & 1);
}

// The length of the admin frame that starts with `first`, or 0 for a byte that
// starts none: a marker of MUX_ADMIN_FLAG alone names no data, and a frame's
// data always begins with its command byte.
uint_fast8_t
mux_admin_frame_len(uint8_t first)
{
    if (!(first & MUX_ADMIN_FLAG))
        return 0;
    uint_fast8_t len = first & MUX_ADMIN_LEN_MASK;
    if (!len || len > MUX_ADMIN_DATA_MAX)
        return 0;
    return 1 + len;
}

// Whether `frame` is a whole admin frame, and the bytes behind its marker.
//
// The length the marker names has to be exactly what is present: a frame cut
// short would hand the reader a command whose arguments are still arriving.
int
mux_parse_admin(const uint8_t *frame, uint_fast8_t frame_len
                , struct mux_admin *out)
{
    if (!frame_len)
        return 0;
    uint_fast8_t len = mux_admin_frame_len(frame[0]);
    if (len != frame_len)
        return 0;
    out->args = &frame[1];
    out->args_len = len - 1;
    return 1;
}

// Build `[0x80 | args_len][args]`, answering its length or 0 when it names no
// bytes or does not fit.
uint_fast8_t
mux_admin_frame(uint8_t *buf, uint_fast8_t buf_size
                , const uint8_t *args, uint_fast8_t args_len)
{
    if (!args_len || args_len > MUX_ADMIN_DATA_MAX || 1 + args_len > buf_size)
        return 0;
    buf[0] = MUX_ADMIN_FLAG | args_len;
    memcpy(&buf[1], args, args_len);
    return 1 + args_len;
}

// Build a whole unit: the header naming `arb`, then the admin frame above.
// The frame is built first and the header over the bytes reserved for it,
// because the header's check bits cover the frame's first byte.
uint_fast8_t
mux_admin_unit(uint8_t *buf, uint_fast8_t buf_size, uint32_t arb
               , const uint8_t *args, uint_fast8_t args_len)
{
    if (buf_size <= MUX_HEADER_BYTES)
        return 0;
    uint_fast8_t frame = mux_admin_frame(&buf[MUX_HEADER_BYTES]
                                         , buf_size - MUX_HEADER_BYTES
                                         , args, args_len);
    if (!frame)
        return 0;
    uint_fast8_t header = mux_encode_header(buf, arb, buf[MUX_HEADER_BYTES]);
    if (!header)
        return 0;
    return header + frame;
}

// The broadcast that tells the device with `uuid` to take `nodeid` - the same
// `[cmd][uuid][nodeid]` body CAN's admin message carries.
uint_fast8_t
mux_set_node_id(uint8_t *buf, uint_fast8_t buf_size
                , const uint8_t *uuid, uint32_t nodeid)
{
    if (!mux_arb_id(nodeid))
        return 0;
    uint8_t args[1 + MUX_UUID_LEN + 1];
    args[0] = MUX_CMD_SET_KLIPPER_NODEID;
    memcpy(&args[1], uuid, MUX_UUID_LEN);
    args[1 + MUX_UUID_LEN] = nodeid;
    return mux_admin_unit(buf, buf_size, MUX_ADMIN_LISTEN, args, sizeof(args));
}

// An unassigned device's answer to a scan: its uuid, and - in the builds that
// send one - the application byte saying what it runs. A device that sends no
// byte is read as Klipper, so this one does not (the shorter of the two shapes
// the host accepts).
//
// `arb` is where the answer goes, and it is also the answer's shape: on
// MUX_ADMIN_REPLY (a scan on the broadcast channel) no device is named, so the
// frame is `[0x20][uuid]` alone and `nodeid` is not written; on
// MUX_ADMIN_UNICAST_REPLY (one pointed at this device) the answering device's own
// id comes first - `[nodeid][0x20][uuid]` - because every bridge fans the answer
// upward and the host has to be able to tell the boards apart from the frames
// alone.
//
// The buffer a caller builds this in has room for the longest answer either
// channel can carry: MUX_HEADER_BYTES + 1 (the marker) + MUX_ADMIN_DATA_MAX data
// bytes, which holds the unicast answer's extra id byte with room to spare.
uint_fast8_t
mux_need_nodeid(uint8_t *buf, uint_fast8_t buf_size, uint32_t arb
                , uint32_t nodeid
                , const uint8_t *uuid, int with_app, uint8_t app)
{
    uint8_t args[1 + 1 + MUX_UUID_LEN + 1];
    uint_fast8_t args_len = 0;
    if (arb == MUX_ADMIN_UNICAST_REPLY)
        args[args_len++] = nodeid;
    args[args_len++] = MUX_RESP_NEED_NODEID;
    memcpy(&args[args_len], uuid, MUX_UUID_LEN);
    args_len += MUX_UUID_LEN;
    if (with_app)
        args[args_len++] = app;
    return mux_admin_unit(buf, buf_size, arb, args, args_len);
}


/****************************************************************
 * The device half
 ****************************************************************/

// The identity the host assigned (or the chip id the micro-controller derived),
// and the node id this device answers on. All zeros and 0 mean "nothing yet":
// an unnamed device, told apart by nothing and addressed by nobody.
static uint8_t mux_identity[MUX_UUID_LEN];
static uint32_t mux_assigned;

#if CONFIG_MUX && !CONFIG_MUX_CAN
// The identity question, answered the way a CAN node answers it
// (`generic/canserial.c`): this device's six-byte uuid and the node id it has
// adopted. Same command name, same reply, so one host code path covers every
// id-addressed device - and the old name stays declared as an alias for hosts
// that predate the rename.
void
command_get_mcu_id(uint32_t *args)
{
    sendf("canbus_id canbus_uuid=%.*s canbus_nodeid=%u"
          , MUX_UUID_LEN, mux_uuid(), mux_node_id());
}
DECL_COMMAND_FLAGS(command_get_mcu_id, HF_IN_SHUTDOWN, "get_mcu_id");
DECL_COMMAND_FLAGS(command_get_mcu_id, HF_IN_SHUTDOWN, "get_canbus_id");
#endif // CONFIG_MUX && !CONFIG_MUX_CAN

void
mux_set_uuid(const uint8_t *uuid)
{
    memcpy(mux_identity, uuid, MUX_UUID_LEN);
}

const uint8_t *
mux_uuid(void)
{
    return mux_identity;
}

uint32_t
mux_node_id(void)
{
    return mux_assigned;
}

// Adopt 'nodeid' as the address this device answers on.
//
// The segment the id may come from follows from what this instance **is**, not
// from how it was built: an instance that carries downstream ports is a bridge of
// the protocol's tree and takes an id from the segment reserved for bridges
// (mux.h MUX_BRIDGE_ID_MAX), while one that carries none is a device behind
// someone else's bridge and takes any addressable id. Every mux build carries the
// router (CONFIG_BRIDGE comes with the mux half, src/Kconfig), so the build flag
// says nothing about the role - a mux build is also what a named downstream device
// runs - and the segment is therefore enforced against the port table
// (bridge_carries_ports) here, and at the other end of that role in bridge.c
// bridge_add_port.
static void
mux_adopt_id(uint32_t nodeid)
{
#if CONFIG_BRIDGE
    if (bridge_carries_ports()) {
        if (nodeid < 1 || nodeid > MUX_BRIDGE_ID_MAX)
            shutdown("bridge: a bridge's node id must be 1..=4"
                     " (the bridge segment)");
    }
#endif
    mux_assigned = nodeid;
}

// Adopt a node id another layer already accepted (generic/canserial.c's admin
// frame is where a CAN build hears one). The device half answers, heads and
// routes by this value, so it has to be the same number.
void
mux_set_assigned(uint32_t nodeid)
{
    mux_adopt_id(nodeid);
}

// What our own frames go out with: the reply header, or nothing while this
// device has no node id (bare frames, the old wire format).
uint_fast8_t
mux_out_header(uint8_t *buf, uint8_t first)
{
    if (!mux_assigned)
        return 0;
    return mux_encode_header(buf, mux_reply_arb_id(mux_assigned), first);
}

// The room a frame leaves in front of itself for that header. A writer asks this
// before the frame is encoded and compares it with what mux_out_header answers:
// a difference means a node id arrived in between, so the frame no longer fits
// the room it left and is dropped rather than sent unreadable.
uint_fast8_t
mux_out_header_len(void)
{
    return mux_assigned ? MUX_HEADER_BYTES : 0;
}

// A REQUEST_BOOTLOADER that reached this device: ask for the bootloader the way
// CAN's CANBUS_CMD_REQUEST_BOOTLOADER does (generic/canserial.c). What said the
// command was for this device has done its work by the time this runs - the uuid
// it named (the broadcast form) or the id byte it carried (the unicast form) - so
// neither is read here. A build with no bootloader simply does nothing, the same
// no-op canserial.c makes without the config.
static void
mux_process_request_bootloader(void)
{
    if (!CONFIG_HAVE_BOOTLOADER_REQUEST)
        return;
    bootloader_request();
}

// One unit that arrived on the broadcast channel (MUX_ADMIN_LISTEN): the scan
// answer and the two commands about a device that has no id yet.
//
// A device that has no node id answers the discovery broadcast with its identity
// and adopts the id it is handed when the assignment names that identity. The
// commands that name a device other than this one are ignored: one broadcast
// reaches every device behind every port, and only the one that was named acts.
//
// Nothing here names a device by node id: the commands that do have the unicast
// channel of their own (mux_unicast_unit), which is where a restart went.
static void
mux_broadcast_unit(uint8_t *frame, uint_fast8_t frame_len)
{
    struct mux_admin admin;
    if (!mux_parse_admin(frame, frame_len, &admin))
        // No admin frame here: nothing reads the marker byte as one.
        return;
    uint8_t out[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
    uint32_t nodeid;
    switch (admin.args[0]) {
    case MUX_CMD_QUERY_UNASSIGNED:
        if (mux_assigned)
            // An addressed device stays quiet, which is what makes a scan list
            // the boards a config still has to name. (Named by its id it does
            // answer - mux_unicast_unit.)
            return;
        uint_fast8_t n = mux_need_nodeid(out, sizeof(out), MUX_ADMIN_REPLY, 0
                                         , mux_identity, 0, 0);
        if (n)
            mux_send(out, n);
        return;
    case MUX_CMD_SET_KLIPPER_NODEID:
        if (admin.args_len < 1 + MUX_UUID_LEN + 1)
            return;
        nodeid = admin.args[1 + MUX_UUID_LEN];
        if (!memcmp(&admin.args[1], mux_identity, MUX_UUID_LEN)) {
            // Ours: adopt it. Idempotent, and an id the wire cannot address is
            // not adopted at all (there is no header to answer on).
            if (mux_arb_id(nodeid))
                mux_adopt_id(nodeid);
            return;
        }
        if (nodeid && nodeid == mux_assigned)
            // Someone else was handed the id we already answer on: the CAN
            // rule, spelled the same way (generic/canserial.c:can_id_conflict) -
            // give it up and say so, rather than answer for two boards.
            goto conflict;
        return;
    case MUX_CMD_REQUEST_BOOTLOADER:
        // [0x02][uuid]: the broadcast form names the board by uuid, because the
        // one this command is for may have no id yet - a device parked in its
        // bootloader answers no scan and has an id nothing knows.
        if (admin.args_len < 1 + MUX_UUID_LEN
            || memcmp(&admin.args[1], mux_identity, MUX_UUID_LEN))
            return;
        mux_process_request_bootloader();
        return;
    default:
        return;
    }
conflict:
    mux_assigned = 0;
    shutdown("Another node assigned this ID");
}

// One unit that arrived on the unicast channel (MUX_ADMIN_UNICAST): a command
// whose frame names the device it is for.
//
// Its first data byte is the target's node id and the bytes after it are the
// command, exactly the admin frame the broadcast channel carries - so the two
// channels share the table and differ only in how a device is named. Naming it in
// the frame is what makes the fan-out safe: every bridge between forwards the
// unit to every port, and each device decides here whether the id is its own.
//
// A device the id does not name stays **silent** - it neither acts nor answers,
// and it does not shut down either: that silence is the whole of the addressing.
// MUX_BROADCAST_ID names every device, the ones with no id yet included.
static void
mux_unicast_unit(uint8_t *frame, uint_fast8_t frame_len)
{
    struct mux_admin admin;
    if (!mux_parse_admin(frame, frame_len, &admin))
        // No admin frame here: the marker byte is not one.
        return;
    if (admin.args_len < 2)
        return;                     // no command behind the id
    uint32_t nodeid = mux_node_id();
    uint32_t target = admin.args[0];
    if (target != MUX_BROADCAST_ID && (!nodeid || target != nodeid))
        return;                     // not this device: silence, no answer
    // What follows the id byte is the admin frame the device acts on, with the
    // command in the position both channels agree on.
    struct mux_admin cmd = { .args = &admin.args[1]
                             , .args_len = admin.args_len - 1 };
    switch (cmd.args[0]) {
    case MUX_CMD_QUERY_UNASSIGNED: {
        // The pointed scan: the frame named this device, so it answers whatever
        // its node id is - the broadcast's "the id-less ones only" rule is the
        // other channel's. The answer goes out on the channel's reply id with
        // this device's id first, which is what the host's attach handshake
        // reads.
        uint8_t out[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
        uint_fast8_t n = mux_need_nodeid(out, sizeof(out)
                                         , MUX_ADMIN_UNICAST_REPLY, nodeid
                                         , mux_identity, 0, 0);
        if (n)
            mux_send(out, n);
        return;
    }
    case MUX_CMD_REQUEST_BOOTLOADER:
        mux_process_request_bootloader();
        return;
    case MUX_CMD_RESTART_DEVICE:
        // The other reset, and a different destination - restart the firmware
        // itself (mcu_restart, the body of the `reset` command) and come back
        // up, rather than wait in a bootloader.
        mcu_restart();
        return;
    default:
        return;
    }
}

// One unit that arrived with its header already decoded: what this device does
// with it. Answers MUX_UNIT_OURS for a frame addressed to us (the caller leaves
// it for the parser, its header stripped) and MUX_UNIT_CONSUMED for everything
// else.
enum mux_unit_result { MUX_UNIT_CONSUMED = 0, MUX_UNIT_OURS = 1 };

static int
mux_unit(uint32_t arb, uint8_t *frame, uint_fast8_t frame_len)
{
#if CONFIG_BRIDGE
    // The bridge reads every unit first (bridge.c bridge_admin_unit, the routing
    // rules): a unit for a device behind one of its ports is routed to that port,
    // both admin channels are fanned out, and an id no port claims is either this
    // instance's own (a device of the tree like any other) or an ordinary frame
    // still to be fanned out. What it answers 0 for is what this half still owns:
    // an admin unit (whose own copy of the command this half executes), a frame
    // for this device's own id, and a frame for the parser.
    if (bridge_admin_unit(arb, frame, frame_len))
        return MUX_UNIT_CONSUMED;
#endif
    if (arb == MUX_ADMIN_LISTEN) {
        mux_broadcast_unit(frame, frame_len);
        return MUX_UNIT_CONSUMED;
    }
    if (arb == MUX_ADMIN_UNICAST) {
        mux_unicast_unit(frame, frame_len);
        return MUX_UNIT_CONSUMED;
    }
    if (mux_assigned && arb == mux_arb_id(mux_assigned))
        // Our own device channel: only data frames arrive here, because every
        // admin command has a channel of its own now - so the frame is the
        // parser's, whatever byte it starts with.
        return MUX_UNIT_OURS;
    // Anything else addresses a device this one is not: the bridge routed it in
    // the rules above (and a degraded port gets its header stripped), while
    // without one there is nobody to hand the frame to, so it is dropped.
    return MUX_UNIT_CONSUMED;
}

// The katapult block contract (the MUX_TUNNEL_* defines and the length rule)
// lives in mux.h with the rest of the shared wire format; the bridge's degraded
// port read side (bridge.c bridge_port_scan) uses the same definitions to cut
// whole blocks out of that line.

// One block's length for its word count, or 0 when the count is past the
// limit - katapult's own rule, and the one host serial.rs mirrors.
size_t
mux_tunnel_frame_len(uint8_t word_cnt)
{
    size_t frame_len = (size_t)word_cnt * 4 + MUX_TUNNEL_FRAME_MIN;
    if (frame_len > MUX_TUNNEL_FRAME_MAX)
        return 0;
    return frame_len;
}

// The head at the front of the buffer, and what follows it.
//
// A stream carries two kinds of item and the first byte says which. With 0x80
// set it is a unit: its head is the two-byte unit header and the frame behind
// it is one this device may be addressed by. With 0x80 clear it is a raw
// klipper frame - what a path with one device on it, and the wire format that
// predates the mux, carries - and it has no head at all: its first byte is the
// length the frame parser will read. Answering both in the same pair (how much
// of the front is head, how much behind it is frame) is what lets one loop
// resolve either; the framing bit is the only thing told apart here, and it has
// to stay that way - read as headed, a raw frame is a bad header at every unit
// boundary and would be dropped a byte at a time.
//
// The frame behind a head is one of three: a klipper frame (its own length
// byte), a katapult block (a tag pair) or an admin frame (a marker byte, bit 7
// set - mux.h). The block and the admin frame are read first, because their
// first byte is in a range a klipper length never occupies.
struct mux_head {
    uint32_t arb;           // the id a unit addresses (no id for a raw frame)
    uint_fast8_t consumed;  // MUX_HEADER_BYTES, or 0 when there is no head
    size_t frame_len;       // what follows the head; 0 where the head is junk
};

// What reading the head found. `head` is meaningful for JUNK (drop its
// consumed bytes, there is no frame) and UNIT (consumed + frame_len bytes).
enum mux_head_scan {
    MUX_HEAD_PARTIAL,       // the buffer ends inside the head or the item
    MUX_HEAD_JUNK,          // the head alone is junk: drop it and rescan
    MUX_HEAD_RAW,           // a raw frame: the parser owns the bytes behind it
    MUX_HEAD_UNIT,          // a whole unit of frame_len bytes behind its head
};

static enum mux_head_scan
mux_head_scan(uint8_t *buf, size_t len, struct mux_head *head)
{
    if (!(buf[0] & 0x80)) {
        // No header: an ordinary frame, and the parser owns it. Nothing here
        // may hold it back - not even a length byte this loop would call too
        // short or too long, because the parser judges that itself and a frame
        // dropped here would be resynchronised by a rule it does not share.
        head->consumed = 0;
        head->frame_len = buf[0];
        return MUX_HEAD_RAW;
    }
    if (len < MUX_HEADER_SCAN_BYTES)
        return MUX_HEAD_PARTIAL;
    if (mux_decode_header(buf, MUX_HEADER_SCAN_BYTES, &head->arb
                          , &head->consumed) != MUX_HEADER_COMPLETE) {
        // A byte with the framing bit set that is not a header: no frame starts
        // that way either, so it is dropped and the parse resynchronises on the
        // next byte - the same policy the frame parser applies to a block it
        // cannot read.
        head->consumed = 1;
        head->frame_len = 0;
        return MUX_HEAD_JUNK;
    }
    if (len < (size_t)head->consumed + 1)
        return MUX_HEAD_PARTIAL;      // the length byte is still coming
    if (buf[head->consumed] == MUX_TUNNEL_TAG0) {
        // A unit carrying a katapult block opens with two tag bytes: until the
        // second arrives, such a unit and junk that merely starts with 0x01 cannot
        // be told apart, so a lone 0x01 waits - the host reader waits the same way.
        if (len < (size_t)head->consumed + 2)
            return MUX_HEAD_PARTIAL;  // the second tag byte is still coming
        if (buf[head->consumed + 1] != MUX_TUNNEL_TAG1) {
            head->frame_len = 0;      // 0x01 is no klipper length either: junk
            return MUX_HEAD_JUNK;
        }
        if (len < (size_t)head->consumed + MUX_TUNNEL_POS_WORDCNT + 1)
            return MUX_HEAD_PARTIAL;  // the word count is still coming
        size_t frame_len = mux_tunnel_frame_len(
            buf[head->consumed + MUX_TUNNEL_POS_WORDCNT]);
        if (!frame_len) {
            head->frame_len = 0;      // a word count past 128: junk
            return MUX_HEAD_JUNK;
        }
        if (len < (size_t)head->consumed + frame_len)
            return MUX_HEAD_PARTIAL;  // the frame is still arriving
        head->frame_len = frame_len;
        return MUX_HEAD_UNIT;
    }
    uint_fast8_t msglen = buf[head->consumed];
    if (msglen & MUX_ADMIN_FLAG) {
        // An admin frame: the marker names its own length, and 0x80 alone names
        // no data at all - no frame starts that way either.
        msglen = mux_admin_frame_len(msglen);
        if (!msglen) {
            head->frame_len = 0;
            return MUX_HEAD_JUNK;
        }
    } else if (msglen < MESSAGE_MIN || msglen > MESSAGE_MAX) {
        head->frame_len = 0;          // a length no frame has: drop the header
        return MUX_HEAD_JUNK;
    }
    if (len < (size_t)head->consumed + msglen)
        return MUX_HEAD_PARTIAL;      // the frame is still arriving
    head->frame_len = msglen;
    return MUX_HEAD_UNIT;
}

// Resolve the items at the front of the buffer, in place.
//
// The items are read where they lie: `start` is how many bytes of the front the
// call has already accounted for (units handled, junk dropped), so each one is
// read at &buf[start] and never moves the bytes behind it. A unit and a raw
// frame go through the same two steps - what the head takes (mux_head_scan) and
// what this device does with the frame behind it - so there is one place a
// header comes off and one place the stream advances.
//
// What a call moves, in bytes: one memmove at most, over at most the length the
// call was handed (*len) - the frame it ends on, taken down over its head and
// over the junk and other devices' units in front of it, the tail following it
// so that it stays contiguous. The frame is copied once there, and no
// intermediate buffer holds it. A raw frame comes through that same move with
// no head to take off, so it lands at the front untouched and the parser reads
// it where it was. Everything else moves nothing at all: junk and a unit
// another device owns are only counted in `start`.
//
// That is what takes the quadratic term out of a busy wire. Dropping a unit
// used to move every byte behind it, so resolving N units that arrive together
// cost ~N/2 buffer lengths - O(N^2) in the bytes buffered. Now the same burst
// costs one pass over the buffer, O(N): one move of the unconsumed remainder,
// and one copy of a frame plus its tail in the same move when the call ends on
// a frame of ours.
int
mux_input(uint8_t *buf, size_t *len)
{
    size_t start = 0;
    for (;;) {
        size_t avail = *len - start;
        if (!avail)
            break;                    // nothing left: no frame to hand over
        struct mux_head head;
        enum mux_head_scan scan = mux_head_scan(&buf[start], avail, &head);
        if (scan == MUX_HEAD_PARTIAL)
            break;        // an item is on its way: handing it over would lose it
        // What the parser gets: a raw frame whole, or a unit addressed to this
        // device. Junk and another device's unit (routed or dropped inside
        // mux_unit) are neither, and never reach mux_unit().
        int to_parser = scan == MUX_HEAD_RAW
            || (scan == MUX_HEAD_UNIT
                && mux_unit(head.arb, &buf[start + head.consumed]
                            , head.frame_len) == MUX_UNIT_OURS);
        if (!to_parser) {
            // Clear the item without moving it: junk drops its head alone
            // (frame_len 0), a unit of another device's all of itself.
            start += head.consumed + head.frame_len;
            continue;
        }
        memmove(buf, &buf[start + head.consumed], *len - start - head.consumed);
        *len -= start + head.consumed;
        return 1;
    }
    memmove(buf, &buf[start], *len - start);
    *len -= start;
    return 0;
}
