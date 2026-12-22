#ifndef __MUX_H
#define __MUX_H

#include <stddef.h> // size_t
#include <stdint.h> // uint8_t, uint32_t

// The serial mux: the unit format a shared byte stream carries.
//
// A unit is a checked two-byte header naming an arbitration id, followed by one
// frame - either an unmodified klipper frame or, on an admin channel, one CAN
// admin frame behind a one-byte marker (below). The header's check bits cover
// the frame body's first byte as well as the id, so they read that byte too (the
// header check is three bytes wide; mux.c holds the codeword). The byte stream a
// device reads is therefore either raw frames (a path with one device on it) or
// units (a path with several), and the first byte says which: a header always
// starts with a bit set that no frame length has.
//
// The specification is docs/klippy/developer-manual/mux-protocol.md in
// the klipperx checkout; the definitions here mirror its single Rust
// implementation (src/core/klippy/interface/devices/serial.rs and
// src/core/klippy/assign.rs). mux.c holds the encoding, the decoders, the unit
// builders, and the device half that uses them: the identity and node id this
// device answers with, the admin channels it replies on, the id-collision rule,
// and the in-place resolution of an incoming stream (mux_input).

// The id a device is addressed by, as arbitration ids: CAN's mapping, and the
// same one the host uses (assign.rs). `mux_arb_id` and `mux_reply_arb_id`
// answer 0 for an id the wire format cannot address (the range is the single
// byte the admin message carries), so 0 is also "not a node's id".
#define MUX_ARB_BASE 0x100
#define MUX_MAX_NODE_ID 0xff
uint32_t mux_arb_id(uint32_t nodeid);
uint32_t mux_reply_arb_id(uint32_t nodeid);
uint32_t mux_node_id_from_arb(uint32_t arb);
int mux_is_reply_arb(uint32_t arb);

// The admin channels, spelled with CAN's own values (generic/canserial.h): the
// ids sit outside the assigned band, the even one listens and the odd one
// answers, and the commands and the response byte mean what they mean there.
// There are two pairs of them and no third, and they differ in how a frame says
// who it is for:
//
//   0x3f0 / 0x3f1  the **broadcast** channel: every device behind every port
//                  hears it, including the ones with no node id yet, so a frame
//                  that names a device carries that name (a uuid).
//   0x3f2 / 0x3f3  the **unicast** channel: the frame's first data byte is the
//                  target's node id, and the answer's first byte is the
//                  answering device's own id - so what a command means never
//                  depends on the arb it arrived on, and `0xff` in that byte
//                  names every device, the id-less boards included.
//
// A bridge is a device of this tree like any other and answers on these channels
// as one, so it needs no channel of its own - the one it had (0x3e0/0x3e1, the
// port-level command family) is gone with that family.
#define MUX_ADMIN_LISTEN 0x3f0
#define MUX_ADMIN_REPLY 0x3f1
#define MUX_ADMIN_UNICAST 0x3f2
#define MUX_ADMIN_UNICAST_REPLY 0x3f3
#define MUX_CMD_QUERY_UNASSIGNED 0x00
#define MUX_CMD_SET_KLIPPER_NODEID 0x01
#define MUX_RESP_NEED_NODEID 0x20

// An admin unit is that shape with the channel's own frame behind the header
// instead of a klipper one:
//
//     [2B header][0x80 | len][data …len bytes…]
//                    ▲          ▲
//                    │          └── one CAN admin frame's data, byte for byte:
//                    │              [cmd][args…] on the broadcast channel,
//                    │              [id][cmd][args…] on the unicast one -
//                    │              nothing added or removed
//                    └── marker: bit 7 set, the low bits how many data bytes
//
// `len` is a byte count, never CAN FD's DLC code: the frame carries 1..=127
// data bytes, so 0x80 alone (len 0) is no frame at all (a frame's data begins
// with its command byte). The marker cannot collide with a klipper frame - a
// frame's first byte is its length, bit 7 clear - which is what tells the two
// kinds of unit apart one byte after the header. The marker is also all the mux
// adds to the table below: how far a frame travels is the port's business, and a
// classic CAN port carries 8 data bytes where a CAN FD port carries 64.
//
// The command table is each firmware's own CAN table, taken over as it stands:
// the bytes below are exactly what its CAN admin message carries
// (generic/canserial.c for klipper). The two channels carry different rows,
// because they reach different devices: the broadcast one is for the id-less
// boards a naming pass is about, the unicast one for everything a node id
// already addresses.
//
// The broadcast channel, MUX_ADMIN_LISTEN (answers MUX_ADMIN_REPLY): every
// device behind every port hears it, including the ones with no id yet, so a
// frame that names a device has to carry that name. klipper's rows:
//
//   0x00 QUERY_UNASSIGNED   [0x00]              every unassigned device
//                                               answers [0x20][uuid]
//   0x01 SET_KLIPPER_NODEID [0x01][uuid][id]    the device `uuid` adopts `id`;
//                                               idempotent
//   0x02 REQUEST_BOOTLOADER [0x02][uuid]        the device `uuid` parks itself
//                                               in its bootloader, for a
//                                               flashing tool to write it
//
// and one response on it, which is how a scan names what it found:
//
//   0x20 NEED_NODEID        [0x20][uuid][app?][path?]  an unassigned device's
//                                               answer to 0x00
//
// The unicast channel, MUX_ADMIN_UNICAST (answers MUX_ADMIN_UNICAST_REPLY): the
// frame's first data byte is the target's node id, so one unit reaches the whole
// tree and only the device that byte names acts on it. klipper's rows, every one
// of them after that id byte:
//
//   0x00 QUERY_UNASSIGNED   [id][0x00]          the pointed scan: the device
//                                               answers [id][0x20][uuid], its own
//                                               id first, on the channel that
//                                               asked
//   0x02 REQUEST_BOOTLOADER [id][0x02]          park in the bootloader
//   0x05 RESTART_DEVICE     [id][0x05]          restart the firmware
//
// 0x00 on the unicast channel is not 0x00 on the broadcast one, and the two are
// deliberate: a broadcast reaches the id-less boards a scan is looking for and an
// assigned one stays quiet there (which is what makes the answer mean "this one
// has no id yet"), while a unicast frame names its device in the frame itself, so
// it is always the one asked and always answers. That answer is what the host's
// attach handshake reads.
//
// 0x02 is on both channels because it has to be: the broadcast form reaches a
// device that has no id yet (it names itself by uuid), the unicast form reaches
// one a node id already names. 0x01 is on the broadcast channel alone, for the
// same reason - an id-less device is the only one it can be about. 0x05 is on the
// unicast channel alone: a restart names a device by id, and MUX_BROADCAST_ID
// names every one of them, the id-less boards included.
//
// The application byte of an answer says what the device runs (katapult sends
// 0x11, klipper none at all), and the path after it says where it is: each bridge
// the answer came through appends its own port index there, one byte per hop,
// `MUX_PATH_FLAG | port` - the flag marks a path byte, the low bits are the port
// index - innermost first. The application byte never has the flag set, so the
// two are told apart by the byte that starts each, and the number of hops is the
// number of flagged bytes: nothing has to be counted when one is appended. A
// device answered directly sends no path at all.

// What says a device command is for this device is the frame itself - the uuid
// the broadcast form carries, the id byte the unicast form carries - and never
// the arb it arrived on: a bridge fans both admin channels out to every default
// port, so the same unit reaches every device behind it. The silence of the ones
// it does not name is what makes that fan-out safe.
//
// The two device commands are the two resets a device can be asked for, and
// they differ in where it ends up: MUX_CMD_REQUEST_BOOTLOADER is CAN's
// CANBUS_CMD_REQUEST_BOOTLOADER by value and meaning (generic/canserial.c) and
// leaves the device in its bootloader, for a flashing tool to write it;
// MUX_CMD_RESTART_DEVICE restarts the firmware itself (mcu_restart(), the
// body of the `reset` command) and is what names a device that should come back
// up.
//
// These are the whole of the device-facing command table, and a bridge reads none
// of it: it forwards an admin frame's bytes as they arrived, and the two admin
// channels are fanned out to every default port exactly as an ordinary frame for
// an id no port claims is (bridge.c bridge_admin_unit). The device a frame names
// is the one that acts, whichever bridge and port it came through.
//
// No port-level command exists any more: the family that named
// a port, set its shape, reset its line, retimed it or asked which ports a bridge
// carries (0x03, 0x04, 0x06, 0x07, formerly on a bridge channel of its own) is
// gone, and a byte of it - like any other unknown byte - is dropped in silence.
// The shape a port has is the id its configuration gives it (port.c
// config_bridge_port), and a bridge itself is an ordinary device of the tree: id
// from the segment reserved for bridges (MUX_BRIDGE_ID_MAX), no channel of its
// own.
#define MUX_CMD_REQUEST_BOOTLOADER 0x02
#define MUX_CMD_RESTART_DEVICE 0x05

// The node id that names every device rather than one: the unicast channel's
// target byte, which is how a restart says "every board" ([0xff][0x05], mux.h's
// 0x05 row). The id-less boards are in it - that is what makes it "every" - and a
// bridge hands the unit to every default port in use before its own device half
// reads its copy, so one unit reaches the whole tree in one pass (bridge.c
// bridge_admin_unit). Reserved in that byte: a node id of 0xff is otherwise an
// ordinary id.
//
// 0x02 has no such byte: what it names is a uuid (the broadcast form) or a node
// id (the unicast form), so a frame that names neither reaches nobody.
#define MUX_BROADCAST_ID 0xff

// The last id of the segment the protocol reserves for bridges: a bridge is a
// device of the tree like any other, it just holds one of these ids, so a
// downstream device's automatic id starts above it and the two never meet. Which
// segment an instance may hold is its **role**'s - an instance that carries
// downstream ports is a bridge (bridge.c bridge_carries_ports) - and not its
// build's, because every mux build carries the router (src/Kconfig) while the same
// build is also what a named downstream device runs. Enforced at a bridge's two
// transitions: adopting an id while ports are attached (mux.c mux_adopt_id) and
// registering a port while the id is outside the segment (bridge.c
// bridge_add_port).
#define MUX_BRIDGE_ID_MAX 4

// The marker of an admin frame (the byte at the frame position, right after the
// header): bit 7 set, and the low bits are how many data bytes follow. One CAN
// admin frame's data is carried whole behind it - the command byte first, the
// arguments after - so a well-formed marker names 1..=MUX_ADMIN_DATA_MAX data
// bytes and MUX_ADMIN_FLAG alone (len 0) is no frame at all. The bit is what
// tells the marker from a klipper frame's length byte, which always has it clear.
//
// The cap is 64 and not the 127 the seven bits could name: a CAN FD data segment
// stops there, so a longer admin message has no wire that could carry it. Keeping
// `0xC1..=0xff` out of the marker range also doubles the bytes a resynchronising
// reader may drop as "cannot start a frame".
#define MUX_ADMIN_FLAG 0x80
#define MUX_ADMIN_LEN_MASK 0x7f
#define MUX_ADMIN_DATA_MAX 0x40

// What reading the marker of a frame finds: the whole frame's length (the marker
// and the data behind it), or 0 for a byte that does not start one. The three
// readers of a unit frame call this (mux.c mux_head_scan, bridge.c
// bridge_port_scan, generic/bridge_can.c bridge_can_piece_len), and the
// builders below write through it, so the shape is spelled once.
uint_fast8_t mux_admin_frame_len(uint8_t first);

// The body of an admin frame: the bytes behind the marker, which are one CAN
// admin frame's data. `args` points into `frame`.
struct mux_admin {
    const uint8_t *args;
    uint_fast8_t args_len;
};
int mux_parse_admin(const uint8_t *frame, uint_fast8_t frame_len
                    , struct mux_admin *out);

// The top bit of a port-path byte: set, the byte is one hop of an answer's path
// and its low bits are the port index. Each bridge a scan answer came through
// appends one such byte on the end of the data and grows the frame's length by
// one (bridge.c bridge_port_unit_up), so the path is read as the run of flagged
// bytes after the application byte, innermost bridge first.
#define MUX_PATH_FLAG 0x80

// A uuid is six bytes, most significant first.
#define MUX_UUID_LEN 6

// The two bytes a unit's header occupies, and the three a header check reads:
// the header, plus the frame body's first byte whose value the check bits cover
// (mux.c). The frame's own bytes are unmodified - that first one is only also
// part of the codeword.
#define MUX_HEADER_BYTES 2
#define MUX_HEADER_SCAN_BYTES (MUX_HEADER_BYTES + 1)

// One katapult message block, carried whole inside one mux unit - the
// byte-for-byte contract host `serial.rs` ("The tunnel unit") states and this side
// mirrors. It is how a **degraded** port's flashing session travels: the line
// carries the bootloader's raw stream, the bridge cuts each block out of it
// (bridge.c bridge_port_scan) and sends it up under the port's reply id. The tag
// sits at the frame position (the bytes after the header) and can never collide
// with a klipper frame: a klipper frame's first byte is its length
// (MESSAGE_MIN..MESSAGE_MAX) and neither 0x01 nor 0x88 is in that range. The unit
// layer checks only the frame's shape - never the inner CRC and never the command
// byte; those belong to the consumer of the block.
#define MUX_TUNNEL_TAG0 0x01             // katapult MESSAGE_STX1 / MESSAGE_STX2
#define MUX_TUNNEL_TAG1 0x88
#define MUX_TUNNEL_POS_WORDCNT 3         // katapult MESSAGE_POS_LEN (after cmd)
#define MUX_TUNNEL_FRAME_MIN 8           // katapult MESSAGE_MIN / MESSAGE_MAX
#define MUX_TUNNEL_FRAME_MAX 128

// One block's length for its word count - katapult's own rule - or 0 when the
// count is past the limit (31 would make 132 bytes).
size_t mux_tunnel_frame_len(uint8_t word_cnt);

// The band of legal codewords that name no address: a reader drops a unit whose
// header decodes into it, which is also where an extended header would start. It
// begins past the admin channels (0x3f0..0x3f3): those are ids an ordinary unit's
// header names, so they have to decode.
#define MUX_HEADER_RESERVED_FIRST 0x3f4
#define MUX_HEADER_MAX 0x3ff

// What reading a header off the front of a buffer found.
enum mux_header_scan {
    MUX_HEADER_COMPLETE,   // a whole arbitration id, in *consumed bytes
    MUX_HEADER_NEED_MORE,  // the buffer ends inside the header
    MUX_HEADER_INVALID,    // not a header: framing bit, check bits, or reserved
};
enum mux_header_scan mux_decode_header(const uint8_t *buf, uint_fast8_t len
                                       , uint32_t *arb, uint_fast8_t *consumed);
// The two header bytes for `arb` and the frame body's `first` byte, which the
// check bits cover: the frame is written first and the header over the bytes
// reserved in front of it.
uint_fast8_t mux_encode_header(uint8_t *buf, uint32_t arb, uint8_t first);

// The frames and units this protocol carries, each answering the bytes it wrote
// or 0 when the buffer is too small (or the id names no address).
//
// mux_admin_frame() writes `[0x80 | args_len][args]` and mux_admin_unit() puts an
// arbitrary id's header in front of it; mux_set_node_id() and mux_need_nodeid()
// are the two shapes the device half builds itself (the assignment it would
// send, and the answer to a scan). The answer names `arb` because it is the same
// frame on both channels, in the shape that channel has: on MUX_ADMIN_REPLY for a
// scan on the broadcast channel, on MUX_ADMIN_UNICAST_REPLY for one pointed at
// this device - and on that channel `nodeid`, this device's own, is the frame's
// first data byte, so the host can tell which board answered a fan-out it sent.
uint_fast8_t mux_admin_frame(uint8_t *buf, uint_fast8_t buf_size
                             , const uint8_t *args, uint_fast8_t args_len);
uint_fast8_t mux_admin_unit(uint8_t *buf, uint_fast8_t buf_size, uint32_t arb
                            , const uint8_t *args, uint_fast8_t args_len);
uint_fast8_t mux_set_node_id(uint8_t *buf, uint_fast8_t buf_size
                             , const uint8_t *uuid, uint32_t nodeid);
uint_fast8_t mux_need_nodeid(uint8_t *buf, uint_fast8_t buf_size, uint32_t arb
                             , uint32_t nodeid
                             , const uint8_t *uuid, int with_app, uint8_t app);

// The device half: who this device is inside the mux, and how a stream reaches
// it. The identity is the six bytes the host assigns (its own device behind a
// bridge) or the micro-controller derives from its chip id; the node id starts
// at 0 ("no address yet") and is adopted from the assignment.
void mux_set_uuid(const uint8_t *uuid);
const uint8_t *mux_uuid(void);
uint32_t mux_node_id(void);
// Hand the device half the node id another layer adopted. A CAN build hears its
// id on the bus's own admin frame, so the CAN layer is the one that adopts it
// there; without this the device's own frames would go out unheaded (no unit
// framing) and units addressed to it would be turned away.
void mux_set_assigned(uint32_t nodeid);

// The header our own frames go out with: 0 bytes while the device has no node
// id (raw frames, exactly the old wire format), else the reply header naming us.
// `first` is the frame body's first byte, which the header's check bits cover -
// so whoever writes a frame upward writes the frame first, then calls this with
// the bytes it wrote at MUX_HEADER_BYTES. mux_out_header_len() is the room that
// frame has to leave in front of it, for a caller building into a fixed buffer;
// a count other than that room means a node id arrived in between, and the frame
// no longer fits its header (it is dropped, never sent unreadable).
uint_fast8_t mux_out_header(uint8_t *buf, uint8_t first);
uint_fast8_t mux_out_header_len(void);

// Resolve the units at the front of an incoming byte buffer, in place.
//
// This is the device's whole input path: whatever carries the stream (the host
// library's console task in src/host/console.c, the serial consoles in
// src/generic/serial_irq.c and src/linux/console.c, the USB CDC console in
// src/generic/usb_cdc.c, the byte stream CAN's nodes reassemble in
// src/generic/canserial.c) hands its bytes here before the
// ordinary frame parser reads them. Admin units are
// answered or consumed; one of our own frames is left at the front with its
// header stripped, which is the frame the parser then reads. Raw frames - a
// path with one device on it - are left alone, which is what keeps the old wire
// format working.
//
// Returns 1 when the front is an ordinary frame the caller's parser should look
// at, 0 when there is nothing to parse: the front is a unit that was handled, or
// one that has not arrived whole yet. In the second case the caller must not
// parse - a unit's leading bytes are not a frame, and reading them as one would
// lose the unit.
int mux_input(uint8_t *buf, size_t *len);

// Bytes going upward: implemented by whoever carries the stream
// (host/console.c, generic/serial_irq.c, generic/canserial.c, generic/usb_cdc.c,
// linux/console.c),
// because only it knows where the transmit buffer is. A frame of our own needs
// no hook - the input side leaves it at the front of the caller's buffer,
// header stripped.
void mux_send(const uint8_t *bytes, uint_fast8_t len);

#endif // mux.h
