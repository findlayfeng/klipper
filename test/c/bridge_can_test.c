// C-level unit test for the bridge's CAN downstream port receive path.
//
// Why it exists: on the bench (F446 bridge, F103 downstream at id 5, a CANable2
// on the same bus as `can0`) the downstream answered every frame and its
// firmware was plainly running - `candump` showed its replies - and yet the host
// never saw one byte of them: `identify` retransmitted until it timed out, so
// the board behind the CAN port could not be brought up at all. Two defects,
// neither visible to a build and neither reachable from the Rust tests:
//
//  1. **The receive filter only let the admin answer through.** The port armed
//     one bank for MUX_ADMIN_REPLY when it opened, plus one pair of ids for
//     every node the routing table *learned* (`bridge.c` bridge_learn_id_port) -
//     but the table is learned from the frames the filter has to let in, so an
//     id never heard could never be learned. Once that admin bank was armed the
//     controller passed nothing else, and a device's replies were dropped in
//     hardware. The test asks the filter set, before anything has been learned,
//     whether a device's reply id (0x10b) gets through - the old set answers no.
//
//  2. **A device's frames went up bare.** A CAN bus has no unit framing: the arb
//     is the address, and the interrupt strips it. But the router reads a
//     **default** port as a unit wire (`bridge.c` bridge_port_scan), so a bare
//     frame is a desynchronised stream and is dropped whole - which is what
//     happened to every reply. The test asserts that what `bridge_port_input()`
//     receives is `header + frame`, headed with the device's reply arb.
//
// Build and run: `make -C test/c`.

#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The sources under test, included so their statics are reachable: this is a
// unit test of those files, not of copies of them. `mux.c` is the real wire
// format (the header the port has to write, and the one the test decodes with),
// not a re-implementation of it.
#include "../src/mux.c"
#include "../src/generic/bridge_can.c"

static int failures;

static void
check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        failures++;
}

/****************************************************************
 * The board the port talks to, as the test plays it
 ****************************************************************/

// What the router would receive: one whole unit per bridge_port_input() call.
#define MAX_UNITS 8
#define UNIT_MAX 256
static struct {
    int port;
    size_t len;
    uint8_t bytes[UNIT_MAX];
} units[MAX_UNITS];
static int unit_count;

void
bridge_port_input(int port, const uint8_t *data, size_t len)
{
    if (unit_count >= MAX_UNITS) {
        printf("FAIL more units than the test records\n");
        failures++;
        return;
    }
    units[unit_count].port = port;
    units[unit_count].len = len;
    memcpy(units[unit_count].bytes, data, len);
    unit_count++;
}

// The hardware filter the port asked for, kept as (arb, mask) pairs.
static struct {
    uint32_t arb, mask;
} filters[8];
static int filter_count;

int
canhw_add_filter_ctrl(int ctrl, uint32_t arb, uint32_t mask)
{
    (void)ctrl;
    if (filter_count >= (int)(sizeof(filters) / sizeof(filters[0])))
        return -1;
    filters[filter_count].arb = arb;
    filters[filter_count].mask = mask;
    filter_count++;
    return 0;
}

// Whether an id on the bus passes the filter set the port installed: bxCAN
// semantics, a set mask bit means the corresponding id bit has to be equal.
static int
filter_passes(uint32_t arb)
{
    for (int i = 0; i < filter_count; i++)
        if (!((arb ^ filters[i].arb) & filters[i].mask))
            return 1;
    return 0;
}

// The rest of the driver the port calls out to.
int
canhw_port_ctrl(int slot)
{
    return slot == 0 ? 0 : -1;
}

void
canhw_port_connect(int slot)
{
    (void)slot;
}

int
canhw_set_rate_ctrl(int ctrl, uint32_t bitrate)
{
    (void)ctrl;
    return bitrate ? 0 : -1;
}

int
canbus_send_ctrl(int ctrl, struct canbus_msg *msg)
{
    (void)ctrl;
    return CANMSG_DATA_LEN(msg);
}

void
sched_wake_tasks(void)
{
}

// The router's hooks the device half of `mux.c` calls; this test drives the port
// directly, so nothing routes through them.
int
bridge_admin_unit(uint32_t arb, uint8_t *frame, uint_fast8_t frame_len)
{
    (void)arb;
    (void)frame;
    (void)frame_len;
    return 0;
}

int
bridge_carries_ports(void)
{
    return 0;
}

// bridge.c is not linked here: the port only ever compares the pointer.
static uint8_t dummy_port[8];

static void
reset(void)
{
    unit_count = 0;
    filter_count = 0;
    memset(&bridge_can[0], 0, sizeof(bridge_can[0]));
}

// Open the port and hand it to the router, the way a configuration does.
static void
open_port(void)
{
    reset();
    struct port_s *p = (struct port_s *)dummy_port;
    check(bridge_can_open(p, 1000000, 0) == PORT_OPEN_OK, "the CAN candidate opens");
    bridge_can_set_port(p, 0);
}

/****************************************************************
 * Frames off the bus
 ****************************************************************/

// One CAN frame, the way the driver hands it over: an arb and up to 8 data
// bytes. Answers what the port said about it.
static int
feed(uint32_t arb, const uint8_t *data, size_t len)
{
    struct canbus_msg msg;
    memset(&msg, 0, sizeof(msg));
    msg.id = arb;
    msg.dlc = len;
    memcpy(msg.data, data, len);
    return bridge_can_process_data(0, &msg);
}

// One klipper frame of `len` bytes, sliced into the frames a classical CAN bus
// carries it in (8 data bytes each).
static void
feed_frame(uint32_t arb, const uint8_t *frame, size_t len)
{
    for (size_t off = 0; off < len; off += 8) {
        size_t n = len - off < 8 ? len - off : 8;
        if (feed(arb, &frame[off], n) != 1) {
            printf("FAIL the port did not consume a frame byte slice\n");
            failures++;
            return;
        }
    }
}

// The device's ack frame, byte for byte from the bench: a 5-byte klipper frame
// (length, sequence, crc, sync) with no payload.
static const uint8_t ACK_FRAME[5] = { 0x05, 0x11, 0x8F, 0x08, 0x7E };

// A device's periodic status frame (13 bytes, so it spans two CAN frames).
static const uint8_t STATUS_FRAME[13] = {
    0x0D, 0x11, 0x77, 0x33, 0x81, 0xB7, 0x35, 0x82,
    0xED, 0x4A, 0xF1, 0xB0, 0x7E,
};

/****************************************************************
 * The tests
 ****************************************************************/

// The filter the port opens with has to let a device's replies in: the routing
// table is learned from them, so nothing has taught it an id yet.
static void
test_the_whole_device_band_is_heard_from_the_start(void)
{
    open_port();
    check(filter_passes(0x10b), "node 5's reply id (0x10b) is heard before any id"
          " has been learned");
    check(filter_passes(0x291), "and so is a node id in the upper half (0x291 is"
          " 200's reply id)");
    check(filter_passes(MUX_ADMIN_REPLY), "the admin answer (0x3f1) is heard");
    check(filter_passes(MUX_ADMIN_UNICAST_REPLY),
          "and so is the unicast answer (0x3f3), which is how a scan that named"
          " a device comes back");
    check(!filter_passes(0x10a), "a node's **command** id (0x10a) is not this"
          " port's traffic");
    check(!filter_passes(MUX_ADMIN_LISTEN), "nor is the broadcast channel"
          " (0x3f0), which only a master writes");
    check(!filter_passes(MUX_ADMIN_UNICAST), "nor the unicast request channel"
          " (0x3f2), which only a master writes either");
    check(!filter_passes(0x050), "nor an id below the device band");
    // The seam between the two band banks, and the band's upper end: the reply
    // id of node 1 (0x103), of node 127 (0x1ff), of node 128 (0x201) and of
    // node 255 (0x2ff) - and the first odd id past it.
    check(filter_passes(0x103) && filter_passes(0x1ff), "the low bank covers"
          " 0x103..0x1ff");
    check(filter_passes(0x201) && filter_passes(0x2ff), "the high bank covers"
          " 0x201..0x2ff");
    check(!filter_passes(0x301), "and nothing above the band gets in");
}

// What the router gets is a unit: the header the bus cannot carry, then the
// frame. Handing the frame up bare is the defect - a default port's line is a
// unit line, and bridge.c drops a bare frame as a desynchronised stream.
static void
test_a_device_frame_goes_up_as_a_unit(void)
{
    open_port();
    feed_frame(0x10b, ACK_FRAME, sizeof(ACK_FRAME));
    bridge_can_task();
    check(unit_count == 1, "one frame, one unit");
    if (unit_count != 1)
        return;
    uint32_t arb = 0;
    uint_fast8_t consumed = 0;
    enum mux_header_scan scan = mux_decode_header(units[0].bytes, units[0].len
                                                  , &arb, &consumed);
    check(scan == MUX_HEADER_COMPLETE,
          "the unit starts with a header (a bare frame does not decode as one)");
    check(arb == 0x10b, "and the header names the device's reply id");
    check(consumed == MUX_HEADER_BYTES, "the header is the two bytes the format has");
    check(units[0].len == MUX_HEADER_BYTES + sizeof(ACK_FRAME),
          "the unit is the header and the whole frame, nothing else");
    check(!memcmp(&units[0].bytes[MUX_HEADER_BYTES], ACK_FRAME, sizeof(ACK_FRAME)),
          "and the frame behind it is the bytes the device sent");
}

// Two devices on one bus interleave frame by frame; each one's stream has to
// come up whole and under its own id.
static void
test_two_devices_do_not_splice_into_one_unit(void)
{
    open_port();
    uint8_t other[13];
    memcpy(other, STATUS_FRAME, sizeof(other));
    other[1] = 0x22;             // a different sequence: node 9's own frame
    // 0x113 is the reply id of node id 9.
    const uint8_t *frames[4] = { STATUS_FRAME, other, &STATUS_FRAME[8], &other[8] };
    const uint32_t arbs[4] = { 0x10b, 0x113, 0x10b, 0x113 };
    const size_t lens[4] = { 8, 8, 5, 5 };
    for (int i = 0; i < 4; i++)
        feed(arbs[i], frames[i], lens[i]);
    bridge_can_task();
    check(unit_count == 2, "one unit per device, not one spliced unit");
    if (unit_count != 2)
        return;
    const uint32_t expect_arb[2] = { 0x10b, 0x113 };
    const uint8_t *expect_frame[2] = { STATUS_FRAME, other };
    for (int i = 0; i < 2; i++) {
        uint32_t arb = 0;
        uint_fast8_t consumed = 0;
        enum mux_header_scan scan = mux_decode_header(units[i].bytes
                                                      , units[i].len, &arb
                                                      , &consumed);
        check(scan == MUX_HEADER_COMPLETE && arb == expect_arb[i],
              i ? "the second device's unit is headed with its own id"
              : "the first device's unit is headed with its id");
        check(units[i].len == MUX_HEADER_BYTES + 13
              && !memcmp(&units[i].bytes[MUX_HEADER_BYTES], expect_frame[i], 13),
              i ? "and carries only the second device's frame"
              : "and carries only the first device's frame");
    }
}

// A frame that has not fully arrived is the node's to finish: nothing is handed
// up until the whole piece is in, so a partial frame can never reach the parser.
static void
test_a_partial_frame_is_not_handed_up(void)
{
    open_port();
    // A 48-byte identify_response frame: the size the bench's dictionary comes
    // in at, six CAN frames.
    uint8_t response[48];
    response[0] = sizeof(response);
    response[1] = 0x12;
    response[2] = 0x00;          // the message id
    response[3] = 0x00;          // offset
    response[4] = 0x28;          // count
    for (size_t i = 5; i < sizeof(response); i++)
        response[i] = (uint8_t)(i * 7);
    feed(0x10b, response, 8);
    feed(0x10b, &response[8], 8);
    feed(0x10b, &response[16], 8);
    bridge_can_task();
    check(unit_count == 0, "three of six frames hand nothing up");
    feed(0x10b, &response[24], 8);
    feed(0x10b, &response[32], 8);
    feed(0x10b, &response[40], 8);
    bridge_can_task();
    check(unit_count == 1, "the last frame completes the piece, and then it goes up");
    if (unit_count != 1)
        return;
    check(units[0].len == MUX_HEADER_BYTES + sizeof(response)
          && !memcmp(&units[0].bytes[MUX_HEADER_BYTES], response, sizeof(response)),
          "whole and unchanged");
}

// An even arb in the band is a master on the same bus writing to a device: the
// port must not reassemble it as if the device had said it.
static void
test_a_command_id_is_not_reassembled_as_a_device_reply(void)
{
    open_port();
    check(feed(0x10a, ACK_FRAME, sizeof(ACK_FRAME)) == 0,
          "a frame on a command id is left to whoever it was addressed to");
    bridge_can_task();
    check(unit_count == 0, "and nothing goes up under the device's id");
}

// A device that already writes units (`CONFIG_MUX_CAN`: canserial.c's
// console_sendf heads its own frames) sends a **unit** in the CAN payload. The
// port must hand that up as it is: a second header makes the router read the
// device's header as an admin marker and the stream desynchronises.
static void
test_a_headed_unit_goes_up_once(void)
{
    open_port();
    uint8_t unit[MUX_HEADER_BYTES + sizeof(ACK_FRAME)];
    uint_fast8_t header = mux_encode_header(unit, 0x10b, ACK_FRAME[0]);
    check(header == MUX_HEADER_BYTES, "the test builds the device's own unit");
    memcpy(&unit[header], ACK_FRAME, sizeof(ACK_FRAME));
    feed(0x10b, unit, sizeof(unit));
    bridge_can_task();
    check(unit_count == 1, "one headed piece, one unit");
    if (unit_count != 1)
        return;
    uint32_t arb = 0;
    uint_fast8_t consumed = 0;
    enum mux_header_scan scan = mux_decode_header(units[0].bytes, units[0].len
                                                  , &arb, &consumed);
    check(scan == MUX_HEADER_COMPLETE && arb == 0x10b,
          "headed with the device's own header, not a second one");
    check(units[0].len == sizeof(unit),
          "the unit is exactly what the device sent (no wrapper, no cut)");
    check(!memcmp(&units[0].bytes[MUX_HEADER_BYTES], ACK_FRAME, sizeof(ACK_FRAME)),
          "and the frame behind the header is untouched");
}

// A buffer that runs out of room for an unfinished piece must not take the
// pieces that are already whole with it: those are answers the host is waiting
// for, and the task has not been handed them yet.
static void
test_a_full_buffer_keeps_the_pieces_that_are_already_whole(void)
{
    open_port();
    feed_frame(0x10b, ACK_FRAME, sizeof(ACK_FRAME));    // one whole piece
    uint8_t big[60];
    memset(big, 0x5A, sizeof(big));
    big[0] = sizeof(big);       // a 60-byte frame: a piece of its own
    big[1] = 0x20;              // its sequence byte
    big[sizeof(big) - 1] = MESSAGE_SYNC;
    for (int i = 0; i < 4; i++)
        feed_frame(0x10b, big, sizeof(big));            // four more whole pieces
    // Then the start of another 60-byte piece, in slices: the tail can never
    // complete in what is left of the buffer, so the overrun path runs.
    for (int i = 0; i < 6; i++)
        feed(0x10b, &big[i * 8], 8);
    bridge_can_task();
    check(unit_count == 5, "the five whole pieces still go up");
    if (unit_count != 5)
        return;
    check(units[0].len == MUX_HEADER_BYTES + sizeof(ACK_FRAME),
          "the first one is the ack, whole");
    for (int i = 1; i < 5; i++)
        check(units[i].len == MUX_HEADER_BYTES + sizeof(big)
              && !memcmp(&units[i].bytes[MUX_HEADER_BYTES], big, sizeof(big)),
              i == 4 ? "and the last of them is whole too"
              : "and so is the next one");
}

// The table of devices a port reassembles is a build-time size
// (CONFIG_BRIDGE_CAN_NODE_MAX): past it a node's frames are dropped and counted,
// which is the one way this port can go quiet for one board while everything
// else on the bus keeps working.
static void
test_the_node_table_is_the_configured_size(void)
{
    open_port();
    // One 5-byte frame from each of five node ids: the table holds
    // CONFIG_BRIDGE_CAN_NODE_MAX (4 here) of them.
    const uint32_t reply[5] = { 0x10b, 0x10d, 0x10f, 0x111, 0x113 };
    for (int i = 0; i < 5; i++)
        feed(reply[i], ACK_FRAME, sizeof(ACK_FRAME));
    bridge_can_task();
    check(unit_count == CONFIG_BRIDGE_CAN_NODE_MAX,
          "as many devices go up as the table was built for");
    check(bridge_can[0].rx_overrun == 1,
          "and the one with no room is counted, not lost silently");
}

// The unicast admin answer is heard on its own channel and goes up on it: the
// unit the router reads names 0x3f3, not 0x3f1, because that is what tells the
// host the answer names the device it asked (mux.h). A request on 0x3f2 is a
// master's traffic, not this port's.
static void
test_a_unicast_answer_is_heard_and_goes_up_on_its_channel(void)
{
    // [id][0x20][uuid]: the shape a device answers a unicast scan with.
    static const uint8_t ANSWER[8] = { 0x05, 0x20, 0x01, 0x02, 0x03, 0x04, 0x05
                                       , 0x06 };
    open_port();
    check(feed(MUX_ADMIN_UNICAST_REPLY, ANSWER, sizeof(ANSWER)) == 1,
          "the port consumes a frame heard on 0x3f3");
    bridge_can_task();
    check(unit_count == 1, "and hands it up as one unit");
    if (unit_count == 1) {
        uint32_t arb = 0;
        uint_fast8_t consumed = 0;
        enum mux_header_scan scan = mux_decode_header(units[0].bytes
                                                      , units[0].len, &arb
                                                      , &consumed);
        check(scan == MUX_HEADER_COMPLETE && arb == MUX_ADMIN_UNICAST_REPLY,
              "headed with 0x3f3, the channel it was heard on");
        check(units[0].len == MUX_HEADER_BYTES + 1 + sizeof(ANSWER)
              && units[0].bytes[MUX_HEADER_BYTES]
                 == (MUX_ADMIN_FLAG | sizeof(ANSWER))
              && !memcmp(&units[0].bytes[MUX_HEADER_BYTES + 1], ANSWER
                         , sizeof(ANSWER)),
              "wrapped in a marker, with the device's bytes behind it untouched");
    }

    // The controls: the broadcast answer still goes up on its own id, and a
    // request on 0x3f2 is not this port's to consume.
    open_port();
    check(feed(MUX_ADMIN_REPLY, ANSWER, sizeof(ANSWER)) == 1,
          "a frame on 0x3f1 is consumed too");
    bridge_can_task();
    if (unit_count == 1) {
        uint32_t arb = 0;
        uint_fast8_t consumed = 0;
        check(mux_decode_header(units[0].bytes, units[0].len, &arb, &consumed)
              == MUX_HEADER_COMPLETE && arb == MUX_ADMIN_REPLY,
              "and heads it with 0x3f1, its own channel");
    }
    open_port();
    check(feed(MUX_ADMIN_UNICAST, ANSWER, sizeof(ANSWER)) == 0,
          "a frame on 0x3f2 is left to whoever it was addressed to");
    bridge_can_task();
    check(unit_count == 0, "and nothing goes up for it");
}

int
main(void)
{
    test_the_whole_device_band_is_heard_from_the_start();
    test_a_device_frame_goes_up_as_a_unit();
    test_two_devices_do_not_splice_into_one_unit();
    test_a_partial_frame_is_not_handed_up();
    test_a_headed_unit_goes_up_once();
    test_a_full_buffer_keeps_the_pieces_that_are_already_whole();
    test_the_node_table_is_the_configured_size();
    test_a_command_id_is_not_reassembled_as_a_device_reply();
    test_a_unicast_answer_is_heard_and_goes_up_on_its_channel();
    if (failures) {
        printf("FAILED: %d failure(s)\n", failures);
        return 1;
    }
    printf("PASSED: 0 failure(s)\n");
    return 0;
}
