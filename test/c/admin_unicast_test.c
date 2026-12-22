// C-level unit test for the admin channels' unicast form and the bridge's
// fan-out of both admin channels.
//
// Why it exists: the admin unicast commands used to travel with the arb as their
// address - a frame on a device's own data channel, judged by the channel it
// arrived on. A bridge fans an unknown-id unit out to every port, so any
// mis-delivery at the arb level handed another board a restart. The frame now
// names its target in its first data byte and travels on 0x3f2 (answer 0x3f3),
// which both admin channels - broadcast and unicast - fan out to every default
// port alike. The device a frame names is the one that acts; the others are
// silent, and silence is the whole of the addressing.
//
// What the tests pin down, each with its control:
//
//  1. A unicast command is executed by the device it names, once, and by no
//     other: the same unit with another id reaches every port all the same (that
//     is the fan-out) and **not one device acts or answers** for it.
//  2. The unicast scan is answered by the named device only, on
//     0x3f3, with the answering device's own id as the frame's first byte.
//  3. 0x3f2 is fanned out exactly as 0x3f0 is: to every default port, never to a
//     degraded one.
//  4. A NEED_NODEID answer coming up 0x3f3 grows the port path, its response byte
//     sits one position later than the broadcast answer's, and a 0x3f3 frame that
//     is not that answer goes up untouched.
//  5. 0x3f2 and 0x3f3 are ids a header decodes to; the reserved band starts at
//     0x3f4, which still names no address (the old floor of 0x3f2 is gone).
//  6. The device channel no longer carries admin frames at all: a marker byte
//     there is a frame for the parser, not a command.
//
// Build and run: `make -C test/c`.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// The sources under test, included so their statics are reachable (the device
// half's dispatch and the router's statics are the thing being tested, not a copy
// of them). mux.c is the real wire format, bridge.c the real routing funnel.
#include "../src/mux.c"
#include "../src/bridge.c"

static int failures;

static void
check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        failures++;
}

/****************************************************************
 * The symbols the firmware sources call out to
 ****************************************************************/

// What the device half sent upward: one whole unit per mux_send() call.
#define MAX_SENT 8
#define SENT_MAX 64
static struct {
    size_t len;
    uint8_t bytes[SENT_MAX];
} sent[MAX_SENT];
static int sent_count;

void
mux_send(const uint8_t *bytes, uint_fast8_t len)
{
    if (sent_count >= MAX_SENT || len > SENT_MAX) {
        printf("FAIL more or longer sends than the test records\n");
        failures++;
        return;
    }
    memcpy(sent[sent_count].bytes, bytes, len);
    sent[sent_count].len = len;
    sent_count++;
}

// The two resets a device can be asked for, counted rather than performed.
static int restart_count;
static int bootloader_count;

void
mcu_restart(void)
{
    restart_count++;
}

void
bootloader_request(void)
{
    bootloader_count++;
}

// The shutdown path is a `__noreturn` in the firmware, and nothing the tests do
// reaches it (only an id collision does, and none of them collide).
void
sched_shutdown(uint_fast8_t reason)
{
    (void)reason;
    printf("FAIL the device half shut down\n");
    failures++;
    abort();
}

uint32_t
timer_read_time(void)
{
    return 0;
}

uint8_t
ctr_lookup_static_string(const char *str)
{
    (void)str;
    return 0;
}

/****************************************************************
 * The ports a bridge build carries, as the test plays them
 ****************************************************************/

// One port's wire: every blob the router wrote to it, in one record (a port
// writes a whole unit per call, so a second write would mean two units).
struct fake_port {
    int writes;
    size_t len;
    uint8_t bytes[SENT_MAX];
};

static struct fake_port ports[3];

static int
fake_write(void *ctx, const uint8_t *data, size_t len)
{
    struct fake_port *p = ctx;
    if (p->writes++ || len > SENT_MAX) {
        printf("FAIL a port was written twice, or with too long a blob\n");
        failures++;
        return 0;
    }
    memcpy(p->bytes, data, len);
    p->len = len;
    return 0;
}

static const struct bridge_port_ops fake_ops = { .write = fake_write };

// The ports' indices in the router's table (0, 1, 2 below).
static int port_default_a, port_default_b, port_degraded;

// Put the bridge and the device half in a known state: a bridge of two default
// ports and one degraded one (the degraded port's id is its route, which is why
// it takes no part in a fan-out), and a device half answering on `own_id`.
static void
setup(uint32_t own_id)
{
    static const uint8_t uuid[MUX_UUID_LEN] = { 1, 2, 3, 4, 5, 6 };
    memset(bridge_ports, 0, sizeof(bridge_ports));
    memset(bridge_id_port, 0, sizeof(bridge_id_port));
    memset(ports, 0, sizeof(ports));
    sent_count = restart_count = bootloader_count = 0;
    mux_set_uuid(uuid);
    mux_set_assigned(own_id);
    port_default_a = bridge_add_port(&fake_ops, &ports[0], 0);
    port_default_b = bridge_add_port(&fake_ops, &ports[1], 0);
    port_degraded = bridge_add_port(&fake_ops, &ports[2], 6);
    check(port_default_a == 0 && port_default_b == 1 && port_degraded == 2,
          "the bridge takes two default ports and one degraded one");
}

/****************************************************************
 * Frames, fed the way the console feeds them
 ****************************************************************/

// One whole unit for `arb` carrying the admin frame `[args…]`, and what the
// device half does with it (the header stripped is what mux_input hands over).
static uint_fast8_t
feed_admin(uint32_t arb, const uint8_t *args, uint_fast8_t args_len)
{
    uint8_t unit[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
    uint_fast8_t len = mux_admin_unit(unit, sizeof(unit), arb, args, args_len);
    if (!len) {
        printf("FAIL could not build a %#x unit\n", (unsigned)arb);
        failures++;
        return 0;
    }
    mux_unit(arb, &unit[MUX_HEADER_BYTES], len - MUX_HEADER_BYTES);
    return len;
}

// The arb a recorded answer went up on, and its admin frame.
static int
sent_unit(int i, uint32_t *arb, struct mux_admin *admin)
{
    if (i >= sent_count)
        return 0;
    uint_fast8_t consumed = 0;
    if (mux_decode_header(sent[i].bytes, sent[i].len, arb, &consumed)
        != MUX_HEADER_COMPLETE)
        return 0;
    return mux_parse_admin(&sent[i].bytes[consumed], sent[i].len - consumed
                           , admin);
}

/****************************************************************
 * The tests
 ****************************************************************/

// The broadcast channel's unchanged behaviour is the control: a restart named by
// node id is on the unicast channel now, acts on the one device it names, and
// that device does not answer.
static void
test_a_unicast_restart_acts_only_on_the_device_it_names(void)
{
    setup(1);
    static const uint8_t restart_named[] = { 1, MUX_CMD_RESTART_DEVICE };
    feed_admin(MUX_ADMIN_UNICAST, restart_named, sizeof(restart_named));
    check(restart_count == 1, "the device the id names restarts, once");
    check(sent_count == 0, "and says nothing back");
    check(ports[0].writes == 1 && ports[1].writes == 1,
          "the unit reached every default port");
    check(ports[2].writes == 0, "the degraded port took no part in the fan-out");
    check(ports[0].len == MUX_HEADER_BYTES + 1 + sizeof(restart_named)
          && !memcmp(&ports[0].bytes[MUX_HEADER_BYTES + 1], restart_named
                     , sizeof(restart_named)),
          "and it went out byte for byte, id byte and all");

    // The control: the same frame naming another device is still fanned out to
    // every port, and no device acts on it or answers it.
    setup(1);
    static const uint8_t restart_other[] = { 5, MUX_CMD_RESTART_DEVICE };
    feed_admin(MUX_ADMIN_UNICAST, restart_other, sizeof(restart_other));
    check(restart_count == 0, "a device the id does not name does not restart");
    check(sent_count == 0, "and does not answer either - it stays silent");
    check(ports[0].writes == 1 && ports[1].writes == 1,
          "while the unit itself still reaches every default port");

    // 0xff names every device, the ones with no id yet included: that is the
    // broadcast restart the old channel spelled [0x05][0xff].
    setup(1);
    static const uint8_t restart_all[] = { MUX_BROADCAST_ID
                                           , MUX_CMD_RESTART_DEVICE };
    feed_admin(MUX_ADMIN_UNICAST, restart_all, sizeof(restart_all));
    check(restart_count == 1, "0xff restarts every device, this one included");
    check(sent_count == 0, "and it answers nothing");
}

// The pointed scan: answered by the device the id names, on the unicast reply
// channel, with the answering device's own id as the frame's first byte.
static void
test_a_unicast_scan_is_answered_by_the_named_device_only(void)
{
    setup(1);
    static const uint8_t scan[] = { 1, MUX_CMD_QUERY_UNASSIGNED };
    feed_admin(MUX_ADMIN_UNICAST, scan, sizeof(scan));
    check(sent_count == 1, "the named device answers, once");
    uint32_t arb = 0;
    struct mux_admin admin;
    if (sent_count == 1 && sent_unit(0, &arb, &admin)) {
        check(arb == MUX_ADMIN_UNICAST_REPLY,
              "on the unicast reply channel (0x3f3)");
        check(admin.args_len == 1 + 1 + MUX_UUID_LEN,
              "the answer is [id][resp][uuid], nothing else");
        check(admin.args[0] == 1, "its first byte is the answering device's id");
        check(admin.args[1] == MUX_RESP_NEED_NODEID, "then the response byte");
        check(!memcmp(&admin.args[2], mux_uuid(), MUX_UUID_LEN),
              "and then the uuid the board names itself by");
    }

    // The control: an id that names nobody is not answered at all.
    setup(1);
    static const uint8_t scan_other[] = { 7, MUX_CMD_QUERY_UNASSIGNED };
    feed_admin(MUX_ADMIN_UNICAST, scan_other, sizeof(scan_other));
    check(sent_count == 0, "a scan naming another device is not answered");

    // 0xff names every device, so an id-less board answers it too - and names
    // itself with the id it has (none), which is how a host finds an unnamed
    // board on a channel it did not expect it on.
    setup(0);
    static const uint8_t scan_all[] = { MUX_BROADCAST_ID
                                        , MUX_CMD_QUERY_UNASSIGNED };
    feed_admin(MUX_ADMIN_UNICAST, scan_all, sizeof(scan_all));
    check(sent_count == 1, "a device with no id answers a 0xff scan");
    if (sent_count == 1 && sent_unit(0, &arb, &admin))
        check(arb == MUX_ADMIN_UNICAST_REPLY && admin.args_len > 0
              && admin.args[0] == 0
              && admin.args[1] == MUX_RESP_NEED_NODEID,
              "and its first byte is the id it has: none, then the response");
}

// Both admin channels are one routing rule: every default port gets a copy, no
// degraded port does, and this instance's own device half reads one too.
static void
test_the_unicast_channel_is_fanned_out_like_the_broadcast_one(void)
{
    setup(1);
    static const uint8_t bootloader_broadcast[] = { MUX_CMD_REQUEST_BOOTLOADER
                                                    , 1, 2, 3, 4, 5, 6 };
    uint_fast8_t len = feed_admin(MUX_ADMIN_LISTEN, bootloader_broadcast
                                  , sizeof(bootloader_broadcast));
    check(bootloader_count == 1, "the broadcast reaches this instance's device half");
    check(ports[0].writes == 1 && ports[1].writes == 1 && ports[2].writes == 0,
          "0x3f0 goes to every default port and to no degraded one");
    check(ports[0].len == len
          && !memcmp(ports[0].bytes, ports[1].bytes, len),
          "both copies are the same unit");

    setup(1);
    static const uint8_t bootloader_unicast[] = { 1, MUX_CMD_REQUEST_BOOTLOADER };
    len = feed_admin(MUX_ADMIN_UNICAST, bootloader_unicast
                     , sizeof(bootloader_unicast));
    check(bootloader_count == 1, "so does the unicast one");
    check(ports[0].writes == 1 && ports[1].writes == 1 && ports[2].writes == 0,
          "0x3f2 goes to every default port and to no degraded one");
    check(ports[0].len == len
          && !memcmp(ports[0].bytes, ports[1].bytes, len),
          "and that fan-out is the same shape as the broadcast one's");
}

// An answer coming up a port: the bridge appends the port index to a NEED_NODEID
// answer's path, on both reply channels, and rewrites nothing else.
static void
test_a_unicast_answer_goes_up_with_its_path(void)
{
    static const uint8_t uuid[MUX_UUID_LEN] = { 0xA0, 0xA1, 0xA2, 0xA3, 0xA4, 0xA5 };
    setup(1);
    uint8_t unit[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
    // [id][0x20][uuid] coming up 0x3f3, the shape the unicast scan's answer has.
    uint8_t answer[1 + 1 + MUX_UUID_LEN];
    answer[0] = 5;
    answer[1] = MUX_RESP_NEED_NODEID;
    memcpy(&answer[2], uuid, MUX_UUID_LEN);
    uint_fast8_t len = mux_admin_unit(unit, sizeof(unit), MUX_ADMIN_UNICAST_REPLY
                                      , answer, sizeof(answer));
    check(len > 0, "the test builds a device's unicast answer");
    bridge_port_input(port_default_a, unit, len);
    check(sent_count == 1, "the answer goes up");
    uint32_t arb = 0;
    struct mux_admin admin;
    if (sent_count == 1 && sent_unit(0, &arb, &admin)) {
        check(arb == MUX_ADMIN_UNICAST_REPLY, "on the channel it arrived on");
        check(admin.args_len == sizeof(answer) + 1, "one byte longer - the path");
        check(admin.args[0] == 5 && admin.args[1] == MUX_RESP_NEED_NODEID
              && !memcmp(&admin.args[2], uuid, MUX_UUID_LEN),
              "with the id byte and the answer where they were (the response"
              " byte's position follows the channel)");
        check(admin.args[admin.args_len - 1] == (MUX_PATH_FLAG | port_default_a),
              "and the port index appended as the path byte");
    }

    // The control: a 0x3f3 frame that is not a NEED_NODEID answer goes up
    // untouched - nothing to place, nothing appended.
    setup(1);
    static const uint8_t other[] = { 5, 0x1f };
    len = mux_admin_unit(unit, sizeof(unit), MUX_ADMIN_UNICAST_REPLY, other
                         , sizeof(other));
    bridge_port_input(port_default_b, unit, len);
    check(sent_count == 1, "another 0x3f3 frame goes up too");
    if (sent_count == 1 && sent_unit(0, &arb, &admin))
        check(admin.args_len == sizeof(other)
              && !memcmp(admin.args, other, sizeof(other)),
              "byte for byte, with no path appended");

    // The broadcast answer is the old channel's, and its response byte is the
    // frame's first: that behaviour has to be exactly what it was.
    setup(1);
    uint8_t broadcast_answer[1 + MUX_UUID_LEN];
    broadcast_answer[0] = MUX_RESP_NEED_NODEID;
    memcpy(&broadcast_answer[1], uuid, MUX_UUID_LEN);
    len = mux_admin_unit(unit, sizeof(unit), MUX_ADMIN_REPLY, broadcast_answer
                         , sizeof(broadcast_answer));
    bridge_port_input(port_default_a, unit, len);
    if (sent_count == 1 && sent_unit(0, &arb, &admin))
        check(arb == MUX_ADMIN_REPLY
              && admin.args_len == sizeof(broadcast_answer) + 1
              && admin.args[admin.args_len - 1] == (MUX_PATH_FLAG | port_default_a),
              "a 0x3f1 answer still grows its path at args[0]");
}

// The wire format: the admin channels are ordinary ids now, and the band that
// names no address starts one past them.
static void
test_the_admin_channels_decode_and_the_reserved_band_starts_after_them(void)
{
    static const uint32_t channels[4] = { MUX_ADMIN_LISTEN, MUX_ADMIN_REPLY
                                          , MUX_ADMIN_UNICAST
                                          , MUX_ADMIN_UNICAST_REPLY };
    uint8_t marker = MUX_ADMIN_FLAG | 1;
    uint8_t buf[8];
    for (int i = 0; i < 4; i++) {
        uint32_t arb = 0;
        uint_fast8_t consumed = 0;
        buf[2] = marker;
        check(mux_encode_header(buf, channels[i], marker) == MUX_HEADER_BYTES,
              i == 2 ? "a header can name 0x3f2"
              : i == 3 ? "and 0x3f3" : "the broadcast pair still encodes");
        check(mux_decode_header(buf, MUX_HEADER_SCAN_BYTES, &arb, &consumed)
              == MUX_HEADER_COMPLETE && arb == channels[i],
              i == 2 ? "and it decodes back to 0x3f2"
              : i == 3 ? "and that one back to 0x3f3"
              : "and the broadcast pair decodes back");
    }
    check(MUX_HEADER_RESERVED_FIRST == 0x3f4,
          "the reserved band starts at 0x3f4");
    check(mux_encode_header(buf, MUX_HEADER_RESERVED_FIRST, marker) == 0,
          "an id in the reserved band names no address, so no header is written");
    // The control the other way round: the same two bytes written by hand for
    // 0x3f4 are a well-formed codeword (the check bits agree), and the decoder
    // still drops them - the band is what rules that id out, not the codeword.
    uint32_t code = mux_codeword(mux_data_value(MUX_HEADER_RESERVED_FIRST, marker));
    uint32_t arb = 0;
    uint_fast8_t consumed = 0;
    buf[0] = 0x80 | ((MUX_HEADER_RESERVED_FIRST >> 3) & 0x7f);
    buf[1] = (mux_check_bits(code) << 3) | (MUX_HEADER_RESERVED_FIRST & 7);
    buf[2] = marker;
    check(mux_syndrome(code) == 0, "a 0x3f4 header is a valid codeword");
    check(mux_decode_header(buf, MUX_HEADER_SCAN_BYTES, &arb, &consumed)
          == MUX_HEADER_INVALID, "and is still dropped as naming no address");
}

// The device channel carries data frames only now: a marker byte on it is the
// parser's business, and no command is executed for it.
static void
test_the_device_channel_no_longer_carries_admin(void)
{
    setup(1);
    uint8_t unit[MUX_HEADER_BYTES + 1 + MUX_ADMIN_DATA_MAX];
    static const uint8_t restart[] = { MUX_CMD_RESTART_DEVICE };
    uint_fast8_t len = mux_admin_unit(unit, sizeof(unit), mux_arb_id(1), restart
                                      , sizeof(restart));
    check(len > 0, "the old shape - a command on the device channel - still frames");
    int result = mux_unit(mux_arb_id(1), &unit[MUX_HEADER_BYTES]
                          , len - MUX_HEADER_BYTES);
    check(result == MUX_UNIT_OURS,
          "but it is handed to the parser as an ordinary frame");
    check(restart_count == 0, "so no command is executed for it");
    check(sent_count == 0, "and nothing is answered");

    // The control: on the unicast channel the same command does restart this
    // device, so the silence above is the channel, not a broken dispatch.
    static const uint8_t unicast[] = { 1, MUX_CMD_RESTART_DEVICE };
    feed_admin(MUX_ADMIN_UNICAST, unicast, sizeof(unicast));
    check(restart_count == 1, "the unicast channel's copy of it does act");
}

int
main(void)
{
    test_a_unicast_restart_acts_only_on_the_device_it_names();
    test_a_unicast_scan_is_answered_by_the_named_device_only();
    test_the_unicast_channel_is_fanned_out_like_the_broadcast_one();
    test_a_unicast_answer_goes_up_with_its_path();
    test_the_admin_channels_decode_and_the_reserved_band_starts_after_them();
    test_the_device_channel_no_longer_carries_admin();
    if (failures) {
        printf("FAILED: %d failure(s)\n", failures);
        return 1;
    }
    printf("PASSED: 0 failure(s)\n");
    return 0;
}
