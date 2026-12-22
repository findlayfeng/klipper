// C-level unit tests for the console receive paths.
//
// These exist because the two defects below could not be caught by anything the
// repository runs today: `cargo test` never compiles the firmware's C, and the
// build matrix only proves the sources compile. Both were found by reading the
// code and then by a board misbehaving:
//
//  1. **The receive window must hold one whole mux unit.** `mux_input` hands a
//     unit to the parser only when all of it is in the buffer (its PARTIAL rule).
//     A window sized for a bare frame (72 bytes) leaves every tunnel unit of 17
//     words or more PARTIAL forever: nothing is consumed, the ring fills, the
//     console stops answering and there is no way back. The fix is a window of
//     `MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX`; the test asserts progress at
//     that size **and** that a smaller window makes no progress at all, which is
//     what makes it a regression test rather than a happy path.
//
//  2. **A short packet at the ring's wrap must not copy past what arrived.**
//     A hand-rolled `memcpy(ring, &src[run], ret - run)` underflows when the
//     producer delivers fewer bytes than the distance to the wrap, which is a
//     legal short USB packet; the unsigned difference wraps to about SIZE_MAX and
//     the write takes the board down. `rx_ring_store` cannot express it, and the
//     test guards the bytes past the ring with a sentinel.
//
// Build and run: `make -C test/c`.

#include <stdint.h>
#include <stdio.h>
#include <string.h>

// The source under test, included so its statics (mux_head_scan and friends) are
// reachable: this is a unit test of that file, not of a copy of it.
#include "../src/mux.c"

#include "../src/generic/rx_ring.h" // RX_WINDOW_MAX, rx_ring_store

static int failures;

static void
check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        failures++;
}

// Build one tunnel unit carrying `words` words of block, headed for this
// device's own arbitration id, into `out`. Answers the unit's length (header and
// frame), 0 when it does not fit.
static size_t
build_tunnel_unit(uint8_t *out, size_t size, uint32_t words)
{
    uint8_t body[MUX_TUNNEL_FRAME_MAX];
    size_t frame_len = mux_tunnel_frame_len(words);
    if (!frame_len || frame_len > sizeof(body))
        return 0;
    // A tunnel frame's own shape is the block's: a tag pair, a word count, the
    // words, and the sync the parser looks for.
    memset(body, 0, frame_len);
    body[0] = MUX_TUNNEL_TAG0;
    body[1] = MUX_TUNNEL_TAG1;
    body[MUX_TUNNEL_POS_WORDCNT] = (uint8_t)words;
    body[frame_len - 1] = MESSAGE_SYNC;
    if (MUX_HEADER_BYTES + frame_len > size)
        return 0;
    if (!mux_encode_header(out, mux_arb_id(mux_node_id()), body[0]))
        return 0;
    memcpy(&out[MUX_HEADER_BYTES], body, frame_len);
    return MUX_HEADER_BYTES + frame_len;
}

// 1. A window of one unit's worth makes progress; a window of one frame's worth
//    does not - which is the defect, and the reason the window is sized this way.
static void
test_the_window_must_hold_a_whole_unit(void)
{
    // This device's own id: the unit is then one the mux hands to the parser,
    // which is the case the window has to be able to carry.
    mux_adopt_id(5);
    uint8_t unit[MUX_HEADER_BYTES + MUX_TUNNEL_FRAME_MAX];
    size_t unit_len = build_tunnel_unit(unit, sizeof(unit), 17);
    printf("# tunnel unit for 17 words: %u bytes (window is %u)\n"
           , (unsigned)unit_len, (unsigned)RX_WINDOW_MAX);
    check(unit_len == (size_t)(MUX_HEADER_BYTES + 17 * 4 + 8)
          , "the unit is a header plus a 17-word tunnel block");

    // The window the firmware uses is big enough for this unit - the assertion
    // the defect broke - and the unit is then handed over whole, with its header
    // consumed and its frame left for the parser.
    check(RX_WINDOW_MAX >= unit_len, "the window holds a 17-word unit");
    uint8_t buf[sizeof(unit)];
    memcpy(buf, unit, unit_len);
    size_t len = unit_len;
    int ready = mux_input(buf, &len);
    printf("# window %u: ready=%d len=%u\n", (unsigned)RX_WINDOW_MAX, ready, (unsigned)len);
    // What comes back for the parser is the frame, with the header stripped.
    check(ready == 1 && len == unit_len - MUX_HEADER_BYTES
          , "a whole unit in a window of one unit is handed over");

    // The window the defect used (a bare frame): `mux_input` cannot hand the
    // unit over, consumes nothing, and the console would stop here for good.
    uint8_t small[sizeof(unit)];
    memcpy(small, unit, unit_len);
    size_t small_len = MESSAGE_MAX + 8;
    int small_ready = mux_input(small, &small_len);
    printf("# window %u: ready=%d len=%u\n", (unsigned)(MESSAGE_MAX + 8), small_ready, (unsigned)small_len);
    check(!small_ready && small_len == (size_t)(MESSAGE_MAX + 8)
          , "a window of one frame leaves the unit PARTIAL and consumes nothing");
    (void)ready;
}

// 2. The wrap copy: a short run is clamped to what arrived, and the bytes past
//    the ring are untouched.
static void
test_a_short_packet_at_the_wrap_writes_only_what_arrived(void)
{
    enum { SIZE = 16 };
    uint8_t ring[SIZE + 8];
    memset(ring, 0xab, sizeof(ring));      // sentinel past the ring's end
    uint8_t src[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };

    // Six bytes left before the wrap, and only two arrived.
    rx_ring_store(ring, SIZE, SIZE - 6, src, 2);
    check(ring[SIZE - 6] == 1 && ring[SIZE - 5] == 2
          , "a short packet lands where it was written");
    check(ring[SIZE - 4] == 0xab
          , "the bytes after a short packet are left alone");

    int untouched = 1;
    for (size_t i = SIZE; i < sizeof(ring); i++)
        if (ring[i] != 0xab)
            untouched = 0;
    check(untouched, "nothing is written past the ring");

    // A run that really does cross the wrap is still copied whole.
    memset(ring, 0xab, sizeof(ring));
    rx_ring_store(ring, SIZE, SIZE - 2, src, 5);
    check(ring[SIZE - 2] == 1 && ring[SIZE - 1] == 2 && ring[0] == 3
          && ring[1] == 4 && ring[2] == 5
          , "a packet that crosses the wrap is copied around the corner");
    check(ring[3] == 0xab, "and stops after what arrived");
}

int
main(void)
{
    test_the_window_must_hold_a_whole_unit();
    test_a_short_packet_at_the_wrap_writes_only_what_arrived();
    printf("%s: %d failure(s)\n", failures ? "FAILED" : "PASSED", failures);
    return failures ? 1 : 0;
}
