// C-level unit test for the mux serial console's output queue
// (src/linux/console.c): console_queue() must hand the unit it was given to the
// tty before it returns.
//
// Why it exists: the linux process task loop sleeps in ppoll when no task asks
// for another pass, and console_queue() used to flush only *before* appending
// the new unit. A reply handed to mux_send() / console_sendf() therefore waited
// in transmit_buf for the next task wake-up. A bridge's 1 ms port poll timer
// masks that, but a mux device that carries no ports has only the periodic timer
// (and its first tick lands about a second after boot): a reply to a scan
// arriving inside that window went out up to ~1 s late, and the 500 ms scan
// window could see no answer at all. The queue now flushes after appending.
//
// What the tests pin down, each with its control:
//
//  1. console_queue() writes the new unit to the tty immediately: the bytes are
//     on the readable end of the pipe before any further task pass runs. (On
//     the old code the read behind it sees EAGAIN - the unit is still queued.)
//  2. A unit the pty does not take whole stays queued in order, and the next
//     console_task() pass flushes exactly that tail: no loss, no duplication.
//
// Build and run: `make -C test/c`.

// console.c defines it too, but the feature macro has to be in place before
// the first system header here pulls in poll.h.
#define _GNU_SOURCE
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

// The source under test is included so its statics (the transmit queue,
// main_pfd, console_queue, console_task) are reachable here.
#include "../src/linux/console.c"

static int failures;

static void
check(int ok, const char *what)
{
    printf("%s %s\n", ok ? "ok  " : "FAIL", what);
    if (!ok)
        failures++;
}

/****************************************************************
 * The symbols the console calls out to
 ****************************************************************/

// The console task's read side and the dispatch of received commands: this
// test drives the output queue only, and a call here would be a test bug.
int
mux_input(uint8_t *buf, size_t *len)
{
    (void)buf;
    (void)len;
    printf("FAIL mux_input called\n");
    failures++;
    return 0;
}

uint_fast8_t
mux_out_header(uint8_t *buf, uint8_t first)
{
    (void)buf;
    (void)first;
    abort();
}

uint_fast8_t
mux_out_header_len(void)
{
    abort();
}

uint_fast8_t
command_encode_and_frame(uint8_t *buf, uint_fast8_t bus_size
                         , const struct command_encoder *ce, va_list args)
{
    (void)buf;
    (void)bus_size;
    (void)ce;
    (void)args;
    abort();
}

int_fast8_t
command_find_and_dispatch(uint8_t *buf, uint_fast8_t buf_len
                          , uint_fast8_t *pop_count)
{
    (void)buf;
    (void)buf_len;
    (void)pop_count;
    printf("FAIL command_find_and_dispatch called\n");
    failures++;
    return 0;
}

// No task wake-up is requested in these tests: console_task() then does only
// its start-of-pass flush, which is what case 2 is about.
uint8_t
sched_check_wake(struct task_wake *w)
{
    (void)w;
    return 0;
}

void
sched_wake_task(struct task_wake *w)
{
    (void)w;
}

uint8_t
ctr_lookup_static_string(const char *str)
{
    (void)str;
    return 0;
}

void
sched_shutdown(uint_fast8_t reason)
{
    (void)reason;
    printf("FAIL the console shut down\n");
    failures++;
    abort();
}

/****************************************************************
 * Helpers
 ****************************************************************/

static int
make_pipe(int fds[2])
{
    if (pipe(fds)) {
        perror("pipe");
        return -1;
    }
    for (int i = 0; i < 2; i++) {
        int flags = fcntl(fds[i], F_GETFL);
        if (flags < 0 || fcntl(fds[i], F_SETFL, flags | O_NONBLOCK) < 0) {
            perror("fcntl");
            return -1;
        }
    }
    main_pfd[MP_TTY_IDX].fd = fds[1];
    main_pfd[MP_TTY_IDX].events = POLLIN;
    return 0;
}

// Read whatever is waiting on the pipe's read end, up to `size` bytes. Returns
// the byte count, or -1 on error (EAGAIN when nothing is there).
static ssize_t
take_bytes(int fd, uint8_t *buf, size_t size)
{
    return read(fd, buf, size);
}

// Drain a pipe whose write end is non-blocking, returning how many bytes came
// out and checking they are all the fill byte.
static size_t
drain_pipe(int rd, uint8_t fill, int *uniform)
{
    uint8_t buf[512];
    size_t total = 0;
    *uniform = 1;
    for (;;) {
        ssize_t n = read(rd, buf, sizeof(buf));
        if (n < 0) {
            if (errno == EAGAIN)
                return total;
            perror("read");
            *uniform = 0;
            return total;
        }
        if (n == 0)
            return total;
        for (ssize_t i = 0; i < n; i++)
            if (buf[i] != fill)
                *uniform = 0;
        total += (size_t)n;
    }
}

/****************************************************************
 * Cases
 ****************************************************************/

static void
test_a_queued_unit_is_written_before_console_queue_returns(void)
{
    int fds[2];
    if (make_pipe(fds))
        return;
    // One whole admin reply unit, header included, as mux_send() hands it over.
    const uint8_t unit[] = { 0xfe, 0xf9, 0x87, 0x20, 0x0d, 0x1e, 0x2f, 0x3a,
                             0x4b, 0x5c };
    console_queue(unit, sizeof(unit));

    uint8_t got[sizeof(unit) + 8];
    ssize_t n = take_bytes(fds[0], got, sizeof(got));
    check(n == (ssize_t)sizeof(unit)
          && !memcmp(got, unit, sizeof(unit))
          , "console_queue writes the unit to the tty before returning");
    check(take_bytes(fds[0], got, sizeof(got)) < 0 && errno == EAGAIN
          , "the unit is written once, not duplicated");

    close(fds[0]);
    close(fds[1]);
}

static void
test_a_tail_the_pty_refuses_stays_queued_until_the_next_pass(void)
{
    int fds[2];
    if (make_pipe(fds))
        return;

    // Fill the pipe until the tty stops taking bytes: the unit queued now
    // cannot go out, so both flushes inside console_queue() leave it queued.
    const uint8_t fill = 0xa5;
    uint8_t block[512];
    memset(block, fill, sizeof(block));
    while (write(fds[1], block, sizeof(block)) > 0) {
    }
    check(errno == EAGAIN, "the control pipe is full before the unit is queued");

    const uint8_t unit[] = { 0xfe, 0xf9, 0x87, 0x20, 0xaa, 0xbb, 0xcc, 0xdd,
                             0xee, 0xff };
    console_queue(unit, sizeof(unit));
    check(transmit_max - transmit_pos == sizeof(unit)
          , "a unit the pty refuses stays queued whole");

    // The queue holds one whole unit, not a partial write of it: everything in
    // the pipe is still the fill that was there, never the unit's bytes.
    int uniform = 0;
    size_t drained = drain_pipe(fds[0], fill, &uniform);
    check(drained > 0 && uniform
          , "the refused unit did not land in the pipe, not even partially");

    uint8_t got[sizeof(unit) + 16];
    check(take_bytes(fds[0], got, sizeof(got)) < 0 && errno == EAGAIN
          , "the queue still holds the unit after the pipe is drained");

    // The next scheduler pass is what flushes the queue (console_task runs its
    // flush before checking whether input woke it).
    console_task();
    ssize_t n = take_bytes(fds[0], got, sizeof(got));
    check(n == (ssize_t)sizeof(unit)
          && !memcmp(got, unit, sizeof(unit))
          , "the next console_task pass flushes the queued unit whole");
    check(take_bytes(fds[0], got, sizeof(got)) < 0 && errno == EAGAIN
          , "the tail is flushed once and the queue is empty");

    close(fds[0]);
    close(fds[1]);
}

int
main(void)
{
    test_a_queued_unit_is_written_before_console_queue_returns();
    test_a_tail_the_pty_refuses_stays_queued_until_the_next_pass();
    if (failures) {
        printf("%d failure(s)\n", failures);
        return 1;
    }
    printf("all console queue tests passed\n");
    return 0;
}
