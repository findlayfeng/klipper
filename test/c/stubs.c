// The few symbols the firmware sources under test call out to.
//
// They are here so a unit test can link `src/mux.c` (and anything else that is
// pure logic) without a board: nothing in these tests sends, restarts or shuts
// down, and the stubs say so if one ever tries.

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

void
mux_send(const uint8_t *bytes, uint_fast8_t len)
{
    (void)bytes;
    (void)len;
    fprintf(stderr, "stub: mux_send called (%u bytes)\n", (unsigned)len);
    abort();
}

void
mcu_restart(void)
{
    fprintf(stderr, "stub: mcu_restart called\n");
    abort();
}

void
sched_shutdown(const char *msg)
{
    fprintf(stderr, "stub: shutdown: %s\n", msg);
    abort();
}

const char *
ctr_lookup_static_string(uint32_t index)
{
    (void)index;
    return "";
}
