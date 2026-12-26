# C-level unit tests for the firmware's console receive paths and its bridge's
# CAN downstream port.
#
#   make -C test/c        build and run
#
# The firmware sources are compiled for the host here, with a fake `autoconf.h`
# standing in for the configuration a board build would generate (`fake/` for the
# console side, `fake-bridge/` for a bridge build with a CAN port). Only pure
# logic is tested this way - the parts whose defects no build and no Rust test can
# see.

CC ?= cc
# `-Wno-unterminated-string-initialization`: the firmware's DECL_CTR macros
# (src/ctr.h) declare a fixed-size request string on purpose, and newer host gcc
# warns about it. The board's own toolchain does not, and nothing under test
# depends on the wording, so the host build just silences it.
CFLAGS ?= -O1 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter \
	-Wno-unterminated-string-initialization

RING := ../../out/test-c-ring-window
CAN := ../../out/test-c-bridge-can
ADMIN := ../../out/test-c-admin-unicast
CONSOLE := ../../out/test-c-console-queue

all: run

$(RING): ring_window_test.c stubs.c ../../src/mux.c ../../src/generic/rx_ring.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Ifake -I../../src -o $@ ring_window_test.c stubs.c

$(CAN): bridge_can_test.c stubs.c ../../src/generic/bridge_can.c ../../src/mux.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Ifake-bridge -Ifake -I../../src -o $@ bridge_can_test.c \
		stubs.c

# Its own stubs: this one records what the device half sends and what the router
# writes to a port, so it cannot share stubs.c (whose mux_send aborts).
$(ADMIN): admin_unicast_test.c ../../src/mux.c ../../src/bridge.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Ifake-admin -I../../src -o $@ admin_unicast_test.c

# The linux console needs its board headers (irq.h/misc.h) and openpty from
# libutil; its own stubs live in the test file so it does not link stubs.c.
$(CONSOLE): console_queue_test.c ../../src/linux/console.c ../../src/mux.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Ifake-console -I../../src -o $@ console_queue_test.c -lutil

run: $(RING) $(CAN) $(ADMIN) $(CONSOLE)
	./$(RING)
	./$(CAN)
	./$(ADMIN)
	./$(CONSOLE)

clean:
	rm -f $(RING) $(CAN) $(ADMIN) $(CONSOLE)

.PHONY: all run clean
