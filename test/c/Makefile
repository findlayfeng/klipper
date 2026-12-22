# C-level unit tests for the firmware's console receive paths.
#
#   make -C test/c        build and run
#
# The firmware sources are compiled for the host here, with a fake `autoconf.h`
# standing in for the configuration a board build would generate (`fake/`).
# Only pure logic is tested this way - the parts whose defects no build and no
# Rust test can see.

CC ?= cc
# `-Wno-unterminated-string-initialization`: the firmware's DECL_CTR macros
# (src/ctr.h) declare a fixed-size request string on purpose, and newer host gcc
# warns about it. The board's own toolchain does not, and nothing under test
# depends on the wording, so the host build just silences it.
CFLAGS ?= -O1 -g -std=gnu11 -Wall -Wextra -Wno-unused-parameter \
	-Wno-unterminated-string-initialization

RING := ../../out/test-c-ring-window

all: run

$(RING): ring_window_test.c stubs.c ../../src/mux.c ../../src/generic/rx_ring.h
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -Ifake -I../../src -o $@ ring_window_test.c stubs.c

run: $(RING)
	./$(RING)

clean:
	rm -f $(RING)

.PHONY: all run clean