// The configuration the console-output-queue unit test compiles
// src/linux/console.c with.
//
// A linux process console that speaks the mux wire (CONFIG_MUX_SERIAL): the
// transmit queue under test exists only there, and the CAN console branch is
// left out so the tty path is the one compiled.
#ifndef __TEST_AUTOCONF_CONSOLE_H
#define __TEST_AUTOCONF_CONSOLE_H

#define CONFIG_MUX_SERIAL 1
#define CONFIG_CANSERIAL 0
#define CONFIG_MUX_CAN 0
#define CONFIG_BRIDGE 0
#define CONFIG_HAVE_BOOTLOADER_REQUEST 0

// internal.h derives NSECS_PER_TICK from it; nothing here uses the timer.
#define CONFIG_CLOCK_FREQ 1000000

#endif
