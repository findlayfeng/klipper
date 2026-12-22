// The configuration the C-level unit tests compile the firmware sources with.
// Kept minimal on purpose: a test that needs another symbol says so here.
#ifndef __TEST_AUTOCONF_H
#define __TEST_AUTOCONF_H

#define CONFIG_MUX_SERIAL 1
#define CONFIG_MUX_CAN 0
#define CONFIG_BRIDGE 0
#define CONFIG_HAVE_BOOTLOADER_REQUEST 0

#endif
