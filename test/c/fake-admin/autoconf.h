// The configuration the admin-unicast unit test compiles mux.c and bridge.c with.
//
// A bridge build with a bootloader request, so both admin channels' command
// tables are live in the test: `fake-bridge/autoconf.h` is the CAN port's and
// leaves that request out, which would make a REQUEST_BOOTLOADER a silent no-op
// there and prove nothing. The port count is what the test's three ports need.
#ifndef __TEST_AUTOCONF_ADMIN_H
#define __TEST_AUTOCONF_ADMIN_H

#define CONFIG_MUX_SERIAL 1
#define CONFIG_MUX_CAN 0
#define CONFIG_BRIDGE 1
#define CONFIG_HAVE_BOOTLOADER_REQUEST 1

// Two default ports and one degraded one, which is the shape the fan-out rules
// are stated over (bridge.c bridge_fan_out).
#define CONFIG_BRIDGE_MAX_PORTS 3

#endif
