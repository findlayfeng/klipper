// The configuration the CAN-port unit test compiles generic/bridge_can.c with.
//
// A bridge build that has a CAN downstream port: the router, the port backend,
// and the filter capability the port's receive band needs. Kept to what the file
// under test reads - `fake/autoconf.h` is the console-side one and this suite
// needs CONFIG_BRIDGE and CONFIG_CANBUS_FILTER_MULTI, which that one leaves off.
#ifndef __TEST_AUTOCONF_BRIDGE_H
#define __TEST_AUTOCONF_BRIDGE_H

#define CONFIG_MUX_SERIAL 1
#define CONFIG_MUX_CAN 0
#define CONFIG_BRIDGE 1
#define CONFIG_CANBUS_FILTER_MULTI 1
#define CONFIG_HAVE_BOOTLOADER_REQUEST 0

// How many downstream node ids the port can reassemble at once: the Kconfig
// value the build was made with (src/Kconfig, reported in the dictionary too).
#define CONFIG_BRIDGE_CAN_NODE_MAX 4

// The candidate list: one CAN1 pin pair is enough to have a controller the test
// can open (slot 0). The rest is off, so the build offers one controller.
#define CONFIG_STM32_BRIDGE_CAN1_PB8_PB9 1
#define CONFIG_STM32_BRIDGE_CAN1_PD0_PD1 0
#define CONFIG_STM32_BRIDGE_CAN2_PB5_PB6 0
#define CONFIG_STM32_BRIDGE_CAN2_PB12_PB13 0

#endif
