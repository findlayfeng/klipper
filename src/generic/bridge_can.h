#ifndef __BRIDGE_CAN_H
#define __BRIDGE_CAN_H

#include <stdint.h> // uint32_t
#include "autoconf.h" // CONFIG_STM32_BRIDGE_CAN1_PB8_PB9
#include "bridge.h" // struct bridge_port_ops
#include "port.h" // struct port_s, enum port_open_result

struct canbus_msg;

// A bridge build's CAN downstream ports (generic/bridge_can.c): each CAN
// candidate is one controller on one pair of pins, handed to the bridge the way
// a USART is (stm32/bridge_serial.c), so the devices wired to that bus are
// reached through the bridge's port commands. The seam itself is the
// dispatcher's (port.h, answered by stm32/bridge_port.c); this header is what
// the dispatcher and the CAN wrapper call, the way canserial.h is what
// canbus.c calls.

// How many CAN candidates this build offers: one entry of the dictionary's
// BRIDGE_CAN_PORTS each (a controller and its pins). The dispatcher
// (stm32/bridge_port.c) numbers them after every UART candidate, so this count
// is what BRIDGE_UART_COUNT adds on top of the USARTs, and canonical slot order
// is CAN1's pin variants first, then CAN2's. It is a preprocessor sum of the
// arch's per-candidate options, because the dispatcher's DECL_CONSTANT and the
// driver's candidate table (stm32/can.c) both have to fold it at compile time;
// those options are the only place the list is written down.
#define BRIDGE_CAN_CANDIDATES                                          \
    (CONFIG_STM32_BRIDGE_CAN1_PB8_PB9 + CONFIG_STM32_BRIDGE_CAN1_PD0_PD1 \
     + CONFIG_STM32_BRIDGE_CAN2_PB5_PB6 + CONFIG_STM32_BRIDGE_CAN2_PB12_PB13)

// How many controllers those candidates are on: one controller can be offered
// on more than one pin pair, but each controller is one bus and takes one port
// at a time, so the backend keeps its ports' state per controller. A CAN2
// candidate is the second bxCAN controller of an F4 part (the driver numbers it
// 1); a build that offers none has only the first.
#if CONFIG_STM32_BRIDGE_CAN2_PB5_PB6 || CONFIG_STM32_BRIDGE_CAN2_PB12_PB13
#define BRIDGE_CAN_CONTROLLERS 2
#else
#define BRIDGE_CAN_CONTROLLERS 1
#endif

// Open the CAN candidate 'slot' (0..BRIDGE_CAN_CANDIDATES-1) for 'p' at
// 'bitrate' bits per second. The rate is the port's, not the build's
// (config_can carries it), and a rate this controller cannot be set to is
// refused with PORT_OPEN_BAD_BAUD. A controller takes one object: a second
// candidate whose controller is already open is refused with PORT_OPEN_BUSY,
// even if its own pins are free - one controller drives one bus.
enum port_open_result bridge_can_open(struct port_s *p, uint32_t bitrate,
                                      int slot);

// Whether 'p' is the object that opened the CAN controller - how the dispatcher
// tells a CAN port from a USART one.
int bridge_can_owns(const struct port_s *p);

// The router's ops for 'p' as a downstream port.
const struct bridge_port_ops *bridge_can_port_ops(struct port_s *p);

// The bridge took 'p' as a downstream port with this index.
void bridge_can_set_port(struct port_s *p, int index);

// The CAN driver's two callbacks (generic/canbus.c): a frame heard on the bus,
// and the transmitter having room again. Both name the controller they came
// from, because a port is one controller and another controller's frames are
// not this port's. process_data() answers 1 when the frame belongs to this port
// (a device behind it), 0 for everything else on the bus.
int bridge_can_process_data(int ctrl, struct canbus_msg *msg);
void bridge_can_notify_tx(int ctrl);

#endif // __BRIDGE_CAN_H
