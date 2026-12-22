#ifndef __CANBUS_H__
#define __CANBUS_H__

#include <stdint.h> // uint32_t

struct canbus_msg {
    uint32_t id;
    uint32_t dlc;
    union {
        uint8_t data[8];
        uint32_t data32[2];
    };
};

#define CANMSG_ID_RTR (1<<30)
#define CANMSG_ID_EFF (1<<31)

#define CANMSG_DATA_LEN(msg) ((msg)->dlc > 8 ? 8 : (msg)->dlc)

struct canbus_status {
    uint32_t rx_error, tx_error, tx_retries;
    uint32_t bus_state;
};

enum {
    CANBUS_STATE_ACTIVE, CANBUS_STATE_WARN, CANBUS_STATE_PASSIVE,
    CANBUS_STATE_OFF,
};

// callbacks provided by board specific code
int canhw_send(struct canbus_msg *msg);
void canhw_set_filter(uint32_t id);
void canhw_get_status(struct canbus_status *status);

// The same, naming the controller they are for. A driver that hands more than
// one controller to the bridge's CAN ports numbers them (stm32/can.c drives
// both bxCAN controllers of an F4), and a port is one controller - so the
// port's calls name which, and one controller's frames and filters are never the
// other's. Only that driver implements these; the forms above are the one
// controller a single-controller driver has (canbus_send() and its siblings
// below are these with ctrl 0 on every other arch). 'ctrl' is the driver's
// numbering: 0 is the first controller it drives.
int canhw_send_ctrl(int ctrl, struct canbus_msg *msg);
// Set the rate of that controller's bus, in bits per second. Called at power-up
// with the build's CAN rate, and again when a bridge CAN port is opened for the
// rate its host picked (generic/bridge_can.c). Returns 0 on success, -1 when
// the driver cannot represent this rate for its clock.
int canhw_set_rate_ctrl(int ctrl, uint32_t bitrate);
// Add one more entry to that controller's hardware receive filter, on top of
// the ids it installs for this node.  arb and mask are an 11-bit standard
// arbitration id and its "must match" bits (a set mask bit means the
// corresponding arb bit must be equal).  Returns 0 on success, -1 if no filter
// is left or the driver cannot add filters.  Only called from a
// CONFIG_CANBUS_FILTER_MULTI build, and only implemented by a driver whose
// architecture selects that option.
int canhw_add_filter_ctrl(int ctrl, uint32_t arb, uint32_t mask);
// A bridge build's CAN candidates (generic/bridge_can.c): the candidate a slot
// names is one controller on one pair of pins, so the backend asks which
// controller that is (the driver's number, -1 for a slot this build does not
// offer) and asks the driver to take the pins when the host opens the port.
// Connecting is not part of power-up: a candidate nobody opens takes no pins.
int canhw_port_ctrl(int slot);
void canhw_port_connect(int slot);

// canbus.c
int canbus_send(struct canbus_msg *msg);
int canbus_send_ctrl(int ctrl, struct canbus_msg *msg);
void canbus_set_filter(uint32_t id);
void canbus_notify_tx(void);
void canbus_notify_tx_ctrl(int ctrl);
void canbus_process_data(struct canbus_msg *msg);
void canbus_process_data_ctrl(int ctrl, struct canbus_msg *msg);

#endif // canbus.h
