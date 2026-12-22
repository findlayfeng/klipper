// Wrapper functions connecting canserial.c to low-level can hardware
//
// Copyright (C) 2022  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h" // CONFIG_BRIDGE_PORT_CAN, CONFIG_CANSERIAL
#include "canbus.h" // canhw_send
#include "command.h" // DECL_CONSTANT
#if CONFIG_BRIDGE_PORT_CAN
#include "bridge_can.h" // bridge_can_process_data, bridge_can_notify_tx
#endif
#if CONFIG_CANSERIAL
#include "canserial.h" // canserial_notify_tx
#endif

#if CONFIG_CANSERIAL || CONFIG_USBCANBUS
// A node on this bus has one rate for its whole life, and the host checks the
// build's rate against the bus it is wiring up. A bridge CAN port has no node of
// its own: its rate is the host's to pick when it creates the port (config_can,
// src/port.c), so declaring a build-wide rate here would be a second, misleading
// answer to the same question.
DECL_CONSTANT("CANBUS_FREQUENCY", CONFIG_CANBUS_FREQUENCY);
#endif

int
canbus_send(struct canbus_msg *msg)
{
    return canhw_send(msg);
}

void
canbus_set_filter(uint32_t id)
{
    canhw_set_filter(id);
}

// The controller a bridge build's CAN port is on (generic/bridge_can.c): a port
// is one controller, so the calls it makes name which one.
int
canbus_send_ctrl(int ctrl, struct canbus_msg *msg)
{
    return canhw_send_ctrl(ctrl, msg);
}

void
canbus_notify_tx(void)
{
#if CONFIG_BRIDGE_PORT_CAN
    // The bridge's CAN downstream port queues its own blobs: a blob the
    // mailboxes could not take waits there until the transmitter frees one.
    bridge_can_notify_tx(0);
#endif
#if CONFIG_CANSERIAL
    canserial_notify_tx();
#endif
}

void
canbus_notify_tx_ctrl(int ctrl)
{
#if CONFIG_BRIDGE_PORT_CAN
    bridge_can_notify_tx(ctrl);
#elif CONFIG_CANSERIAL
    (void)ctrl;
    // A **node** on this bus is what filled those mailboxes, and the interrupt
    // that reports them drained has to wake the task that could not hand the
    // rest over (`canhw_send_on` arms TMEIE and returns -1 for exactly that
    // case). The generic entry does this (`canbus_notify_tx` ->
    // `canserial_notify_tx`); this controller-specific one was written for the
    // bridge's ports and left the node calling nobody, so a node's remaining
    // bytes waited for an unrelated wake-up - on the bench that made one
    // identify chunk take ~200 ms instead of ~0.2 ms (2026-11-01).
    canserial_notify_tx();
#else
    (void)ctrl;
#endif
}

void
canbus_process_data(struct canbus_msg *msg)
{
#if CONFIG_BRIDGE_PORT_CAN
    // The frames of the devices behind the bridge's CAN port belong to the
    // router; it answers whether it took the frame. Everything else on the bus
    // is this node's own traffic (or nobody's) and falls through.
    if (bridge_can_process_data(0, msg))
        return;
#endif
#if CONFIG_CANSERIAL
    canserial_process_data(msg);
#endif
}

void
canbus_process_data_ctrl(int ctrl, struct canbus_msg *msg)
{
#if CONFIG_BRIDGE_PORT_CAN
    // A bridge build's ports are what hears the bus: every controller it drives
    // belongs to one of them, and the node side is off in such a build (Kconfig
    // refuses CANSERIAL beside a port).
    bridge_can_process_data(ctrl, msg);
#elif CONFIG_CANSERIAL
    // A node of this build hears only its own controller's frames.
    if (!ctrl)
        canserial_process_data(msg);
#else
    (void)ctrl;
    (void)msg;
#endif
}
