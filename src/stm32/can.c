// Serial over CAN emulation for STM32 boards.
//
// Copyright (C) 2019 Eug Krashtan <eug.krashtan@gmail.com>
// Copyright (C) 2020 Pontus Borg <glpontus@gmail.com>
// Copyright (C) 2021-2025  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include <string.h> // memcpy
#include "autoconf.h" // CONFIG_MACH_STM32F1
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_CONSTANT_STR
#include "generic/armcm_boot.h" // armcm_enable_irq
#include "generic/canbus.h" // canbus_notify_tx
#include "generic/canserial.h" // CANBUS_ID_ADMIN
#if CONFIG_BRIDGE_PORT_CAN
#include "generic/bridge_can.h" // BRIDGE_CAN_CANDIDATES
#endif
#include "internal.h" // enable_pclock
#include "sched.h" // DECL_INIT

// A node's own pins: the pair this build's CAN bus is wired to, under the name
// the host keeps them reserved by. A bridge build has no node on this arch: its
// controllers are downstream ports (generic/bridge_can.c), each candidate in
// canhw_ports[] below names the pins it needs, and those are muxed when the host
// opens the candidate it picked - so no candidate's pins are reserved here, and
// the build's four candidate options are not four competing GPIO_Rx definitions.
#if !CONFIG_BRIDGE_PORT_CAN
#if CONFIG_STM32_CANBUS_PA11_PA12 || CONFIG_STM32_CANBUS_PA11_PA12_REMAP
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PA11,PA12");
 #define GPIO_Rx GPIO('A', 11)
 #define GPIO_Tx GPIO('A', 12)
#endif
#if CONFIG_STM32_CANBUS_PB8_PB9
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PB8,PB9");
 #define GPIO_Rx GPIO('B', 8)
 #define GPIO_Tx GPIO('B', 9)
#endif
#if CONFIG_STM32_CANBUS_PI9_PH13
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PI9,PH13");
 #define GPIO_Rx GPIO('I', 9)
 #define GPIO_Tx GPIO('H', 13)
#endif
#if CONFIG_STM32_CANBUS_PB5_PB6
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PB5,PB6");
 #define GPIO_Rx GPIO('B', 5)
 #define GPIO_Tx GPIO('B', 6)
#endif
#if CONFIG_STM32_CANBUS_PB12_PB13
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PB12,PB13");
 #define GPIO_Rx GPIO('B', 12)
 #define GPIO_Tx GPIO('B', 13)
#endif
#if CONFIG_STM32_CANBUS_PD0_PD1
 DECL_CONSTANT_STR("RESERVE_PINS_CAN", "PD0,PD1");
 #define GPIO_Rx GPIO('D', 0)
 #define GPIO_Tx GPIO('D', 1)
#endif
#endif // !CONFIG_BRIDGE_PORT_CAN

// The controllers this arch has, as the driver's table names them: where the
// registers are, whose filter memory holds this controller's banks, and the
// vectors it interrupts on. The second bxCAN controller of an F4 shares the
// first one's filter memory, so the driver writes its banks through that
// controller's registers (CAN_FMR_CAN2SB picks the first of them).
#if CONFIG_MACH_STM32F0
 #define CANHW_CAN1_SOC    CAN
 #define CANHW_CAN1_FILTER CAN
 #define CANHW_CAN1_RX0_IRQn CEC_CAN_IRQn
 #define CANHW_CAN1_RX1_IRQn CEC_CAN_IRQn
 #define CANHW_CAN1_TX_IRQn  CEC_CAN_IRQn
 #define CANHW_CAN1_SCE_IRQn CEC_CAN_IRQn
 #define CANHW_FUNCTION  GPIO_FUNCTION(4)  // Alternative function mapping number
#endif

#if CONFIG_MACH_STM32F1
 #define CANHW_CAN1_SOC    CAN1
 #define CANHW_CAN1_FILTER CAN1
 #define CANHW_CAN1_RX0_IRQn CAN1_RX0_IRQn
 #define CANHW_CAN1_RX1_IRQn CAN1_RX1_IRQn
 #define CANHW_CAN1_TX_IRQn  CAN1_TX_IRQn
 #define CANHW_CAN1_SCE_IRQn CAN1_SCE_IRQn
 #define CANHW_FUNCTION  GPIO_FUNCTION(9)  // Alternative function mapping number
#endif

#if CONFIG_MACH_STM32F4
 #define CANHW_CAN1_SOC    CAN1
 #define CANHW_CAN1_FILTER CAN1
 #define CANHW_CAN1_RX0_IRQn CAN1_RX0_IRQn
 #define CANHW_CAN1_RX1_IRQn CAN1_RX1_IRQn
 #define CANHW_CAN1_TX_IRQn  CAN1_TX_IRQn
 #define CANHW_CAN1_SCE_IRQn CAN1_SCE_IRQn
 #define CANHW_CAN2_SOC    CAN2
 #define CANHW_CAN2_FILTER CAN1
 #define CANHW_CAN2_RX0_IRQn CAN2_RX0_IRQn
 #define CANHW_CAN2_RX1_IRQn CAN2_RX1_IRQn
 #define CANHW_CAN2_TX_IRQn  CAN2_TX_IRQn
 #define CANHW_CAN2_SCE_IRQn CAN2_SCE_IRQn
 #define CANHW_FUNCTION  GPIO_FUNCTION(9) // Alternative function mapping number
#endif

// How many bxCAN controllers this arch has - not how many this build uses. The
// F4 parts have two; an F1 or F0 part has one.
#if CONFIG_MACH_STM32F4
 #define CANHW_CONTROLLERS 2
#else
 #define CANHW_CONTROLLERS 1
#endif

// Which controller a node's own bus is on: the one its pins name. A node is on
// one bus, so every single-controller call (canhw_send() and its siblings) is
// this controller's, and the table below still holds both controllers of an F4.
#if CONFIG_MACH_STM32F4 \
    && (CONFIG_STM32_CANBUS_PB5_PB6 || CONFIG_STM32_CANBUS_PB12_PB13) \
    && !(CONFIG_STM32_CANBUS_PA11_PA12 || CONFIG_STM32_CANBUS_PA11_PA12_REMAP \
         || CONFIG_STM32_CANBUS_PB8_PB9 || CONFIG_STM32_CANBUS_PD0_PD1 \
         || CONFIG_STM32_CANBUS_PI9_PH13)
 #define CANHW_NODE_CONTROLLER 1
#else
 #define CANHW_NODE_CONTROLLER 0
#endif

// The node's controller's vectors and entry point, as the compile-time requests
// armcm_enable_irq() writes them: a vector number is a constant there, not a
// value read out of a table.
#if CANHW_NODE_CONTROLLER
 #define CANHW_NODE_RX0_IRQn CANHW_CAN2_RX0_IRQn
 #define CANHW_NODE_RX1_IRQn CANHW_CAN2_RX1_IRQn
 #define CANHW_NODE_TX_IRQn  CANHW_CAN2_TX_IRQn
 #define CANHW_NODE_SCE_IRQn CANHW_CAN2_SCE_IRQn
 #define CANHW_NODE_IRQ_HANDLER CAN2_IRQHandler
#else
 #define CANHW_NODE_RX0_IRQn CANHW_CAN1_RX0_IRQn
 #define CANHW_NODE_RX1_IRQn CANHW_CAN1_RX1_IRQn
 #define CANHW_NODE_TX_IRQn  CANHW_CAN1_TX_IRQn
 #define CANHW_NODE_SCE_IRQn CANHW_CAN1_SCE_IRQn
 #define CANHW_NODE_IRQ_HANDLER CAN1_IRQHandler
#endif

#ifndef CANHW_CAN1_SOC
 #error No known CAN device for configured MCU
#endif

#if CONFIG_MACH_STM32F4 && !CONFIG_BRIDGE_PORT_CAN \
    && !(CONFIG_STM32_CANBUS_PA11_PA12 || CONFIG_STM32_CANBUS_PA11_PA12_REMAP \
         || CONFIG_STM32_CANBUS_PB8_PB9 || CONFIG_STM32_CANBUS_PD0_PD1 \
         || CONFIG_STM32_CANBUS_PI9_PH13 || CONFIG_STM32_CANBUS_PB5_PB6 \
         || CONFIG_STM32_CANBUS_PB12_PB13)
 #error Uknown pins for STMF32F4 CAN
#endif

// Whether this build drives both controllers: a bridge build on a part that has
// two, because every candidate the chip can offer is one the build offers. A
// node build is on one bus, and keeps all of the filter banks for it.
#if CONFIG_BRIDGE_PORT_CAN && CANHW_CONTROLLERS > 1
 #define CANHW_BOTH_CONTROLLERS 1
#else
 #define CANHW_BOTH_CONTROLLERS 0
#endif

// The filter banks bxCAN gives a controller, and where the second controller's
// start when a build drives both: the 14 banks are split in two, so each
// controller has banks of its own and a filter write for one never touches the
// other's (CAN_FMR_CAN2SB).
#define CANHW_BANK_COUNT 14
#if CANHW_BOTH_CONTROLLERS
 #define CANHW_CAN2SB 7
#else
 #define CANHW_CAN2SB 0
#endif

// The four banks a node's own receive ids take (canhw_set_filter()): the two
// admin channels it has to hear whatever its id is - the broadcast one (a naming
// pass) and the unicast one (a command that names it by id) - and its own id with
// the reply id above it, which are its device channel. A port build installs no id
// of its own, so there its filters start at the first bank of the controller's
// window instead of leaving four idle.
#define CANHW_FILTER_BANKS 4
#define CANHW_NODE_BANKS (CONFIG_CANBUS_FILTER ? CANHW_FILTER_BANKS : 0)

// The most extra receive ids one controller keeps, as a table size: the spare
// banks of a window, capped so that one bridge port cannot take the whole
// filter set (14 banks, 4 for a node's own ids, split in two when both run).
#define CANHW_EXTRA_FILTERS_MAX 8

// One bxCAN controller as this build drives it: what is fixed about it, and the
// state one controller keeps - the id its own banks were armed with, the extra
// ids in them, and its error counters. Everything a controller owns is here, so
// two of them share nothing (a frame of the one is not the other's to hand on).
struct canhw {
    CAN_TypeDef *soc;      // its registers
    CAN_TypeDef *filter;   // the controller whose filter memory holds its banks
    uint32_t base_bank;    // the first of its banks in that memory
    uint32_t banks;        // how many banks are its window
    // The id its own receive banks were last armed with (canhw_set_filter()):
    // a rate change has to install the filter again, and the id it belongs to
    // is not a fact of the rate.
    uint32_t filter_id;
    // Extra receive ids added through canhw_add_filter(), kept in a table
    // because canhw_set_filter() clears its own banks on every id change and
    // has to install them again.
    int extra_count;
    struct {
        uint32_t arb, mask;
    } extra[CANHW_EXTRA_FILTERS_MAX];
    // Error interrupts seen on this controller.
    uint32_t rx_error, tx_error;
};

#define CANHW_CAN1_ENTRY                                                  \
    { .soc = CANHW_CAN1_SOC, .filter = CANHW_CAN1_FILTER                  \
      , .base_bank = 0                                                \
      , .banks = CANHW_CAN2SB ? CANHW_CAN2SB : CANHW_BANK_COUNT }
#if CANHW_CONTROLLERS > 1
#define CANHW_CAN2_ENTRY                                                  \
    { .soc = CANHW_CAN2_SOC, .filter = CANHW_CAN2_FILTER                  \
      , .base_bank = CANHW_CAN2SB, .banks = CANHW_BANK_COUNT - CANHW_CAN2SB }
#endif

// The controllers this build drives, in the driver's own numbering (the 'ctrl'
// every multi-controller call names). An F4 part has both, so a bridge build
// can hand either of them to a port; a node build only ever uses the one its
// pins name (CANHW_NODE_CONTROLLER).
static struct canhw canhw[] = {
    CANHW_CAN1_ENTRY
#if CANHW_CONTROLLERS > 1
    , CANHW_CAN2_ENTRY
#endif
};

#if CONFIG_CANBUS_FILTER_MULTI
// How many extra ids a controller has room for: the spare banks of its window.
static int
canhw_extra_capacity(const struct canhw *c)
{
    int spare = c->banks - CANHW_NODE_BANKS;
    return spare < CANHW_EXTRA_FILTERS_MAX ? spare : CANHW_EXTRA_FILTERS_MAX;
}
#endif

// Transmit a packet on 'c'
static int
canhw_send_on(struct canhw *c, struct canbus_msg *msg)
{
    uint32_t tsr = c->soc->TSR;
    if (!(tsr & (CAN_TSR_TME0|CAN_TSR_TME1|CAN_TSR_TME2))) {
        // No space in transmit fifo - enable tx irq
        irq_disable();
        c->soc->IER |= CAN_IER_TMEIE;
        irq_enable();
        return -1;
    }
    int mbox = 2;
    if (tsr & CAN_TSR_TME0)
        mbox = 0;
    else if (tsr & CAN_TSR_TME1)
        mbox = 1;
    CAN_TxMailBox_TypeDef *mb = &c->soc->sTxMailBox[mbox];

    /* Set up the DLC */
    mb->TDTR = (mb->TDTR & 0xFFFFFFF0) | (msg->dlc & 0x0F);

    /* Set up the data field */
    mb->TDLR = msg->data32[0];
    mb->TDHR = msg->data32[1];

    /* Request transmission */
    uint32_t tir;
    if (msg->id & CANMSG_ID_EFF)
        tir = ((msg->id & 0x1fffffff) << CAN_TI0R_EXID_Pos) | CAN_TI0R_IDE;
    else
        tir = (msg->id & 0x7ff) << CAN_TI0R_STID_Pos;
    tir |= msg->id & CANMSG_ID_RTR ? CAN_TI0R_RTR : 0;
    mb->TIR = tir | CAN_TI0R_TXRQ;
    return CANMSG_DATA_LEN(msg);
}

int
canhw_send_ctrl(int ctrl, struct canbus_msg *msg)
{
    return canhw_send_on(&canhw[ctrl], msg);
}

int
canhw_send(struct canbus_msg *msg)
{
    return canhw_send_ctrl(CANHW_NODE_CONTROLLER, msg);
}

// Write the extra filters into the spare banks of 'c'. The caller must be in
// filter initialisation mode with this controller's window cleared, so both the
// bank content and the activation bit are (re)written here.
static void
canhw_set_extra_filters(struct canhw *c)
{
#if CONFIG_CANBUS_FILTER_MULTI
    CAN_TypeDef *fcan = c->filter;
    int i;
    for (i = 0; i < c->extra_count; i++) {
        uint32_t bank = c->base_bank + CANHW_NODE_BANKS + i;
        // A bank must be deactivated while its registers are written
        fcan->FA1R &= ~(1 << bank);
        fcan->FS1R |= 1 << bank;
        fcan->sFilterRegister[bank].FR1 =
            c->extra[i].arb << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[bank].FR2 =
            (c->extra[i].mask << CAN_RI0R_STID_Pos)
            | CAN_TI0R_IDE | CAN_TI0R_RTR;
        fcan->FA1R |= 1 << bank;
    }
#else
    (void)c;
#endif
}

// Put 'c' into filter initialisation mode and write its window's start. The
// start of the second controller's banks lives in the first controller's filter
// master register, so it is written there for both - and never cleared again:
// a write that dropped it would point both controllers at the same banks, and
// then one FA1R update would silently disarm the other's filters.
static uint32_t
canhw_filter_init_start(struct canhw *c)
{
    CAN_TypeDef *fcan = c->filter;
    uint32_t fmr = fcan->FMR;
    fmr = (fmr & ~CAN_FMR_CAN2SB) | (CANHW_CAN2SB << CAN_FMR_CAN2SB_Pos);
    fcan->FMR = fmr | CAN_FMR_FINIT;
    return fmr;
}

#if CONFIG_CANBUS_FILTER_MULTI
// Add an arbitration id to this controller's hardware receive filter, on top of
// the ids it installs for its own node (see canbus.h)
int
canhw_add_filter_ctrl(int ctrl, uint32_t arb, uint32_t mask)
{
    struct canhw *c = &canhw[ctrl];
    irqstatus_t flag = irq_save();
    int i;
    for (i = 0; i < c->extra_count; i++)
        if (c->extra[i].arb == arb && c->extra[i].mask == mask) {
            // Already in the filter - idempotent, takes no extra bank
            irq_restore(flag);
            return 0;
        }
    if (c->extra_count >= canhw_extra_capacity(c)) {
        irq_restore(flag);
        return -1;
    }
    c->extra[c->extra_count].arb = arb;
    c->extra[c->extra_count].mask = mask;
    c->extra_count++;

    uint32_t fmr = canhw_filter_init_start(c);
    canhw_set_extra_filters(c);
    c->filter->FMR = fmr & ~CAN_FMR_FINIT;
    irq_restore(flag);
    return 0;
}
#endif

// Setup the receive packet filter of 'c' for its own node's id. Only this
// controller's window is cleared and armed: the banks of the other controller
// (or of the same memory, in a single-controller build, none) are not this
// call's to touch.
static void
canhw_set_filter_on(struct canhw *c, uint32_t id)
{
    CAN_TypeDef *fcan = c->filter;
    uint32_t node = c->base_bank;
    uint32_t window = ((1u << c->banks) - 1) << c->base_bank;
    uint32_t fmr = canhw_filter_init_start(c);
    /* Its own banks only, and deactivated while they are written */
    fcan->FA1R &= ~window;

    if (CONFIG_CANBUS_FILTER) {
        uint32_t mask = CAN_TI0R_STID | CAN_TI0R_IDE | CAN_TI0R_RTR;
        // The two always-armed ids first, so the banks an instance's own id takes
        // are the pair after them and a node id change touches only those.
        fcan->sFilterRegister[node+0].FR1 = CANBUS_ID_ADMIN << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[node+0].FR2 = mask;
        fcan->sFilterRegister[node+1].FR1 =
            CANBUS_ID_ADMIN_UNICAST << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[node+1].FR2 = mask;
        fcan->sFilterRegister[node+2].FR1 = (id + 1) << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[node+2].FR2 = mask;
        fcan->sFilterRegister[node+3].FR1 = id << CAN_RI0R_STID_Pos;
        fcan->sFilterRegister[node+3].FR2 = mask;
    } else {
        fcan->sFilterRegister[node+0].FR1 = 0;
        fcan->sFilterRegister[node+0].FR2 = 0;
        id = 0;
    }
    c->filter_id = id;

    /* 32-bit scale for the filter */
    fcan->FS1R |= (1u<<node) | (1u<<(node+1)) | (1u<<(node+2))
        | (1u<<(node+3));

    /* Filter activation */
    fcan->FA1R |= (1u<<node) | (1u<<(node+1))
        | (id ? (1u<<(node+2)) | (1u<<(node+3)) : 0);
    /* This controller's window was cleared above, so the extra filters have to
       be written and activated again or a node id change would silently drop
       them */
    canhw_set_extra_filters(c);
    /* Leave the initialisation mode for the filter */
    fcan->FMR = fmr & ~CAN_FMR_FINIT;
}

// Setup the receive packet filter of the controller a node is on
void
canhw_set_filter(uint32_t id)
{
    canhw_set_filter_on(&canhw[CANHW_NODE_CONTROLLER], id);
}

// Report interface status
void
canhw_get_status(struct canbus_status *status)
{
    struct canhw *c = &canhw[CANHW_NODE_CONTROLLER];
    irqstatus_t flag = irq_save();
    uint32_t esr = c->soc->ESR;
    uint32_t rx_error = c->rx_error, tx_error = c->tx_error;
    irq_restore(flag);

    status->rx_error = rx_error;
    status->tx_error = tx_error;
    if (esr & CAN_ESR_BOFF)
        status->bus_state = CANBUS_STATE_OFF;
    else if (esr & CAN_ESR_EPVF)
        status->bus_state = CANBUS_STATE_PASSIVE;
    else if (esr & CAN_ESR_EWGF)
        status->bus_state = CANBUS_STATE_WARN;
    else
        status->bus_state = 0;
}

// The global interrupts of one controller
static void
canhw_irq(struct canhw *c, int ctrl)
{
    if (c->soc->RF0R & CAN_RF0R_FMP0) {
        // Read and ack data packet
        CAN_FIFOMailBox_TypeDef *mb = &c->soc->sFIFOMailBox[0];
        uint32_t rir = mb->RIR;
        struct canbus_msg msg;
        if (rir & CAN_RI0R_IDE)
            msg.id = ((rir >> CAN_RI0R_EXID_Pos) & 0x1fffffff) | CANMSG_ID_EFF;
        else
            msg.id = (rir >> CAN_RI0R_STID_Pos) & 0x7ff;
        msg.id |= rir & CAN_RI0R_RTR ? CANMSG_ID_RTR : 0;
        msg.dlc = mb->RDTR & CAN_RDT0R_DLC;
        msg.data32[0] = mb->RDLR;
        msg.data32[1] = mb->RDHR;
        c->soc->RF0R = CAN_RF0R_RFOM0;

        // Process packet
        canbus_process_data_ctrl(ctrl, &msg);
    }

    // Check for transmit ready
    uint32_t ier = c->soc->IER;
    if (ier & CAN_IER_TMEIE
        && c->soc->TSR & (CAN_TSR_RQCP0|CAN_TSR_RQCP1|CAN_TSR_RQCP2)) {
        // Tx
        c->soc->IER = ier & ~CAN_IER_TMEIE;
        canbus_notify_tx_ctrl(ctrl);
    }

    // Check for error irq
    uint32_t msr = c->soc->MSR;
    if (msr & CAN_MSR_ERRI) {
        uint32_t esr = c->soc->ESR;
        uint32_t lec = (esr & CAN_ESR_LEC_Msk) >> CAN_ESR_LEC_Pos;
        if (lec && lec != 7) {
            c->soc->ESR = 7 << CAN_ESR_LEC_Pos;
            if (lec >= 3 && lec <= 5)
                c->tx_error += 1;
            else
                c->rx_error += 1;
        }
        c->soc->MSR = CAN_MSR_ERRI;
    }
}

// One entry point per controller: the two controllers of an F4 have separate
// vectors, and the frame heard on one is not the other's.
#if CANHW_CONTROLLERS > 1
void
CAN1_IRQHandler(void)
{
    canhw_irq(&canhw[0], 0);
}

void
CAN2_IRQHandler(void)
{
    canhw_irq(&canhw[1], 1);
}
#elif CANHW_NODE_CONTROLLER
void
CAN2_IRQHandler(void)
{
    canhw_irq(&canhw[0], 0);
}
#else
void
CAN1_IRQHandler(void)
{
    canhw_irq(&canhw[0], 0);
}
#endif

static inline const uint32_t
make_btr(uint32_t sjw,       // Sync jump width, ... hmm
         uint32_t time_seg1, // time segment before sample point, 1 .. 16
         uint32_t time_seg2, // time segment after sample point, 1 .. 8
         uint32_t brp)       // Baud rate prescaler, 1 .. 1024
{
    return (((uint32_t)(sjw-1)) << CAN_BTR_SJW_Pos
            | ((uint32_t)(time_seg1-1)) << CAN_BTR_TS1_Pos
            | ((uint32_t)(time_seg2-1)) << CAN_BTR_TS2_Pos
            | ((uint32_t)(brp - 1)) << CAN_BTR_BRP_Pos);
}

static inline const uint32_t
compute_btr(uint32_t pclock, uint32_t bitrate)
{
    /*
        Some equations:
        Tpclock = 1 / pclock
        Tq      = brp * Tpclock
        Tbs1    = Tq * TS1
        Tbs2    = Tq * TS2
        NominalBitTime = Tq + Tbs1 + Tbs2
        BaudRate = 1/NominalBitTime

        Bit value sample point is after Tq+Tbs1. Ideal sample point
        is at 87.5% of NominalBitTime

        Use the lowest brp where ts1 and ts2 are in valid range
     */

    uint32_t bit_clocks = pclock / bitrate; // clock ticks per bit

    uint32_t sjw = 2;
    uint32_t qs;
    // Find number of time quantas that gives us the exact wanted bit time
    for (qs = 18; qs > 9; qs--) {
        // check that bit_clocks / quantas is an integer
        uint32_t brp_rem = bit_clocks % qs;
        if (brp_rem == 0)
            break;
    }
    uint32_t brp       = bit_clocks / qs;
    uint32_t time_seg2 = qs / 8; // sample at ~87.5%
    uint32_t time_seg1 = qs - (1 + time_seg2);

    return make_btr(sjw, time_seg1, time_seg2, brp);
}

// Set the rate of the bus 'c' is on. Called at power-up with the build's CAN
// rate, and again when a bridge CAN port is opened for a rate the host picked
// (generic/bridge_can.c). The bit time is written in initialisation mode only,
// which stops the controller, and the filter bank is re-installed afterwards for
// the id it was last armed with: a node id set before the rate change must not
// be lost to a filter bank that was never re-armed. Returns 0 on success, -1
// when this clock has no bit time for the rate.
static int
canhw_set_rate_on(struct canhw *c, uint32_t bitrate)
{
    uint32_t pclock = get_pclock_frequency((uint32_t)c->soc);
    uint32_t bit_clocks = bitrate ? pclock / bitrate : 0;
    // The bit time is 9..18 quanta of a 1..1024 prescaler, so a rate that gives
    // fewer than 10 clocks per bit, or needs more than 1024 clocks per quantum,
    // has no BTR value at all.
    if (bit_clocks < 10 || bit_clocks > 1024 * 9)
        return -1;
    uint32_t btr = compute_btr(pclock, bitrate);

    /*##-1- Set the bit time #######################################*/

    /* Request initialisation */
    c->soc->MCR = CAN_MCR_INRQ;
    /* Wait the acknowledge */
    while (!(c->soc->MSR & CAN_MSR_INAK))
        ;

    c->soc->BTR = btr;

    // TXFP makes packets posted to the TX mboxes transmit in chronologcal order
    // ABOM makes the hardware automatically leave bus-off state
    c->soc->MCR = CAN_MCR_TXFP | CAN_MCR_ABOM;
    /* Wait the acknowledge */
    while (c->soc->MSR & CAN_MSR_INAK)
        ;

    /*##-2- Re-install the receive filter for the id it holds #######*/
    canhw_set_filter_on(c, c->filter_id);
    return 0;
}

int
canhw_set_rate_ctrl(int ctrl, uint32_t bitrate)
{
    return canhw_set_rate_on(&canhw[ctrl], bitrate);
}

// Enable the clock of 'c', and of the controller whose filter memory holds its
// banks (the second controller's filters are unusable without the first one's
// clock, whether or not the first one is driven).
static void
canhw_enable_clock(struct canhw *c)
{
    enable_pclock((uint32_t)c->soc);
    if (c->filter != c->soc)
        enable_pclock((uint32_t)c->filter);
}

// Arm the vectors the node's controller interrupts on (one registration per
// distinct vector: an F0 runs all four on one). The numbers are the constants
// the compile-time request needs, so this is written out rather than looped
// over. A bridge build arms the vectors of the controllers it opens instead
// (canhw_connect_can1/canhw_connect_can2 below).
#if !CONFIG_BRIDGE_PORT_CAN
static void
canhw_enable_node_irqs(void)
{
    armcm_enable_irq(CANHW_NODE_IRQ_HANDLER, CANHW_NODE_RX0_IRQn, 0);
    if (CANHW_NODE_RX0_IRQn != CANHW_NODE_RX1_IRQn)
        armcm_enable_irq(CANHW_NODE_IRQ_HANDLER, CANHW_NODE_RX1_IRQn, 0);
    if (CANHW_NODE_RX0_IRQn != CANHW_NODE_TX_IRQn)
        armcm_enable_irq(CANHW_NODE_IRQ_HANDLER, CANHW_NODE_TX_IRQn, 0);
    if (CANHW_NODE_RX0_IRQn != CANHW_NODE_SCE_IRQn)
        armcm_enable_irq(CANHW_NODE_IRQ_HANDLER, CANHW_NODE_SCE_IRQn, 0);
}
#endif

void
can_init(void)
{
#if CONFIG_BRIDGE_PORT_CAN
    // A bridge build is not a node on any bus: each of its controllers is a
    // downstream port the host opens (generic/bridge_can.c), so pins, clock and
    // rate are all the port's and are set in canhw_port_connect() at that
    // moment. Nothing here may touch them at power-up.
#else
    // A node is on one controller and starts on the build's rate with the pins
    // this build wired to it (above).
    struct canhw *c = &canhw[CANHW_NODE_CONTROLLER];
    canhw_enable_clock(c);

    gpio_peripheral(GPIO_Rx, CANHW_FUNCTION, 1);
    gpio_peripheral(GPIO_Tx, CANHW_FUNCTION, 0);

    /*##-1- Configure the CAN #######################################*/
    canhw_set_rate_on(c, CONFIG_CANBUS_FREQUENCY);

    /*##-2- Configure the CAN Filter #######################################*/
    canhw_set_filter_on(c, 0);

    /*##-3- Configure Interrupts #################################*/
    canhw_enable_node_irqs();
    c->soc->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_LECIE;
#endif // !CONFIG_BRIDGE_PORT_CAN
}
DECL_INIT(can_init);

/****************************************************************
 * A bridge build's CAN candidates: a controller and the pins it is on
 ****************************************************************/

#if CONFIG_BRIDGE_PORT_CAN
// One candidate of the dictionary's BRIDGE_CAN_PORTS list: the controller it
// drives (the driver's own numbering, canhw[]) and the pair of pins it is wired
// to. Two candidates may name the same controller - they are that controller's
// pin variants - and only one of them can be open at a time
// (generic/bridge_can.c refuses the second with PORT_OPEN_BUSY).
struct canhw_port {
    uint8_t ctrl;   // the controller, as canhw[] numbers it
    uint8_t rx_pin; // GPIO('x', n) of the line the controller receives on
    uint8_t tx_pin; // GPIO('x', n) of the line it transmits on
};

// The candidates in the host's slot order: CAN1's pin variants first, then
// CAN2's (generic/bridge_port_table.rs reads the same order). The per-candidate
// Kconfig symbols build this table and BRIDGE_CAN_PORTS below, and the array
// length is that count, so a candidate added to one without the other is a
// compile error rather than a slot that names the wrong wire.
static const struct canhw_port canhw_ports[BRIDGE_CAN_CANDIDATES] = {
#if CONFIG_STM32_BRIDGE_CAN1_PB8_PB9
    { .ctrl = 0, .rx_pin = GPIO('B', 8), .tx_pin = GPIO('B', 9) },
#endif
#if CONFIG_STM32_BRIDGE_CAN1_PD0_PD1
    { .ctrl = 0, .rx_pin = GPIO('D', 0), .tx_pin = GPIO('D', 1) },
#endif
#if CONFIG_STM32_BRIDGE_CAN2_PB5_PB6
    { .ctrl = 1, .rx_pin = GPIO('B', 5), .tx_pin = GPIO('B', 6) },
#endif
#if CONFIG_STM32_BRIDGE_CAN2_PB12_PB13
    { .ctrl = 1, .rx_pin = GPIO('B', 12), .tx_pin = GPIO('B', 13) },
#endif
};

// The same list as the host reads it: `<name>:<RX>/<TX>`, `;` between entries.
// Written here, next to the table above rather than in a header, because the two
// are one list in two spellings - the slot numbers the host passes back are
// indexes into that table. The trailing separator is an empty entry the host's
// parser drops.
DECL_CONSTANT_STR("BRIDGE_CAN_PORTS",
#if CONFIG_STM32_BRIDGE_CAN1_PB8_PB9
                  "CAN1:PB8/PB9;"
#endif
#if CONFIG_STM32_BRIDGE_CAN1_PD0_PD1
                  "CAN1:PD0/PD1;"
#endif
#if CONFIG_STM32_BRIDGE_CAN2_PB5_PB6
                  "CAN2:PB5/PB6;"
#endif
#if CONFIG_STM32_BRIDGE_CAN2_PB12_PB13
                  "CAN2:PB12/PB13;"
#endif
                  "");

// Mux one controller's pins, enable its clock and arm its vectors, for the
// candidate whose pin pair this is. armcm_enable_irq() takes a vector number the
// compiler folds in, so this is written once per controller and not once per
// candidate: two candidates of one controller differ only in the pins they hand
// in.
static void
canhw_connect_can1(uint32_t rx_pin, uint32_t tx_pin)
{
    struct canhw *c = &canhw[0];
    gpio_peripheral(rx_pin, CANHW_FUNCTION, 1);
    gpio_peripheral(tx_pin, CANHW_FUNCTION, 0);
    canhw_enable_clock(c);
    armcm_enable_irq(CAN1_IRQHandler, CANHW_CAN1_RX0_IRQn, 0);
    if (CANHW_CAN1_RX0_IRQn != CANHW_CAN1_RX1_IRQn)
        armcm_enable_irq(CAN1_IRQHandler, CANHW_CAN1_RX1_IRQn, 0);
    if (CANHW_CAN1_RX0_IRQn != CANHW_CAN1_TX_IRQn)
        armcm_enable_irq(CAN1_IRQHandler, CANHW_CAN1_TX_IRQn, 0);
    if (CANHW_CAN1_RX0_IRQn != CANHW_CAN1_SCE_IRQn)
        armcm_enable_irq(CAN1_IRQHandler, CANHW_CAN1_SCE_IRQn, 0);
    c->soc->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_LECIE;
}

// The second bxCAN controller of an F4 part, for the candidates that name it.
// Its filter banks live in the first controller's filter memory (written through
// that one's registers, CAN_FMR_CAN2SB), so canhw_enable_clock() enables both
// clocks - the second controller's filters are unusable without the first one's.
#if CANHW_CONTROLLERS > 1
static void
canhw_connect_can2(uint32_t rx_pin, uint32_t tx_pin)
{
    struct canhw *c = &canhw[1];
    gpio_peripheral(rx_pin, CANHW_FUNCTION, 1);
    gpio_peripheral(tx_pin, CANHW_FUNCTION, 0);
    canhw_enable_clock(c);
    armcm_enable_irq(CAN2_IRQHandler, CANHW_CAN2_RX0_IRQn, 0);
    if (CANHW_CAN2_RX0_IRQn != CANHW_CAN2_RX1_IRQn)
        armcm_enable_irq(CAN2_IRQHandler, CANHW_CAN2_RX1_IRQn, 0);
    if (CANHW_CAN2_RX0_IRQn != CANHW_CAN2_TX_IRQn)
        armcm_enable_irq(CAN2_IRQHandler, CANHW_CAN2_TX_IRQn, 0);
    if (CANHW_CAN2_RX0_IRQn != CANHW_CAN2_SCE_IRQn)
        armcm_enable_irq(CAN2_IRQHandler, CANHW_CAN2_SCE_IRQn, 0);
    c->soc->IER = CAN_IER_FMPIE0 | CAN_IER_ERRIE | CAN_IER_LECIE;
}
#endif

// The controller the candidate 'slot' names, or -1 when this build offers no
// such candidate.
int
canhw_port_ctrl(int slot)
{
    if (slot < 0 || slot >= BRIDGE_CAN_CANDIDATES)
        return -1;
    return canhw_ports[slot].ctrl;
}

// Open the candidate 'slot': its pins, its clock and its vectors. Called once,
// when the host creates the port that names this candidate
// (generic/bridge_can.c bridge_can_open), and before the port's rate is set - a
// controller with no clock has no register to write a bit time into. A candidate
// nobody opens takes no pins at all, which is what lets one controller offer two
// candidate pin pairs. 'slot' must be a candidate (canhw_port_ctrl).
void
canhw_port_connect(int slot)
{
    const struct canhw_port *port = &canhw_ports[slot];
    switch (port->ctrl) {
    case 0: canhw_connect_can1(port->rx_pin, port->tx_pin); break;
#if CANHW_CONTROLLERS > 1
    case 1: canhw_connect_can2(port->rx_pin, port->tx_pin); break;
#endif
    }
}
#endif // CONFIG_BRIDGE_PORT_CAN
