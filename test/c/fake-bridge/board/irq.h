// The interrupt guard the firmware sources under test call out to.
//
// A host build has no interrupts to mask: the sections the port protects against
// its own CAN interrupt are simply run straight through, which is what the test
// wants - a single thread plays the interrupt (bridge_can_process_data) and then
// the task (bridge_can_task) in the order a bus would.
#ifndef __TEST_FAKE_BOARD_IRQ_H
#define __TEST_FAKE_BOARD_IRQ_H

typedef int irqstatus_t;

static inline irqstatus_t
irq_save(void)
{
    return 0;
}

static inline void
irq_restore(irqstatus_t flag)
{
    (void)flag;
}

#endif
