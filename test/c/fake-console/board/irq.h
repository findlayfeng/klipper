// The interrupt primitives console.c's headers declare. The console task runs
// in a single host thread here, so no interrupt is ever masked.
#ifndef __TEST_FAKE_CONSOLE_BOARD_IRQ_H
#define __TEST_FAKE_CONSOLE_BOARD_IRQ_H

typedef unsigned long irqstatus_t;

static inline void
irq_disable(void)
{
}

static inline void
irq_enable(void)
{
}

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

static inline void
irq_wait(void)
{
}

static inline void
irq_poll(void)
{
}

#endif
