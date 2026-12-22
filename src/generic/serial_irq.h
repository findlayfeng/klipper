#ifndef __GENERIC_SERIAL_IRQ_H
#define __GENERIC_SERIAL_IRQ_H

#include <stdint.h> // uint32_t

// callback provided by board specific code
void serial_enable_tx_irq(void);

// serial_irq.c
void serial_rx_byte(uint_fast8_t data);
int serial_get_tx_byte(uint8_t *pdata);

#endif // serial_irq.h

// The console's lost-byte probe (generic/serial_irq.c): off unless a bench build
// asks for it, so a product build compiles the counting away entirely.
#ifndef CONSOLE_RX_PROBE
#define CONSOLE_RX_PROBE 0
#endif
#if CONSOLE_RX_PROBE
void serial_rx_overrun(void);
void serial_rx_irq_taken(uint32_t taken);
#else
#define serial_rx_overrun() do { } while (0)
#define serial_rx_irq_taken(taken) do { } while (0)
#endif
