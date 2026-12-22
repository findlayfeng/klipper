// Generic reset command handler for ARM Cortex-M boards
//
// Copyright (C) 2019  Kevin O'Connor <kevin@koconnor.net>
//
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "armcm_reset.h" // try_request_canboot
#include "autoconf.h" // CONFIG_FLASH_APPLICATION_ADDRESS
#include "board/internal.h" // NVIC_SystemReset
#include "board/irq.h" // irq_disable
#include "command.h" // DECL_COMMAND_FLAGS

#define CANBOOT_SIGNATURE 0x21746f6f426e6143
#define CANBOOT_REQUEST   0x5984E3FA6CA1589B
#define CANBOOT_BYPASS    0x7b06ec45a9a8243d

// Answers 1 when the reset was taken (a CanBoot signature is where the bootloader
// leaves it), 0 when there is no such bootloader. A caller can then say so
// instead of falling back to some other bootloader's magic: a board whose
// bootloader is CanBoot and whose signature is missing is a board nothing will
// park, and silence there is what makes a `tools reset --bootloader` look sent.
static int
canboot_reset(uint64_t req_signature)
{
    if (CONFIG_FLASH_APPLICATION_ADDRESS == CONFIG_FLASH_BOOT_ADDRESS)
        // No bootloader
        return 0;
    uint32_t *bl_vectors = (uint32_t *)CONFIG_FLASH_BOOT_ADDRESS;
    uint64_t *boot_sig = (uint64_t *)(bl_vectors[1] - 9);
    uint64_t *req_sig = (uint64_t *)bl_vectors[0];
    if (boot_sig != (void*)ALIGN((size_t)boot_sig, 8)
        || *boot_sig != CANBOOT_SIGNATURE
        || req_sig != (void*)ALIGN((size_t)req_sig, 8))
        return 0;
    irq_disable();
    *req_sig = req_signature;
#if __CORTEX_M == 7
    SCB_CleanDCache_by_Addr((void*)req_sig, sizeof(*req_sig));
#endif
    NVIC_SystemReset();
    return 1;
}

int
try_request_canboot(void)
{
    return canboot_reset(CANBOOT_REQUEST);
}

// Restart this firmware - the body of the `reset` command, which the mux's
// RESTART_DEVICE also calls (mux.c). CANBOOT_BYPASS is what makes it a restart:
// a canboot that is installed is told not to arm itself, so the device comes
// back up instead of waiting in its bootloader (try_request_canboot above and
// the mux's REQUEST_BOOTLOADER are that other ask).
void
mcu_restart(void)
{
    canboot_reset(CANBOOT_BYPASS);
    NVIC_SystemReset();
}

void
command_reset(uint32_t *args)
{
    mcu_restart();
}
DECL_COMMAND_FLAGS(command_reset, HF_IN_SHUTDOWN, "reset");
