#ifndef __GENERIC_ARMCM_RESET_H
#define __GENERIC_ARMCM_RESET_H

// Answers 1 when the request was taken (the board is resetting into its
// bootloader), 0 when no CanBoot signature was found.
int try_request_canboot(void);

#endif // armcm_reset.h
