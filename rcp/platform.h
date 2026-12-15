/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* Shared between the process platform (platform.c) and the radio backend (radio.c). */
#ifndef AIC8800_RCP_PLATFORM_H
#define AIC8800_RCP_PLATFORM_H

#include <openthread/instance.h>

/* Logs the cause to syslog and exits. */
void die(const char *aFormat, ...) __attribute__((format(printf, 1, 2), noreturn));

/* Opens the radio at aPath and reads its INFO record. */
void radioOpen(const char *aPath);
int  radioFd(void);
/* Handles one record from the radio; called when radioFd() is readable. */
void radioProcess(otInstance *aInstance);

#endif
