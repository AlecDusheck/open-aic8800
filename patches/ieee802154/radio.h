// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* Between the receiver (rx.c) and the radio around it (radio.c). */
#pragma once
#include <stdint.h>

#include "aic15d4_mailbox.h"
#include "firmware.h"

#define STRIDE 40u /* cycles between grid samples: two per chip */

extern struct aic15d4_mailbox aic15d4_mb;

/* Cycles since the radio started, from SysTick (call at least every 100 ms). */
uint32_t now(void);

/* Demodulate n samples, the first at grid index g, from a capture that restarted at cycle t. */
void demod(const uint32_t *b, uint32_t n, uint32_t g, uint32_t t);
void rx_reset(void);

/* A decoded frame: psdu with its FCS, whether the FCS matched, the grid index of its preamble and its
 * frequency-bit errors. */
void radio_frame(const uint8_t *psdu, uint32_t len, int fcs_ok, uint32_t g, uint32_t errs);
