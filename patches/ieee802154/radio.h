// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* Between the receiver (rx.c) and the radio around it (radio.c). */
#pragma once

#define STRIDE 40u /* cycles between grid samples: two per chip */
/* The channel sits IF_MHZ from the tuned centre, away from the receiver's DC. A whole, even number of
 * MHz: the receiver then sees the signal as if centred (rx.c). The tone's frequency word for it, at 204.8
 * per MHz, rounded. */
#define IF_MHZ (-2)
#define IF_WORD ((IF_MHZ * 2048 - 5) / 10)

#ifndef __ASSEMBLER__
#include <stdint.h>

#include "aic15d4_mailbox.h"
#include "firmware.h"
/* Decoding a segment stops this many cycles after its capture restarted, so the ring cannot wrap. */
#define DECODE_BUDGET 28000u

extern struct aic15d4_mailbox aic15d4_mb;

/* Cycles since the radio started, from SysTick (call at least every 100 ms). */
uint32_t now(void);

/* Demodulate n samples, the first at grid index g, from a capture that restarted at cycle t. */
void demod(const uint32_t *b, uint32_t n, uint32_t g, uint32_t t);
void rx_reset(void);
uint16_t crc16(const uint8_t *p, uint32_t n); /* the 802.15.4 FCS */

/* A decoded frame: psdu with its FCS, whether the FCS matched, the grid indices where its SFD ends and
 * of its last sample, and its frequency-bit errors. */
void radio_frame(const uint8_t *psdu, uint32_t len, int fcs_ok, uint32_t g, uint32_t g_end, uint32_t errs);
#endif
