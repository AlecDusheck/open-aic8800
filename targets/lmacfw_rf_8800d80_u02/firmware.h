// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* What patch code may rely on in this firmware: the RF-test request and the radio blocks it drives. */
#pragma once
#include <stdint.h>

/* DBG_RFTEST_CMD_REQ as the driver sends it (lmac_msg.h). `rdwr_drvibit 1 N` arrives as cmd 23,
 * argc 2, argv {1, N}. The host sees the first 16 bytes of the reply. */
struct rftest_req {
	uint32_t cmd;
	uint32_t argc;
	uint8_t argv[30];
};

#define REG(a) (*(volatile uint32_t *)(a))

/* IQ capture into the ring at 0x100000 (32768 words, I in [31:20], Q in [15:4], 160 MS/s). The ring
 * reads as one fixed value while a capture runs and until CAP_CTRL is written back to 0. */
#define CAP_CLK REG(0x40330800)	/* 0x10000002 while capturing, 0 after */
#define CAP_NODE REG(0x40342000) /* tap; 0x44f10010 = rx data iq; 0x00010199 = idle */
#define CAP_CTRL REG(0x40342004) /* 0x301 start (from index 0), 0x309 stop, then 0 */
#define CAP_MODE REG(0x4034202c) /* low byte: (old & 0x70) | mode */
#define CAP_STATUS REG(0x40342228) /* bit 31 busy (1305 cycles after a stop), [15:0] end index */
#define CAP_RING ((volatile uint32_t *)0x100000)
#define CAP_WORDS 32768u
#define CAP_STOP_CYCLES 1305u

/* Test tone: [25:12] frequency, 14-bit two's complement, 204.8 per MHz; [11:0] amplitude; [28] on. */
#define TONE REG(0x4034206c)
#define TONE_FREQ(w) (((uint32_t)(w) & 0x3fffu) << 12)
#define TONE_FREQ_MASK 0x03fff000u

/* Cortex-M4 SysTick; the core runs at 160 MHz, one capture sample per cycle. */
#define SYST_CSR REG(0xe000e010)
#define SYST_RVR REG(0xe000e014)
#define SYST_CVR REG(0xe000e018)
