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

/* Test tone: [25:12] frequency offset from the tuned centre, 14-bit two's complement, 204.8 per MHz;
 * [11:0] amplitude; [28] on; [26] must stay clear. The frequency can be rewritten while the tone runs. */
#define TONE REG(0x4034206c)
#define TONE_FREQ(w) (((uint32_t)(w) & 0x3fffu) << 12)
#define TONE_FREQ_MASK 0x03fff000u
#define TONE_AMP_MASK 0xfffu
#define TONE_ON 0x10000000u

/* What the RF-test tone command (0x148ab8) writes besides TONE to transmit it: RF_ANA holds the transmit
 * gain in [5:0] (forced by bit 6; bit 7 stays set) and the radio's enable overrides in [22:19], all clear
 * while receiving; rf_tx_ramp (symbols.ld) steps those to transmit in microseconds. RF_TX_EN and TONE_OUT
 * carry one enable bit each, and CAP_MODE_TONE routes the tone to the transmitter. An interrupt handler
 * (0x1449f8) also writes RF_ANA. The command's defaults: amplitude 0x3ff, gain 1. */
#define RF_ANA REG(0x40344088)
#define RF_ANA_GAIN_MASK 0x3fu
#define RF_ANA_TX 0xc0u
#define RF_ANA_ENABLES 0x780000u
#define RF_TX_EN REG(0x40340010)
#define RF_TX_EN_BIT 0x1000000u
#define TONE_OUT REG(0x40342030)
#define TONE_OUT_BIT 0x100u
#define CAP_MODE_TONE 0x10000u
#define TONE_AMP_DEFAULT 0x3ffu
#define RF_ANA_GAIN_DEFAULT 1u

/* Signal energy at the antenna in dBm, signed, in [7:0]; 0 until the receiver has measured. */
#define RF_ENERGY REG(0x4033b20c)

/* Nonzero once set_rx has started reception; rf_tune then only retunes. */
#define RFTEST_RECEIVING (*(volatile uint8_t *)0x15ba18)

/* What rf_tune takes, as set_rx builds it: frequencies in MHz; the synthesizer uses prim20, and center1
 * equals it at 20 MHz. */
struct rf_chan {
	uint8_t band; /* 0: 2.4 GHz */
	uint8_t bw; /* 0: 20 MHz */
	uint16_t center1, prim20, center2;
	uint8_t reserved[4];
};

/* Cortex-M4 SysTick; the core runs at 160 MHz, one capture sample per cycle. */
#define SYST_CSR REG(0xe000e010)
#define SYST_RVR REG(0xe000e014)
#define SYST_CVR REG(0xe000e018)
