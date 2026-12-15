/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * The radio patch's mailbox in chip RAM, read and written by the driver through chip memory access.
 * Its address is in the reply to the patch's ping.
 *
 * Host to radio: write a request's body, then its *_seq (one more than before). The radio sets the
 * matching *_ack (or *_done_seq) to that number when it has applied it; send the next only after that.
 * Received frames: the radio fills rx[rx_head % AIC15D4_RX_SLOTS] and then advances rx_head; the host
 * reads up to rx_head and then sets rx_tail. A frame arriving with the ring full is counted in
 * rx_dropped. Everything the radio advances sits in struct aic15d4_status, at the start, so the host
 * polls it with one read.
 */
#ifndef AIC15D4_MAILBOX_H
#define AIC15D4_MAILBOX_H

#include "aic15d4.h"

#define AIC15D4_MAILBOX_MAGIC 0x34443531u /* "15D4" */
#define AIC15D4_RX_SLOTS 8
#define AIC15D4_WORDS __attribute__((aligned(4)))

/* What the radio cannot do yet; the matching request completes with an error status. */
#define AIC15D4_LACKS_ENH_ACK 0x01 /* Enh-ACK: frames of version 2015 that want an ACK get none */

struct aic15d4_counters {
	uint32_t segments; /* capture segments decoded */
	uint32_t overruns; /* segments lost: the main loop came back too late */
	uint32_t late; /* segments cut short: decoding fell behind */
	uint32_t preambles;
	uint32_t frames; /* with a good FCS */
	uint32_t fcs_errors;
	uint32_t filtered; /* not addressed to us */
	uint32_t acks_owed; /* frames that wanted an ACK the radio cannot send (AIC15D4_LACKS_ENH_ACK) */
	uint32_t transmits; /* frames and ACKs sent */
	uint32_t tx_late; /* transmits in which a chip started a whole chip late */
	uint32_t rx_dropped;
};

struct aic15d4_status {
	uint32_t magic;
	uint32_t lacks;
	int32_t rx_sensitivity_dbm;
	uint32_t config_ack, src_match_ack, tx_done_seq, scan_done_seq, rx_head;
};

struct aic15d4_mailbox {
	struct aic15d4_status st;
	uint32_t config_seq, src_match_seq, tx_seq, scan_seq, rx_tail;

	/* Each body on its own words, so the host writes whole words without touching the next. */
	struct aic15d4_config config AIC15D4_WORDS;
	struct aic15d4_src_match src_match AIC15D4_WORDS;
	struct aic15d4_tx tx AIC15D4_WORDS;
	struct aic15d4_tx_done tx_done AIC15D4_WORDS;
	struct aic15d4_energy_scan scan AIC15D4_WORDS;
	struct aic15d4_energy_scan_done scan_done AIC15D4_WORDS;
	struct aic15d4_rx rx[AIC15D4_RX_SLOTS] AIC15D4_WORDS;

	struct aic15d4_counters counters;
};

#endif
