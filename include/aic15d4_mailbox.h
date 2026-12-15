/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * The radio patch's mailbox in chip RAM, read and written by the driver through chip memory access.
 * Its address is in the reply to the patch's ping.
 *
 * Host to radio: write a request's body, then its *_seq (one more than before). The radio sets the
 * matching *_ack (or tx_done_seq) to that number when it has applied it; send the next only after that.
 * Received frames: the radio fills rx[rx_head % AIC15D4_RX_SLOTS] and then advances rx_head; the host
 * reads up to rx_head and then sets rx_tail. A frame arriving with the ring full is counted in
 * rx_dropped.
 */
#ifndef AIC15D4_MAILBOX_H
#define AIC15D4_MAILBOX_H

#include "aic15d4.h"

#define AIC15D4_MAILBOX_MAGIC 0x34443531u /* "15D4" */
#define AIC15D4_RX_SLOTS 8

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

struct aic15d4_mailbox {
	uint32_t magic;
	uint32_t lacks;

	uint32_t config_seq, config_ack;
	struct aic15d4_config config;
	uint32_t src_match_seq, src_match_ack;
	struct aic15d4_src_match src_match;
	uint32_t tx_seq, tx_done_seq;
	struct aic15d4_tx tx;
	struct aic15d4_tx_done tx_done;
	uint32_t scan_seq, scan_done_seq;
	struct aic15d4_energy_scan scan;
	struct aic15d4_energy_scan_done scan_done;

	uint32_t rx_head, rx_tail;
	struct aic15d4_rx rx[AIC15D4_RX_SLOTS];

	struct aic15d4_counters counters;
};

#endif
