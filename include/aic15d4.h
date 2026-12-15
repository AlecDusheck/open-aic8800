/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * The 802.15.4 radio of an AIC8800 as the host sees it: records read from and written to
 * /dev/aic8800-15d4, one record per read() or write(). Every record starts with struct aic15d4_hdr;
 * len counts the bytes after it. A record holding a frame ends with the frame (psdu cut to len, ack to
 * ack_len). Fields are in the host's byte order.
 *
 * The radio does what must be timed on the chip: receive with address filtering, clear-channel check
 * before a transmit, waiting for the ACK of a transmitted frame, and acknowledging received frames
 * (with the frame-pending bit from the source match table). Retries, CSMA-CA backoff and security are
 * the host's.
 *
 * Host to radio: AIC15D4_CONFIG, AIC15D4_SRC_MATCH, AIC15D4_TX, AIC15D4_ENERGY_SCAN.
 * Radio to host: AIC15D4_INFO (first read after open), AIC15D4_RX, AIC15D4_TX_DONE,
 * AIC15D4_ENERGY_SCAN_DONE.
 *
 * Signal levels are in dBm; AIC15D4_RSSI_UNKNOWN when the radio has not measured one.
 */
#ifndef AIC15D4_H
#define AIC15D4_H

#ifdef __KERNEL__
#include <linux/types.h>
#else
#include <stdint.h>
#endif

#define AIC15D4_PSDU_MAX 127
#define AIC15D4_RSSI_UNKNOWN 127
#define AIC15D4_SRC_SHORT_MAX 32
#define AIC15D4_SRC_EXT_MAX 16

enum aic15d4_type {
	AIC15D4_INFO = 1,
	AIC15D4_CONFIG = 2,
	AIC15D4_SRC_MATCH = 3,
	AIC15D4_TX = 4,
	AIC15D4_TX_DONE = 5,
	AIC15D4_RX = 6,
	AIC15D4_ENERGY_SCAN = 7,
	AIC15D4_ENERGY_SCAN_DONE = 8,
};

struct aic15d4_hdr {
	uint8_t type;
	uint8_t reserved;
	uint16_t len;
} __attribute__((packed));

struct aic15d4_info {
	uint8_t eui64[8]; /* most significant byte first */
	int8_t rx_sensitivity_dbm;
	uint8_t reserved[3];
} __attribute__((packed));

/* The whole radio state; the host sends it again on every change. With rx_on clear the radio sleeps. */
struct aic15d4_config {
	uint8_t channel; /* 11..26 */
	uint8_t rx_on;
	uint8_t promiscuous; /* no address filtering and no ACKs */
	uint8_t src_match; /* frame pending only for sources in the table; else on every ACK */
	int8_t tx_power_dbm; /* the radio sends at one fixed power for now */
	int8_t cca_threshold_dbm;
	uint16_t pan_id;
	uint16_t short_addr;
	uint8_t ext_addr[8]; /* as sent on air: least significant byte first */
} __attribute__((packed));

/* The whole source match table, replacing the radio's copy. */
struct aic15d4_src_match {
	uint8_t n_short;
	uint8_t n_ext;
	uint16_t short_addr[AIC15D4_SRC_SHORT_MAX];
	uint8_t ext_addr[AIC15D4_SRC_EXT_MAX][8]; /* as sent on air */
} __attribute__((packed));

#define AIC15D4_TX_CCA 0x01 /* send only if the channel is clear */
#define AIC15D4_TX_WAIT_ACK 0x02 /* the frame requests an ACK: wait for it */

/* One transmit at a time: the next waits for AIC15D4_TX_DONE. psdu ends in two FCS bytes, which the
 * radio fills in. */
struct aic15d4_tx {
	uint8_t channel;
	uint8_t flags;
	uint8_t len;
	uint8_t psdu[AIC15D4_PSDU_MAX];
} __attribute__((packed));

enum aic15d4_tx_status {
	AIC15D4_TX_OK = 0,
	AIC15D4_TX_NO_ACK = 1,
	AIC15D4_TX_CHANNEL_BUSY = 2,
	AIC15D4_TX_ABORTED = 3,
};

/* ack holds the received ACK (FCS included) when status is AIC15D4_TX_OK and the frame wanted one. */
struct aic15d4_tx_done {
	uint8_t status;
	int8_t ack_rssi_dbm;
	uint8_t ack_lqi;
	uint8_t ack_len;
	uint8_t ack[AIC15D4_PSDU_MAX];
} __attribute__((packed));

#define AIC15D4_RX_ACKED 0x01 /* the radio acknowledged this frame */
#define AIC15D4_RX_ACKED_PENDING 0x02 /* ... with the frame-pending bit set */

/* A frame with a good FCS (FCS included in psdu). */
struct aic15d4_rx {
	uint64_t timestamp_us; /* end of the SFD, on the radio's clock */
	uint8_t channel;
	int8_t rssi_dbm;
	uint8_t lqi;
	uint8_t flags;
	uint8_t len;
	uint8_t psdu[AIC15D4_PSDU_MAX];
} __attribute__((packed));

struct aic15d4_energy_scan {
	uint8_t channel;
	uint8_t reserved;
	uint16_t duration_ms;
} __attribute__((packed));

struct aic15d4_energy_scan_done {
	int8_t max_rssi_dbm;
	uint8_t reserved[3];
} __attribute__((packed));

#endif
