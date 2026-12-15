/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * A fake AIC8800 802.15.4 radio: serves the aic15d4 records (include/aic15d4.h) on a Unix SEQPACKET
 * socket and puts frames on the radio medium of OpenThread's simulation platform
 * (examples/platforms/simulation/radio.c), so simulated nodes hear it and it hears them.
 *
 * The medium: UDP multicast to 224.0.0.116 port 9000 over 127.0.0.1. Node n sends from port 9000 + n;
 * a message is the channel byte followed by the PSDU with its FCS.
 *
 * Usage: fake_radio <socket path> <node id>
 */
#include <arpa/inet.h>
#include <errno.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

#include "aic15d4.h"

#define PORT_BASE 9000
#define GROUP "224.0.0.116"
#define LOCALHOST "127.0.0.1"
#define RX_RSSI_DBM (-50)
#define RX_LQI 200
#define RX_SENSITIVITY_DBM (-100)
/* OpenThread's SubMac waits this long for an ACK (kAckTimeout in src/core/mac/sub_mac.hpp). */
#define ACK_WAIT_MS 16

#define FRAME_TYPE_ACK 2
#define FCF_FRAME_PENDING 0x0010
#define FCF_ACK_REQUEST 0x0020
#define FCF_PANID_COMPRESSION 0x0040
#define FCF_SEQ_SUPPRESSION 0x0100
#define ADDR_NONE 0
#define ADDR_SHORT 2
#define ADDR_EXT 3
#define VERSION_2015 2

struct record {
	struct aic15d4_hdr hdr;
	union {
		struct aic15d4_info             info;
		struct aic15d4_config           config;
		struct aic15d4_src_match        src_match;
		struct aic15d4_tx               tx;
		struct aic15d4_tx_done          tx_done;
		struct aic15d4_rx               rx;
		struct aic15d4_energy_scan      energy_scan;
		struct aic15d4_energy_scan_done energy_scan_done;
	};
} __attribute__((packed));

struct frame {
	unsigned type, version, dst_mode, src_mode;
	bool     ack_request, has_seq, has_dst_pan;
	uint8_t  seq;
	uint16_t dst_pan, dst_short, src_short;
	uint8_t  dst_ext[8], src_ext[8]; /* as on air */
};

static unsigned                 sNodeId;
static int                      sTxFd, sRxFd, sConn = -1;
static struct sockaddr_in       sGroup;
static struct aic15d4_config    sConfig;
static struct aic15d4_src_match sSrcMatch;
static struct aic15d4_tx        sTx;
static bool                     sWaitingAck;
static uint64_t                 sAckDeadline;
static bool                     sScanning;
static uint64_t                 sScanDeadline;

static void die(const char *aFormat, ...)
{
	va_list args;

	va_start(args, aFormat);
	fprintf(stderr, "fake_radio: ");
	vfprintf(stderr, aFormat, args);
	fprintf(stderr, "\n");
	va_end(args);
	exit(EXIT_FAILURE);
}

static void logLine(const char *aFormat, ...)
{
	va_list args;

	va_start(args, aFormat);
	vprintf(aFormat, args);
	printf("\n");
	fflush(stdout);
	va_end(args);
}

static uint64_t nowMs(void)
{
	struct timespec t;

	clock_gettime(CLOCK_MONOTONIC, &t);
	return (uint64_t)t.tv_sec * 1000 + (uint64_t)t.tv_nsec / 1000000;
}

/* CRC-16/KERMIT, the IEEE 802.15.4 FCS. */
static uint16_t fcs(const uint8_t *aData, size_t aLength)
{
	uint16_t crc = 0;

	for (size_t i = 0; i < aLength; i++) {
		crc ^= aData[i];
		for (int b = 0; b < 8; b++)
			crc = (crc & 1) ? (crc >> 1) ^ 0x8408 : crc >> 1;
	}
	return crc;
}

static uint16_t le16(const uint8_t *aData) { return (uint16_t)(aData[0] | aData[1] << 8); }

/* Parses the addressing fields (IEEE 802.15.4-2020 7.2); returns false for a frame too short for them. */
static bool parseFrame(const uint8_t *aPsdu, uint8_t aLength, struct frame *aFrame)
{
	size_t   i = 2;
	uint16_t fcf;
	bool     comp, has_src_pan;

	if (aLength < 2 + 2)
		return false;
	fcf                  = le16(aPsdu);
	aFrame->type         = fcf & 7;
	aFrame->ack_request  = fcf & FCF_ACK_REQUEST;
	aFrame->dst_mode     = (fcf >> 10) & 3;
	aFrame->version      = (fcf >> 12) & 3;
	aFrame->src_mode     = (fcf >> 14) & 3;
	comp                 = fcf & FCF_PANID_COMPRESSION;
	aFrame->has_seq      = !(aFrame->version == VERSION_2015 && (fcf & FCF_SEQ_SUPPRESSION));

	if (aFrame->version == VERSION_2015) {
		/* Table 7-2. */
		if (aFrame->dst_mode == ADDR_NONE || aFrame->src_mode == ADDR_NONE) {
			aFrame->has_dst_pan = aFrame->src_mode == ADDR_NONE && (aFrame->dst_mode == ADDR_NONE) == comp;
			has_src_pan         = aFrame->dst_mode == ADDR_NONE && aFrame->src_mode != ADDR_NONE && !comp;
		} else if (aFrame->dst_mode == ADDR_EXT && aFrame->src_mode == ADDR_EXT) {
			aFrame->has_dst_pan = !comp;
			has_src_pan         = false;
		} else {
			aFrame->has_dst_pan = true;
			has_src_pan         = !comp;
		}
	} else {
		aFrame->has_dst_pan = aFrame->dst_mode != ADDR_NONE;
		has_src_pan         = aFrame->src_mode != ADDR_NONE && !comp;
	}

#define NEED(n)                      \
	do {                             \
		if (i + (n) > aLength - 2u) \
			return false;            \
	} while (0)
	if (aFrame->has_seq) {
		NEED(1);
		aFrame->seq = aPsdu[i++];
	}
	if (aFrame->has_dst_pan) {
		NEED(2);
		aFrame->dst_pan = le16(aPsdu + i);
		i += 2;
	}
	if (aFrame->dst_mode == ADDR_SHORT) {
		NEED(2);
		aFrame->dst_short = le16(aPsdu + i);
		i += 2;
	} else if (aFrame->dst_mode == ADDR_EXT) {
		NEED(8);
		memcpy(aFrame->dst_ext, aPsdu + i, 8);
		i += 8;
	}
	if (has_src_pan) {
		NEED(2);
		i += 2;
	}
	if (aFrame->src_mode == ADDR_SHORT) {
		NEED(2);
		aFrame->src_short = le16(aPsdu + i);
	} else if (aFrame->src_mode == ADDR_EXT) {
		NEED(8);
		memcpy(aFrame->src_ext, aPsdu + i, 8);
	}
#undef NEED
	return true;
}

/* The same rules as OpenThread's otMacFrameDoesAddrMatchAny() (examples/platforms/utils/mac_frame.cpp). */
static bool addressedToUs(const struct frame *aFrame)
{
	if (aFrame->dst_mode == ADDR_SHORT &&
	    (aFrame->dst_short == 0xfffe || (aFrame->dst_short != 0xffff && aFrame->dst_short != sConfig.short_addr)))
		return false;
	if (aFrame->dst_mode == ADDR_EXT && memcmp(aFrame->dst_ext, sConfig.ext_addr, 8) != 0)
		return false;
	return !aFrame->has_dst_pan || aFrame->dst_pan == 0xffff || aFrame->dst_pan == sConfig.pan_id;
}

static bool framePending(const struct frame *aFrame)
{
	if (!sConfig.src_match)
		return true;
	if (aFrame->src_mode == ADDR_SHORT) {
		for (unsigned i = 0; i < sSrcMatch.n_short; i++)
			if (sSrcMatch.short_addr[i] == aFrame->src_short)
				return true;
	} else if (aFrame->src_mode == ADDR_EXT) {
		for (unsigned i = 0; i < sSrcMatch.n_ext; i++)
			if (memcmp(sSrcMatch.ext_addr[i], aFrame->src_ext, 8) == 0)
				return true;
	}
	return false;
}

static void sendRecord(uint8_t aType, const void *aBody, uint16_t aLength)
{
	struct record r = {.hdr = {.type = aType, .len = aLength}};
	ssize_t       n;

	memcpy(&r.info, aBody, aLength);
	n = write(sConn, &r, sizeof(r.hdr) + aLength);
	if (n != (ssize_t)(sizeof(r.hdr) + aLength))
		die("write record %u to the RCP: %s", aType, n < 0 ? strerror(errno) : "short write");
}

/* Puts a PSDU on the medium; fills in its FCS. */
static void transmit(uint8_t aChannel, uint8_t *aPsdu, uint8_t aLength)
{
	uint8_t  msg[1 + AIC15D4_PSDU_MAX];
	uint16_t crc = fcs(aPsdu, aLength - 2);

	aPsdu[aLength - 2] = crc & 0xff;
	aPsdu[aLength - 1] = crc >> 8;
	msg[0]             = aChannel;
	memcpy(msg + 1, aPsdu, aLength);
	if (sendto(sTxFd, msg, 1 + aLength, 0, (struct sockaddr *)&sGroup, sizeof(sGroup)) != 1 + aLength)
		die("sendto medium: %s", strerror(errno));
}

static void txDone(uint8_t aStatus, const uint8_t *aAck, uint8_t aAckLength)
{
	struct aic15d4_tx_done done = {.status = aStatus, .ack_rssi_dbm = RX_RSSI_DBM, .ack_lqi = RX_LQI, .ack_len = aAckLength};

	memcpy(done.ack, aAck, aAckLength);
	sendRecord(AIC15D4_TX_DONE, &done, (uint16_t)(offsetof(struct aic15d4_tx_done, ack) + aAckLength));
}

static void handleTx(void)
{
	struct frame f;

	if (sTx.len < 2 + 2 || !parseFrame(sTx.psdu, sTx.len, &f))
		die("TX of an unparseable %u-byte frame", sTx.len);
	/* CCA: the simulated channel is always clear. */
	transmit(sTx.channel, sTx.psdu, sTx.len);
	logLine("tx ch %u len %u seq %u%s", sTx.channel, sTx.len, f.seq, (sTx.flags & AIC15D4_TX_WAIT_ACK) ? " wait-ack" : "");
	if (sTx.flags & AIC15D4_TX_WAIT_ACK) {
		sWaitingAck  = true;
		sAckDeadline = nowMs() + ACK_WAIT_MS;
	} else
		txDone(AIC15D4_TX_OK, NULL, 0);
}

static void handleMedium(uint8_t aChannel, uint8_t *aPsdu, uint8_t aLength)
{
	struct frame     f;
	struct aic15d4_rx rx = {.channel = aChannel, .rssi_dbm = RX_RSSI_DBM, .lqi = RX_LQI, .len = aLength};

	if (aLength < 2 + 2 || fcs(aPsdu, aLength - 2) != le16(aPsdu + aLength - 2) || !parseFrame(aPsdu, aLength, &f))
		return;

	if (sWaitingAck && f.type == FRAME_TYPE_ACK && aChannel == sTx.channel && f.has_seq && f.seq == sTx.psdu[2]) {
		sWaitingAck = false;
		logLine("ack seq %u%s", f.seq, (le16(aPsdu) & FCF_FRAME_PENDING) ? " pending" : "");
		txDone(AIC15D4_TX_OK, aPsdu, aLength);
		return;
	}
	if (!sConfig.rx_on || aChannel != sConfig.channel)
		return;
	if (!sConfig.promiscuous) {
		if (f.type == FRAME_TYPE_ACK || !addressedToUs(&f))
			return;
		if (f.ack_request && !(f.dst_mode == ADDR_SHORT && f.dst_short == 0xffff)) {
			bool    pending = framePending(&f);
			uint16_t fcf    = FRAME_TYPE_ACK | (uint16_t)(f.version << 12) | (pending ? FCF_FRAME_PENDING : 0);
			uint8_t ack[5]  = {fcf & 0xff, fcf >> 8, f.seq};

			if (f.version == VERSION_2015)
				fprintf(stderr, "fake_radio: a 2015 frame wants an enhanced ACK; sending an immediate ACK\n");
			transmit(aChannel, ack, sizeof(ack));
			rx.flags = AIC15D4_RX_ACKED | (pending ? AIC15D4_RX_ACKED_PENDING : 0);
		}
	}
	rx.timestamp_us = nowMs() * 1000;
	memcpy(rx.psdu, aPsdu, aLength);
	logLine("rx ch %u len %u seq %u%s", aChannel, aLength, f.seq, rx.flags ? " acked" : "");
	sendRecord(AIC15D4_RX, &rx, (uint16_t)(offsetof(struct aic15d4_rx, psdu) + aLength));
}

static void expectLength(const struct record *aRecord, size_t aLength)
{
	if (aRecord->hdr.len != aLength)
		die("record type %u of %u bytes, expected %zu", aRecord->hdr.type, aRecord->hdr.len, aLength);
}

/* Returns false when the RCP closed the connection. */
static bool handleRecord(void)
{
	struct record r;
	ssize_t       n = read(sConn, &r, sizeof(r));

	if (n == 0)
		return false;
	if (n < 0)
		die("read from the RCP: %s", strerror(errno));
	if (n < (ssize_t)sizeof(r.hdr) || r.hdr.len != n - sizeof(r.hdr))
		die("record of %zd bytes with len %u", n, n < (ssize_t)sizeof(r.hdr) ? 0 : r.hdr.len);

	switch (r.hdr.type) {
	case AIC15D4_CONFIG:
		expectLength(&r, sizeof(r.config));
		sConfig = r.config;
		logLine("config ch %u rx %u promisc %u srcmatch %u pan %04x short %04x", sConfig.channel, sConfig.rx_on,
		        sConfig.promiscuous, sConfig.src_match, sConfig.pan_id, sConfig.short_addr);
		break;
	case AIC15D4_SRC_MATCH:
		expectLength(&r, sizeof(r.src_match));
		if (r.src_match.n_short > AIC15D4_SRC_SHORT_MAX || r.src_match.n_ext > AIC15D4_SRC_EXT_MAX)
			die("SRC_MATCH with %u short and %u extended entries", r.src_match.n_short, r.src_match.n_ext);
		sSrcMatch = r.src_match;
		break;
	case AIC15D4_TX:
		if (sWaitingAck)
			die("TX while the previous one waits for its ACK");
		if (r.hdr.len < offsetof(struct aic15d4_tx, psdu) || r.tx.len > AIC15D4_PSDU_MAX)
			die("TX record of %u bytes", r.hdr.len);
		expectLength(&r, offsetof(struct aic15d4_tx, psdu) + r.tx.len);
		sTx = r.tx;
		handleTx();
		break;
	case AIC15D4_ENERGY_SCAN:
		expectLength(&r, sizeof(r.energy_scan));
		sScanning     = true;
		sScanDeadline = nowMs() + r.energy_scan.duration_ms;
		break;
	default:
		die("unexpected record type %u from the RCP", r.hdr.type);
	}
	return true;
}

static void openMedium(void)
{
	struct sockaddr_in local = {.sin_family = AF_INET, .sin_port = htons(PORT_BASE + sNodeId)};
	struct ip_mreq     mreq  = {0};
	struct in_addr     lo;
	int                one = 1;

	inet_pton(AF_INET, LOCALHOST, &lo);
	inet_pton(AF_INET, GROUP, &sGroup.sin_addr);
	sGroup.sin_family = AF_INET;
	sGroup.sin_port   = htons(PORT_BASE);
	local.sin_addr    = lo;

	if ((sTxFd = socket(AF_INET, SOCK_DGRAM, 0)) < 0 ||
	    setsockopt(sTxFd, IPPROTO_IP, IP_MULTICAST_IF, &lo, sizeof(lo)) != 0 ||
	    setsockopt(sTxFd, IPPROTO_IP, IP_MULTICAST_LOOP, &one, sizeof(one)) != 0 ||
	    bind(sTxFd, (struct sockaddr *)&local, sizeof(local)) != 0)
		die("medium transmit socket on port %u: %s", PORT_BASE + sNodeId, strerror(errno));

	mreq.imr_multiaddr = sGroup.sin_addr;
	mreq.imr_interface = lo;
	if ((sRxFd = socket(AF_INET, SOCK_DGRAM, 0)) < 0 ||
	    setsockopt(sRxFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) != 0 ||
	    setsockopt(sRxFd, SOL_SOCKET, SO_REUSEPORT, &one, sizeof(one)) != 0 ||
	    setsockopt(sRxFd, IPPROTO_IP, IP_ADD_MEMBERSHIP, &mreq, sizeof(mreq)) != 0 ||
	    bind(sRxFd, (struct sockaddr *)&sGroup, sizeof(sGroup)) != 0)
		die("medium receive socket on %s:%u: %s", GROUP, PORT_BASE, strerror(errno));
}

static void receiveMedium(void)
{
	uint8_t            msg[1 + AIC15D4_PSDU_MAX];
	struct sockaddr_in from;
	socklen_t          fromLength = sizeof(from);
	ssize_t            n          = recvfrom(sRxFd, msg, sizeof(msg), 0, (struct sockaddr *)&from, &fromLength);

	if (n < 0)
		die("recvfrom medium: %s", strerror(errno));
	if (ntohs(from.sin_port) == PORT_BASE + sNodeId || n < 1 + 2)
		return;
	handleMedium(msg[0], msg + 1, (uint8_t)(n - 1));
}

/* A real radio starts asleep with an empty table each time it is opened. */
static void acceptRcp(int aListenFd)
{
	struct aic15d4_info info = {.eui64 = {0x18, 0xb4, 0x30, 0, 0, 0, 0, (uint8_t)sNodeId}, .rx_sensitivity_dbm = RX_SENSITIVITY_DBM};

	if ((sConn = accept(aListenFd, NULL, NULL)) < 0)
		die("accept: %s", strerror(errno));
	memset(&sConfig, 0, sizeof(sConfig));
	memset(&sSrcMatch, 0, sizeof(sSrcMatch));
	sWaitingAck = sScanning = false;
	logLine("rcp connected");
	sendRecord(AIC15D4_INFO, &info, sizeof(info));
}

int main(int argc, char *argv[])
{
	struct sockaddr_un addr = {.sun_family = AF_UNIX};
	int                listenFd;

	if (argc != 3 || (sNodeId = (unsigned)atoi(argv[2])) == 0 || strlen(argv[1]) >= sizeof(addr.sun_path))
		die("usage: %s <socket path> <node id>", argv[0]);
	strcpy(addr.sun_path, argv[1]);

	openMedium();
	if ((listenFd = socket(AF_UNIX, SOCK_SEQPACKET, 0)) < 0 || bind(listenFd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
	    listen(listenFd, 1) != 0)
		die("listen on %s: %s", argv[1], strerror(errno));
	logLine("listening on %s as node %u", argv[1], sNodeId);
	acceptRcp(listenFd);

	for (;;) {
		struct pollfd fds[] = {{.fd = sConn, .events = POLLIN}, {.fd = sRxFd, .events = POLLIN}};
		int           timeout = -1;
		uint64_t      now     = nowMs();

		if (sWaitingAck)
			timeout = sAckDeadline > now ? (int)(sAckDeadline - now) : 0;
		if (sScanning && (timeout < 0 || sScanDeadline - now < (uint64_t)timeout))
			timeout = sScanDeadline > now ? (int)(sScanDeadline - now) : 0;

		if (poll(fds, 2, timeout) < 0 && errno != EINTR)
			die("poll: %s", strerror(errno));
		if (fds[1].revents)
			receiveMedium();
		if (fds[0].revents && !handleRecord()) {
			close(sConn);
			logLine("rcp closed");
			acceptRcp(listenFd);
			continue;
		}

		now = nowMs();
		if (sWaitingAck && now >= sAckDeadline) {
			sWaitingAck = false;
			logLine("no ack for seq %u", sTx.psdu[2]);
			txDone(AIC15D4_TX_NO_ACK, NULL, 0);
		}
		if (sScanning && now >= sScanDeadline) {
			struct aic15d4_energy_scan_done done = {.max_rssi_dbm = RX_SENSITIVITY_DBM};

			sScanning = false;
			sendRecord(AIC15D4_ENERGY_SCAN_DONE, &done, sizeof(done));
		}
	}
}
