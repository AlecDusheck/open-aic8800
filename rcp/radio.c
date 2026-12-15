/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * OpenThread's radio platform on the AIC8800's 802.15.4 radio, reached through aic15d4 records
 * (include/aic15d4.h). The radio filters, acknowledges, checks the channel before a transmit and waits
 * for the ACK. OpenThread's SubMac does retries, CSMA-CA backoff and frame security in software.
 */
#include <errno.h>
#include <fcntl.h>
#include <stddef.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>

#include <openthread/platform/radio.h>
#include <openthread/platform/time.h>

#include "aic15d4.h"
#include "platform.h"

#define FCF_ACK_REQUEST 0x20 /* first PSDU byte */

static const char *const kTypeNames[] = {
	[AIC15D4_INFO] = "INFO",
	[AIC15D4_CONFIG] = "CONFIG",
	[AIC15D4_SRC_MATCH] = "SRC_MATCH",
	[AIC15D4_TX] = "TX",
	[AIC15D4_TX_DONE] = "TX_DONE",
	[AIC15D4_RX] = "RX",
	[AIC15D4_ENERGY_SCAN] = "ENERGY_SCAN",
	[AIC15D4_ENERGY_SCAN_DONE] = "ENERGY_SCAN_DONE",
};

/* Header plus the largest body in either direction. */
struct record {
	struct aic15d4_hdr hdr;
	union {
		struct aic15d4_info              info;
		struct aic15d4_config            config;
		struct aic15d4_src_match         src_match;
		struct aic15d4_tx                tx;
		struct aic15d4_tx_done           tx_done;
		struct aic15d4_rx                rx;
		struct aic15d4_energy_scan       energy_scan;
		struct aic15d4_energy_scan_done  energy_scan_done;
	};
} __attribute__((packed));

static int                      sFd = -1;
static struct aic15d4_info      sInfo;
static struct aic15d4_config    sConfig;
static struct aic15d4_config    sConfigSent;
static struct aic15d4_src_match sSrcMatch;
static otRadioState             sState = OT_RADIO_STATE_DISABLED;
static bool                     sScanning;
static bool                     sTxPending;
static uint8_t                  sTxPsdu[AIC15D4_PSDU_MAX];
static uint8_t                  sRxPsdu[AIC15D4_PSDU_MAX];
static uint8_t                  sAckPsdu[AIC15D4_PSDU_MAX];
static otRadioFrame             sTxFrame  = {.mPsdu = sTxPsdu};
static otRadioFrame             sRxFrame  = {.mPsdu = sRxPsdu};
static otRadioFrame             sAckFrame = {.mPsdu = sAckPsdu};

static int8_t rssi(int8_t aDbm) { return aDbm == AIC15D4_RSSI_UNKNOWN ? OT_RADIO_RSSI_INVALID : aDbm; }

static const char *typeName(uint8_t aType)
{
	return aType < sizeof(kTypeNames) / sizeof(kTypeNames[0]) && kTypeNames[aType] ? kTypeNames[aType] : "unknown";
}

static void writeRecord(uint8_t aType, const void *aBody, uint16_t aLength)
{
	struct record r = {.hdr = {.type = aType, .len = aLength}};
	ssize_t       n;

	memcpy(&r.info, aBody, aLength);
	n = write(sFd, &r, sizeof(r.hdr) + aLength);
	if (n != (ssize_t)(sizeof(r.hdr) + aLength))
		die("write %s record to the radio: %s", typeName(aType), n < 0 ? strerror(errno) : "short write");
}

/* Reads one record; returns false when the read was interrupted. */
static bool readRecord(struct record *aRecord)
{
	ssize_t n = read(sFd, aRecord, sizeof(*aRecord));

	if (n < 0 && (errno == EINTR || errno == EAGAIN))
		return false;
	if (n < 0)
		die("read from the radio: %s", strerror(errno));
	if (n == 0)
		die("the radio closed");
	if (n < (ssize_t)sizeof(aRecord->hdr) || aRecord->hdr.len != n - sizeof(aRecord->hdr))
		die("radio record of %zd bytes with len %u", n, n < (ssize_t)sizeof(aRecord->hdr) ? 0 : aRecord->hdr.len);
	return true;
}

static void expectLength(const struct record *aRecord, size_t aLength)
{
	if (aRecord->hdr.len != aLength)
		die("%s record of %u bytes, expected %zu", typeName(aRecord->hdr.type), aRecord->hdr.len, aLength);
}

static void sendConfig(void)
{
	if (memcmp(&sConfig, &sConfigSent, sizeof(sConfig)) == 0)
		return;
	writeRecord(AIC15D4_CONFIG, &sConfig, sizeof(sConfig));
	sConfigSent = sConfig;
}

static void sendSrcMatch(void) { writeRecord(AIC15D4_SRC_MATCH, &sSrcMatch, sizeof(sSrcMatch)); }

void radioOpen(const char *aPath)
{
	struct stat   st;
	struct record r;

	if (stat(aPath, &st) != 0)
		die("%s: %s", aPath, strerror(errno));
	if (S_ISSOCK(st.st_mode)) {
		struct sockaddr_un addr = {.sun_family = AF_UNIX};

		if (strlen(aPath) >= sizeof(addr.sun_path))
			die("%s: socket path too long", aPath);
		strcpy(addr.sun_path, aPath);
		if ((sFd = socket(AF_UNIX, SOCK_SEQPACKET, 0)) < 0)
			die("socket: %s", strerror(errno));
		if (connect(sFd, (struct sockaddr *)&addr, sizeof(addr)) != 0)
			die("connect %s: %s", aPath, strerror(errno));
	} else if ((sFd = open(aPath, O_RDWR)) < 0)
		die("open %s: %s", aPath, strerror(errno));
	/* A reset re-executes the process, which opens the radio again. */
	if (fcntl(sFd, F_SETFD, FD_CLOEXEC) != 0)
		die("fcntl %s: %s", aPath, strerror(errno));

	while (!readRecord(&r))
		;
	if (r.hdr.type != AIC15D4_INFO)
		die("first record from the radio is %s, expected INFO", typeName(r.hdr.type));
	expectLength(&r, sizeof(r.info));
	sInfo = r.info;

	/* The radio sleeps with no addresses until OpenThread configures it. */
	sConfig = (struct aic15d4_config){
		.channel           = OT_RADIO_2P4GHZ_OQPSK_CHANNEL_MIN,
		/* IEEE 802.15.4-2020 10.2.7: at most 10 dB above the receiver sensitivity. */
		.cca_threshold_dbm = (int8_t)(sInfo.rx_sensitivity_dbm + 10),
		.pan_id            = 0xffff,
		.short_addr        = OT_RADIO_INVALID_SHORT_ADDR,
	};
	writeRecord(AIC15D4_CONFIG, &sConfig, sizeof(sConfig));
	sConfigSent = sConfig;
	sendSrcMatch();
}

int radioFd(void) { return sFd; }

static void handleRx(otInstance *aInstance, const struct aic15d4_rx *aRx)
{
	/* A frame received just before the radio went to sleep. */
	if (sState != OT_RADIO_STATE_RECEIVE && sState != OT_RADIO_STATE_TRANSMIT)
		return;

	memcpy(sRxPsdu, aRx->psdu, aRx->len);
	sRxFrame.mLength                            = aRx->len;
	sRxFrame.mChannel                           = aRx->channel;
	sRxFrame.mInfo.mRxInfo.mTimestamp           = otPlatTimeGet();
	sRxFrame.mInfo.mRxInfo.mRssi                = rssi(aRx->rssi_dbm);
	sRxFrame.mInfo.mRxInfo.mLqi                 = aRx->lqi;
	sRxFrame.mInfo.mRxInfo.mAckedWithFramePending = (aRx->flags & AIC15D4_RX_ACKED_PENDING) != 0;
	sRxFrame.mInfo.mRxInfo.mAckedWithSecEnhAck  = false;
	otPlatRadioReceiveDone(aInstance, &sRxFrame, OT_ERROR_NONE);
}

static void handleTxDone(otInstance *aInstance, const struct aic15d4_tx_done *aDone)
{
	otError error;

	if (!sTxPending)
		die("TX_DONE from the radio with no transmit outstanding");
	sTxPending = false;
	sState     = OT_RADIO_STATE_RECEIVE;

	switch (aDone->status) {
	case AIC15D4_TX_OK:
		error = OT_ERROR_NONE;
		break;
	case AIC15D4_TX_NO_ACK:
		error = OT_ERROR_NO_ACK;
		break;
	case AIC15D4_TX_CHANNEL_BUSY:
		error = OT_ERROR_CHANNEL_ACCESS_FAILURE;
		break;
	case AIC15D4_TX_ABORTED:
		error = OT_ERROR_ABORT;
		break;
	default:
		die("TX_DONE with unknown status %u", aDone->status);
	}

	if (error == OT_ERROR_NONE && (sTxPsdu[0] & FCF_ACK_REQUEST)) {
		if (aDone->ack_len == 0)
			die("TX_DONE with status OK and no ACK for a frame that requested one");
		memcpy(sAckPsdu, aDone->ack, aDone->ack_len);
		sAckFrame.mLength                  = aDone->ack_len;
		sAckFrame.mChannel                 = sTxFrame.mChannel;
		sAckFrame.mInfo.mRxInfo.mTimestamp = otPlatTimeGet();
		sAckFrame.mInfo.mRxInfo.mRssi      = rssi(aDone->ack_rssi_dbm);
		sAckFrame.mInfo.mRxInfo.mLqi       = aDone->ack_lqi;
		otPlatRadioTxDone(aInstance, &sTxFrame, &sAckFrame, OT_ERROR_NONE);
	} else
		otPlatRadioTxDone(aInstance, &sTxFrame, NULL, error);
}

void radioProcess(otInstance *aInstance)
{
	struct record r;

	if (!readRecord(&r))
		return;

	switch (r.hdr.type) {
	case AIC15D4_RX:
		if (r.hdr.len < offsetof(struct aic15d4_rx, psdu) || r.rx.len > AIC15D4_PSDU_MAX)
			die("RX record of %u bytes", r.hdr.len);
		expectLength(&r, offsetof(struct aic15d4_rx, psdu) + r.rx.len);
		handleRx(aInstance, &r.rx);
		break;
	case AIC15D4_TX_DONE:
		if (r.hdr.len < offsetof(struct aic15d4_tx_done, ack) || r.tx_done.ack_len > AIC15D4_PSDU_MAX)
			die("TX_DONE record of %u bytes", r.hdr.len);
		expectLength(&r, offsetof(struct aic15d4_tx_done, ack) + r.tx_done.ack_len);
		handleTxDone(aInstance, &r.tx_done);
		break;
	case AIC15D4_ENERGY_SCAN_DONE:
		expectLength(&r, sizeof(r.energy_scan_done));
		if (!sScanning)
			die("ENERGY_SCAN_DONE from the radio with no scan outstanding");
		sScanning = false;
		otPlatRadioEnergyScanDone(aInstance, rssi(r.energy_scan_done.max_rssi_dbm));
		break;
	default:
		die("unexpected %s record (type %u) from the radio", typeName(r.hdr.type), r.hdr.type);
	}
}

otRadioCaps otPlatRadioGetCaps(otInstance *aInstance)
{
	(void)aInstance;
	return OT_RADIO_CAPS_ACK_TIMEOUT | OT_RADIO_CAPS_ENERGY_SCAN;
}

void otPlatRadioGetIeeeEui64(otInstance *aInstance, uint8_t *aIeeeEui64)
{
	(void)aInstance;
	memcpy(aIeeeEui64, sInfo.eui64, sizeof(sInfo.eui64));
}

int8_t otPlatRadioGetReceiveSensitivity(otInstance *aInstance)
{
	(void)aInstance;
	return sInfo.rx_sensitivity_dbm;
}

/* The radio offers no RSSI sample outside an energy scan. */
int8_t otPlatRadioGetRssi(otInstance *aInstance)
{
	(void)aInstance;
	return OT_RADIO_RSSI_INVALID;
}

void otPlatRadioSetPanId(otInstance *aInstance, otPanId aPanId)
{
	(void)aInstance;
	sConfig.pan_id = aPanId;
	sendConfig();
}

/* OpenThread passes it least significant byte first, as the radio wants it. */
void otPlatRadioSetExtendedAddress(otInstance *aInstance, const otExtAddress *aExtAddress)
{
	(void)aInstance;
	memcpy(sConfig.ext_addr, aExtAddress->m8, sizeof(sConfig.ext_addr));
	sendConfig();
}

void otPlatRadioSetShortAddress(otInstance *aInstance, otShortAddress aShortAddress)
{
	(void)aInstance;
	sConfig.short_addr = aShortAddress;
	sendConfig();
}

bool otPlatRadioGetPromiscuous(otInstance *aInstance)
{
	(void)aInstance;
	return sConfig.promiscuous;
}

void otPlatRadioSetPromiscuous(otInstance *aInstance, bool aEnable)
{
	(void)aInstance;
	sConfig.promiscuous = aEnable;
	sendConfig();
}

otError otPlatRadioGetTransmitPower(otInstance *aInstance, int8_t *aPower)
{
	(void)aInstance;
	*aPower = sConfig.tx_power_dbm;
	return OT_ERROR_NONE;
}

otError otPlatRadioSetTransmitPower(otInstance *aInstance, int8_t aPower)
{
	(void)aInstance;
	sConfig.tx_power_dbm = aPower;
	sendConfig();
	return OT_ERROR_NONE;
}

otError otPlatRadioGetCcaEnergyDetectThreshold(otInstance *aInstance, int8_t *aThreshold)
{
	(void)aInstance;
	*aThreshold = sConfig.cca_threshold_dbm;
	return OT_ERROR_NONE;
}

otError otPlatRadioSetCcaEnergyDetectThreshold(otInstance *aInstance, int8_t aThreshold)
{
	(void)aInstance;
	sConfig.cca_threshold_dbm = aThreshold;
	sendConfig();
	return OT_ERROR_NONE;
}

bool otPlatRadioIsEnabled(otInstance *aInstance)
{
	(void)aInstance;
	return sState != OT_RADIO_STATE_DISABLED;
}

otError otPlatRadioEnable(otInstance *aInstance)
{
	(void)aInstance;
	if (sState == OT_RADIO_STATE_DISABLED)
		sState = OT_RADIO_STATE_SLEEP;
	return OT_ERROR_NONE;
}

otError otPlatRadioDisable(otInstance *aInstance)
{
	(void)aInstance;
	sState         = OT_RADIO_STATE_DISABLED;
	sConfig.rx_on  = 0;
	sendConfig();
	return OT_ERROR_NONE;
}

otError otPlatRadioSleep(otInstance *aInstance)
{
	(void)aInstance;
	if (sState != OT_RADIO_STATE_SLEEP && sState != OT_RADIO_STATE_RECEIVE)
		return OT_ERROR_INVALID_STATE;
	sState        = OT_RADIO_STATE_SLEEP;
	sConfig.rx_on = 0;
	sendConfig();
	return OT_ERROR_NONE;
}

otError otPlatRadioReceive(otInstance *aInstance, uint8_t aChannel)
{
	(void)aInstance;
	if (sState == OT_RADIO_STATE_DISABLED)
		return OT_ERROR_INVALID_STATE;
	sState          = OT_RADIO_STATE_RECEIVE;
	sConfig.channel = aChannel;
	sConfig.rx_on   = 1;
	sendConfig();
	return OT_ERROR_NONE;
}

otRadioFrame *otPlatRadioGetTransmitBuffer(otInstance *aInstance)
{
	(void)aInstance;
	return &sTxFrame;
}

otError otPlatRadioTransmit(otInstance *aInstance, otRadioFrame *aFrame)
{
	struct aic15d4_tx tx;

	if (sState != OT_RADIO_STATE_RECEIVE)
		return OT_ERROR_INVALID_STATE;
	if (aFrame->mLength > AIC15D4_PSDU_MAX)
		return OT_ERROR_INVALID_ARGS;

	tx.channel = aFrame->mChannel;
	tx.flags   = (aFrame->mInfo.mTxInfo.mCsmaCaEnabled ? AIC15D4_TX_CCA : 0) |
	           ((aFrame->mPsdu[0] & FCF_ACK_REQUEST) ? AIC15D4_TX_WAIT_ACK : 0);
	tx.len = (uint8_t)aFrame->mLength;
	memcpy(tx.psdu, aFrame->mPsdu, aFrame->mLength);

	sState     = OT_RADIO_STATE_TRANSMIT;
	sTxPending = true;
	otPlatRadioTxStarted(aInstance, aFrame);
	writeRecord(AIC15D4_TX, &tx, (uint16_t)(offsetof(struct aic15d4_tx, psdu) + tx.len));
	return OT_ERROR_NONE;
}

otError otPlatRadioEnergyScan(otInstance *aInstance, uint8_t aScanChannel, uint16_t aScanDuration)
{
	struct aic15d4_energy_scan scan = {.channel = aScanChannel, .duration_ms = aScanDuration};

	(void)aInstance;
	if (sScanning)
		return OT_ERROR_BUSY;
	writeRecord(AIC15D4_ENERGY_SCAN, &scan, sizeof(scan));
	sScanning = true;
	return OT_ERROR_NONE;
}

void otPlatRadioEnableSrcMatch(otInstance *aInstance, bool aEnable)
{
	(void)aInstance;
	sConfig.src_match = aEnable;
	sendConfig();
}

otError otPlatRadioAddSrcMatchShortEntry(otInstance *aInstance, otShortAddress aShortAddress)
{
	(void)aInstance;
	if (sSrcMatch.n_short == AIC15D4_SRC_SHORT_MAX)
		return OT_ERROR_NO_BUFS;
	sSrcMatch.short_addr[sSrcMatch.n_short++] = aShortAddress;
	sendSrcMatch();
	return OT_ERROR_NONE;
}

otError otPlatRadioClearSrcMatchShortEntry(otInstance *aInstance, otShortAddress aShortAddress)
{
	(void)aInstance;
	for (uint8_t i = 0; i < sSrcMatch.n_short; i++) {
		if (sSrcMatch.short_addr[i] == aShortAddress) {
			sSrcMatch.short_addr[i] = sSrcMatch.short_addr[--sSrcMatch.n_short];
			sendSrcMatch();
			return OT_ERROR_NONE;
		}
	}
	return OT_ERROR_NO_ADDRESS;
}

void otPlatRadioClearSrcMatchShortEntries(otInstance *aInstance)
{
	(void)aInstance;
	sSrcMatch.n_short = 0;
	sendSrcMatch();
}

/* Least significant byte first, like the extended address. */
otError otPlatRadioAddSrcMatchExtEntry(otInstance *aInstance, const otExtAddress *aExtAddress)
{
	(void)aInstance;
	if (sSrcMatch.n_ext == AIC15D4_SRC_EXT_MAX)
		return OT_ERROR_NO_BUFS;
	memcpy(sSrcMatch.ext_addr[sSrcMatch.n_ext++], aExtAddress->m8, 8);
	sendSrcMatch();
	return OT_ERROR_NONE;
}

otError otPlatRadioClearSrcMatchExtEntry(otInstance *aInstance, const otExtAddress *aExtAddress)
{
	(void)aInstance;
	for (uint8_t i = 0; i < sSrcMatch.n_ext; i++) {
		if (memcmp(sSrcMatch.ext_addr[i], aExtAddress->m8, 8) == 0) {
			memcpy(sSrcMatch.ext_addr[i], sSrcMatch.ext_addr[--sSrcMatch.n_ext], 8);
			sendSrcMatch();
			return OT_ERROR_NONE;
		}
	}
	return OT_ERROR_NO_ADDRESS;
}

void otPlatRadioClearSrcMatchExtEntries(otInstance *aInstance)
{
	(void)aInstance;
	sSrcMatch.n_ext = 0;
	sendSrcMatch();
}
