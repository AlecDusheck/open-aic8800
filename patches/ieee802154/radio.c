// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* The 802.15.4 radio: runs from the firmware's main loop and talks to the host through aic15d4_mb
 * (aic15d4_mailbox.h). `rdwr_drvibit 1 N` (entry.S) controls it:
 *   N = 0: reply "RAD1" and the mailbox address.
 *   N = 1: start running from the main loop (the main loop's call to msg_drain becomes a call to
 *          radio_idle). Rewriting that call here is safe: the main loop is not running while a command is.
 *   N = 2: stop running from the main loop and switch the capture off.
 *
 * The capture ring can only be read while no capture runs, so the radio captures in segments: let the
 * capture run for SEG_CYCLES, stop it (the hardware keeps writing for CAP_STOP_CYCLES), copy two samples
 * per chip on a fixed 40-cycle grid, restart at once, then demodulate the copy while the next segment
 * captures. Signal is lost only while copying. The main loop must come back within the ring's length
 * (205 us) or the segment is lost. */
#include "radio.h"

#define SEG_CYCLES 5600u
#define BCAST 0xffffu

void msg_drain(void); /* symbols.ld */
extern uint16_t main_loop_call[2];
void radio_idle(void);

struct aic15d4_mailbox aic15d4_mb = {
	.magic = AIC15D4_MAILBOX_MAGIC,
	.lacks = AIC15D4_LACKS_TX | AIC15D4_LACKS_TUNE | AIC15D4_LACKS_RSSI,
};
#define mb aic15d4_mb

static uint32_t buf[CAP_WORDS / STRIDE + 1] __attribute__((section(".noinit")));
static struct aic15d4_config cfg;
static struct aic15d4_src_match srcm;

static uint32_t systick_last, systick_acc;
uint32_t now(void)
{
	uint32_t v = SYST_CVR;
	systick_acc += (systick_last - v) & 0xffffffu;
	systick_last = v;
	return systick_acc;
}

/* Grid index grid_g sits at cycle grid_t; grid_hi counts wraps of grid_g, for timestamps. */
static uint32_t grid_t, grid_g, grid_hi;

static void grid_to(uint32_t t)
{
	uint32_t k = (t - grid_t) / STRIDE, g = grid_g + k;
	if (g < grid_g)
		grid_hi++;
	grid_g = g;
	grid_t += k * STRIDE;
}

static struct {
	int on, hooked;
	uint32_t t; /* cycle the running capture started */
	uint32_t mode; /* CAP_MODE before the radio took the capture block */
} cap;

static void stop(void)
{
	CAP_CTRL = 0x309;
	while (CAP_STATUS & 0x80000000u)
		;
}

/* Copy every STRIDE-th ring word from index i0 up to end. */
static uint32_t copy(uint32_t i0, uint32_t end)
{
	const uint32_t *p = (const uint32_t *)CAP_RING + i0, *e = (const uint32_t *)CAP_RING + end;
	uint32_t *o = buf;
	__asm__ volatile("" ::: "memory"); /* the ring is readable only from here on */
	for (; p + 7 * STRIDE < e; p += 8 * STRIDE, o += 8) {
		o[0] = p[0];
		o[1] = p[STRIDE];
		o[2] = p[2 * STRIDE];
		o[3] = p[3 * STRIDE];
		o[4] = p[4 * STRIDE];
		o[5] = p[5 * STRIDE];
		o[6] = p[6 * STRIDE];
		o[7] = p[7 * STRIDE];
	}
	for (; p < e; p += STRIDE)
		*o++ = *p;
	return (uint32_t)(o - buf);
}

static void radio_on(void)
{
	SYST_RVR = 0xffffff;
	SYST_CVR = 0;
	SYST_CSR = 5;
	systick_last = SYST_CVR;
	cap.mode = CAP_MODE;
	CAP_CLK = 0x10000002;
	CAP_MODE = (cap.mode & ~0xffu) | (cap.mode & 0x70u);
	CAP_NODE = 0x44f10010;
	rx_reset();
	grid_t = now();
	cap.t = grid_t;
	CAP_CTRL = 0x301;
	cap.on = 1;
}

static void radio_off(void)
{
	stop();
	CAP_CTRL = 0;
	CAP_CLK = 0;
	CAP_NODE = 0x00010199;
	CAP_MODE = cap.mode;
	SYST_CSR = 0;
	cap.on = 0;
}

/* Once the running capture has run SEG_CYCLES: stop it, copy its samples, restart, decode. */
static void segment(void)
{
	uint32_t t0 = cap.t, ran = now() - t0;
	if (ran < SEG_CYCLES)
		return;
	int whole = ran < CAP_WORDS - CAP_STOP_CYCLES - 256;
	stop();
	uint32_t end = CAP_STATUS & 0xffffu;
	CAP_CTRL = 0;
	grid_to(t0);
	uint32_t off = t0 - grid_t, i0 = (STRIDE - off) % STRIDE, g = grid_g + (off != 0);
	uint32_t n = whole ? copy(i0, end) : 0;
	cap.t = now();
	CAP_CTRL = 0x301;
	if (!whole) {
		mb.counters.overruns++;
		return;
	}
	mb.counters.segments++;
	demod(buf, n, g, cap.t);
}

static uint32_t rd16(const uint8_t *p)
{
	return p[0] | (uint32_t)p[1] << 8;
}

static int ext_eq(const uint8_t *a, const uint8_t *b)
{
	for (int i = 0; i < 8; i++)
		if (a[i] != b[i])
			return 0;
	return 1;
}

/* Whether srcm holds the source address at p (mode 2 short, 3 extended). */
static int src_listed(const uint8_t *p, uint32_t mode)
{
	if (mode == 2) {
		for (uint32_t i = 0; i < srcm.n_short && i < AIC15D4_SRC_SHORT_MAX; i++)
			if (srcm.short_addr[i] == rd16(p))
				return 1;
	} else if (mode == 3) {
		for (uint32_t i = 0; i < srcm.n_ext && i < AIC15D4_SRC_EXT_MAX; i++)
			if (ext_eq(srcm.ext_addr[i], p))
				return 1;
	}
	return 0;
}

static const uint8_t ADDR_LEN[4] = { 0, 0, 2, 8 };

/* Whether the frame is for us (802.15.4-2015 6.7.2), and whether it wants an ACK and with frame pending
 * set. Beacons pass whatever their PAN, for scans. */
static int accept(const uint8_t *f, uint32_t len, int *ack, int *pending)
{
	*ack = *pending = 0;
	uint32_t fcf = rd16(f), type = fcf & 7, comp = fcf >> 6 & 1, dmode = fcf >> 10 & 3;
	uint32_t ver = fcf >> 12 & 3, smode = fcf >> 14 & 3;
	if (type == 0)
		return 1;
	if (type != 1 && type != 3)
		return 0;
	int dpan = ver < 2 ? dmode != 0 : (dmode && !comp) || (!dmode && !smode && comp);
	uint32_t i = 3;
	if (dpan) {
		uint32_t pan = rd16(f + i);
		if (pan != cfg.pan_id && pan != BCAST)
			return 0;
		i += 2;
	}
	int bcast = 0;
	if (dmode == 2) {
		uint32_t a = rd16(f + i);
		if (a == BCAST)
			bcast = 1;
		else if (a != cfg.short_addr)
			return 0;
	} else if (dmode == 3) {
		if (!ext_eq(f + i, cfg.ext_addr))
			return 0;
	} else {
		return 0; /* to the PAN coordinator, which this radio is not */
	}
	i += ADDR_LEN[dmode];
	int span = ver < 2 ? smode && !comp : smode && !comp && !(dmode == 3 && smode == 3);
	i += span ? 2 : 0;
	const uint8_t *src = f + i;
	i += ADDR_LEN[smode];
	if (fcf & 0x08) { /* auxiliary security header: control, frame counter, key identifier */
		uint32_t sc = f[i], keymode = sc >> 3 & 3;
		static const uint8_t KEYID[4] = { 0, 1, 5, 9 };
		i += 1 + (ver == 2 && (sc & 0x20) ? 0 : 4) + KEYID[keymode];
	}
	if (i >= len)
		return 0;
	*ack = (fcf & 0x20) && !bcast;
	/* A data request (command 0x04; the command identifier is never encrypted) gets frame pending. */
	if (type == 3 && f[i] == 0x04)
		*pending = !cfg.src_match || src_listed(src, smode);
	return 1;
}

void radio_frame(const uint8_t *psdu, uint32_t len, int fcs_ok, uint32_t g, uint32_t errs)
{
	if (!fcs_ok) {
		mb.counters.fcs_errors++;
		return;
	}
	mb.counters.frames++;
	int ack = 0, pending = 0;
	if (!cfg.promiscuous && !accept(psdu, len, &ack, &pending)) {
		mb.counters.filtered++;
		return;
	}
	if (ack)
		mb.counters.acks_owed++;
	if (mb.rx_head - mb.rx_tail >= AIC15D4_RX_SLOTS) {
		mb.counters.rx_dropped++;
		return;
	}
	struct aic15d4_rx *r = &mb.rx[mb.rx_head % AIC15D4_RX_SLOTS];
	uint32_t hi = grid_hi - (g > grid_g); /* g from before the last wrap */
	r->timestamp_us = ((uint64_t)hi << 32 | g) >> 2;
	r->channel = cfg.channel;
	r->rssi_dbm = 127;
	r->lqi = errs >= 255 ? 0 : (uint8_t)(255 - errs);
	r->flags = 0;
	r->len = (uint8_t)len;
	for (uint32_t i = 0; i < len; i++)
		r->psdu[i] = psdu[i];
	__asm__ volatile("dmb" ::: "memory");
	mb.rx_head++;
}

/* Requests from the host: each is applied once, when its sequence number moves. */
static void requests(void)
{
	if (mb.config_seq != mb.config_ack) {
		cfg = mb.config;
		if (cfg.rx_on && !cap.on)
			radio_on();
		else if (!cfg.rx_on && cap.on)
			radio_off();
		mb.config_ack = mb.config_seq;
	}
	if (mb.src_match_seq != mb.src_match_ack) {
		srcm = mb.src_match;
		mb.src_match_ack = mb.src_match_seq;
	}
	if (mb.tx_seq != mb.tx_done_seq) {
		mb.tx_done.status = AIC15D4_TX_ABORTED; /* AIC15D4_LACKS_TX */
		mb.tx_done.ack_len = 0;
		mb.tx_done_seq = mb.tx_seq;
	}
	if (mb.scan_seq != mb.scan_done_seq) {
		mb.scan_done.max_rssi_dbm = 127; /* AIC15D4_LACKS_RSSI */
		mb.scan_done_seq = mb.scan_seq;
	}
}

void radio_idle(void)
{
	msg_drain();
	requests();
	if (cap.on)
		segment();
}

/* Thumb-2 BL at `from` to `to`, as the two halfwords in memory order. */
static void encode_bl(uint16_t hw[2], uint32_t from, uint32_t to)
{
	int32_t off = (int32_t)(to - (from + 4));
	uint32_t s = (uint32_t)off >> 31 & 1, i1 = (uint32_t)off >> 23 & 1, i2 = (uint32_t)off >> 22 & 1;
	uint32_t j1 = !(i1 ^ s), j2 = !(i2 ^ s);
	hw[0] = (uint16_t)(0xf000 | s << 10 | ((uint32_t)off >> 12 & 0x3ff));
	hw[1] = (uint16_t)(0xd000 | j1 << 13 | j2 << 11 | ((uint32_t)off >> 1 & 0x7ff));
}

/* Point the main loop's call at `to` if it currently calls `from`. */
static int retarget(void (*from)(void), void (*to)(void))
{
	uint16_t want[2], next[2];
	encode_bl(want, (uint32_t)main_loop_call, (uint32_t)from & ~1u);
	encode_bl(next, (uint32_t)main_loop_call, (uint32_t)to & ~1u);
	if (main_loop_call[0] != want[0] || main_loop_call[1] != want[1])
		return 0;
	main_loop_call[0] = next[0];
	main_loop_call[1] = next[1];
	__asm__ volatile("dsb\n\tisb" ::: "memory");
	return 1;
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

/* Reply: "RAD1", the mailbox address, whether the radio runs from the main loop, and for N = 1 or 2
 * whether the main loop's call was where it was expected. */
void radio_cmd(const struct rftest_req *req, uint8_t *reply)
{
	uint32_t n = req->argc > 1 ? req->argv[1] : 0, ok = 1;
	if (n == 1 && !cap.hooked) {
		ok = (uint32_t)retarget(msg_drain, radio_idle);
		cap.hooked = (int)ok;
	} else if (n == 2 && cap.hooked) {
		ok = (uint32_t)retarget(radio_idle, msg_drain);
		cap.hooked = !ok;
		if (ok && cap.on)
			radio_off();
	}
	put32(reply, 0x31444152); /* "RAD1" */
	put32(reply + 4, (uint32_t)&mb);
	put32(reply + 8, (uint32_t)cap.hooked);
	put32(reply + 12, ok);
}
