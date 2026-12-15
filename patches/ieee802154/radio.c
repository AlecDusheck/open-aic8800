// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* The 802.15.4 radio: runs from the firmware's main loop and talks to the host through aic15d4_mb
 * (aic15d4_mailbox.h). `rdwr_drvibit 1 N` (entry.S) controls it:
 *   N = 0: reply "RAD1" and the mailbox address.
 *   N = 1: start running from the main loop (the main loop's call to msg_drain becomes a call to
 *          radio_idle). Rewriting that call here is safe: the main loop is not running while a command is.
 *          Refused until set_rx has started reception, which retuning relies on.
 *   N = 2: stop running from the main loop and switch the capture off.
 *
 * The capture ring can only be read while no capture runs, so the radio captures in segments: let the
 * capture run for SEG_CYCLES, stop it (the hardware keeps writing for CAP_STOP_CYCLES), copy two samples
 * per chip on a fixed 40-cycle grid, restart at once, then demodulate the copy while the next segment
 * captures. Signal is lost only while copying. The main loop must come back within the ring's length
 * (205 us) or the segment is lost.
 *
 * The radio tunes the synthesizer itself, IF_MHZ from the channel. Transmitting, it stops the capture and
 * frequency-modulates the test tone: O-QPSK with half-sine chips is MSK, so each chip interval is a tone
 * 500 kHz above or below the channel centre, by the chip interval's frequency bit.
 *
 * Signal levels come from the receiver's energy measurement (RF_ENERGY): read once per segment, the
 * highest reading across a frame is its RSSI. */
#include "radio.h"
#include "tables.h"

#define SEG_CYCLES 5600u
#define BCAST 0xffffu
#define CYCLES_PER_US 160u
#define CHIP_CYCLES 80u
#define TURNAROUND_US 192u /* aTurnaroundTime: 12 symbols */
#define ACK_WAIT_US 864u /* macAckWaitDuration: 54 symbols, from the end of a frame to the end of its ACK */
#define ACK_LEN 5u
#define BYTE_GRID 64u /* grid samples a byte takes: 2 symbols of 32 chips */
#define FCF_ACK 0x0002u
#define FCF_PENDING 0x0010u
/* How long before a frame's start the transmitter comes on: twice the ramp (rf_tx_ramp, four 2 us
 * waits), so no carrier goes out long before the frame. */
#define TX_LEAD_US 16u

void msg_drain(void); /* symbols.ld */
void rf_tune(uint32_t unused, const struct rf_chan *chan, uint32_t a, uint32_t b);
void rf_tx_ramp(void);
extern uint16_t main_loop_call[2];
void radio_idle(void);

#define RX_SENSITIVITY_DBM (-85) /* not measured: the least 802.15.4 allows at 2.4 GHz */

struct aic15d4_mailbox aic15d4_mb = {
	.st = {
		.magic = AIC15D4_MAILBOX_MAGIC,
		.lacks = AIC15D4_LACKS_ENH_ACK,
		.rx_sensitivity_dbm = RX_SENSITIVITY_DBM,
	},
};
#define mb aic15d4_mb

static uint32_t buf[CAP_WORDS / STRIDE + 1] __attribute__((section(".noinit")));
static struct aic15d4_config cfg;
static struct aic15d4_src_match srcm;

#define RSSI_UNKNOWN AIC15D4_RSSI_UNKNOWN
#define ENERGY_SLOTS 128 /* segments remembered: more than the longest frame spans */

static int32_t irq_off(void)
{
	int32_t m;
	__asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(m)::"memory");
	return m;
}

static void irq_restore(int32_t m)
{
	__asm__ volatile("msr primask, %0" ::"r"(m) : "memory");
}

/* The energy at the antenna in dBm, or RSSI_UNKNOWN before the receiver has measured. */
static int8_t energy(void)
{
	int8_t e = (int8_t)(RF_ENERGY & 0xff);
	return e ? e : RSSI_UNKNOWN;
}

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

/* The energy read with each segment, by the grid index of its first sample. */
static struct seg_energy {
	uint32_t g;
	int8_t dbm;
} seg_energy[ENERGY_SLOTS];
static uint32_t energy_head;

/* The highest energy read for the segments from grid index g0 to g1. */
static int8_t energy_over(uint32_t g0, uint32_t g1)
{
	int8_t best = RSSI_UNKNOWN;
	for (uint32_t i = 1; i <= ENERGY_SLOTS && i <= energy_head; i++) {
		const struct seg_energy *e = &seg_energy[(energy_head - i) % ENERGY_SLOTS];
		if ((int32_t)(e->g - g1) > 0)
			continue;
		if ((int32_t)(e->g - g0) < -(int32_t)(SEG_CYCLES / STRIDE))
			break;
		if (e->dbm != RSSI_UNKNOWN && (best == RSSI_UNKNOWN || e->dbm > best))
			best = e->dbm;
	}
	return best;
}

/* An energy scan in progress: the highest reading until `left` milliseconds have passed. */
static struct {
	int on;
	uint32_t left, t;
	int8_t max;
} scan;

/* An ACK owed for a received frame, sent once the segment is decoded. */
static struct {
	int due;
	uint32_t at; /* cycle to start it */
	uint8_t frame[ACK_LEN];
} ack_out;

/* The transmit waiting for its ACK. */
static struct {
	int waiting, got;
	uint32_t seq;
	uint32_t until; /* the ACK must have ended by this grid index */
} ack_in;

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

static void cap_start(void)
{
	cap.t = now();
	CAP_CTRL = 0x301;
}

/* Stop the capture and drop what it holds. */
static void cap_drop(void)
{
	stop();
	CAP_CTRL = 0;
}

static void radio_on(void)
{
	cap.mode = CAP_MODE;
	CAP_CLK = 0x10000002;
	CAP_MODE = (cap.mode & ~0xffu) | (cap.mode & 0x70u);
	CAP_NODE = 0x44f10010;
	rx_reset();
	grid_to(now());
	cap_start();
	cap.on = 1;
}

static void radio_off(void)
{
	cap_drop();
	CAP_CLK = 0;
	CAP_NODE = 0x00010199;
	CAP_MODE = cap.mode;
	cap.on = 0;
}

static uint32_t grid_of(uint32_t t)
{
	return grid_g + (t - grid_t) / STRIDE;
}

static uint32_t cycle_of(uint32_t g)
{
	return grid_t + (uint32_t)((int32_t)(g - grid_g) * (int32_t)STRIDE);
}

/* The tone on at `word`, then the transmit path ramped on. */
static void tone_on(int32_t word)
{
	int32_t m = irq_off();
	TONE = (TONE & ~(TONE_FREQ_MASK | TONE_AMP_MASK)) | TONE_FREQ(word) | TONE_AMP_DEFAULT;
	RF_ANA = (RF_ANA & ~(RF_ANA_GAIN_MASK | RF_ANA_TX)) | RF_ANA_TX | RF_ANA_GAIN_DEFAULT;
	RF_TX_EN |= RF_TX_EN_BIT;
	CAP_MODE |= CAP_MODE_TONE;
	TONE |= TONE_ON;
	TONE_OUT |= TONE_OUT_BIT;
	rf_tx_ramp();
	irq_restore(m);
}

/* The tone off and the receive path back, as the RF-test tone command turns it off. */
static void tone_off(void)
{
	int32_t m = irq_off();
	TONE &= ~TONE_ON;
	RF_ANA &= ~RF_ANA_ENABLES;
	CAP_MODE &= ~CAP_MODE_TONE;
	RF_ANA = (RF_ANA & ~(RF_ANA_GAIN_MASK | RF_ANA_TX)) | 0x80u;
	irq_restore(m);
}

/* Tune for Thread channel ch (11..26). Reception restarts after. */
static void tune(uint32_t ch)
{
	uint16_t f = (uint16_t)(2405 + 5 * (ch - 11) - IF_MHZ);
	struct rf_chan c = { .center1 = f, .prim20 = f };
	if (cap.on)
		cap_drop();
	rf_tune(0, &c, 0, 0);
	if (cap.on) {
		rx_reset();
		grid_to(now());
		cap_start();
	}
}

/* Frequency bits of symbol s of the PPDU f (n bytes): interval k between chips k and k + 1 has bit
 * c[k] ^ c[k + 1] ^ !(k & 1); 1 turns the phase forward, which the capture shows as a positive frequency
 * (as the tone's frequency word does). */
static uint32_t symbol_fbits(const uint8_t *f, uint32_t n, uint32_t s)
{
	uint32_t c = CHIPS[(f[s >> 1] >> (4 * (s & 1))) & 15], s1 = s + 1;
	uint32_t nx = s1 < 2 * n ? CHIPS[(f[s1 >> 1] >> (4 * (s1 & 1))) & 15] : 0;
	return c ^ (c >> 1 | (nx & 1) << 31) ^ 0x55555555u;
}

uint32_t modulate_chips(const uint32_t *fbits, uint32_t chips, uint32_t keep, uint32_t due);

/* Send n bytes, as their frequency bits fbits, from cycle `at` on, with interrupts off; returns the cycle its last chip
 * ends. */
static uint32_t modulate(uint32_t n, const uint32_t *fbits, uint32_t at)
{
	uint32_t keep = TONE & ~TONE_FREQ_MASK;
	while ((int32_t)(now() - at) < 0)
		;
	int32_t m = irq_off();
	uint32_t start = now();
	uint32_t late = modulate_chips(fbits, 64 * n, keep, SYST_CVR);
	irq_restore(m);
	now();
	mb.counters.tx_late += late >= CHIP_CYCLES;
	return start + 64 * n * CHIP_CYCLES;
}

/* Transmit psdu (len bytes, the last two the FCS this computes) from cycle `at` on, or as soon as the
 * transmitter is up. Reception stops meanwhile. Returns the cycle the frame ends. */
static uint32_t transmit(const uint8_t *psdu, uint32_t len, uint32_t at)
{
	static uint32_t fbits[2 * (6 + AIC15D4_PSDU_MAX)];
	uint8_t f[6 + AIC15D4_PSDU_MAX] = { 0, 0, 0, 0, 0xa7, (uint8_t)len };
	for (uint32_t i = 0; i + 2 < len; i++)
		f[6 + i] = psdu[i];
	uint16_t fcs = crc16(f + 6, len - 2);
	f[4 + len] = (uint8_t)fcs;
	f[5 + len] = (uint8_t)(fcs >> 8);
	for (uint32_t s = 0; s < 2 * (6 + len); s++)
		fbits[s] = symbol_fbits(f, 6 + len, s);
	if (cap.on)
		cap_drop();
	while ((int32_t)(now() - (at - TX_LEAD_US * CYCLES_PER_US)) < 0)
		;
	tone_on(IF_WORD);
	uint32_t end = modulate(6 + len, fbits, (int32_t)(now() - at) < 0 ? at : now());
	tone_off();
	mb.counters.transmits++;
	if (cap.on) {
		rx_reset();
		grid_to(now());
		cap_start();
	}
	return end;
}

/* Once the running capture has run SEG_CYCLES: stop it, copy its samples, restart, decode; then send
 * an ACK the decoded frames owe. */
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
	cap_start();
	if (!whole) {
		mb.counters.overruns++;
		return;
	}
	mb.counters.segments++;
	seg_energy[energy_head % ENERGY_SLOTS] = (struct seg_energy){ g, energy() };
	energy_head++;
	demod(buf, n, g, cap.t);
	if (ack_out.due) {
		ack_out.due = 0;
		transmit(ack_out.frame, ACK_LEN, ack_out.at);
	}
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

/* Whether the frame is for us (802.15.4-2015 6.7.2), whether it wants an ACK (2 for an Enh-ACK, which
 * frames of version 2015 want) and whether that ACK has frame pending set. Beacons pass whatever their
 * PAN, for scans. */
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
	*ack = (fcf & 0x20) && !bcast ? 1 + (ver == 2) : 0;
	/* A data request (command 0x04; the command identifier is never encrypted) gets frame pending. */
	if (type == 3 && f[i] == 0x04)
		*pending = !cfg.src_match || src_listed(src, smode);
	return 1;
}

/* The transmit waiting for an ACK takes this one if it matches. */
static int take_ack(const uint8_t *f, uint32_t len, uint32_t g_end, uint32_t errs)
{
	if (!ack_in.waiting || len != ACK_LEN || (rd16(f) & 7) != FCF_ACK || f[2] != ack_in.seq ||
	    (int32_t)(g_end - ack_in.until) > 0)
		return 0;
	struct aic15d4_tx_done *d = &mb.tx_done;
	d->ack_rssi_dbm = energy_over(g_end - (6 + ACK_LEN) * BYTE_GRID, g_end);
	d->ack_lqi = errs >= 255 ? 0 : (uint8_t)(255 - errs);
	d->ack_len = (uint8_t)len;
	for (uint32_t i = 0; i < len; i++)
		d->ack[i] = f[i];
	ack_in.got = 1;
	return 1;
}

void radio_frame(const uint8_t *psdu, uint32_t len, int fcs_ok, uint32_t g, uint32_t g_end, uint32_t errs)
{
	if (!fcs_ok) {
		mb.counters.fcs_errors++;
		return;
	}
	mb.counters.frames++;
	if (take_ack(psdu, len, g_end, errs))
		return;
	int ack = 0, pending = 0;
	if (!cfg.promiscuous && !accept(psdu, len, &ack, &pending)) {
		mb.counters.filtered++;
		return;
	}
	uint8_t flags = 0;
	if (ack == 1) {
		ack_out.due = 1;
		ack_out.at = cycle_of(g_end) + TURNAROUND_US * CYCLES_PER_US;
		ack_out.frame[0] = (uint8_t)(FCF_ACK | (pending ? FCF_PENDING : 0));
		ack_out.frame[1] = 0;
		ack_out.frame[2] = psdu[2];
		flags = AIC15D4_RX_ACKED | (pending ? AIC15D4_RX_ACKED_PENDING : 0);
	} else if (ack == 2) {
		mb.counters.acks_owed++;
	}
	if (mb.st.rx_head - mb.rx_tail >= AIC15D4_RX_SLOTS) {
		mb.counters.rx_dropped++;
		return;
	}
	struct aic15d4_rx *r = &mb.rx[mb.st.rx_head % AIC15D4_RX_SLOTS];
	uint32_t hi = grid_hi - (g > grid_g); /* g from before the last wrap */
	r->timestamp_us = ((uint64_t)hi << 32 | g) >> 2;
	r->channel = cfg.channel;
	r->rssi_dbm = energy_over(g, g_end);
	r->lqi = errs >= 255 ? 0 : (uint8_t)(255 - errs);
	r->flags = flags;
	r->len = (uint8_t)len;
	for (uint32_t i = 0; i < len; i++)
		r->psdu[i] = psdu[i];
	__asm__ volatile("dmb" ::: "memory");
	mb.st.rx_head++;
}

/* The host's transmit: send it, then wait for its ACK if it asks. Receives meanwhile, so the ACK can be
 * heard, with the capture switched on for the wait if reception is off. */
static void tx_request(void)
{
	const struct aic15d4_tx *t = &mb.tx;
	struct aic15d4_tx_done *d = &mb.tx_done;
	d->ack_len = 0;
	if (t->len < 3 || t->len > AIC15D4_PSDU_MAX) {
		d->status = AIC15D4_TX_ABORTED;
		return;
	}
	if (t->channel != cfg.channel) {
		cfg.channel = t->channel;
		tune(cfg.channel);
	}
	if (t->flags & AIC15D4_TX_CCA) {
		int8_t e = energy();
		if (e != RSSI_UNKNOWN && e > cfg.cca_threshold_dbm) {
			d->status = AIC15D4_TX_CHANNEL_BUSY;
			return;
		}
	}
	uint32_t end = transmit(t->psdu, t->len, now());
	if (!(t->flags & AIC15D4_TX_WAIT_ACK)) {
		d->status = AIC15D4_TX_OK;
		return;
	}
	int was_on = cap.on;
	if (!was_on)
		radio_on();
	ack_in.seq = t->psdu[2];
	ack_in.until = grid_of(end) + ACK_WAIT_US * CYCLES_PER_US / STRIDE;
	ack_in.got = 0;
	ack_in.waiting = 1;
	uint32_t give_up = end + ACK_WAIT_US * CYCLES_PER_US + SEG_CYCLES + DECODE_BUDGET;
	while (!ack_in.got && (int32_t)(now() - give_up) < 0)
		segment();
	ack_in.waiting = 0;
	if (!was_on)
		radio_off();
	d->status = ack_in.got ? AIC15D4_TX_OK : AIC15D4_TX_NO_ACK;
}

/* Requests from the host: each is applied once, when its sequence number moves. */
static void requests(void)
{
	if (mb.config_seq != mb.st.config_ack) {
		uint32_t was = cfg.channel;
		cfg = mb.config;
		if (cfg.channel != was)
			tune(cfg.channel);
		if (cfg.rx_on && !cap.on)
			radio_on();
		else if (!cfg.rx_on && cap.on)
			radio_off();
		mb.st.config_ack = mb.config_seq;
	}
	if (mb.src_match_seq != mb.st.src_match_ack) {
		srcm = mb.src_match;
		mb.st.src_match_ack = mb.src_match_seq;
	}
	if (mb.tx_seq != mb.st.tx_done_seq) {
		tx_request();
		mb.st.tx_done_seq = mb.tx_seq;
	}
	if (mb.scan_seq != mb.st.scan_done_seq && !scan.on) {
		tune(mb.scan.channel);
		if (cap.on)
			cap_drop(); /* no frames from the scanned channel */
		scan.on = 1;
		scan.left = mb.scan.duration_ms;
		scan.t = now();
		scan.max = RSSI_UNKNOWN;
	}
}

/* One reading of the energy scan; the result once its time is up, then back to the configured channel,
 * where reception resumes. */
static void scan_step(void)
{
	int8_t e = energy();
	if (e != RSSI_UNKNOWN && (scan.max == RSSI_UNKNOWN || e > scan.max))
		scan.max = e;
	while (scan.left && now() - scan.t >= 1000 * CYCLES_PER_US) {
		scan.t += 1000 * CYCLES_PER_US;
		scan.left--;
	}
	if (scan.left)
		return;
	scan.on = 0;
	tune(cfg.channel);
	mb.scan_done.max_rssi_dbm = scan.max;
	mb.st.scan_done_seq = mb.scan_seq;
}

void radio_idle(void)
{
	msg_drain();
	requests();
	if (scan.on)
		scan_step();
	if (cap.on && !scan.on)
		segment();
	else
		grid_to(now());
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
	if (n == 1 && !cap.hooked && !RFTEST_RECEIVING) {
		ok = 0;
	} else if (n == 1 && !cap.hooked) {
		SYST_RVR = 0xffffff;
		SYST_CVR = 0;
		SYST_CSR = 5;
		systick_last = SYST_CVR;
		grid_t = now();
		ok = (uint32_t)retarget(msg_drain, radio_idle);
		cap.hooked = (int)ok;
	} else if (n == 2 && cap.hooked) {
		ok = (uint32_t)retarget(radio_idle, msg_drain);
		cap.hooked = !ok;
		if (ok && cap.on)
			radio_off();
		if (ok)
			SYST_CSR = 0;
	}
	put32(reply, 0x31444152); /* "RAD1" */
	put32(reply + 4, (uint32_t)&mb);
	put32(reply + 8, (uint32_t)cap.hooked);
	put32(reply + 12, ok);
}
