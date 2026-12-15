// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* 802.15.4 (Thread) receiver for the RF-test firmware, run by `rdwr_drvibit 1 N`:
 *   N = 0: reply "THR1", then the addresses of cfg, stats and frames. stats.frames counts the frames
 *          written so far; frame i is frames[i % FRAMES].
 *   N = 1: receive for cfg.segments capture segments, then reply with stats.frames, stats.crc_ok,
 *          stats.preambles, stats.overruns.
 *
 * The capture ring can only be read while no capture runs, so the receiver captures in segments: let the
 * capture run, stop it (the hardware keeps writing for CAP_STOP_CYCLES), copy two samples per chip on a
 * fixed 40-cycle grid, restart at once, then demodulate the copy while the next segment captures. Signal is
 * lost only while copying; those samples become erasures, so the chip timing holds across segments.
 *
 * The radio tunes to a Wi-Fi channel a whole number of MHz from the Thread channel (2 MHz above it for
 * channels 12..24). Across one chip (80 cycles) such an offset turns the phase a whole number of half turns,
 * so a discriminator across one chip (each sample against the one two before it) sees the signal as if
 * centred, with its polarity inverted for an odd number of MHz. Its sign per chip is a frequency bit; each
 * symbol is the closest of the 16 patterns in tables.h. Of the two sample phases half a chip apart, a frame
 * is followed on the one nearer the chip edges. */
#include <arm_acle.h>

#include "firmware.h"
#include "tables.h"

#define STRIDE 40u
#define MAX_SAMPLES (CAP_WORDS / STRIDE + 1)
#define FRAMES 16
#define PRE_ERRORS 6u /* most frequency-bit errors accepted in a preamble symbol */
/* Decoding a segment stops this many cycles after its capture restarted, so the ring cannot wrap. */
#define DECODE_BUDGET 28000u

struct cfg {
	uint32_t seg_cycles; /* capture time per segment, before the stop */
	uint32_t segments; /* segments per command */
	uint32_t phase; /* sample grid offset, 0..39 */
};
struct stats {
	uint32_t segments, samples, overruns, preambles, sfds, frames, crc_ok, max_decode, late;
};
struct frame {
	uint32_t time; /* grid index (0.25 us units) where the preamble was found */
	uint8_t len, crc_ok, polarity, errors;
	uint8_t psdu[128];
};

struct cfg cfg = { 5600, 4000, 0 };
struct stats stats;
struct frame frames[FRAMES] __attribute__((section(".noinit")));
static uint32_t buf[MAX_SAMPLES] __attribute__((section(".noinit")));

static uint32_t pop(uint32_t x)
{
	x -= (x >> 1) & 0x55555555u;
	x = (x & 0x33333333u) + ((x >> 2) & 0x33333333u);
	x = (x + (x >> 4)) & 0x0f0f0f0fu;
	return (x * 0x01010101u) >> 24;
}

uint32_t scan(const uint32_t *b, uint32_t pairs, uint32_t s[4], uint32_t dc);

static uint16_t crc16(const uint8_t *p, uint32_t n)
{
	uint16_t c = 0;
	while (n--) {
		c ^= *p++;
		for (int b = 0; b < 8; b++)
			c = (c & 1) ? (c >> 1) ^ 0x8408 : c >> 1;
	}
	return c;
}

/* SysTick runs free from 0xffffff down; now() extends it to 32 bits (call at least every 100 ms). */
static uint32_t systick_last, systick_acc;
static uint32_t now(void)
{
	uint32_t v = SYST_CVR;
	systick_acc += (systick_last - v) & 0xffffffu;
	systick_last = v;
	return systick_acc;
}

/* Frequency bits of one grid phase (every second sample). Samples stay packed as the ring holds them:
 * signed halfwords I*16 (high) and Q*16 (low), DC removed. */
struct stream {
	uint32_t prev;
	uint32_t pvalid;
	uint32_t reg, valid; /* the last 32 bits, newest in bit 31, and which of them were received */
};
static struct stream st[2];

enum { SEARCH, PRE, SFD2, PHR, DATA };
static struct {
	uint32_t state, s, pol, cnt, nsym, half, nib, pos, errs, t;
} rx;
static uint32_t g_next; /* grid index of the next sample */
static const uint32_t *seg_b; /* the segment being decoded */
static uint32_t seg_n;
static uint32_t dc; /* the previous segment's mean, packed like a sample */

static void lose_frame(void)
{
	rx.state = SEARCH;
}

static void symbol(uint32_t sym, uint32_t errs)
{
	struct frame *f = &frames[stats.frames % FRAMES];
	rx.errs += errs;
	switch (rx.state) {
	case PRE:
		if (sym == 0 && rx.nsym < 12)
			rx.nsym++;
		else if (sym == 7 && rx.nsym >= 2)
			rx.state = SFD2;
		else
			lose_frame();
		break;
	case SFD2:
		if (sym == 0xa) {
			rx.state = PHR;
			rx.half = 0;
			stats.sfds++;
		} else {
			lose_frame();
		}
		break;
	case PHR:
		if (!rx.half) {
			rx.nib = sym;
			rx.half = 1;
			break;
		}
		f->len = (uint8_t)(((sym << 4) | rx.nib) & 0x7f);
		if (f->len < 5) {
			lose_frame();
			break;
		}
		rx.state = DATA;
		rx.half = 0;
		rx.pos = 0;
		rx.errs = 0;
		break;
	case DATA:
		if (!rx.half) {
			rx.nib = sym;
			rx.half = 1;
			break;
		}
		rx.half = 0;
		f->psdu[rx.pos++] = (uint8_t)((sym << 4) | rx.nib);
		if (rx.pos < f->len)
			break;
		{
			uint16_t c = crc16(f->psdu, f->len - 2u);
			f->crc_ok = f->psdu[f->len - 2] == (c & 0xff) && f->psdu[f->len - 1] == (c >> 8);
		}
		f->time = rx.t;
		f->polarity = (uint8_t)rx.pol;
		f->errors = (uint8_t)(rx.errs > 255 ? 255 : rx.errs);
		stats.frames++;
		stats.crc_ok += f->crc_ok;
		rx.state = SEARCH;
		break;
	}
}

/* Errors of a stream's window against symbol 0 or its inverse, whichever is nearer; 32 when fewer than 24
 * of its bits were received. */
static uint32_t dist(const struct stream *p)
{
	uint32_t m = p->valid & FBITS_MASK, n = pop(m), e = pop((p->reg ^ FBITS[0]) & m);
	if (n < 24)
		return 32;
	return e < n - e ? e : n - e;
}

/* 1 when the window is nearer the inverse of symbol 0 (symbols 8..15). */
static uint32_t polarity(const struct stream *p)
{
	uint32_t m = p->valid & FBITS_MASK;
	return 2 * pop((p->reg ^ FBITS[0]) & m) > pop(m);
}

/* The closest symbol to the stream's last 32 frequency bits. */
static void decide(const struct stream *p)
{
	uint32_t r = p->reg ^ (rx.pol ? ~0u : 0u), m = p->valid & FBITS_MASK;
	uint32_t best = 0, be = 33;
	for (uint32_t k = 0; k < 16; k++) {
		uint32_t e = pop((r ^ FBITS[k]) & m);
		if (e < be) {
			be = e;
			best = k;
		}
	}
	symbol(best, be);
}

/* Shift a bit into stream s. Searching, returns 1 when the window is near symbol 0 or its inverse. */
static int push(uint32_t s, uint32_t bit, uint32_t valid)
{
	struct stream *p = &st[s];
	p->reg = (p->reg >> 1) | (bit << 31);
	p->valid = (p->valid >> 1) | (valid << 31);
	if (rx.state == SEARCH)
		return dist(p) <= PRE_ERRORS;
	if (s == rx.s && ++rx.cnt == 32) {
		rx.cnt = 0;
		decide(p);
	}
	return 0;
}

/* Frequency bit of `cur` after `prev`: 1 when the phase turned positive (Ip*Q - Qp*I > 0). */
static inline uint32_t fbit(uint32_t prev, uint32_t cur)
{
	return (uint32_t)__smusdx((int32_t)prev, (int32_t)cur) >> 31;
}

static inline uint32_t sample(uint32_t w)
{
	return (uint32_t)__ssub16((int16x2_t)w, (int16x2_t)dc);
}

/* Summed |phase turn| of the phase holding *p, over up to 16 chips either side within the segment. */
static uint32_t turn(const uint32_t *p)
{
	uint32_t sum = 0;
	for (const uint32_t *q = p; q >= seg_b + 2 && q > p - 32; q -= 2) {
		int32_t v = __smusdx((int32_t)sample(q[-2]), (int32_t)sample(q[0]));
		sum += (uint32_t)(v < 0 ? -v : v) >> 8;
	}
	for (const uint32_t *q = p + 2; q < seg_b + seg_n && q < p + 32; q += 2) {
		int32_t v = __smusdx((int32_t)sample(q[-2]), (int32_t)sample(q[0]));
		sum += (uint32_t)(v < 0 ? -v : v) >> 8;
	}
	return sum;
}

static void found(uint32_t s, uint32_t pol, uint32_t g)
{
	rx.state = PRE;
	rx.s = s;
	rx.pol = pol;
	rx.cnt = 0;
	rx.nsym = 1;
	rx.errs = 0;
	rx.t = g;
	stats.preambles++;
	st[s ^ 1].valid = 0; /* the other phase sits out the frame and refills before searching again */
	st[s ^ 1].pvalid = 0;
}

/* Stream hs's window, ending at the sample before p, matched a preamble. Follow the phase nearer the chip
 * edges: it turns further per chip. The other phase's window ends one sample earlier or one later (at *p),
 * whichever matches better; it must look like a preamble too. */
__attribute__((noinline)) static void choose(uint32_t hs, const uint32_t *p, uint32_t g)
{
	uint32_t ho = hs ^ 1, d1 = dist(&st[ho]), d2 = 32;
	struct stream late = st[ho];
	int have_late = p < seg_b + seg_n && late.pvalid;
	if (have_late) {
		late.reg = (late.reg >> 1) | (fbit(late.prev, sample(*p)) << 31);
		late.valid = (late.valid >> 1) | 0x80000000u;
		d2 = dist(&late);
	}
	uint32_t dd = d1 <= d2 ? d1 : d2;
	int other = dd <= 2 * PRE_ERRORS && turn(have_late ? p : p - 2) > turn(p - 1);
	if (!other)
		found(hs, polarity(&st[hs]), g - 1);
	else if (d1 <= d2)
		found(ho, polarity(&st[ho]), g - 2);
	else {
		found(ho, polarity(&late), g);
		rx.cnt = 31; /* the next sample of ho completes the symbol */
	}
}

/* Mean of every 4th sample, packed like a sample. */
static uint32_t mean(const uint32_t *b, uint32_t n)
{
	int32_t si = 0, sq = 0, m = 0;
	for (uint32_t k = 0; k < n; k += 4, m++) {
		si += (int32_t)b[k] >> 16;
		sq += (int16_t)b[k];
	}
	return m ? ((uint32_t)(si / m) << 16) | ((uint32_t)(sq / m) & 0xffffu) : dc;
}

/* Demodulate n samples whose first sits at grid index g. The common cases run in two tight loops:
 * searching with both phases full of received bits, and following one phase through a frame. */
static void demod_run(const uint32_t *b, uint32_t n, uint32_t g)
{
	/* Samples lost between segments. Following a frame they become erasures so the chip count holds;
	 * searching, a window across the gap just fails to match. */
	uint32_t miss = g - g_next;
	if (rx.state != SEARCH && miss <= 64) {
		for (; g_next != g; g_next++) {
			push(g_next & 1, 0, 0);
			st[g_next & 1].pvalid = 0;
		}
	} else if (miss) {
		lose_frame();
		st[0].pvalid = st[1].pvalid = 0;
	}
	uint32_t k = 0;
	while (k < n) {
		uint32_t s = (g + k) & 1;
		struct stream *a = &st[s], *o = &st[s ^ 1];
		if (rx.state == SEARCH && a->pvalid && o->pvalid && (a->valid & o->valid) == ~0u) {
			/* scan.S stops where 12 bits of a window nearly match; the full window decides here. */
			uint32_t v[4] = { a->prev, a->reg, o->prev, o->reg };
			uint32_t got = k + 1 < n ? scan(b + k, (n - k) / 2, v, dc) : 0;
			a->prev = v[0], a->reg = v[1], o->prev = v[2], o->reg = v[3];
			if (!got) {
				k += (n - k) & ~1u;
			} else {
				k += got;
				uint32_t hs = got & 1 ? s : s ^ 1;
				if (dist(&st[hs]) <= PRE_ERRORS)
					choose(hs, b + k, g + k);
				goto next;
			}
		} else if (rx.state != SEARCH && s == rx.s && a->pvalid) {
			uint32_t prev = a->prev, reg = a->reg, valid = a->valid, cnt = rx.cnt;
			for (; k < n; k += 2) {
				uint32_t x = sample(b[k]);
				reg = (reg >> 1) | (fbit(prev, x) << 31);
				valid = (valid >> 1) | 0x80000000u;
				prev = x;
				if (++cnt == 32) {
					cnt = 0;
					a->reg = reg;
					a->valid = valid;
					decide(a);
					if (rx.state == SEARCH) {
						k += 2;
						break;
					}
				}
			}
			a->prev = prev;
			a->reg = reg;
			a->valid = valid;
			rx.cnt = cnt;
			goto next;
		}
		if (k < n) { /* one sample the loops above do not cover */
			uint32_t x = sample(b[k]);
			int hit = (a->pvalid || rx.state != SEARCH) && push(s, a->pvalid ? fbit(a->prev, x) : 0, a->pvalid);
			a->prev = x;
			a->pvalid = 1;
			k++;
			if (hit)
				choose(s, b + k, g + k);
		}
next:;
	}
	g_next = g + n;
}

/* Demodulate a segment in runs of 64 samples, giving up on the rest once the capture that restarted at
 * cycle t has run DECODE_BUDGET cycles. */
static void demod(const uint32_t *b, uint32_t n, uint32_t g, uint32_t t)
{
	seg_b = b;
	seg_n = n;
	for (uint32_t k = 0; k < n; k += 64) {
		if (now() - t > DECODE_BUDGET) {
			stats.late++;
			lose_frame();
			break;
		}
		demod_run(b + k, n - k < 64 ? n - k : 64, g + k);
	}
	dc = mean(b, n);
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

static void stop(void)
{
	CAP_CTRL = 0x309;
	while (CAP_STATUS & 0x80000000u)
		;
}

static void rx_run(void)
{
	uint32_t mode = CAP_MODE;
	SYST_RVR = 0xffffff;
	SYST_CVR = 0;
	SYST_CSR = 5;
	systick_last = SYST_CVR;
	CAP_CLK = 0x10000002;
	CAP_MODE = (mode & ~0xffu) | (mode & 0x70u);
	CAP_NODE = 0x44f10010;
	lose_frame();
	st[0].pvalid = st[1].pvalid = 0;
	st[0].valid = st[1].valid = ~0u; /* stale bits only fail to match */

	uint32_t n = 0, g = 0, have = 0;
	uint32_t t = now();
	g_next = (t + STRIDE - 1) / STRIDE;
	CAP_CTRL = 0x301;
	for (uint32_t seg = 0; seg < cfg.segments; seg++) {
		if (have) {
			uint32_t d = now();
			demod(buf, n, g, t);
			d = now() - d;
			if (d > stats.max_decode)
				stats.max_decode = d;
		}
		while (now() - t < cfg.seg_cycles)
			;
		have = now() - t < CAP_WORDS - CAP_STOP_CYCLES - 256;
		if (!have)
			stats.overruns++;
		stop();
		uint32_t end = CAP_STATUS & 0xffffu;
		CAP_CTRL = 0;
		uint32_t i0 = (cfg.phase + STRIDE - t % STRIDE) % STRIDE;
		n = have ? copy(i0, end) : 0;
		g = (t + i0) / STRIDE;
		t = now();
		CAP_CTRL = 0x301;
		stats.segments++;
		stats.samples += n;
	}
	if (have)
		demod(buf, n, g, now());
	stop();
	CAP_CTRL = 0;
	CAP_CLK = 0;
	CAP_NODE = 0x00010199;
	CAP_MODE = mode;
	SYST_CSR = 0;
}

static void put32(uint8_t *p, uint32_t v)
{
	p[0] = (uint8_t)v;
	p[1] = (uint8_t)(v >> 8);
	p[2] = (uint8_t)(v >> 16);
	p[3] = (uint8_t)(v >> 24);
}

void thread_cmd(const struct rftest_req *req, uint8_t *reply)
{
	uint32_t n = req->argc > 1 ? req->argv[1] : 0;
	switch (n) {
	case 0:
		put32(reply, 0x31524854); /* "THR1" */
		put32(reply + 4, (uint32_t)&cfg);
		put32(reply + 8, (uint32_t)&stats);
		put32(reply + 12, (uint32_t)frames);
		break;
	case 1:
		rx_run();
		put32(reply, stats.frames);
		put32(reply + 4, stats.crc_ok);
		put32(reply + 8, stats.preambles);
		put32(reply + 12, stats.overruns);
		break;
	}
}
