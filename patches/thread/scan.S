@ SPDX-License-Identifier: GPL-2.0-only
@ Copyright (c) 2026, Alec Dusheck
@ uint32_t scan(const uint32_t *b, uint32_t pairs, uint32_t s[4], uint32_t dc)
@ The preamble search's inner loop. s = {prev_a, reg_a, prev_b, reg_b}: the two sample phases, a first in each
@ pair. Each sample (DC removed with SSUB16) gives a frequency bit (sign of SMUSDX against the phase's previous
@ sample) shifted into its register from the top. Stops when NEAR12 flags bits 19..30 of a register (within
@ one bit of symbol 0's or their inverse). Returns the samples taken (odd: phase a, even: phase b), or 0 after all pairs; s is
@ updated either way.
#include "tables.h"
	.syntax unified
	.thumb
	.text
	.global scan
	.type scan, %function
scan:
	push {r4-r11, lr}
	mov r8, r2
	ldm r8, {r4, r5, r6, r7}
	movw r9, #:lower16:NEAR12
	movt r9, #:upper16:NEAR12
	mov r10, r0
1:	ldr r12, [r0], #4
	ssub16 r12, r12, r3
	smusdx lr, r4, r12
	mov r4, r12
	and lr, lr, #0x80000000
	orr r5, lr, r5, lsr #1
	ubfx r11, r5, #NEAR_SHIFT, #12
	ldrb r11, [r9, r11]
	cmp r11, #0
	bne 2f
	ldr r12, [r0], #4
	ssub16 r12, r12, r3
	smusdx lr, r6, r12
	mov r6, r12
	and lr, lr, #0x80000000
	orr r7, lr, r7, lsr #1
	ubfx r11, r7, #NEAR_SHIFT, #12
	ldrb r11, [r9, r11]
	cmp r11, #0
	bne 2f
	subs r1, r1, #1
	bne 1b
	movs r0, #0
	b 3f
2:	sub r0, r0, r10
	lsr r0, r0, #2
3:	stm r8, {r4, r5, r6, r7}
	pop {r4-r11, pc}
