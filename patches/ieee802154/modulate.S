@ SPDX-License-Identifier: GPL-2.0-only
@ Copyright (c) 2026, Alec Dusheck
@ The chip loop of modulate() in radio.c, where every cycle counts:
@   uint32_t modulate_chips(const uint32_t *fbits, uint32_t chips, uint32_t keep, uint32_t due)
@ fbits: the frequency bits of each symbol, bit k for chip interval k; chips: how many to send, a multiple of
@ 32; keep: the tone word without its frequency field, which gets IF_WORD (radio.h) plus the modulation;
@ due: the SysTick value at the first chip instant (SysTick counts down through 24 bits). Interrupts must
@ be off. Returns the most cycles a write landed after its chip instant.
@
@ The phase is kept in word-cycles: a frequency word w turns the tone w / 32768 of a turn per cycle, so a
@ chip interval's quarter turn is 8192. While waiting for chip instant k, the loop works out the word that
@ reaches the ideal phase one chip after the coming write, expecting that write as late as the last one.
@ Past the wait there is only the write and a SysTick read that times it; the phase sent is booked from
@ that read, so a write that lands earlier or later than expected is put right on the next chip.
@
@ r0 fbits  r1 chips left  r2 keep  r3 due  r4 frequency bits left in the symbol  r5 latest write
@ r6 ideal phase one chip after the coming write  r7 phase at the last write  r8 word in the tone
@ r9 cycles from the last write's instant to it  r10 &SYST_CVR  r11 &TONE  r12 the next tone word
#include "radio.h"
	.syntax unified
	.thumb
	.text
	.global modulate_chips
	.type modulate_chips, %function
modulate_chips:
	push {r4-r11, lr}
	ldr r4, [r0], #4
	movs r5, #0
	movs r6, #0
	movs r7, #0
	mov r8, #0
	mov r9, #0
	ldr r10, =0xe000e018
	ldr r11, =0x4034206c
chip:
	lsrs r4, r4, #1			@ carry: this interval's frequency bit
	ite cs
	addcs r6, r6, #8192
	subcc r6, r6, #8192
	add lr, r7, r8, lsl #6
	add lr, lr, r8, lsl #4		@ phase at the coming write: r7 + 80 w
	sub r12, r6, lr
	add r12, r12, r12, lsl #1	@ * 3
	add lr, r12, r12, lsl #4
	add r12, lr, r12, lsl #8		@ * 273: * 819 = 2^16 / 80 in all
	add r12, r12, #0x8000
	asr r12, r12, #16		@ the next word
	add r12, r12, #(IF_WORD)
	lsl r12, r12, #18
	orr r12, r2, r12, lsr #6		@ in the frequency field [25:12]
wait:
	ldr lr, [r10]
	subs lr, lr, r3
	lsls lr, lr, #8
	bgt wait
	str r12, [r11]
	ldr lr, [r10]
	sub lr, r3, lr
	bic lr, lr, #0xff000000		@ cycles from the instant to the write
	sub r9, lr, r9
	add r9, r9, #80
	mla r7, r8, r9, r7		@ the old word ran from the last write to this one
	mov r9, lr
	cmp r9, r5
	it hi
	movhi r5, r9
	sbfx r8, r12, #12, #14
	sub r8, r8, #(IF_WORD)		@ the modulation now in the tone
	sub r3, r3, #80
	bic r3, r3, #0xff000000
	subs r1, r1, #1
	beq done
	tst r1, #31
	bne chip
	ldr r4, [r0], #4
	b chip
done:
	mov r0, r5
	pop {r4-r11, pc}
	.ltorg
