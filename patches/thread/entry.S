@ SPDX-License-Identifier: GPL-2.0-only
@ Copyright (c) 2026, Alec Dusheck
@ Case 23 of the RF-test dispatcher: r4 = request, r5 = reply. thread_cmd keeps r4-r11 and sp (AAPCS).
	.syntax unified
	.thumb
	.text
	.global rf_cmd23
	.type rf_cmd23, %function
rf_cmd23:
	mov r0, r4
	mov r1, r5
	bl thread_cmd
	b.w rf_cmd_done
