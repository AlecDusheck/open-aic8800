/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* Firmware addresses patch code calls or jumps to. Thumb code carries bit 0. */

/* RF-test command dispatcher's common exit: frees the request, sends the reply in r5, pops the frame. */
rf_cmd_done = 0x148547;
/* The main loop (0x13a2b6) spins: each pass runs the event scheduler, then this call to the message-queue
 * drain (Thumb function, so odd). The halfword address of the call is data to the patch. */
main_loop_call = 0x13a2be;
msg_drain = 0x14cf61;
