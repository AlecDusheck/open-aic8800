/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* Firmware addresses patch code calls or jumps to. Thumb code carries bit 0. */

/* RF-test command dispatcher's common exit: frees the request, sends the reply in r5, pops the frame. */
rf_cmd_done = 0x148547;
