/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* aic15d4.c as the full driver calls it. */
#ifndef AIC15D4_FDRV_H
#define AIC15D4_FDRV_H

struct rwnx_hw;

void aic15d4_register(struct rwnx_hw *hw);
void aic15d4_unregister(void);

#endif
