/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/* OpenThread build configuration of ot-aic8800-rcp. */
#ifndef OPENTHREAD_CORE_AIC8800_CONFIG_H
#define OPENTHREAD_CORE_AIC8800_CONFIG_H

#define OPENTHREAD_CONFIG_PLATFORM_INFO "AIC8800"
#define OPENTHREAD_CONFIG_NCP_HDLC_ENABLE 1

/* The radio leaves retries, CSMA-CA backoff and frame security to the host; SubMac does them. */
#define OPENTHREAD_CONFIG_MAC_SOFTWARE_RETRANSMIT_ENABLE 1
#define OPENTHREAD_CONFIG_MAC_SOFTWARE_CSMA_BACKOFF_ENABLE 1
#define OPENTHREAD_CONFIG_MAC_SOFTWARE_TX_SECURITY_ENABLE 1

#endif
