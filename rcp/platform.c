/* SPDX-License-Identifier: GPL-2.0-only */
/* Copyright (c) 2026, Alec Dusheck */
/*
 * OpenThread platform for an RCP that runs as a Linux process: Spinel/HDLC on stdin and stdout, alarms
 * from the monotonic clock, entropy from the kernel, logs to syslog. The radio is in radio.c.
 */
#include <errno.h>
#include <poll.h>
#include <stdio.h>
#include <setjmp.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>
#include <sys/random.h>
#include <syslog.h>
#include <time.h>
#include <unistd.h>

#include <openthread/tasklet.h>
#include <openthread/platform/alarm-milli.h>
#include <openthread/platform/entropy.h>
#include <openthread/platform/logging.h>
#include <openthread/platform/misc.h>
#include <openthread/platform/time.h>

#include "openthread-system.h"
#include "platform.h"
#include "utils/uart.h"

/* Defined by OpenThread's RCP main(): jumping to it re-executes the process. */
extern jmp_buf gResetJump;

static bool     sAlarmRunning;
static uint32_t sAlarmAt;
static bool     sUartSendDone;

void die(const char *aFormat, ...)
{
	va_list args;

	va_start(args, aFormat);
	vsyslog(LOG_ERR, aFormat, args);
	va_end(args);
	/* Also to stderr, for a run by hand; under ot-daemon that is the radio link, which ends here anyway. */
	va_start(args, aFormat);
	fputs("ot-aic8800-rcp: ", stderr);
	vfprintf(stderr, aFormat, args);
	fputc('\n', stderr);
	va_end(args);
	exit(EXIT_FAILURE);
}

void otSysInit(int aArgCount, char *aArgVector[])
{
	openlog("ot-aic8800-rcp", LOG_PID, LOG_DAEMON);
	if (aArgCount != 2)
		die("usage: %s <radio device or socket>", aArgVector[0]);
	radioOpen(aArgVector[1]);
}

bool otSysPseudoResetWasRequested(void) { return false; }

void otPlatReset(otInstance *aInstance)
{
	(void)aInstance;
	longjmp(gResetJump, 1);
}

otPlatResetReason otPlatGetResetReason(otInstance *aInstance)
{
	(void)aInstance;
	return OT_PLAT_RESET_REASON_POWER_ON;
}

void otPlatWakeHost(void) {}

void otPlatAssertFail(const char *aFilename, int aLineNumber) { die("assert failed at %s:%d", aFilename, aLineNumber); }

void otPlatLog(otLogLevel aLogLevel, otLogRegion aLogRegion, const char *aFormat, ...)
{
	static const int priority[] = {LOG_ERR, LOG_CRIT, LOG_WARNING, LOG_NOTICE, LOG_INFO, LOG_DEBUG};
	va_list          args;

	(void)aLogRegion;
	va_start(args, aFormat);
	vsyslog(priority[aLogLevel], aFormat, args);
	va_end(args);
}

otError otPlatEntropyGet(uint8_t *aOutput, uint16_t aOutputLength)
{
	/* getentropy() returns at most 256 bytes per call. */
	for (uint16_t done = 0; done < aOutputLength;) {
		size_t n = aOutputLength - done < 256 ? aOutputLength - done : 256;

		if (getentropy(aOutput + done, n) != 0)
			die("getentropy: %s", strerror(errno));
		done += n;
	}
	return OT_ERROR_NONE;
}

uint64_t otPlatTimeGet(void)
{
	struct timespec now;

	if (clock_gettime(CLOCK_MONOTONIC, &now) != 0)
		die("clock_gettime: %s", strerror(errno));
	return (uint64_t)now.tv_sec * 1000000 + (uint64_t)now.tv_nsec / 1000;
}

uint32_t otPlatAlarmMilliGetNow(void) { return (uint32_t)(otPlatTimeGet() / 1000); }

void otPlatAlarmMilliStartAt(otInstance *aInstance, uint32_t aT0, uint32_t aDt)
{
	(void)aInstance;
	sAlarmAt      = aT0 + aDt;
	sAlarmRunning = true;
}

void otPlatAlarmMilliStop(otInstance *aInstance)
{
	(void)aInstance;
	sAlarmRunning = false;
}

otError otPlatUartEnable(void) { return OT_ERROR_NONE; }

otError otPlatUartDisable(void) { return OT_ERROR_NONE; }

/* Writes the whole frame before returning; the done callback follows from the main loop. */
otError otPlatUartSend(const uint8_t *aBuf, uint16_t aBufLength)
{
	while (aBufLength > 0) {
		ssize_t n = write(STDOUT_FILENO, aBuf, aBufLength);

		if (n < 0 && errno == EINTR)
			continue;
		if (n <= 0)
			die("write to the host: %s", n < 0 ? strerror(errno) : "nothing written");
		aBuf += n;
		aBufLength -= (uint16_t)n;
	}
	sUartSendDone = true;
	return OT_ERROR_NONE;
}

otError otPlatUartFlush(void) { return OT_ERROR_NONE; }

static void uartReceive(void)
{
	uint8_t buf[256];
	ssize_t n = read(STDIN_FILENO, buf, sizeof(buf));

	/* A pty whose other end has closed reads EIO. */
	if (n == 0 || (n < 0 && errno == EIO)) {
		syslog(LOG_NOTICE, "the host closed the UART");
		exit(EXIT_SUCCESS);
	}
	if (n < 0 && errno != EINTR)
		die("read from the host: %s", strerror(errno));
	if (n > 0)
		otPlatUartReceived(buf, (uint16_t)n);
}

void otSysProcessDrivers(otInstance *aInstance)
{
	struct pollfd fds[] = {{.fd = STDIN_FILENO, .events = POLLIN}, {.fd = radioFd(), .events = POLLIN}};
	int           timeout = -1;

	if (otTaskletsArePending(aInstance) || sUartSendDone)
		timeout = 0;
	else if (sAlarmRunning) {
		int32_t left = (int32_t)(sAlarmAt - otPlatAlarmMilliGetNow());

		timeout = left > 0 ? left : 0;
	}

	if (poll(fds, 2, timeout) < 0) {
		if (errno != EINTR)
			die("poll: %s", strerror(errno));
		return;
	}
	if (fds[0].revents)
		uartReceive();
	if (fds[1].revents)
		radioProcess(aInstance);
	if (sUartSendDone) {
		sUartSendDone = false;
		otPlatUartSendDone();
	}
	if (sAlarmRunning && (int32_t)(otPlatAlarmMilliGetNow() - sAlarmAt) >= 0) {
		sAlarmRunning = false;
		otPlatAlarmMilliFired(aInstance);
	}
}
