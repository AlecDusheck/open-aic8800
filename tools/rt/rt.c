// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* What the compiler may call even with -ffreestanding: linked into every patch. */
#include <stddef.h>

void *memset(void *d, int c, size_t n)
{
	unsigned char *p = d;
	while (n--)
		*p++ = (unsigned char)c;
	return d;
}

void *memcpy(void *d, const void *s, size_t n)
{
	unsigned char *p = d;
	const unsigned char *q = s;
	while (n--)
		*p++ = *q++;
	return d;
}

/* The ARM EABI names for the same copy (memset's EABI form takes its arguments in another order). */
void __aeabi_memcpy(void *d, const void *s, size_t n) __attribute__((alias("memcpy")));
void __aeabi_memcpy4(void *d, const void *s, size_t n) __attribute__((alias("memcpy")));
void __aeabi_memcpy8(void *d, const void *s, size_t n) __attribute__((alias("memcpy")));

void __aeabi_memclr(void *d, size_t n)
{
	memset(d, 0, n);
}
void __aeabi_memclr4(void *d, size_t n) __attribute__((alias("__aeabi_memclr")));
void __aeabi_memclr8(void *d, size_t n) __attribute__((alias("__aeabi_memclr")));
