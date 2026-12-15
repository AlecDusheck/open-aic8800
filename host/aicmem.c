// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* Chip memory over the lab ioctl (SIOCDEVPRIVATE+2).
 *   aicmem IFACE r ADDR COUNT [FILE]  read COUNT words; hex to stdout, or raw little-endian to FILE
 *   aicmem IFACE w ADDR WORD...       write words from ADDR on
 *   aicmem IFACE s                    run a sequence from stdin back to back: lines "r ADDR", "w ADDR VALUE",
 *                                     "d MICROSECONDS"; prints each read as "ADDR VALUE" */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <net/if.h>
#include <linux/sockios.h>
static int seq(const char *iface) {
  static uint32_t b[3 + 3 * 16384];
  uint32_t n = 0; char k; unsigned long a, v;
  char line[128];
  while (fgets(line, sizeof line, stdin)) {
    if (n == 16384) { fprintf(stderr, "more than 16384 steps\n"); return 2; }
    v = 0;
    if (sscanf(line, " %c %li %li", &k, &a, &v) < 2) continue;
    uint32_t *e = b + 3 + 3 * n++;
    e[0] = k == 'r' ? 0 : k == 'w' ? 1 : 2; e[1] = a; e[2] = k == 'd' ? a : v;
  }
  if (!n) { fprintf(stderr, "no steps\n"); return 2; }
  b[0] = 2; b[2] = n;
  struct ifreq ifr; memset(&ifr, 0, sizeof ifr);
  strncpy(ifr.ifr_name, iface, IFNAMSIZ - 1); ifr.ifr_data = (void *)b;
  int s = socket(AF_INET, SOCK_DGRAM, 0);
  if (s < 0 || ioctl(s, SIOCDEVPRIVATE + 2, &ifr) < 0) { perror("aicmem"); return 1; }
  for (uint32_t i = 0; i < n; i++) if (b[3 + 3 * i] == 0) printf("%08x %08x\n", b[4 + 3 * i], b[5 + 3 * i]);
  return 0;
}
int main(int argc, char **argv) {
  if (argc == 3 && argv[2][0] == 's') return seq(argv[1]);
  if (argc < 5) { fprintf(stderr, "usage: aicmem IFACE r ADDR COUNT [FILE] | aicmem IFACE w ADDR WORD...\n"); return 2; }
  int wr = argv[2][0] == 'w';
  uint32_t addr = strtoul(argv[3], NULL, 0);
  uint32_t count = wr ? (uint32_t)(argc - 4) : strtoul(argv[4], NULL, 0);
  if (count == 0 || count > 16384) { fprintf(stderr, "count 1..16384\n"); return 2; }
  uint32_t *b = calloc(3 + count, 4);
  b[0] = wr; b[1] = addr; b[2] = count;
  if (wr) for (uint32_t i = 0; i < count; i++) b[3 + i] = strtoul(argv[4 + i], NULL, 0);
  struct ifreq ifr; memset(&ifr, 0, sizeof ifr);
  strncpy(ifr.ifr_name, argv[1], IFNAMSIZ - 1); ifr.ifr_data = (void *)b;
  int s = socket(AF_INET, SOCK_DGRAM, 0);
  if (s < 0 || ioctl(s, SIOCDEVPRIVATE + 2, &ifr) < 0) { perror("aicmem"); return 1; }
  if (wr) return 0;
  if (argc > 5) {
    FILE *f = fopen(argv[5], "wb");
    if (!f || fwrite(b + 3, 4, count, f) != count) { perror(argv[5]); return 1; }
    fclose(f);
    return 0;
  }
  for (uint32_t i = 0; i < count; i++) printf("%08x: %08x\n", addr + 4 * i, b[3 + i]);
  return 0;
}
