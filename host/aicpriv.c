// SPDX-License-Identifier: GPL-2.0-only
/* Copyright (c) 2026, Alec Dusheck */
/* Send one AIC8800 private command (SIOCDEVPRIVATE+1) and print the reply. */
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <net/if.h>
#include <linux/sockios.h>
struct priv_cmd { char *buf; int used_len; int total_len; };
int main(int argc, char **argv) {
  if (argc < 3) { fprintf(stderr, "usage: aicpriv IFACE CMD [ARGS...]\n"); return 2; }
  char buf[512] = {0};
  for (int i = 2; i < argc; i++) { strncat(buf, argv[i], sizeof buf - strlen(buf) - 2); if (i + 1 < argc) strcat(buf, " "); }
  struct priv_cmd pc = { buf, (int)strlen(buf) + 1, sizeof buf };
  struct ifreq ifr; memset(&ifr, 0, sizeof ifr);
  strncpy(ifr.ifr_name, argv[1], IFNAMSIZ - 1); ifr.ifr_data = (void *)&pc;
  int s = socket(AF_INET, SOCK_DGRAM, 0);
  if (s < 0) { perror("socket"); return 1; }
  int r = ioctl(s, SIOCDEVPRIVATE + 1, &ifr);
  if (r < 0) { perror("ioctl"); return 1; }
  printf("ret=%d hex:", r);
  for (int i = 0; i < 16; i++) printf(" %02x", (unsigned char)buf[i]);
  printf("\n");
  return 0;
}
