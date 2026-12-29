/* vendor_mon_inject.c — the vendor-driver control for an embedded board that
 * has no iw: put a kernel wireless interface into monitor mode over raw
 * nl80211 (no libnl) and inject the demos' canonical test frame through an
 * AF_PACKET socket as fast as the driver takes it. An SDR or a witness on the
 * bench then measures the vendor driver the same way it measures devourer on
 * the same module, slot and antenna.
 *
 *   vendor_mon_inject <ifname> monitor            switch the interface type
 *   vendor_mon_inject <ifname> flood <mcs> <payload> <seconds> [gap_us]
 *
 * <mcs> is an HT MCS index at 20 MHz, or -1 for 6M legacy. The channel is the
 * driver's own business — Realtek's vendor drivers take it through
 * /proc/net/<drv>/<ifname>/monitor ("<channel> <offset> <bw>") once the
 * interface is a monitor. The interface must be down for the type change and
 * nothing else may own it (stop wpa_supplicant first).
 *
 * Log the board's console the first time: the RTL8733BS vendor driver writes
 * to the card from its monitor transmit entry, which the kernel reports as
 * "scheduling while atomic" per frame, and a flood panicked a 5.10 kernel.
 *
 * Build: $CC -static -O2 -o vendor_mon_inject tests/vendor_mon_inject.c
 */
#define _GNU_SOURCE
#include <arpa/inet.h>
#include <errno.h>
#include <linux/genetlink.h>
#include <linux/if_packet.h>
#include <linux/netlink.h>
#include <linux/nl80211.h>
#include <net/ethernet.h>
#include <net/if.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

static int nl_open(void) {
  int fd = socket(AF_NETLINK, SOCK_RAW, NETLINK_GENERIC);
  struct sockaddr_nl a = {.nl_family = AF_NETLINK};
  if (fd < 0 || bind(fd, (struct sockaddr *)&a, sizeof(a)) < 0) {
    perror("netlink");
    exit(1);
  }
  return fd;
}

struct req {
  struct nlmsghdr n;
  struct genlmsghdr g;
  char buf[256];
};

static void put_attr(struct req *r, uint16_t type, const void *data,
                     size_t len) {
  struct nlattr *a =
      (struct nlattr *)((char *)&r->n + NLMSG_ALIGN(r->n.nlmsg_len));
  a->nla_type = type;
  a->nla_len = (uint16_t)(NLA_HDRLEN + len);
  memcpy((char *)a + NLA_HDRLEN, data, len);
  r->n.nlmsg_len = NLMSG_ALIGN(r->n.nlmsg_len) + NLA_ALIGN(a->nla_len);
}

/* Send one request; walk the answer. Returns 0 or the kernel's -errno, and
 * hands back the family id when the answer carries one. */
static int transact(int fd, struct req *r, uint16_t *family_out) {
  char rx[4096];
  r->n.nlmsg_flags = NLM_F_REQUEST | NLM_F_ACK;
  r->n.nlmsg_seq = 1;
  if (send(fd, r, r->n.nlmsg_len, 0) < 0)
    return -errno;
  for (;;) {
    ssize_t n = recv(fd, rx, sizeof(rx), 0);
    if (n < 0)
      return -errno;
    for (struct nlmsghdr *h = (struct nlmsghdr *)rx; NLMSG_OK(h, (size_t)n);
         h = NLMSG_NEXT(h, n)) {
      if (h->nlmsg_type == NLMSG_ERROR)
        return ((struct nlmsgerr *)NLMSG_DATA(h))->error;
      if (h->nlmsg_type == GENL_ID_CTRL && family_out) {
        struct nlattr *a =
            (struct nlattr *)((char *)NLMSG_DATA(h) + GENL_HDRLEN);
        int left = (int)h->nlmsg_len - NLMSG_LENGTH(GENL_HDRLEN);
        while (left >= NLA_HDRLEN && a->nla_len >= NLA_HDRLEN &&
               a->nla_len <= left) {
          if (a->nla_type == CTRL_ATTR_FAMILY_ID)
            memcpy(family_out, (char *)a + NLA_HDRLEN, 2);
          left -= NLA_ALIGN(a->nla_len);
          a = (struct nlattr *)((char *)a + NLA_ALIGN(a->nla_len));
        }
      }
    }
  }
}

static void set_up(const char *ifname, int up) {
  int s = socket(AF_INET, SOCK_DGRAM, 0);
  struct ifreq ifr = {0};
  strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
  if (ioctl(s, SIOCGIFFLAGS, &ifr) < 0) {
    perror("SIOCGIFFLAGS");
    exit(1);
  }
  if (up)
    ifr.ifr_flags |= IFF_UP;
  else
    ifr.ifr_flags &= ~IFF_UP;
  if (ioctl(s, SIOCSIFFLAGS, &ifr) < 0) {
    perror(up ? "interface up" : "interface down");
    exit(1);
  }
  close(s);
}

static int to_monitor(const char *ifname) {
  unsigned ifindex = if_nametoindex(ifname);
  if (!ifindex) {
    fprintf(stderr, "%s: no such interface\n", ifname);
    return 1;
  }
  int fd = nl_open();
  uint16_t family = 0;
  struct req r = {0};
  r.n.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN);
  r.n.nlmsg_type = GENL_ID_CTRL;
  r.g.cmd = CTRL_CMD_GETFAMILY;
  r.g.version = 1;
  put_attr(&r, CTRL_ATTR_FAMILY_NAME, "nl80211", sizeof("nl80211"));
  int rc = transact(fd, &r, &family);
  if (rc || !family) {
    fprintf(stderr, "nl80211 family not found (%d)\n", rc);
    return 1;
  }
  set_up(ifname, 0);
  memset(&r, 0, sizeof(r));
  r.n.nlmsg_len = NLMSG_LENGTH(GENL_HDRLEN);
  r.n.nlmsg_type = family;
  r.g.cmd = NL80211_CMD_SET_INTERFACE;
  uint32_t type = NL80211_IFTYPE_MONITOR;
  put_attr(&r, NL80211_ATTR_IFINDEX, &ifindex, 4);
  put_attr(&r, NL80211_ATTR_IFTYPE, &type, 4);
  rc = transact(fd, &r, NULL);
  if (rc) {
    fprintf(stderr, "set monitor: %s\n", strerror(-rc));
    return 1;
  }
  set_up(ifname, 1);
  printf("%s: monitor, up\n", ifname);
  return 0;
}

static double now_s(void) {
  struct timespec t;
  clock_gettime(CLOCK_MONOTONIC, &t);
  return (double)t.tv_sec + (double)t.tv_nsec / 1e9;
}

static int flood(const char *ifname, int mcs, int payload, double secs,
                 int gap_us) {
  unsigned ifindex = if_nametoindex(ifname);
  int fd = socket(AF_PACKET, SOCK_RAW, htons(ETH_P_ALL));
  struct sockaddr_ll ll = {.sll_family = AF_PACKET,
                           .sll_protocol = htons(ETH_P_ALL),
                           .sll_ifindex = (int)ifindex};
  if (fd < 0 || bind(fd, (struct sockaddr *)&ll, sizeof(ll)) < 0) {
    perror("packet socket");
    return 1;
  }
  static uint8_t f[4096];
  size_t n = 0;
  if (mcs < 0) {
    /* radiotap: RATE only, 6 Mbit/s (unit 500 kbit/s). */
    static const uint8_t rt[] = {0x00, 0x00, 0x0a, 0x00, 0x04, 0x00,
                                 0x00, 0x00, 0x0c, 0x00};
    memcpy(f, rt, sizeof(rt));
    n = sizeof(rt);
  } else {
    /* radiotap: MCS only — known = BW|MCS|GI, flags = 20 MHz long GI. */
    const uint8_t rt[] = {0x00, 0x00, 0x0b, 0x00, 0x00, 0x00, 0x08, 0x00,
                          0x07, 0x00, (uint8_t)mcs};
    memcpy(f, rt, sizeof(rt));
    n = sizeof(rt);
  }
  /* The demos' canonical frame: a beacon from 57:42:75:05:d6:00. */
  static const uint8_t hdr[] = {0x80, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff,
                                0xff, 0xff, 0x57, 0x42, 0x75, 0x05, 0xd6, 0x00,
                                0x57, 0x42, 0x75, 0x05, 0xd6, 0x00, 0x00, 0x00};
  memcpy(f + n, hdr, sizeof(hdr));
  n += sizeof(hdr);
  if (payload < 0 || n + (size_t)payload > sizeof(f)) {
    fprintf(stderr, "payload out of range\n");
    return 1;
  }
  memset(f + n, 0x5a, (size_t)payload);
  n += (size_t)payload;

  unsigned long sent = 0, busy = 0, failed = 0;
  const double t0 = now_s();
  while (now_s() - t0 < secs) {
    ssize_t w = send(fd, f, n, 0);
    if (w == (ssize_t)n) {
      ++sent;
      if (gap_us > 0)
        usleep((useconds_t)gap_us);
    } else if (errno == ENOBUFS || errno == EAGAIN) {
      ++busy;
      struct pollfd p = {.fd = fd, .events = POLLOUT};
      poll(&p, 1, 1);
    } else {
      if (failed++ == 0)
        perror("send");
      usleep(1000);
    }
  }
  const double dt = now_s() - t0;
  printf("{\"ev\":\"vendor_inject\",\"if\":\"%s\",\"mcs\":%d,\"frame_bytes\":%zu,"
         "\"sent\":%lu,\"busy\":%lu,\"failed\":%lu,\"secs\":%.2f,\"fps\":%.0f}\n",
         ifname, mcs, n, sent, busy, failed, dt, (double)sent / dt);
  return failed ? 1 : 0;
}

int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[2], "monitor"))
    return to_monitor(argv[1]);
  if (argc >= 6 && !strcmp(argv[2], "flood"))
    return flood(argv[1], atoi(argv[3]), atoi(argv[4]), atof(argv[5]),
                 argc > 6 ? atoi(argv[6]) : 0);
  fprintf(stderr,
          "usage: %s <ifname> monitor\n"
          "       %s <ifname> flood <mcs|-1> <payload> <seconds> [gap_us]\n",
          argv[0], argv[0]);
  return 2;
}
