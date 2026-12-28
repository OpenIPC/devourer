/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#ifndef DEVOURER_MT7921U_H
#define DEVOURER_MT7921U_H

/*
 * MT7921AU (0e8d:7961, chip MT7961) over USB, as far as the boot ROM: reset the
 * WF subsystem, bring the ROM's USB DMA up, and load and start a program of the
 * caller's on the WF MCU. No vendor firmware is loaded and there is no Wi-Fi
 * here: this is what a raw-IQ receiver needs (waybeam-sdr). It is not an
 * IRadio and WiFiDriver does not route to it.
 *
 * Plain C ABI. Every function that returns int returns 0 or a negative
 * mt7921u_error, unless it says otherwise. One thread at a time.
 */
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MT7921U_VID 0x0e8d
#define MT7921U_PID 0x7961

enum mt7921u_error {
	MT7921U_EIO = -1,       /* a transfer failed */
	MT7921U_ETIMEDOUT = -2, /* the chip did not get there */
	MT7921U_EPROTO = -3,    /* the ROM refused a command, or the image */
	MT7921U_EPATCHED = -4,  /* a vendor ROM patch is still loaded after the reset */
	MT7921U_ENODEV = -5,    /* not an MT7961, or not its USB interface */
	MT7921U_EINVAL = -6,    /* an argument; nothing was sent */
	MT7921U_EBUSY = -7,     /* another program has the interface */
	MT7921U_ENOMEM = -8,
};

struct mt7921u_dev;

const char *mt7921u_strerror(int err);

/*
 * Adopt a libusb handle the caller opened: find the Wi-Fi interface, claim it
 * and check the chip id. *dev is set on success only. A kernel driver bound to
 * the interface is detached, and attached again by mt7921u_release() (this
 * turns libusb's auto-detach on for the handle). No register is written.
 *
 * `ctx` is `libusb_context *` and `h` is `libusb_device_handle *`, spelled
 * void * so this header does not force libusb on a consumer, as in mt7612u.h.
 * Both stay the caller's.
 */
int mt7921u_adopt(void *ctx, void *h, struct mt7921u_dev **dev);
/* Give the interface back and free dev. Safe on NULL. 1 when libusb still owns
 * a transfer it could not cancel: the caller must then not close the handle or
 * the context. Else 0. */
int mt7921u_release(struct mt7921u_dev *dev);

/* The bulk-IN endpoint: the ROM's events, then whatever the program sends. */
uint8_t mt7921u_ep_in(const struct mt7921u_dev *dev);

/* Chip addresses (0x7c......, 0x54......, 0x83......, SYSRAM). */
int mt7921u_rr(struct mt7921u_dev *dev, uint32_t addr, uint32_t *val);
int mt7921u_wr(struct mt7921u_dev *dev, uint32_t addr, uint32_t val);
int mt7921u_rmw(struct mt7921u_dev *dev, uint32_t addr, uint32_t clear, uint32_t set);
/* Until (reg & mask) == val. */
int mt7921u_poll(struct mt7921u_dev *dev, uint32_t addr, uint32_t mask, uint32_t val, unsigned ms);

/* Whatever ran is gone and the boot ROM has the chip. */
int mt7921u_reset(struct mt7921u_dev *dev);
/* mt7921u_reset, then the ROM ready to take a program. */
int mt7921u_rom_up(struct mt7921u_dev *dev);
/* The image to `entry`; the chip verifies the checksum word it ends with. */
int mt7921u_load(struct mt7921u_dev *dev, uint32_t entry, const uint8_t *image, size_t size);
/* The ROM jumps there. Whether the program runs is the caller's to find out. */
int mt7921u_start(struct mt7921u_dev *dev, uint32_t entry);

#ifdef __cplusplus
}
#endif

#endif
