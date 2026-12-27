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
 * The sequence is mt76's (mt7921/usb.c, mt792x_usb.c, mt76_connac_mcu.c) without
 * the firmware. Control and bulk transfers are src/mt76usb's; the connac2
 * register requests (0x63 / 0x66 and the UHW pair) are here.
 *
 * Every function returns 0 or a negative mt7921u_error. One thread at a time.
 */
#include <stddef.h>
#include <stdint.h>
#include <vector>

#include "../mt76usb/mt76usb.h"

#define MT7921U_VID 0x0e8d
#define MT7921U_PID 0x7961

enum mt7921u_error {
	MT7921U_EIO = -1,       /* a transfer failed */
	MT7921U_ETIMEDOUT = -2, /* the chip did not get there */
	MT7921U_EPROTO = -3,    /* the ROM refused a command */
	MT7921U_EPATCHED = -4,  /* a vendor ROM patch is still loaded after the reset */
	MT7921U_ENODEV = -5,    /* not an MT7961, or not its USB interface */
};

struct mt7921u_dev : mt76usb_dev {
	int     interface_number = -1;
	uint8_t ep_in = 0;       /* events, and what the program sends */
	uint8_t ep_cmd = 0;      /* ROM commands */
	uint8_t ep_fwdl = 0;     /* the program itself */
	uint8_t seq = 0;
};

const char *mt7921u_strerror(int err);

/* d->ctx and d->h set by the caller: finds and claims the interface and checks
 * the chip. Reads only. mt7921u_release undoes it. */
int mt7921u_adopt(struct mt7921u_dev *d);
void mt7921u_release(struct mt7921u_dev *d);

/* Chip addresses (0x7c......, 0x54......, 0x83......, SYSRAM). */
int mt7921u_rr(struct mt7921u_dev *d, uint32_t addr, uint32_t *val);
int mt7921u_wr(struct mt7921u_dev *d, uint32_t addr, uint32_t val);
int mt7921u_rmw(struct mt7921u_dev *d, uint32_t addr, uint32_t clear, uint32_t set);
/* Until (reg & mask) == val. */
int mt7921u_poll(struct mt7921u_dev *d, uint32_t addr, uint32_t mask, uint32_t val, unsigned ms);

/* Whatever ran is gone and the boot ROM has the chip. */
int mt7921u_reset(struct mt7921u_dev *d);
/* mt7921u_reset, then the ROM ready to take a program. */
int mt7921u_rom_up(struct mt7921u_dev *d);
/* The image to `entry`, its checksum verified by the chip. */
int mt7921u_load(struct mt7921u_dev *d, uint32_t entry, const uint8_t *image, size_t size);
/* The byte layout, for tests: a command to the ROM as it goes out, and whether r
 * is the ROM's answer to command seq (then its status byte). Pure. */
std::vector<uint8_t> mt7921u_frame(uint8_t cmd, uint8_t seq, const uint8_t *data, size_t n);
bool mt7921u_reply(const uint8_t *r, size_t n, uint8_t seq, int *status);
/* The ROM jumps there. Whether the program runs is the caller's to find out. */
int mt7921u_start(struct mt7921u_dev *d, uint32_t entry);

#endif
