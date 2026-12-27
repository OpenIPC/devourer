/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#ifndef DEVOURER_MT7921U_INTERNAL_H
#define DEVOURER_MT7921U_INTERNAL_H

/* Internal, C++ only: the device, and the byte layouts the tests pin. */
#include <vector>

#include "../mt76usb/mt76usb.h"
#include "mt7921u/mt7921u.h"

struct mt7921u_dev : mt76usb_dev {
	int     interface_number = -1;
	uint8_t ep_in = 0;       /* events, and what the program sends */
	uint8_t ep_cmd = 0;      /* ROM commands */
	uint8_t ep_fwdl = 0;     /* the program itself */
	uint8_t seq = 0;
};

/* A command to the ROM as it goes out. Pure. */
std::vector<uint8_t> mt7921u_frame(uint8_t cmd, uint8_t seq, const uint8_t *data, size_t n);
/* Whether r is the ROM's answer to command seq, and then its status byte. Pure. */
bool mt7921u_reply(const uint8_t *r, size_t n, uint8_t seq, int *status);

#endif
