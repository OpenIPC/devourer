/* SPDX-License-Identifier: BSD-3-Clause-Clear AND MIT */
/*
 * MT7921AU: from whatever state the adapter is in to a program of the caller's.
 *
 * After mt76 (Linux drivers/net/wireless/mediatek/mt76: mt792x_usb.c,
 * mt7921/usb.c, mt76_connac_mcu.c), Copyright (C) 2022 MediaTek Inc. and
 * Lorenzo Bianconi.
 *
 * Adapted from BirriaSDR's src/chips/mt7921_boot.c
 * (https://github.com/luigifcruz/BirriaSDR), Copyright (c) 2026 Luigi C., MIT:
 * LICENSE-birriasdr. That a program other than the vendor's can be started this
 * way, which parts of mt76's sequence that takes and in what order, and the
 * download check through the PDA registers are from there.
 */
#include <chrono>
#include <new>
#include <string.h>
#include <vector>

#include "internal.h"

namespace {

/* bmRequestType recipients of the connac2 USB parts (mt76.h MT_USB_TYPE_*). */
constexpr uint8_t kTypeVendor = 0x5f;    /* registers by chip address */
constexpr uint8_t kTypeUhwVendor = 0x5e; /* the USB host wrapper's own */
constexpr uint8_t kDirIn = 0x80;
constexpr uint8_t kReadExt = 0x63, kWriteExt = 0x66;
constexpr uint8_t kUhwRead = 0x01, kUhwWrite = 0x02, kPowerOn = 0x04;

/* mt792x_regs.h */
constexpr uint32_t MT_UDMA_TX_QSEL = 0x74000008;      /* [3] FW_DL_EN */
constexpr uint32_t MT_UDMA_WLCFG_1 = 0x7400000c;      /* [27:8] timeout, [7:0] RX aggregation packets */
constexpr uint32_t MT_UDMA_WLCFG_0 = 0x74000018;
constexpr uint32_t MT_WL_RX_FLUSH = 1u << 19;
constexpr uint32_t MT_WL_BUSY = 3u << 30;
constexpr uint32_t MT_UDMA_INFRA_STATUS = 0x74000a20; /* [22] WFSYS init done */
constexpr uint32_t MT_UDMA_INFRA_STATUS_SEL = 0x74000a24;
constexpr uint32_t MT_SSUSB_EP_RST_OPT = 0x74011890;
constexpr uint32_t MT_WF_SUBSYS_RST = 0x70002600;
constexpr uint32_t MT_HW_CHIPID = 0x70010200;
constexpr uint32_t MT_UWFDMA0_GLO_CFG = 0x7c024208;
constexpr uint32_t MT_UWFDMA0_TX_EXT = 0x7c024600;
constexpr uint32_t MT_DMASHDL = 0x7c026000;
constexpr uint32_t MT_WFDMA_HOST_CONFIG = 0x7c027030; /* [6] events on EP 4 IN */
constexpr uint32_t MT_CONN_ON_MISC = 0x7c0600f0;      /* [2:0] the ROM's state */
constexpr uint32_t MT_WFDMA_DUMMY_CR = 0x54000120;
constexpr uint32_t MT_SWDEF_MODE = 0x0041f23c;        /* 0: MT_SWDEF_NORMAL_MODE */

/* Not in mt76: BirriaSDR's, the names ours */
constexpr uint32_t PDA_STATUS = 0x54000808;           /* 0x25: all of a download arrived */
constexpr uint32_t PDA_ERROR = 0x54000814;            /* not 0: its checksum is wrong */

/* mt76_connac_mcu.h */
constexpr uint8_t kCmdDownload = 0x01, kCmdStart = 0x02, kCmdPower = 0x04;
constexpr uint8_t kCmdPatchSem = 0x10, kCmdScatter = 0xee;
/* PATCH_NOT_DL_SEM_FAIL, PATCH_IS_DL, PATCH_NOT_DL_SEM_SUCCESS, PATCH_REL_SEM_SUCCESS */
constexpr int kPatchSemBusy = 0, kPatchLoaded = 1, kPatchSemTaken = 2, kPatchReleased = 3;
constexpr uint32_t kDlNeedRsp = 1u << 31;

using Clock = std::chrono::steady_clock;

uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24;
}
void put32(uint8_t *p, uint32_t v)
{
	for (int i = 0; i < 4; i++)
		p[i] = static_cast<uint8_t>(v >> (8 * i));
}

int req(struct mt7921u_dev *d, uint8_t type, uint8_t request, uint32_t addr, uint32_t *v, bool in)
{
	uint8_t b[4];
	if (!in)
		put32(b, *v);
	const int rc = mt76usb_vendor_req(d, request, type | (in ? kDirIn : 0), static_cast<uint16_t>(addr >> 16),
	                                  static_cast<uint16_t>(addr), b, sizeof b);
	if (rc != 4)
		return MT7921U_EIO;
	if (in)
		*v = le32(b);
	return 0;
}
int uhw_rr(struct mt7921u_dev *d, uint32_t a, uint32_t *v) { return req(d, kTypeUhwVendor, kUhwRead, a, v, true); }
int uhw_wr(struct mt7921u_dev *d, uint32_t a, uint32_t v) { return req(d, kTypeUhwVendor, kUhwWrite, a, &v, false); }
int uhw_rmw(struct mt7921u_dev *d, uint32_t a, uint32_t clear, uint32_t set)
{
	uint32_t v;
	const int rc = uhw_rr(d, a, &v);
	return rc ? rc : uhw_wr(d, a, (v & ~clear) | set);
}

struct Rmw {
	uint32_t addr, clear, set;
};
int run(struct mt7921u_dev *d, const Rmw *ops, size_t n)
{
	for (size_t i = 0; i < n; i++)
		if (const int rc = mt7921u_rmw(d, ops[i].addr, ops[i].clear, ops[i].set))
			return rc;
	return 0;
}

/* mt792xu_epctl_rst_opt(false): endpoint resets do not outlive the WF reset.
 * mt76 uses the host wrapper's request, which WinUSB refuses here: it takes 0x5e's
 * recipient for an endpoint, and 0x90 (wIndex's low byte) is none of the adapter's.
 * The plain request reaches the same register. */
int ep_rst_opt(struct mt7921u_dev *d) { return mt7921u_rmw(d, MT_SSUSB_EP_RST_OPT, 0x007003f0, 0); }

/* mt792xu_dma_init. "TX" is host to chip: the ROM's commands. */
int dma_init(struct mt7921u_dev *d)
{
	static const struct { uint8_t ring; uint16_t base; } kRings[] = {{0, 0x80}, {1, 0xc0}, {2, 0x100}, {3, 0x140},
	                                                                {4, 0x180}, {16, 0x280}, {17, 0x2c0}};
	for (const auto &r : kRings)
		if (const int rc = mt7921u_rmw(d, MT_UWFDMA0_TX_EXT + 4u * r.ring, 0xffff00ff, static_cast<uint32_t>(r.base) << 16 | 4))
			return rc;
	static const Rmw kWfdma[] = {
		{MT_UWFDMA0_GLO_CFG, 1u << 27, 0}, /* OMIT_RX_INFO */
		{MT_UWFDMA0_GLO_CFG, 0, 1u << 28 | 1u << 21 | 1u << 9 | 1u << 2 | 1u << 0},
		/* the scheduler (mt792xu_dma_init's dmashdl part) */
		{MT_DMASHDL + 0x10, 0xffff0000, 0xffe00000},
		{MT_DMASHDL + 0x0c, 1u << 16, 0},
		{MT_DMASHDL + 0x1c, 0x0fff0fff, 1},
	};
	if (const int rc = run(d, kWfdma, sizeof kWfdma / sizeof *kWfdma))
		return rc;
	for (uint32_t g = 0; g < 16; g++)
		if (const int rc = mt7921u_wr(d, MT_DMASHDL + 0x20 + 4 * g, g < 5 ? 0x0fff0003 : 0))
			return rc;
	static const uint32_t kQueues[] = {0x32013201, 0x32013201, 0x55555444, 0x55555444, 0x76540132, 0xfedcba98};
	for (uint32_t i = 0; i < 6; i++)
		if (const int rc = mt7921u_wr(d, MT_DMASHDL + 0x60 + 4 * i, kQueues[i]))
			return rc;
	static const Rmw kUdma[] = {
		{MT_WFDMA_DUMMY_CR, 0, 1u << 1}, /* NEED_REINIT */
		{MT_UDMA_WLCFG_0, MT_WL_RX_FLUSH, 0},
		{MT_UDMA_WLCFG_0, 0, 1u << 23 | 1u << 22 | 1u << 20 | 1u << 18}, /* TX, RX, 1 us tick, padding */
		{MT_UDMA_WLCFG_1, 0x0fffff00, 50000u << 8},
		{MT_UDMA_WLCFG_0, 0, 1u << 16},
		{MT_UDMA_WLCFG_0, 0xffff, 0}, /* no aggregation: every event by itself */
		{MT_UDMA_WLCFG_1, 0xff, 0},
	};
	if (const int rc = run(d, kUdma, sizeof kUdma / sizeof *kUdma))
		return rc;
	if (const int rc = mt7921u_poll(d, MT_UWFDMA0_GLO_CFG, 1u << 3, 0, 1000)) /* RX DMA idle */
		return rc;
	static const Rmw kEvents[] = {
		{MT_UWFDMA0_GLO_CFG, 1u << 2, 0},
		{MT_WFDMA_HOST_CONFIG, 0, 1u << 6},
		{MT_UWFDMA0_GLO_CFG, 0, 1u << 2},
	};
	if (const int rc = run(d, kEvents, sizeof kEvents / sizeof *kEvents))
		return rc;
	return ep_rst_opt(d);
}

/* What a program that was stopped left in the pipe: gone before the ROM's first
 * answer is looked for in it. */
int drain(struct mt7921u_dev *d)
{
	std::vector<uint8_t> b(65536);
	for (int i = 0; i < 64; i++) {
		int got = 0;
		const int rc = mt76usb_bulk(d, d->ep_in, b.data(), static_cast<int>(b.size()), &got, 10);
		/* (on some hosts an idle endpoint's timeout reports a full buffer: mt76usb_rx_flush) */
		if (rc == LIBUSB_ERROR_TIMEOUT && (got <= 0 || got == static_cast<int>(b.size())))
			return 0;
		if (rc == LIBUSB_ERROR_TIMEOUT)
			continue;
		if (rc && rc != LIBUSB_ERROR_OVERFLOW)
			return MT7921U_EIO;
	}
	return MT7921U_ETIMEDOUT;
}

/* One command to the ROM. status: wait for the answer. */
int rom_cmd(struct mt7921u_dev *d, uint8_t cmd, const uint8_t *data, size_t n, int *status)
{
	d->seq = static_cast<uint8_t>(d->seq % 15 + 1);
	std::vector<uint8_t> f = mt7921u_frame(cmd, d->seq, data, n);
	int sent = 0;
	if (mt76usb_bulk(d, cmd == kCmdScatter ? d->ep_fwdl : d->ep_cmd, f.data(), static_cast<int>(f.size()), &sent, 3000) ||
	    sent != static_cast<int>(f.size()))
		return MT7921U_EIO;
	if (!status)
		return 0;
	std::vector<uint8_t> r(4096);
	for (const auto end = Clock::now() + std::chrono::seconds(3); Clock::now() < end;) {
		int got = 0;
		memset(r.data(), 0, 36); /* (a timeout can claim bytes that did not come: drain()) */
		const int rc = mt76usb_bulk(d, d->ep_in, r.data(), static_cast<int>(r.size()), &got, 500);
		if (rc && rc != LIBUSB_ERROR_TIMEOUT)
			return MT7921U_EIO;
		/* an answer can land just as the read is cancelled: it is here then, and nowhere else */
		if (got > 0 && mt7921u_reply(r.data(), static_cast<size_t>(got), d->seq, status))
			return 0;
	}
	return MT7921U_ETIMEDOUT;
}

/* mt76_connac_mcu_patch_sem_ctrl, taken and given back: a vendor ROM patch
 * would still hook the ROM functions a program calls. */
int rom_is_unpatched(struct mt7921u_dev *d)
{
	uint8_t get[4] = {1, 0, 0, 0}, release[4] = {0, 0, 0, 0};
	int status = kPatchSemBusy;
	for (int i = 0; i < 10 && status == kPatchSemBusy; i++) {
		if (i)
			mt76usb_usleep(10000);
		if (const int rc = rom_cmd(d, kCmdPatchSem, get, 4, &status))
			return rc;
	}
	if (status == kPatchLoaded)
		return MT7921U_EPATCHED;
	if (status != kPatchSemTaken)
		return MT7921U_EPROTO;
	if (const int rc = rom_cmd(d, kCmdPatchSem, release, 4, &status))
		return rc;
	return status == kPatchReleased ? 0 : MT7921U_EPROTO;
}

} // namespace

/* mt7921_mcu_fill_message's envelope: SDIO/USB header, TXD, connac2 MCU header.
 * A piece of a download has the first alone. */
std::vector<uint8_t> mt7921u_frame(uint8_t cmd, uint8_t seq, const uint8_t *data, size_t n)
{
	const size_t head = cmd == kCmdScatter ? 0 : 64, body = head + n;
	std::vector<uint8_t> f(((4 + body + 3) & ~size_t{3}) + 4);
	put32(&f[0], static_cast<uint32_t>(body));
	if (head) {
		uint8_t *h = &f[4];
		put32(h, static_cast<uint32_t>(body) | 0x41000000); /* TXD0: a command, to the MCU's queue */
		put32(h + 4, 0x80010000);
		h[32] = static_cast<uint8_t>(body - 32);
		h[33] = static_cast<uint8_t>((body - 32) >> 8);
		h[35] = 0x80; /* pq_id */
		h[36] = cmd;
		h[37] = 0xa0; /* MCU_PKT_ID */
		h[38] = 3;    /* neither query nor set */
		h[39] = seq;
	}
	if (n)
		memcpy(&f[4 + head], data, n);
	return f;
}

bool mt7921u_reply(const uint8_t *r, size_t n, uint8_t seq, int *status)
{
	if (n < 36 || le32(r) >> 27 != 7 || r[29] != seq) /* RXD0 [31:27]: an event */
		return false;
	*status = r[32];
	return true;
}

const char *mt7921u_strerror(int err)
{
	switch (err) {
	case 0: return "ok";
	case MT7921U_EIO: return "USB transfer failed";
	case MT7921U_ETIMEDOUT: return "the chip did not answer in time";
	case MT7921U_EPROTO: return "the chip's boot ROM refused a command or the program";
	case MT7921U_EPATCHED: return "a vendor ROM patch is still in the chip: unplug the adapter and plug it back in";
	case MT7921U_ENODEV: return "not an MT7921AU";
	case MT7921U_EINVAL: return "invalid argument";
	case MT7921U_EBUSY: return "the adapter's Wi-Fi interface is in use";
	case MT7921U_ENOMEM: return "out of memory";
	}
	return "unknown error";
}

int mt7921u_rr(struct mt7921u_dev *d, uint32_t a, uint32_t *v) { return req(d, kTypeVendor, kReadExt, a, v, true); }
int mt7921u_wr(struct mt7921u_dev *d, uint32_t a, uint32_t v) { return req(d, kTypeVendor, kWriteExt, a, &v, false); }
int mt7921u_rmw(struct mt7921u_dev *d, uint32_t a, uint32_t clear, uint32_t set)
{
	uint32_t v;
	const int rc = mt7921u_rr(d, a, &v);
	return rc ? rc : mt7921u_wr(d, a, (v & ~clear) | set);
}
int mt7921u_poll(struct mt7921u_dev *d, uint32_t a, uint32_t mask, uint32_t val, unsigned ms)
{
	const auto end = Clock::now() + std::chrono::milliseconds(ms);
	for (;;) {
		const bool last = Clock::now() >= end;
		uint32_t v;
		if (const int rc = mt7921u_rr(d, a, &v))
			return rc;
		if ((v & mask) == val)
			return 0;
		if (last)
			return MT7921U_ETIMEDOUT;
		mt76usb_usleep(500);
	}
}

/* mt76u_set_endpoints: the roles go by the order of the descriptors in the
 * ff/ff/ff interface (Bluetooth is on others). */
static int find_interface(struct mt7921u_dev *d, int *found)
{
	struct libusb_config_descriptor *c = nullptr;
	if (libusb_get_active_config_descriptor(libusb_get_device(d->h), &c) || !c)
		return MT7921U_EIO;
	*found = -1;
	for (int i = 0; i < c->bNumInterfaces && *found < 0; i++) {
		if (c->interface[i].num_altsetting < 1)
			continue;
		const struct libusb_interface_descriptor &a = c->interface[i].altsetting[0];
		if (a.bInterfaceClass != 0xff || a.bInterfaceSubClass != 0xff || a.bInterfaceProtocol != 0xff)
			continue;
		uint8_t in[2] = {}, out[6] = {};
		int ni = 0, no = 0;
		for (int e = 0; e < a.bNumEndpoints; e++) {
			const struct libusb_endpoint_descriptor &ep = a.endpoint[e];
			if ((ep.bmAttributes & 3) != LIBUSB_TRANSFER_TYPE_BULK)
				continue;
			if (ep.bEndpointAddress & LIBUSB_ENDPOINT_IN) {
				if (ni < 2)
					in[ni] = ep.bEndpointAddress;
				ni++;
			} else {
				if (no < 6)
					out[no] = ep.bEndpointAddress;
				no++;
			}
		}
		if (ni == 2 && no == 6) {
			*found = a.bInterfaceNumber;
			d->ep_in = in[0], d->ep_cmd = out[0], d->ep_fwdl = out[1];
		}
	}
	libusb_free_config_descriptor(c);
	return *found < 0 ? MT7921U_ENODEV : 0;
}

int mt7921u_adopt(void *ctx, void *h, struct mt7921u_dev **dev)
{
	if (!h || !dev)
		return MT7921U_EINVAL;
	struct mt7921u_dev *d = new (std::nothrow) mt7921u_dev;
	if (!d)
		return MT7921U_ENOMEM;
	d->ctx = static_cast<libusb_context *>(ctx);
	d->h = static_cast<libusb_device_handle *>(h);
	int found = -1;
	if (const int rc = find_interface(d, &found)) {
		delete d;
		return rc;
	}
	(void)libusb_set_auto_detach_kernel_driver(d->h, 1); /* (not supported everywhere: the claim tells) */
	if (const int rc = libusb_claim_interface(d->h, found)) {
		delete d;
		return rc == LIBUSB_ERROR_BUSY ? MT7921U_EBUSY : MT7921U_EIO;
	}
	d->interface_number = found;
	mt76usb_state_init(d);
	uint32_t id = 0;
	int rc = mt7921u_rr(d, MT_HW_CHIPID, &id);
	if (!rc && (id & 0xffff) != 0x7961)
		rc = MT7921U_ENODEV;
	if (rc) {
		mt7921u_release(d);
		return rc;
	}
	*dev = d;
	return 0;
}

int mt7921u_release(struct mt7921u_dev *d)
{
	if (!d)
		return 0;
	libusb_release_interface(d->h, d->interface_number);
	mt76usb_state_destroy(d);
	const int stranded = d->transfers_stranded != 0;
	delete d; /* (an abandoned transfer's callback does not touch it: src/mt76usb/usb.cpp) */
	return stranded;
}

uint8_t mt7921u_ep_in(const struct mt7921u_dev *d) { return d->ep_in; }

/* mt792xu_wfsys_reset */
int mt7921u_reset(struct mt7921u_dev *d)
{
	if (const int rc = mt7921u_rmw(d, MT_UDMA_WLCFG_0, 0, MT_WL_RX_FLUSH))
		return rc;
	const int idle = mt7921u_poll(d, MT_UDMA_WLCFG_0, MT_WL_BUSY, 0, 1000); /* (reset it all the same) */
	if (idle && idle != MT7921U_ETIMEDOUT)
		return idle;
	if (const int rc = ep_rst_opt(d))
		return rc;
	if (const int rc = uhw_rmw(d, MT_WF_SUBSYS_RST, 0, 1))
		return rc;
	mt76usb_usleep(1000);
	if (const int rc = uhw_rmw(d, MT_WF_SUBSYS_RST, 1, 0))
		return rc;
	if (const int rc = uhw_wr(d, MT_UDMA_INFRA_STATUS_SEL, 0))
		return rc;
	for (int i = 0; i < 200; i++) {
		uint32_t v;
		if (const int rc = uhw_rr(d, MT_UDMA_INFRA_STATUS, &v))
			return rc;
		if (v & 1u << 22)
			return 0;
		mt76usb_usleep(1000);
	}
	return MT7921U_ETIMEDOUT;
}

int mt7921u_rom_up(struct mt7921u_dev *d)
{
	if (const int rc = mt7921u_reset(d))
		return rc;
	if (mt76usb_vendor_req(d, kPowerOn, kTypeVendor, 0, 1, nullptr, 0) < 0) /* mt792xu_mcu_power_on */
		return MT7921U_EIO;
	if (const int rc = mt7921u_poll(d, MT_CONN_ON_MISC, 1, 1, 500))
		return rc;
	if (const int rc = dma_init(d))
		return rc;
	if (const int rc = mt7921u_wr(d, MT_SWDEF_MODE, 0))
		return rc;
	if (const int rc = mt7921u_rmw(d, MT_UDMA_TX_QSEL, 0, 1u << 3))
		return rc;
	if (const int rc = drain(d))
		return rc;
	const uint8_t restart[4] = {1, 0, 0, 0}; /* mt76_connac_mcu_restart */
	if (const int rc = rom_cmd(d, kCmdPower, restart, 4, nullptr))
		return rc;
	if (const int rc = mt7921u_poll(d, MT_CONN_ON_MISC, 7, 1, 1000))
		return rc;
	return rom_is_unpatched(d);
}

int mt7921u_load(struct mt7921u_dev *d, uint32_t entry, const uint8_t *image, size_t size)
{
	if (!image || !size || static_cast<uint64_t>(size) > UINT32_MAX)
		return MT7921U_EINVAL;
	if (const int rc = mt7921u_wr(d, PDA_STATUS, 1u << 31))
		return rc;
	uint8_t dl[12];
	put32(dl, entry), put32(dl + 4, static_cast<uint32_t>(size)), put32(dl + 8, kDlNeedRsp);
	int status = 0;
	if (const int rc = rom_cmd(d, kCmdDownload, dl, sizeof dl, &status))
		return rc;
	if (status)
		return MT7921U_EPROTO;
	for (size_t at = 0; at < size;) {
		const size_t n = size - at < 4096 ? size - at : 4096;
		if (const int rc = rom_cmd(d, kCmdScatter, image + at, n, nullptr))
			return rc;
		at += n;
	}
	if (const int rc = mt7921u_poll(d, PDA_STATUS, ~0u, 0x25, 100))
		return rc == MT7921U_ETIMEDOUT ? MT7921U_EPROTO : rc; /* (it did not take all of it) */
	uint32_t err = 0;
	if (const int rc = mt7921u_rr(d, PDA_ERROR, &err))
		return rc;
	return err ? MT7921U_EPROTO : 0;
}

int mt7921u_start(struct mt7921u_dev *d, uint32_t entry)
{
	uint8_t s[8];
	put32(s, 1); /* FW_START_OVERRIDE */
	put32(s + 4, entry);
	return rom_cmd(d, kCmdStart, s, sizeof s, nullptr); /* (it jumps without an answer) */
}
