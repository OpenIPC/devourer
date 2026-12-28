/* src/mt7921u against a scripted MT7921AU behind mt76usb_io_hook, headless:
 * how registers are asked for, the reset and DMA sequence write by write, which
 * endpoint gets what, a download's pieces, the patch semaphore's answers, and
 * what an unplug or a refusal comes back as. */
#include <cstdio>
#include <cstring>
#include <map>
#include <utility>
#include <vector>

#include "internal.h"

static int failed;
static void check(bool ok, const char *what)
{
	if (!ok) {
		std::printf("FAIL: %s\n", what);
		failed++;
	}
}

static uint32_t le32(const uint8_t *p)
{
	return p[0] | p[1] << 8 | p[2] << 16 | static_cast<uint32_t>(p[3]) << 24;
}

enum { kIn = 0x84, kCmd = 0x08, kFwdl = 0x04 };

struct Chip {
	std::map<uint32_t, uint32_t> reg;
	std::vector<std::pair<uint32_t, uint32_t>> writes;
	std::vector<uint8_t> sem;       /* answers to "get", the last repeats */
	std::vector<size_t> pieces;     /* payload bytes of each scatter transfer */
	std::vector<uint8_t> image, reply;
	uint32_t entry = 0, length = 0, mode = 0, started = 0;
	unsigned transfers = 0, gets = 0, releases = 0, bad = 0;
	uint8_t release_status = 3, download_status = 0;
	uint32_t pda_error = 0;
	bool late_replies = false;      /* each answer comes with the timeout's error code */
	bool swallow = false;           /* the download never completes */
	bool gone = false, gone_after_image = false;

	int ctrl(uint8_t type, uint8_t req, uint16_t val, uint16_t idx, uint8_t *data, uint16_t len)
	{
		transfers++;
		if (gone)
			return LIBUSB_ERROR_NO_DEVICE;
		const uint32_t a = static_cast<uint32_t>(val) << 16 | idx;
		if (type == 0x5f && req == 0x04) { /* power on: value 0, index 1, no data */
			bad += a != 1 || len;
			reg[0x7c0600f0] = 1;
			return 0;
		}
		const bool uhw = (type & 0x7f) == 0x5e, in = type & 0x80;
		if (len != 4 || (!uhw && (type & 0x7f) != 0x5f) || req != (uhw ? (in ? 0x01 : 0x02) : (in ? 0x63 : 0x66))) {
			bad++;
			return LIBUSB_ERROR_PIPE;
		}
		/* the host wrapper's requests are for these alone */
		bad += uhw != (a == 0x74011890 || a == 0x70002600 || a == 0x74000a20 || a == 0x74000a24);
		if (in) {
			const uint32_t v = reg[a];
			for (int i = 0; i < 4; i++)
				data[i] = static_cast<uint8_t>(v >> (8 * i));
			return 4;
		}
		const uint32_t v = le32(data);
		writes.push_back({a, v});
		if (a == 0x70002600 && !(v & 1) && (reg[a] & 1))
			reg[0x74000a20] = 1u << 22; /* out of reset: init done */
		reg[a] = v;
		return 4;
	}

	void answer(uint8_t seq, uint8_t status)
	{
		reply.assign(36, 0);
		reply[3] = 7 << 3;
		reply[29] = seq;
		reply[32] = status;
	}

	int bulk(uint8_t ep, uint8_t *buf, int len, int *n)
	{
		transfers++;
		*n = 0;
		if (gone)
			return LIBUSB_ERROR_NO_DEVICE;
		if (ep == kIn) {
			if (reply.empty())
				return LIBUSB_ERROR_TIMEOUT;
			std::memcpy(buf, reply.data(), reply.size());
			*n = static_cast<int>(reply.size());
			reply.clear();
			return late_replies ? LIBUSB_ERROR_TIMEOUT : 0;
		}
		*n = len;
		const size_t body = le32(buf);
		bad += static_cast<size_t>(len) != ((4 + body + 3) & ~size_t{3}) + 4;
		if (ep == kFwdl) {
			pieces.push_back(body);
			image.insert(image.end(), buf + 4, buf + 4 + body);
			if (image.size() == length && !swallow) {
				reg[0x54000808] = 0x25;
				reg[0x54000814] = pda_error;
			}
			gone = gone_after_image && image.size() == length;
			return 0;
		}
		const uint8_t cmd = buf[4 + 36], seq = buf[4 + 39], *p = buf + 4 + 64;
		if (ep != kCmd || body < 64) {
			bad++;
			return 0;
		}
		switch (cmd) {
		case 0x04: /* power: no answer */
			bad += body != 68 || le32(p) != 1;
			break;
		case 0x10: /* the patch semaphore */
			if (p[0]) {
				answer(seq, sem[gets < sem.size() ? gets : sem.size() - 1]);
				gets++;
			} else {
				answer(seq, release_status);
				releases++;
			}
			break;
		case 0x01:
			entry = le32(p), length = le32(p + 4), mode = le32(p + 8);
			answer(seq, download_status);
			break;
		case 0x02: /* start: no answer */
			bad += body != 72 || le32(p) != 1;
			started = le32(p + 4);
			break;
		default:
			bad++;
		}
		return 0;
	}
};

static int ctrl(void *u, uint8_t type, uint8_t req, uint16_t val, uint16_t idx, uint8_t *data, uint16_t len)
{
	return static_cast<Chip *>(u)->ctrl(type, req, val, idx, data, len);
}
static int bulk(void *u, uint8_t ep, uint8_t *buf, int len, int *n, unsigned)
{
	return static_cast<Chip *>(u)->bulk(ep, buf, len, n);
}

struct Bench {
	Chip c;
	mt76usb_io_hook hook{ctrl, bulk, &c};
	mt7921u_dev d;
	explicit Bench(std::vector<uint8_t> sem = {2})
	{
		c.sem = std::move(sem);
		d.io_hook = &hook;
		d.ep_in = kIn, d.ep_cmd = kCmd, d.ep_fwdl = kFwdl;
	}
};

/* What mt7921u_rom_up writes to a chip whose registers all read 0. By mt76:
 * mt792xu_wfsys_reset, mt792xu_dma_init, then mt7921u_mcu_init up to the first command. */
static const std::pair<uint32_t, uint32_t> kRomUp[] = {
	{0x74000018, 0x00080000}, {0x74011890, 0}, {0x70002600, 1}, {0x70002600, 0}, {0x74000a24, 0},
	{0x7c024600, 0x00800004}, {0x7c024604, 0x00c00004}, {0x7c024608, 0x01000004}, {0x7c02460c, 0x01400004},
	{0x7c024610, 0x01800004}, {0x7c024640, 0x02800004}, {0x7c024644, 0x02c00004},
	{0x7c024208, 0}, {0x7c024208, 0x10200205},
	{0x7c026010, 0xffe00000}, {0x7c02600c, 0}, {0x7c02601c, 1},
	{0x7c026020, 0x0fff0003}, {0x7c026024, 0x0fff0003}, {0x7c026028, 0x0fff0003}, {0x7c02602c, 0x0fff0003},
	{0x7c026030, 0x0fff0003}, {0x7c026034, 0}, {0x7c026038, 0}, {0x7c02603c, 0}, {0x7c026040, 0}, {0x7c026044, 0},
	{0x7c026048, 0}, {0x7c02604c, 0}, {0x7c026050, 0}, {0x7c026054, 0}, {0x7c026058, 0}, {0x7c02605c, 0},
	{0x7c026060, 0x32013201}, {0x7c026064, 0x32013201}, {0x7c026068, 0x55555444}, {0x7c02606c, 0x55555444},
	{0x7c026070, 0x76540132}, {0x7c026074, 0xfedcba98},
	{0x54000120, 2}, {0x74000018, 0}, {0x74000018, 0x00d40000}, {0x7400000c, 0x00c35000}, {0x74000018, 0x00d50000},
	{0x74000018, 0x00d50000}, {0x7400000c, 0x00c35000},
	{0x7c024208, 0x10200201}, {0x7c027030, 0x40}, {0x7c024208, 0x10200205}, {0x74011890, 0},
	{0x0041f23c, 0}, {0x74000008, 8},
};

int main()
{
	{
		Bench b;
		uint32_t v = 0;
		b.c.reg[0x83000124] = 0x89abcdef;
		check(mt7921u_rr(&b.d, 0x83000124, &v) == 0 && v == 0x89abcdef, "a register is read by chip address, little-endian");
		check(mt7921u_rmw(&b.d, 0x83000124, 0xff, 0x12) == 0 && b.c.reg[0x83000124] == 0x89abcd12, "read, change, write");
		check(mt7921u_poll(&b.d, 0x83000124, 0xff, 0x34, 5) == MT7921U_ETIMEDOUT, "a poll that is not met times out");
		b.c.gone = true;
		check(mt7921u_poll(&b.d, 0x83000124, 0xff, 0x34, 1000) == MT7921U_EIO, "a poll of an unplugged adapter is EIO");
		check(!b.c.bad, "every request as the chip takes it");
	}
	{
		Bench b;
		check(mt7921u_rom_up(&b.d) == 0, "ROM up");
		const size_t n = sizeof kRomUp / sizeof *kRomUp;
		check(b.c.writes.size() == n, "ROM up: the number of writes");
		for (size_t i = 0; i < n && i < b.c.writes.size(); i++)
			if (b.c.writes[i] != kRomUp[i]) {
				std::printf("FAIL: write %zu: %08x = %08x, not %08x = %08x\n", i, b.c.writes[i].first,
				            b.c.writes[i].second, kRomUp[i].first, kRomUp[i].second);
				failed++;
				break;
			}
		check(b.c.gets == 1 && b.c.releases == 1 && !b.c.bad, "the patch semaphore is taken and given back");
	}
	{
		Bench b({1});
		check(mt7921u_rom_up(&b.d) == MT7921U_EPATCHED && b.c.gets == 1, "a loaded patch is EPATCHED");
		Bench busy({0, 0, 2});
		check(mt7921u_rom_up(&busy.d) == 0 && busy.c.gets == 3 && busy.c.releases == 1, "a busy semaphore is asked for again");
		Bench stuck({0});
		check(mt7921u_rom_up(&stuck.d) == MT7921U_EPROTO && stuck.c.gets == 10, "one that stays busy is EPROTO, not a patch");
		Bench odd({7});
		check(mt7921u_rom_up(&odd.d) == MT7921U_EPROTO, "an unknown answer is EPROTO");
		Bench held;
		held.c.release_status = 0;
		check(mt7921u_rom_up(&held.d) == MT7921U_EPROTO, "a semaphore that is not given back is EPROTO");
		Bench late;
		late.c.late_replies = true;
		check(mt7921u_rom_up(&late.d) == 0 && late.c.gets == 1, "an answer that lands as its read times out is taken");
	}

	std::vector<uint8_t> image(4096 * 2 + 1001);
	for (size_t i = 0; i < image.size(); i++)
		image[i] = static_cast<uint8_t>(i * 7 + (i >> 8));
	{
		Bench b;
		check(mt7921u_load(&b.d, 0x00915000, image.data(), image.size()) == 0, "load");
		check(b.c.entry == 0x00915000 && b.c.length == image.size() && b.c.mode == 0x80000000, "the download's address, length and mode");
		check(b.c.pieces == std::vector<size_t>{4096, 4096, 1001} && b.c.image == image, "in pieces of 4 KiB, whole");
		check(b.c.writes.size() == 1 && b.c.writes[0].first == 0x54000808 && b.c.writes[0].second == 0x80000000, "the arrival status is cleared first");
		check(mt7921u_start(&b.d, 0x00915000) == 0 && b.c.started == 0x00915000 && !b.c.bad, "start");
	}
	{
		Bench b;
		check(mt7921u_load(&b.d, 0, nullptr, 16) == MT7921U_EINVAL, "no image is EINVAL");
		check(mt7921u_load(&b.d, 0, image.data(), 0) == MT7921U_EINVAL, "an empty one is EINVAL");
		if (sizeof(size_t) > 4)
			check(mt7921u_load(&b.d, 0, image.data(), static_cast<size_t>(0x100000000ull)) == MT7921U_EINVAL, "4 GiB is EINVAL");
		check(b.c.transfers == 0, "and nothing was sent");
	}
	{
		Bench refused, sum, lost, unplugged;
		refused.c.download_status = 1;
		check(mt7921u_load(&refused.d, 0, image.data(), image.size()) == MT7921U_EPROTO && refused.c.pieces.empty(), "a refused download is EPROTO");
		sum.c.pda_error = 1;
		check(mt7921u_load(&sum.d, 0, image.data(), image.size()) == MT7921U_EPROTO, "a wrong checksum is EPROTO");
		lost.c.swallow = true;
		check(mt7921u_load(&lost.d, 0, image.data(), image.size()) == MT7921U_EPROTO, "an incomplete download is EPROTO");
		unplugged.c.gone_after_image = true;
		check(mt7921u_load(&unplugged.d, 0, image.data(), image.size()) == MT7921U_EIO, "an unplug while waiting for it is EIO");
	}
	if (!failed)
		std::puts("mt7921u_wire: ok");
	return failed != 0;
}
