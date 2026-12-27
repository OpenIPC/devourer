/* mt7921uprobe - src/mt7921u on an adapter: adopt, ROM up, and optionally load
 * and start a program and wait for a word of its. Talks to the C API only.
 *
 *   mt7921uprobe                                    adopt, reset, ROM up
 *   mt7921uprobe IMAGE ENTRY                        and load IMAGE (a raw file) to ENTRY
 *   mt7921uprobe IMAGE ENTRY start [ADDR VALUE]     and start it; wait up to 3 s for VALUE at ADDR
 *
 * Numbers as in C (0x...). IMAGE ends with the checksum word the chip verifies.
 * The adapter is reset at the end, which stops the program. Exit code 0: every
 * step asked for worked. */
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#if defined(__has_include)
#  if __has_include(<libusb.h>)
#    include <libusb.h>
#  else
#    include <libusb-1.0/libusb.h>
#  endif
#else
#  include <libusb-1.0/libusb.h>
#endif

#include "mt7921u/mt7921u.h"

using Clock = std::chrono::steady_clock;

static bool step(const char *what, int rc, Clock::time_point since)
{
	std::printf("%-8s %s (%.1f ms)\n", what, mt7921u_strerror(rc),
	            std::chrono::duration<double, std::milli>(Clock::now() - since).count());
	return rc == 0;
}

static bool number(const char *s, uint32_t *v)
{
	char *end = nullptr;
	const unsigned long long x = std::strtoull(s, &end, 0);
	*v = static_cast<uint32_t>(x);
	return end != s && !*end && x <= 0xffffffffull;
}

static bool read_file(const char *path, std::vector<uint8_t> *out)
{
	std::FILE *f = std::fopen(path, "rb");
	if (!f)
		return false;
	uint8_t b[4096];
	for (size_t n; (n = std::fread(b, 1, sizeof b, f)) > 0;)
		out->insert(out->end(), b, b + n);
	const bool ok = !std::ferror(f);
	std::fclose(f);
	return ok && !out->empty();
}

static bool probe(struct mt7921u_dev *d, const std::vector<uint8_t> &image, uint32_t entry, bool start,
                  bool wait, uint32_t addr, uint32_t value)
{
	auto t = Clock::now();
	if (!step("ROM up", mt7921u_rom_up(d), t))
		return false;
	if (image.empty())
		return true;
	t = Clock::now();
	if (!step("load", mt7921u_load(d, entry, image.data(), image.size()), t))
		return false;
	if (!start)
		return true;
	t = Clock::now();
	if (!step("start", mt7921u_start(d, entry), t))
		return false;
	return !wait || step("running", mt7921u_poll(d, addr, 0xffffffffu, value, 3000), t);
}

int main(int argc, char **argv)
{
	std::vector<uint8_t> image;
	uint32_t entry = 0, addr = 0, value = 0;
	const bool start = argc >= 4, wait = argc == 6;
	if (argc == 2 || argc == 5 || argc > 6 || (argc >= 3 && !number(argv[2], &entry)) ||
	    (start && std::strcmp(argv[3], "start")) || (wait && (!number(argv[4], &addr) || !number(argv[5], &value)))) {
		std::fprintf(stderr, "usage: %s [IMAGE ENTRY [start [ADDR VALUE]]]\n", argv[0]);
		return 2;
	}
	if (argc >= 3 && !read_file(argv[1], &image)) {
		std::fprintf(stderr, "%s: cannot read it, or it is empty\n", argv[1]);
		return 2;
	}

	libusb_context *ctx = nullptr;
	if (libusb_init(&ctx))
		return 1;
	libusb_device_handle *h = libusb_open_device_with_vid_pid(ctx, MT7921U_VID, MT7921U_PID);
	if (!h) {
		std::fprintf(stderr, "no MT7921AU (%04x:%04x), or no permission to open it\n", MT7921U_VID, MT7921U_PID);
		libusb_exit(ctx);
		return 1;
	}
	struct mt7921u_dev *d = nullptr;
	auto t = Clock::now();
	bool ok = step("adopt", mt7921u_adopt(ctx, h, &d), t);
	if (ok) {
		ok = probe(d, image, entry, start, wait, addr, value);
		t = Clock::now();
		ok = step("reset", mt7921u_reset(d), t) && ok;
		if (mt7921u_release(d)) {
			std::fprintf(stderr, "a transfer is stuck: the handle is left open\n");
			return 1;
		}
	}
	libusb_close(h);
	libusb_exit(ctx);
	return ok ? 0 : 1;
}
