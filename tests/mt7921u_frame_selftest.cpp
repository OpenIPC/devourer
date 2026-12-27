/* Headless guard for the MT7921AU's ROM commands (src/mt7921u/boot.cpp): their
 * byte layout, pinned to mt7921_mcu_fill_message / mt76_connac2_mcu_txd, and
 * which events are taken for an answer. */
#include <cstdio>
#include <cstring>

#include "mt7921u/mt7921u.h"

static int failed;
static void check(bool ok, const char *what)
{
	if (!ok) {
		std::printf("FAIL: %s\n", what);
		failed++;
	}
}

int main()
{
	const uint8_t arg[4] = {1, 0, 0, 0};
	const auto f = mt7921u_frame(0x10, 5, arg, 4);
	uint8_t want[76] = {};
	const uint8_t head[] = {68, 0, 0, 0, 68, 0, 0, 0x41, 0, 0, 0x01, 0x80};
	const uint8_t mcu[] = {36, 0, 0, 0x80, 0x10, 0xa0, 3, 5};
	std::memcpy(want, head, sizeof head);
	std::memcpy(want + 36, mcu, sizeof mcu);
	want[68] = 1;
	check(f.size() == sizeof want && !std::memcmp(f.data(), want, sizeof want), "a command: header, TXD, MCU header, payload, zero tail");

	const uint8_t piece[5] = {9, 8, 7, 6, 5};
	const auto g = mt7921u_frame(0xee, 6, piece, 5);
	const uint8_t gw[16] = {5, 0, 0, 0, 9, 8, 7, 6, 5};
	check(g.size() == 16 && !std::memcmp(g.data(), gw, 16), "a download piece: its length, itself, padded to 4 and 4 more");

	uint8_t r[36] = {};
	r[3] = 7 << 3;
	r[29] = 5;
	r[32] = 2;
	int status = -1;
	check(mt7921u_reply(r, 36, 5, &status) && status == 2, "an answer and its status");
	check(!mt7921u_reply(r, 36, 4, &status), "another command's answer is not taken");
	check(!mt7921u_reply(r, 35, 5, &status), "a short one is not");
	r[3] = 2 << 3;
	check(!mt7921u_reply(r, 36, 5, &status), "a frame is not an event");
	if (!failed)
		std::puts("mt7921u_frame: ok");
	return failed != 0;
}
