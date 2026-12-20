// Headless guard for kestrel::ba_cam_words, the BA CAM entry encoder behind
// both the 8852C's BA_CAM H2C and the host's fallback write, and for the
// read-back masks SetBlockAckSession judges an arm by. The layouts are the
// vendor's FWCMD_H2C_BA_CAM_* (fwcmd_intf.h); the read-back case is what an 8852C firmware
// committed for the arm (2026-10-16, 8832CU, macid 63, entry 2), which
// differs from the host words in INIT_REQ, bit 2, the SSN and word 1's
// index, and must still count as holding.
#include <cstdint>
#include <cstdio>

#include "kestrel/KestrelBaCam.h"

namespace {

int failures = 0;

void expect(const char *what, uint32_t got, uint32_t want) {
  if (got != want) {
    std::printf("FAIL %s: got %08x want %08x\n", what, got, want);
    ++failures;
  }
}

void expect_true(const char *what, bool v) {
  if (!v) {
    std::printf("FAIL %s\n", what);
    ++failures;
  }
}

} // namespace

int main() {
  // 8852C arm: entry 2 (after BA_CAM_INIT's two), TID 0, macid 63, SSN 0.
  const auto c = kestrel::ba_cam_words(true, 2, 0, 63, 0, true);
  expect("8852C arm w0", c.w0, 0x00003f03u);
  expect("8852C arm w1", c.w1, 0x20000100u);

  // 8852C teardown: MACID and the index only.
  const auto ci = kestrel::ba_cam_words(false, 2, 7, 63, 0x123, true);
  expect("8852C clear w0", ci.w0, 0x00003f00u);
  expect("8852C clear w1", ci.w1, 0x20000000u);

  // 8852B arm: the index in w0 [3:2], nothing in w1; TID and SSN masked to
  // their fields.
  const auto b = kestrel::ba_cam_words(true, 1, 5, 63, 0xabc, false);
  expect("8852B arm w0", b.w0, 0xabc03f57u);
  expect("8852B arm w1", b.w1, 0u);
  const auto bm = kestrel::ba_cam_words(true, 0, 0x1f, 0, 0xf123, false);
  expect("8852B masked w0", bm.w0, 0x123000f3u);
  const auto bi = kestrel::ba_cam_words(false, 1, 5, 63, 0xabc, false);
  expect("8852B clear w0", bi.w0, 0x00003f04u);

  // The firmware-committed read-back of the 8852C arm holds; the teardown
  // and an entry for another TID or macid do not.
  expect_true("8852C committed entry holds",
              kestrel::ba_cam_holds(c, 0x00103f05u, 0x00000100u, true));
  expect_true("8852C invalid entry does not hold",
              !kestrel::ba_cam_holds(c, ci.w0, ci.w1, true));
  expect_true("8852C other TID does not hold",
              !kestrel::ba_cam_holds(c, 0x00103f15u, 0x00000100u, true));
  expect_true("8852C other macid does not hold",
              !kestrel::ba_cam_holds(c, 0x00103e05u, 0x00000100u, true));
  expect_true("8852C entry without STD_EN does not hold",
              !kestrel::ba_cam_holds(c, 0x00103f05u, 0u, true));
  // The 8852B has nothing in word 1 to compare.
  expect_true("8852B holds on word 0 alone",
              kestrel::ba_cam_holds(b, b.w0, 0xdeadbeefu, false));
  // The failed-read sentinel never holds an arm (VALID set, but TID and
  // MACID all ones).
  expect_true("all-ones read does not hold",
              !kestrel::ba_cam_holds(c, 0xffffffffu, 0xffffffffu, true));

  if (failures == 0)
    std::printf("kestrel_ba_cam: ok\n");
  return failures == 0 ? 0 : 1;
}
