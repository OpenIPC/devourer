// Exercise the real responder methods without powering up a radio.
#include <cstdio>
#include <map>
#include <stdexcept>
#include "kestrel/RtlKestrelDevice.h"
#include "kestrel/MacRegAx.h"

namespace r = kestrel::reg;
constexpr uint32_t ba = r::BA_CAM_MEM_BASE + 2 * r::BA_CAM_ENT_SIZE;
constexpr uint32_t w5 = r::CMAC_TBL_MEM_BASE + 63 * r::CCTL_INFO_SIZE + 20;

struct KestrelResponderTest {
  static void ready(RtlKestrelDevice &dev) { dev._brought_up = true; }
};

// H2Cs go out but never commit, exercising the host fallback.
struct Window final : devourer::ITransport {
  std::map<uint32_t, uint32_t> words;
  uint32_t addr = 0;
  int writes = 0;
  bool fail_clear = false, drop_w6 = false;
  bool usb = true;
  bool is_usb() const override { return usb; }
  uint8_t read8(uint16_t) override { return 0; }
  uint16_t read16(uint16_t) override { return 0; }
  uint32_t read32(uint16_t) override { return 0; }
  bool write8(uint16_t, uint8_t) override { return true; }
  bool write16(uint16_t, uint16_t) override { return true; }
  bool write32(uint16_t reg, uint32_t v) override {
    if (reg == r::R_AX_FILTER_MODEL_ADDR)
      addr = v;
    return true;
  }
  bool try_read32_wide(uint32_t, uint32_t &v) override {
    if (addr == ba && fail_clear)
      throw std::runtime_error("injected read failure");
    v = words[addr];
    return true;
  }
  bool write32_wide(uint32_t, uint32_t v) override {
    ++writes;
    if (!(drop_w6 && addr == w5 + 4))
      words[addr] = v;
    // Report failure even when the store landed.
    return addr != w5 && addr != w5 + 4 && addr != ba && addr != ba + 4;
  }
  bool write_bytes(uint16_t, const uint8_t *, size_t) override { return true; }
  bool tx_async(uint8_t, uint8_t *, size_t, unsigned) override { return true; }
  int tx_sync(uint8_t, uint8_t *, size_t len, int) override {
    return static_cast<int>(len);
  }
  void rx_loop(int, int, const std::function<void(const uint8_t *, int)> &,
               const std::function<bool()> &) override {}
};

#define CHECK(x) do { if (!(x)) { std::puts("FAIL " #x); return 1; } } while (0)

int main() {
  auto bus = std::make_shared<Window>();
  auto log = std::make_shared<Logger>();
  RtlKestrelDevice dev(RtlAdapter(bus, log), log, kestrel::ChipVariant::C8852C);
  KestrelResponderTest::ready(dev);
  const devourer::MacAddr own{{2, 0, 0, 0, 0, 2}}, peer{{2, 0, 0, 0, 0, 3}};
  {
    auto pcie = std::make_shared<Window>();
    pcie->usb = false;
    RtlKestrelDevice ce(RtlAdapter(pcie, log), log, kestrel::ChipVariant::C8852C);
    KestrelResponderTest::ready(ce);
    CHECK(ce.SetAckResponder(own));
    CHECK(!pcie->words.count(w5) && !pcie->words.count(w5 + 4));
    CHECK(!ce.SetBlockAckSession(peer, 0, 0));
    ce.ClearAckResponder();
  }
  bus->words[w5] = 0x1234;
  bus->drop_w6 = true;
  CHECK(!dev.SetAckResponder(own));
  CHECK(bus->words[w5] == 0x1234);
  bus->drop_w6 = false;
  CHECK(dev.SetAckResponder(own));
  CHECK(dev.SetBlockAckSession(peer, 0, 4095));
  CHECK(bus->words[ba] >> 20 == 4095);
  const int writes = bus->writes;
  CHECK(!dev.SetBlockAckSession(peer, 0, 4096));
  CHECK(bus->writes == writes);
  bus->fail_clear = true;
  dev.ClearAckResponder();
  CHECK(bus->words[ba] & 1u);
  bus->fail_clear = false;
  dev.ClearAckResponder();
  CHECK(!(bus->words[ba] & 1u));
  return 0;
}
