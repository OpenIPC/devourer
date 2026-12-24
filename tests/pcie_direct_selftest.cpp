/* Headless guard for PcieTransport's direct mode (Config::direct): what it must
 * refuse, on a made-up sysfs device. It needs no root and no card. Given a file
 * of one 2 MiB huge page below 4 GiB, as root, it also breaks each thing the
 * checks look for and sees that bus mastering goes off. That a real chip keeps
 * to all this only a real chip can tell. Prints the failing case and exits
 * nonzero. */
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include <fcntl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "PcieDma88xx.h"
#include "PcieTransport.h"

namespace fs = std::filesystem;
using devourer::PcieTransport;

static int g_fail = 0;
static void check(bool ok, const char *what) {
  if (!ok) {
    ++g_fail;
    std::printf("FAIL: %s\n", what);
  }
}

static uint16_t command(const fs::path &config) {
  std::ifstream f(config, std::ios::binary);
  f.seekg(4);
  unsigned char b[2] = {0xFF, 0xFF};
  f.read(reinterpret_cast<char *>(b), 2);
  return static_cast<uint16_t>(b[0] | b[1] << 8);
}

static uint8_t *map(const fs::path &p, size_t n) {
  const int fd = open(p.c_str(), O_RDWR);
  void *m = mmap(nullptr, n, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
  close(fd);
  return m == MAP_FAILED ? nullptr : static_cast<uint8_t *>(m);
}

namespace devourer {
/* A direct-mode transport without a huge page: ordinary memory, whose physical
 * address is taken for 0. Its config space is the file `config`. */
struct PcieDma88xxTest {
  std::shared_ptr<PcieTransport> t;
  bool ok = false;

  PcieDma88xxTest(const Logger_t &logger, const fs::path &config) {
    const auto mem = [](size_t n) {
      void *m = mmap(nullptr, n, PROT_READ | PROT_WRITE,
                     MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
      return m == MAP_FAILED ? nullptr : static_cast<uint8_t *>(m);
    };
    PcieTransport::Config cfg;
    cfg.direct = true, cfg.iova_base = 0;
    t.reset(new PcieTransport(logger, cfg));
    t->_device = ::open(config.c_str(), O_RDWR);
    t->_mmio = mem(65536), t->_mmio_len = 65536;
    auto dma = std::make_unique<PcieDma88xx>(*t, logger, 4, 2048, 200);
    t->_slab_len = t->_slab_used = dma->slab_bytes();
    t->_slab = mem(t->_slab_len);
    ok = t->_device >= 0 && t->_mmio && t->_slab && dma->attach(t->_slab, 0);
    t->_dma = std::move(dma);
  }
  /* From here on config space can be read but not written. */
  void stuck(const fs::path &config) {
    close(t->_device);
    t->_device = ::open(config.c_str(), O_RDONLY);
  }
  void break_ring() { t->_mmio[0x338] = 0x08; }
  bool send() {
    uint8_t frame[64] = {};
    frame[5] = 0x12; /* QSEL_MGMT; nobody takes it off the ring */
    return t->tx_sync(0, frame, sizeof frame, 1) > 0;
  }
};
} // namespace devourer

/* Bus mastering that cannot be turned off during a bring-up: the throw alone
 * would leave a caller that goes on with DMA running and nothing checked. */
static void stuck_on(const Logger_t &logger, const fs::path &config,
                     const std::function<void()> &fresh) {
  for (const bool second : {true, false}) {
    fresh();
    devourer::PcieDma88xxTest x(logger, config);
    if (!x.ok)
      return check(false, "no memory to test with");
    x.t->hci_setup();
    if (second)
      check(x.send() && !x.t->dma_fault(), "a fault where there is none");
    else
      x.break_ring();
    x.stuck(config);
    bool threw = false;
    try {
      second ? x.t->hci_setup() : static_cast<void>(x.send());
    } catch (const std::runtime_error &) {
      threw = true;
    }
    check(threw && x.t->dma_fault() && !x.send(),
          second ? "stuck on at a second bring-up" : "stuck on at the first send");
  }
}

/* `open` opens the made-up card, whose registers are the file resource2. */
template <class Open>
static void faults(const Open &open, const fs::path &dev, const fs::path &slab) {
  uint8_t *reg = map(dev / "resource2", 65536), *mem = map(slab, 2u << 20);
  if (!reg || !mem)
    return check(false, "no memory to test with");
  const auto master = [&] { return (command(dev / "config") & 0x4) != 0; };
  uint8_t frame[64] = {};
  frame[5] = 0x12; /* QSEL_MGMT; nobody takes it off the ring: a timeout */
  const auto send = [&](auto &t) { return t->tx_sync(0, frame, sizeof frame, 1); };
  const auto due = [] { std::this_thread::sleep_for(std::chrono::milliseconds(60)); };

  if (auto t = open()) {
    check(!master(), "bus mastering on after Open");
    t->hci_setup();
    check(!master(), "bus mastering on before the first send");
    send(t);
    check(master() && !t->dma_fault(), "bus mastering not on after the first send");
    const uint32_t was = t->read32(0x338);
    t->write32(0x338, 0x1000);
    t->write32_wide(0x338, 0x1000);
    t->write8(0x383, 0x0F);
    t->write32(0x336, 0xFFFFFFFF); /* reaches into it */
    check(t->read32(0x338) == was && t->read8(0x383) == 0, "a ring register was written");
    t->write32(0x3E8, 0x1234);
    check(t->read32(0x3E8) == 0x1234, "another register was not written");
    due(), send(t);
    check(master() && !t->dma_fault(), "a fault where there is none");
    t->hci_setup(); /* a second bring-up */
    check(!master(), "bus mastering on during a second bring-up");
    send(t);
    check(master() && !t->dma_fault(), "no second bring-up");
  } else {
    check(false, "the made-up card was not opened");
  }
  check(!master(), "bus mastering on after the end");

  struct { const char *what; uint8_t *at; uint8_t with; } breaks[] = {
      {"RX ring base", reg + 0x338, 0x08}, {"RX ring base, high half", reg + 0x33C, 1},
      {"TX ring base", reg + 0x328, 0x08}, {"RX ring length", reg + 0x383, 0x0F},
      {"64-bit descriptors", reg + 0x383, 0x80},
      {"H2C ring length", reg + 0x1328, 0x01},
      {"RX descriptor", mem + 8 * 4096 + 8 * 32768 + 8 * 200 + 7, 0xFF},
      {"end of the page", mem + (2u << 20) - 9, 0}, {"bus mastering off", nullptr, 0}};
  for (const auto &b : breaks) {
    for (const bool early : {true, false}) { /* before the first send, or running */
      std::memset(reg, 0, 65536);
      auto t = open();
      if (!t || (early && !b.at)) {
        check(t != nullptr, "not opened again");
        continue;
      }
      t->hci_setup();
      if (!early)
        send(t);
      if (b.at)
        *b.at = static_cast<uint8_t>(*b.at ^ (b.with ? b.with : 0xFF));
      else {
        const uint16_t off = 0x2;
        t->cfg_write(4, &off, 2);
      }
      bool threw = false;
      due();
      try {
        send(t);
      } catch (const std::runtime_error &) {
        threw = true;
      }
      check(!master() && (early ? threw : t->dma_fault() && send(t) == -1), b.what);
      if (!early) {
        try {
          t->hci_setup();
          check(false, "set up again after a fault");
        } catch (const std::runtime_error &) {
        }
        t->rx_loop(0, 0, [](const uint8_t *, int) {}, [] { return false; }); /* returns */
      }
    }
  }
  if (auto t = open()) {
    t->hci_setup(), send(t);
    reg[0x3B7] = 0x0F; /* the RX write index: far outside */
    t->rx_loop(0, 0, [](const uint8_t *, int) {}, [] { return false; });
    check(!master() && t->dma_fault(), "RX index outside the ring");
  }
}

int main(int argc, char **argv) {
  char tmpl[] = "/tmp/devourer-direct-XXXXXX";
  const char *made = mkdtemp(tmpl);
  if (!made)
    return 1;
  const fs::path root = made, dev = root / "0000:09:00.0";
  fs::create_directories(dev);
  std::string cfgs(256, '\0');
  cfgs[0] = '\xec', cfgs[1] = '\x10', cfgs[2] = '\x22', cfgs[3] = '\xc8';
  cfgs[4] = 0x06; /* memory space and bus mastering on, as a driver left it */
  const auto fresh = [&] { std::ofstream(dev / "config", std::ios::binary) << cfgs; };
  fresh();
  std::ofstream(dev / "resource2") << "";
  fs::resize_file(dev / "resource2", 65536);
  const fs::path slab = root / "slab";
  std::ofstream(slab) << "";
  fs::resize_file(slab, 2u << 20); /* the right size, but no huge page */

  auto logger = std::make_shared<Logger>();
  PcieTransport::Config cfg;
  cfg.direct = true;
  cfg.direct_sysfs_root = root.string() + "/";
  cfg.direct_slab_file = slab.string();
  const auto cpu = [&](const char *flags) {
    std::ofstream(root / "cpuinfo") << "processor : 0\nflags\t\t: " << flags << "\n";
  };
  cpu("fpu sse2 smep smap sev sev_es"); /* a Steam Deck has the last two */
  cfg.direct_cpuinfo = (root / "cpuinfo").string();
  const auto open = [&] { return PcieTransport::Open("0000:09:00.0", logger, cfg); };

  check(!open(), "a slab file that is not a huge page was taken");
  check(!(command(dev / "config") & 0x4), "bus mastering on after a refusal");
  fresh();
  cfg.direct_slab_file = (root / "none").string();
  check(!open(), "a missing slab file was taken");
  check(!(command(dev / "config") & 0x4), "bus mastering on after a refusal");

  /* Refused before the card is touched. */
  fresh();
  for (const char *name : {"driver", "iommu_group"}) {
    fs::create_directory(dev / name);
    check(!open(), name);
    check(command(dev / "config") == 0x06, "a card that is not ours was changed");
    fs::remove(dev / name);
  }
  for (const char *flags : {"fpu sme sse2", "fpu tdx_guest", "fpu hypervisor"}) {
    cpu(flags);
    check(!open(), flags);
    check(command(dev / "config") == 0x06, "changed though memory may be encrypted");
  }
  fs::remove(root / "cpuinfo");
  check(!open(), "opened without knowing the CPU");
  check(command(dev / "config") == 0x06, "changed without knowing the CPU");
  cpu("fpu sse2 smep smap sev sev_es");
  cfgs[3] = '\xb8'; /* an RTL8822BE */
  fresh();
  check(!open(), "a card it was never tried on was taken");
  check(command(dev / "config") == 0x06, "a card it was never tried on was changed");
  check(!PcieTransport::Config{}.direct, "direct is not off by default");

  stuck_on(logger, dev / "config", fresh);

  if (argc > 1) {
    cfgs[3] = '\xc8';
    fresh();
    cfg.direct_slab_file = argv[1];
    faults(open, dev, argv[1]);
  }

  fs::remove_all(root);
  std::printf("pcie_direct_selftest: %s\n", g_fail ? "FAILED" : "ok");
  return g_fail ? 1 : 0;
}
