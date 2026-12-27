#include "PcieTransport.h"

/* Linux-only (vfio). Compiled only when DEVOURER_PCIE=ON — the CMake option is
 * gated on Linux. */

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <thread>

#include <fcntl.h>
#include <linux/io_uring.h>
#include <linux/magic.h>
#include <linux/vfio.h>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/uio.h>
#include <sys/mman.h>
#include <sys/vfs.h>
#include <unistd.h>

#include "Event.h"
#if defined(DEVOURER_HAVE_JAGUAR2_8821C) || defined(DEVOURER_HAVE_JAGUAR2_8822B) || \
    defined(DEVOURER_HAVE_JAGUAR3_8822C)
#include "PcieDma88xx.h"
#endif
#if defined(DEVOURER_HAVE_KESTREL_8852C) || defined(DEVOURER_HAVE_KESTREL_8852B)
#include "PcieDmaAx.h"
#endif

namespace devourer {

namespace {
constexpr uint16_t kPciDidRtl8852ce = 0xC852;
constexpr uint16_t kPciDidRtl8852be = 0xB852;
/* RTL8821CE (rtw8821ce.c) — the one part whose PCIe completion timeout rtw88
 * disables (rtw_pci_phy_cfg). */
constexpr uint16_t kPciDidRtl8821ce = 0xC821;
constexpr uint16_t kPciDidRtl8822ce = 0xC822;
constexpr uint16_t kPciDidRtl8821ceAlt = 0xB821;
} /* namespace */

namespace {
/* The unused end of the direct mode's page: at least the longest packet the
 * chip can name (14 bits), several times over, and what it is filled with. */
constexpr size_t kTailMin = 64u << 10;
constexpr uint64_t kTail = 0xA5C3F00DD00F3C5Aull;

/* The physical address behind va, page-aligned; 0 if it cannot be told. `fd` is
 * /proc/self/pagemap, opened with the rights to see it. */
uint64_t phys_of(int fd, const void *va) {
  uint64_t e = 0;
  const auto a = reinterpret_cast<uintptr_t>(va);
  const ssize_t n = pread(fd, &e, 8, static_cast<off_t>(a / 4096 * 8));
  if (n != 8 || !(e >> 63)) /* present */
    return 0;
  return (e & ((1ull << 55) - 1)) * 4096; /* 0 without CAP_SYS_ADMIN */
}

/* Is a physical address, as this kernel sees it, what the chip has to be given,
 * and does the chip see what the CPU writes there? Not in a guest, and not with
 * memory encryption: the chip would read its descriptors as ciphertext, and
 * nothing here could tell. The CPU flags decide: Linux drops `sme` where the
 * firmware or the kernel has it off (early_detect_mem_encrypt, read in v6.18 and
 * v7.0; an older kernel may keep it when only the kernel has it off, which
 * refuses more). `sev` is no reason: a host that could run encrypted guests has
 * it, the Steam Deck too, and such a guest has `hypervisor`. Unknown is no. */
bool plain_memory(const std::string &cpuinfo) {
  std::ifstream f(cpuinfo);
  for (std::string line; std::getline(f, line);) {
    if (line.rfind("flags", 0) != 0)
      continue;
    std::istringstream words(line);
    for (std::string w; words >> w;)
      if (w == "sme" || w == "tdx_guest" || w == "hypervisor")
        return false;
    return true;
  }
  return false;
}
} /* namespace */

std::shared_ptr<PcieTransport> PcieTransport::Open(const std::string &bdf,
                                                   Logger_t logger) {
  return Open(bdf, std::move(logger), Config{});
}

std::shared_ptr<PcieTransport> PcieTransport::Open(const std::string &bdf,
                                                   Logger_t logger,
                                                   const Config &cfg) {
  std::shared_ptr<PcieTransport> t(new PcieTransport(logger, cfg));
  t->_bdf = bdf;
  if (cfg.direct) {
    t->_cfg.use_msi = false; /* vfio's */
    if (cfg.rx_ring_len > 128) {
      t->_cfg.rx_ring_len = 128; /* what the one huge page has room for */
      logger->info("PcieTransport: direct: RX ring of 128, not {}",
                   cfg.rx_ring_len);
    }
  }
  if (!(cfg.direct ? t->open_direct(bdf) : t->open_vfio(bdf)))
    return nullptr;
  if (!t->map_bar2())
    return nullptr;
  if (!t->setup_config_space())
    return nullptr;
  if (!t->select_dma_plane())
    return nullptr;
  if (!t->init_dma())
    return nullptr;
  /* direct: only once the ring registers point into the slab, see
   * setup_trx_rings and start_dma. Until then they hold what the kernel driver left. */
  if (!cfg.direct && !t->enable_bus_master())
    logger->warn("PcieTransport: could not turn bus mastering on");
  if (t->_cfg.use_msi && t->_dma->uses_msi() && !t->setup_msi())
    logger->warn("PcieTransport: MSI setup failed — RX falls back to polling");
  logger->info("PcieTransport: {} ready ({} plane, BAR2 {} KiB, DMA slab {} "
               "KiB @ IOVA 0x{:x}, RX {})",
               bdf, t->_dma->name(), t->_mmio_len / 1024, t->_slab_len / 1024,
               t->_cfg.iova_base,
               t->_msi_evt >= 0 ? "MSI+eventfd" : "polled");
  return t;
}

bool PcieTransport::disable_bus_master() {
  uint16_t cmd = 0;
  bool ok = cfg_read(0x04, &cmd, 2);
  if (ok) {
    cmd = static_cast<uint16_t>(cmd & ~0x4);
    ok = cfg_write(0x04, &cmd, 2) && cfg_read(0x04, &cmd, 2);
  }
  /* time for what was on its way */
  std::this_thread::sleep_for(std::chrono::milliseconds(2));
  if (!ok || (cmd & 0x4)) { /* also a card that is gone: all ones */
    _logger->error("PcieTransport: bus mastering is not known to be off");
    return false;
  }
  return true;
}

const char *PcieTransport::check_slab() {
  if (phys_of(_pagemap_fd, _slab) != _cfg.iova_base)
    return "the page has moved";
  for (size_t i = _slab_used; i < _slab_len; i += 8) {
    uint64_t v;
    memcpy(&v, _slab + i, 8);
    if (v != kTail)
      return "the chip wrote past its buffers";
  }
  return nullptr;
}

const char *PcieTransport::check_direct(bool running) {
  if (const char *what = check_slab())
    return what;
  uint16_t cmd = 0;
  if (!cfg_read(0x04, &cmd, 2) || cmd == 0xFFFF)
    return "the card does not answer";
  if (running != ((cmd & 0x4) != 0))
    return running ? "bus mastering went off" : "bus mastering is on";
  if (!_dma->rings_within(_cfg.iova_base, _slab_len))
    return "ring registers or descriptors are not what was set up";
  return nullptr;
}

void PcieTransport::direct_fault(const char *what) {
  std::lock_guard<std::mutex> lk(_direct_mu);
  fault_locked(what);
}

void PcieTransport::fault_locked(const char *what) {
  _dma_on.store(false);
  const bool off = disable_bus_master();
  if (!_fault.exchange(true))
    _logger->error("PcieTransport: direct: DMA FAULT: {}. Bus mastering {}", what,
                   off ? "turned off" : "NOT known to be off");
}

void PcieTransport::direct_tick() {
  if (!_dma_on.load(std::memory_order_acquire))
    return;
  const int64_t now = std::chrono::steady_clock::now().time_since_epoch() /
                      std::chrono::nanoseconds(1);
  if (now < _next_check_ns.load(std::memory_order_relaxed))
    return;
  std::unique_lock<std::mutex> lk(_direct_mu, std::try_to_lock);
  if (!lk || !_dma_on.load())
    return;
  if (const char *what = check_direct(true))
    fault_locked(what);
  _checks.fetch_add(1, std::memory_order_relaxed);
  _next_check_ns.store(now + 50'000'000, std::memory_order_relaxed);
}

void PcieTransport::setup_trx_rings() {
  if (!_cfg.direct) {
    _dma->setup_rings();
    return;
  }
  std::lock_guard<std::mutex> lk(_direct_mu);
  _dma_on.store(false);
  _start_dma = false;
  if (!disable_bus_master()) {
    /* for good, also for a caller that goes on after the throw */
    fault_locked("bus mastering did not go off");
    throw std::runtime_error("PCIe direct: bus mastering is stuck on");
  }
  if (_fault.load())
    throw std::runtime_error("PCIe direct: stopped by an earlier DMA fault");
  _dma->setup_rings();
  if (const char *what = check_direct(false)) {
    if (!disable_bus_master())
      fault_locked(what);
    throw std::runtime_error(std::string("PCIe direct: ") + what);
  }
  _start_dma = true;
}

bool PcieTransport::enable_bus_master() {
  uint16_t cmd = 0;
  if (!cfg_read(0x04, &cmd, 2) || cmd == 0xFFFF)
    return false;
  cmd |= 0x4 /* MASTER */;
  if (_cfg.direct)
    cmd |= 0x400; /* no INTx: nobody would answer it */
  return cfg_write(0x04, &cmd, 2);
}

bool PcieTransport::select_dma_plane() {
  switch (_pci_did) {
  case kPciDidRtl8852ce:
#if defined(DEVOURER_HAVE_KESTREL_8852C)
    _dma = std::make_unique<PcieDmaAx>(*this, _logger, _cfg.rx_poll_us,
                                       AxDie::C8852C);
    return true;
#else
    _logger->error("PcieTransport: RTL8852CE ({:04x}:{:04x}) needs "
                   "DEVOURER_KESTREL_8852C=ON",
                   _pci_vid, _pci_did);
    return false;
#endif
  case kPciDidRtl8852be:
#if defined(DEVOURER_HAVE_KESTREL_8852B)
    /* The 8852B die's older AX PCIe DMA engine: same plane class, its own
     * channel set / register bank / WD layout. */
    _dma = std::make_unique<PcieDmaAx>(*this, _logger, _cfg.rx_poll_us,
                                       AxDie::C8852B);
    return true;
#else
    _logger->error("PcieTransport: RTL8852BE ({:04x}:{:04x}) needs "
                   "DEVOURER_KESTREL_8852B=ON",
                   _pci_vid, _pci_did);
    return false;
#endif
  default:
#if defined(DEVOURER_HAVE_JAGUAR2_8821C) || defined(DEVOURER_HAVE_JAGUAR2_8822B) || \
    defined(DEVOURER_HAVE_JAGUAR3_8822C)
    /* The HalMAC 88xx ring plane (RTL8821CE, RTL8822BE and RTL8822CE share
     * its register map and BD geometry); the factory still checks the
     * chip-id. */
    _dma = std::make_unique<PcieDma88xx>(*this, _logger, _cfg.rx_ring_len,
                                         _cfg.rx_buf_size, _cfg.rx_poll_us);
    return true;
#else
    _logger->error("PcieTransport: PCI device {:04x}:{:04x} has no DMA plane "
                   "in this build (DEVOURER_JAGUAR2_8821C, _8822B and "
                   "DEVOURER_JAGUAR3_8822C all OFF)",
                   _pci_vid, _pci_did);
    return false;
#endif
  }
}

bool PcieTransport::setup_msi() {
  struct vfio_irq_info info{};
  info.argsz = sizeof(info);
  info.index = VFIO_PCI_MSI_IRQ_INDEX;
  if (ioctl(_device, VFIO_DEVICE_GET_IRQ_INFO, &info) < 0 || info.count < 1) {
    _logger->warn("PcieTransport: no MSI IRQ available");
    return false;
  }
  int evt = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (evt < 0)
    return false;
  /* One MSI vector -> the eventfd. */
  char buf[sizeof(struct vfio_irq_set) + sizeof(int32_t)] = {};
  auto *is = reinterpret_cast<struct vfio_irq_set *>(buf);
  is->argsz = sizeof(buf);
  is->flags = VFIO_IRQ_SET_DATA_EVENTFD | VFIO_IRQ_SET_ACTION_TRIGGER;
  is->index = VFIO_PCI_MSI_IRQ_INDEX;
  is->start = 0;
  is->count = 1;
  memcpy(is->data, &evt, sizeof(int32_t));
  if (ioctl(_device, VFIO_DEVICE_SET_IRQS, is) < 0) {
    _logger->warn("PcieTransport: VFIO_DEVICE_SET_IRQS(MSI) failed: {}",
                  strerror(errno));
    close(evt);
    return false;
  }
  _msi_evt = evt;
  return true;
}

PcieTransport::~PcieTransport() {
  if (_direct_ours) {
    const bool ran = _dma_on.exchange(false);
    disable_bus_master(); /* before the slab goes */
    const char *what = ran ? check_slab() : nullptr; /* the last writes too */
    if (what)
      direct_fault(what);
    _logger->info("PcieTransport: direct: {} checks while running, {}",
                  dma_checks(), dma_fault() ? "FAULT" : "no fault");
  }
  if (_msi_evt >= 0) {
    if (_mmio && _dma)
      _dma->irq_mask(); /* mask before dropping the vector */
    struct vfio_irq_set off{};
    off.argsz = sizeof(off);
    off.flags = VFIO_IRQ_SET_DATA_NONE | VFIO_IRQ_SET_ACTION_TRIGGER;
    off.index = VFIO_PCI_MSI_IRQ_INDEX;
    off.count = 0;
    ioctl(_device, VFIO_DEVICE_SET_IRQS, &off);
    close(_msi_evt);
  }
  _dma.reset();
  if (_mmio)
    munmap(const_cast<uint8_t *>(_mmio), _mmio_len);
  if (_slab && _container >= 0) {
    struct vfio_iommu_type1_dma_unmap um{};
    um.argsz = sizeof(um);
    um.iova = _cfg.iova_base;
    um.size = _slab_len;
    ioctl(_container, VFIO_IOMMU_UNMAP_DMA, &um);
  }
  if (_slab)
    munmap(_slab, _slab_len);
  if (_pin_fd >= 0)
    close(_pin_fd);
  if (_pagemap_fd >= 0)
    close(_pagemap_fd);
  if (_slab_fd >= 0)
    close(_slab_fd);
  if (_bar_fd >= 0)
    close(_bar_fd);
  if (_device >= 0)
    close(_device);
  if (_group >= 0)
    close(_group);
  if (_container >= 0)
    close(_container);
}

bool PcieTransport::open_vfio(const std::string &bdf) {
  /* IOMMU group number from sysfs. */
  std::string link = "/sys/bus/pci/devices/" + bdf + "/iommu_group";
  char buf[256];
  ssize_t n = readlink(link.c_str(), buf, sizeof(buf) - 1);
  if (n <= 0) {
    _logger->error("PcieTransport: readlink({}) failed: {}", link,
                   strerror(errno));
    return false;
  }
  buf[n] = 0;
  const char *slash = strrchr(buf, '/');
  std::string group_num = slash ? slash + 1 : buf;

  _container = open("/dev/vfio/vfio", O_RDWR);
  if (_container < 0) {
    _logger->error("PcieTransport: open /dev/vfio/vfio failed: {} (modprobe "
                   "vfio-pci?)",
                   strerror(errno));
    return false;
  }
  if (ioctl(_container, VFIO_GET_API_VERSION) != VFIO_API_VERSION) {
    _logger->error("PcieTransport: VFIO API version mismatch");
    return false;
  }
  int iommu_type = 0;
  if (ioctl(_container, VFIO_CHECK_EXTENSION, VFIO_TYPE1v2_IOMMU) == 1)
    iommu_type = VFIO_TYPE1v2_IOMMU;
  else if (ioctl(_container, VFIO_CHECK_EXTENSION, VFIO_TYPE1_IOMMU) == 1)
    iommu_type = VFIO_TYPE1_IOMMU;
  else {
    _logger->error("PcieTransport: no Type1 IOMMU support");
    return false;
  }

  std::string group_path = "/dev/vfio/" + group_num;
  _group = open(group_path.c_str(), O_RDWR);
  if (_group < 0) {
    _logger->error("PcieTransport: open {} failed: {} (device bound to "
                   "vfio-pci? permissions?)",
                   group_path, strerror(errno));
    return false;
  }
  struct vfio_group_status st{};
  st.argsz = sizeof(st);
  if (ioctl(_group, VFIO_GROUP_GET_STATUS, &st) < 0 ||
      !(st.flags & VFIO_GROUP_FLAGS_VIABLE)) {
    _logger->error("PcieTransport: IOMMU group {} not viable (all devices in "
                   "the group must be bound to vfio-pci)",
                   group_num);
    return false;
  }
  if (ioctl(_group, VFIO_GROUP_SET_CONTAINER, &_container) < 0) {
    _logger->error("PcieTransport: GROUP_SET_CONTAINER failed: {}",
                   strerror(errno));
    return false;
  }
  if (ioctl(_container, VFIO_SET_IOMMU, iommu_type) < 0) {
    _logger->error("PcieTransport: SET_IOMMU failed: {}", strerror(errno));
    return false;
  }
  _device = ioctl(_group, VFIO_GROUP_GET_DEVICE_FD, bdf.c_str());
  if (_device < 0) {
    _logger->error("PcieTransport: GET_DEVICE_FD({}) failed: {}", bdf,
                   strerror(errno));
    return false;
  }
  _logger->info("PcieTransport: vfio group {} opened for {}", group_num, bdf);
  return true;
}

bool PcieTransport::open_direct(const std::string &bdf) {
#if !defined(__x86_64__)
  /* It takes a physical address for a bus address, DMA for coherent and a
   * page for 4 KiB. */
  _logger->error("PcieTransport: direct mode is for x86-64 only");
  return false;
#endif
  if (!plain_memory(_cfg.direct_cpuinfo)) {
    _logger->error("PcieTransport: direct: memory encryption may be active, or "
                   "this is a virtual machine: not possible here");
    return false;
  }
  const std::string dir = _cfg.direct_sysfs_root + bdf;
  if (access((dir + "/iommu_group").c_str(), F_OK) == 0) {
    _logger->error("PcieTransport: direct: {} has an IOMMU group, use vfio-pci",
                   bdf);
    return false;
  }
  if (access((dir + "/driver").c_str(), F_OK) == 0) {
    _logger->error("PcieTransport: direct: {} still has a kernel driver", bdf);
    return false;
  }
  _device = open((dir + "/config").c_str(), O_RDWR | O_CLOEXEC);
  _bar_fd = open((dir + "/resource2").c_str(), O_RDWR | O_CLOEXEC);
  if (_device < 0 || _bar_fd < 0) {
    _logger->error("PcieTransport: direct: open {} failed: {}", dir,
                   strerror(errno));
    return false;
  }
  _logger->warn("PcieTransport: direct mode, NO IOMMU: nothing confines the "
                "chip's memory accesses");
  return true;
}

/* A long-term pin, as vfio takes one: the kernel then neither moves nor frees
 * the page. Without vfio an io_uring's registered buffer is the way to ask for
 * it; the ring itself is not used. */
bool PcieTransport::pin_slab() {
  struct io_uring_params p{};
  _pin_fd = static_cast<int>(syscall(__NR_io_uring_setup, 1, &p));
  if (_pin_fd < 0)
    return false;
  struct iovec iov{_slab, _slab_len};
  return syscall(__NR_io_uring_register, _pin_fd, IORING_REGISTER_BUFFERS, &iov,
                 1) == 0;
}

bool PcieTransport::map_slab_direct() {
  constexpr size_t kHuge = 2u << 20;
  if (_slab_len + kTailMin > kHuge) {
    _logger->error("PcieTransport: direct: slab {} KiB leaves less than {} KiB "
                   "of the huge page", _slab_len / 1024, kTailMin / 1024);
    return false;
  }
  _slab_used = _slab_len;
  _slab_len = kHuge;
  _slab_fd = open(_cfg.direct_slab_file.c_str(), O_RDWR | O_CLOEXEC);
  if (_slab_fd < 0) {
    _logger->error("PcieTransport: direct: open {} failed: {}",
                   _cfg.direct_slab_file, strerror(errno));
    return false;
  }
  struct stat st{};
  struct statfs fs{};
  if (fstat(_slab_fd, &st) < 0 || fstatfs(_slab_fd, &fs) < 0 ||
      fs.f_type != HUGETLBFS_MAGIC || fs.f_bsize != kHuge ||
      st.st_size != static_cast<off_t>(kHuge)) {
    _logger->error("PcieTransport: direct: {} is not one 2 MiB huge page",
                   _cfg.direct_slab_file);
    return false;
  }
  void *p = mmap(nullptr, kHuge, PROT_READ | PROT_WRITE,
                 MAP_SHARED | MAP_POPULATE, _slab_fd, 0);
  if (p == MAP_FAILED) {
    _logger->error("PcieTransport: direct: mmap failed: {}", strerror(errno));
    return false;
  }
  _slab = static_cast<uint8_t *>(p);
  memset(_slab, 0, kHuge);
  for (size_t i = _slab_used; i < kHuge; i += 8)
    memcpy(_slab + i, &kTail, 8);
  if (!pin_slab()) {
    _logger->error("PcieTransport: direct: the page could not be pinned "
                   "(io_uring): {}", strerror(errno));
    return false;
  }
  _pagemap_fd = open("/proc/self/pagemap", O_RDONLY | O_CLOEXEC);
  const uint64_t pa = phys_of(_pagemap_fd, _slab);
  if (pa == 0 || pa % kHuge != 0 || pa + kHuge > (1ull << 32) ||
      phys_of(_pagemap_fd, _slab + kHuge - 1) != pa + kHuge - 4096) {
    _logger->error("PcieTransport: direct: the page is at 0x{:x}, not a whole "
                   "one below 4 GiB", pa);
    return false;
  }
  _cfg.iova_base = pa;
  return _dma->attach(_slab, pa);
}

bool PcieTransport::map_bar2() {
  if (_cfg.direct) {
    struct stat st{};
    if (fstat(_bar_fd, &st) < 0 || st.st_size == 0)
      return false;
    void *p = mmap(nullptr, static_cast<size_t>(st.st_size),
                   PROT_READ | PROT_WRITE, MAP_SHARED, _bar_fd, 0);
    if (p == MAP_FAILED) {
      _logger->error("PcieTransport: direct: BAR2 mmap failed: {}",
                     strerror(errno));
      return false;
    }
    _mmio = static_cast<volatile uint8_t *>(p);
    _mmio_len = static_cast<size_t>(st.st_size);
    return true;
  }
  struct vfio_region_info reg{};
  reg.argsz = sizeof(reg);
  reg.index = VFIO_PCI_BAR2_REGION_INDEX;
  if (ioctl(_device, VFIO_DEVICE_GET_REGION_INFO, &reg) < 0) {
    _logger->error("PcieTransport: BAR2 region info failed: {}",
                   strerror(errno));
    return false;
  }
  if (!(reg.flags & VFIO_REGION_INFO_FLAG_MMAP) || reg.size == 0) {
    _logger->error("PcieTransport: BAR2 not mmap-able (size={} flags={:#x})",
                   (unsigned long long)reg.size, reg.flags);
    return false;
  }
  void *p = mmap(nullptr, reg.size, PROT_READ | PROT_WRITE, MAP_SHARED,
                 _device, reg.offset);
  if (p == MAP_FAILED) {
    _logger->error("PcieTransport: BAR2 mmap failed: {}", strerror(errno));
    return false;
  }
  _mmio = static_cast<volatile uint8_t *>(p);
  _mmio_len = reg.size;
  return true;
}

bool PcieTransport::cfg_read(uint32_t off, void *buf, size_t len) {
  return pread(_device, buf, len, _cfg_region_off + off) ==
         static_cast<ssize_t>(len);
}

bool PcieTransport::cfg_write(uint32_t off, const void *buf, size_t len) {
  return pwrite(_device, buf, len, _cfg_region_off + off) ==
         static_cast<ssize_t>(len);
}

bool PcieTransport::ltr_allowed() {
  if (!_pcie_cap)
    return false;
  uint16_t devctl2 = 0;
  if (!cfg_read(_pcie_cap + 0x28, &devctl2, 2) || devctl2 == 0xFFFF)
    return false;
  return (devctl2 & (1u << 10)) != 0; /* LTR Mechanism Enable */
}

bool PcieTransport::setup_config_space() {
  if (!_cfg.direct) { /* the sysfs file is the region itself, from 0 */
    struct vfio_region_info reg{};
    reg.argsz = sizeof(reg);
    reg.index = VFIO_PCI_CONFIG_REGION_INDEX;
    if (ioctl(_device, VFIO_DEVICE_GET_REGION_INFO, &reg) < 0) {
      _logger->error("PcieTransport: config region info failed: {}",
                     strerror(errno));
      return false;
    }
    _cfg_region_off = reg.offset;
    _cfg_region_len = reg.size;
  }

  uint16_t vid = 0, did = 0;
  cfg_read(0x00, &vid, 2);
  cfg_read(0x02, &did, 2);
  if (vid == 0xFFFF) {
    _logger->error("PcieTransport: config space reads 0xFFFF — link down?");
    return false;
  }
  if (vid != 0x10ec) {
    _logger->error("PcieTransport: {:04x}:{:04x} is not a Realtek card", vid, did);
    return false;
  }
  _pci_vid = vid;
  _pci_did = did;
  _logger->info("PcieTransport: PCI device {:04x}:{:04x}", vid, did);
  if (_cfg.direct && (vid != 0x10EC || did != kPciDidRtl8822ce)) {
    _logger->error("PcieTransport: direct mode was only tried on an RTL8822CE");
    return false;
  }
  if (_cfg.direct) {
    _direct_ours = true;
    if (!disable_bus_master()) /* as the kernel driver left it */
      return false;
  }

  /* Memory + bus-master enable. Without bus-master every register read works
   * but no DMA moves — the classic silent-failure trap. */
  uint16_t cmd = 0;
  cfg_read(0x04, &cmd, 2);
  /* MEMORY now; bus mastering only once init_dma has mapped the slab (see
   * Open): a chip the previous session left armed — or one a kernel driver
   * owned — fetches its ring descriptors the instant mastering turns on,
   * and before the mapping exists that is an IOMMU fault at the stale IOVA
   * (seen on an RTL8822BE whose prior session had not quiesced). */
  cmd = static_cast<uint16_t>((cmd | 0x2 /* MEMORY */) & ~0x4 /* MASTER off */);
  cfg_write(0x04, &cmd, 2);

  /* Find the PCI Express capability (id 0x10) for LNKCTL / DEVCTL2. */
  uint8_t cap_ptr = 0;
  cfg_read(0x34, &cap_ptr, 1);
  uint32_t pcie_cap = 0;
  for (int guard = 0; cap_ptr && guard < 48; guard++) {
    uint8_t id = 0, next = 0;
    cfg_read(cap_ptr, &id, 1);
    cfg_read(cap_ptr + 1, &next, 1);
    if (id == 0x10) {
      pcie_cap = cap_ptr;
      break;
    }
    cap_ptr = next;
  }
  _pcie_cap = pcie_cap;
  if (pcie_cap) {
    /* Clear ASPM (LNKCTL[1:0]) during bring-up — L1 entry on a half-configured
     * link is a known hang source. */
    uint16_t lnkctl = 0;
    cfg_read(pcie_cap + 0x10, &lnkctl, 2);
    if (lnkctl & 0x3) {
      lnkctl &= ~0x3;
      cfg_write(pcie_cap + 0x10, &lnkctl, 2);
      _logger->info("PcieTransport: ASPM disabled for bring-up");
    }
    /* Disable completion timeout (DEVCTL2 bit4) — rtw88 does this specifically
     * for the 8821C (rtw_pci_phy_cfg). Only there: with the timeout off, a
     * read of a device that stops answering never completes and the CPU
     * hangs in the MMIO load instead of seeing all-ones, so every other part
     * (the 8822CE under rtw88, the AX parts under rtw89) keeps it. */
    if (_pci_did == kPciDidRtl8821ce || _pci_did == kPciDidRtl8821ceAlt) {
      uint16_t devctl2 = 0;
      cfg_read(pcie_cap + 0x28, &devctl2, 2);
      devctl2 |= 1u << 4;
      cfg_write(pcie_cap + 0x28, &devctl2, 2);
    }
  } else {
    _logger->warn("PcieTransport: PCIe capability not found — skipping "
                  "ASPM/completion-timeout config");
  }
  return true;
}

bool PcieTransport::init_dma() {
  _slab_len = _dma->slab_bytes();
  if (_cfg.direct)
    return map_slab_direct();
  void *p = mmap(nullptr, _slab_len, PROT_READ | PROT_WRITE,
                 MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  if (p == MAP_FAILED) {
    _logger->error("PcieTransport: DMA slab mmap({} KiB) failed: {}",
                   _slab_len / 1024, strerror(errno));
    return false;
  }
  _slab = static_cast<uint8_t *>(p);
  memset(_slab, 0, _slab_len);

  if (_cfg.iova_base + _slab_len > (1ull << 32)) {
    _logger->error("PcieTransport: IOVA base 0x{:x} + slab exceeds 4 GiB (the "
                   "descriptor dma fields are 32-bit)",
                   _cfg.iova_base);
    return false;
  }
  struct vfio_iommu_type1_dma_map m{};
  m.argsz = sizeof(m);
  m.flags = VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE;
  m.vaddr = reinterpret_cast<uint64_t>(_slab);
  m.iova = _cfg.iova_base;
  m.size = _slab_len;
  if (ioctl(_container, VFIO_IOMMU_MAP_DMA, &m) < 0) {
    _logger->error("PcieTransport: VFIO_IOMMU_MAP_DMA failed: {}",
                   strerror(errno));
    return false;
  }
  return _dma->attach(_slab, _cfg.iova_base);
}

void PcieTransport::warn_oob(uint32_t off) {
  if (!_warned_oob.exchange(true))
    _logger->warn("PcieTransport: register 0x{:x} is past the {} KiB BAR2 — "
                  "access dropped (further ones silent)",
                  off, _mmio_len / 1024);
}

bool PcieTransport::write32_wide(uint32_t addr, uint32_t v) {
  if (addr + 4 > _mmio_len) {
    warn_oob(addr);
    return false;
  }
  mmio_write<uint32_t>(addr, v);
  return true;
}

uint32_t PcieTransport::read32_wide(uint32_t addr) {
  if (addr + 4 > _mmio_len) {
    warn_oob(addr);
    return 0;
  }
  return mmio_read<uint32_t>(addr);
}

uint32_t PcieTransport::read_split(uint32_t off, size_t n) {
  /* Misaligned access: 16-bit halves when the offset allows, else bytes. */
  uint32_t v = 0;
  size_t done = 0;
  while (done < n) {
    const uint32_t a = off + static_cast<uint32_t>(done);
    if ((a & 1) == 0 && n - done >= 2) {
      v |= static_cast<uint32_t>(*reinterpret_cast<volatile uint16_t *>(_mmio + a))
           << (8 * done);
      done += 2;
    } else {
      v |= static_cast<uint32_t>(*reinterpret_cast<volatile uint8_t *>(_mmio + a))
           << (8 * done);
      done += 1;
    }
  }
  return v;
}

void PcieTransport::write_split(uint32_t off, size_t n, uint32_t v) {
  size_t done = 0;
  while (done < n) {
    const uint32_t a = off + static_cast<uint32_t>(done);
    if ((a & 1) == 0 && n - done >= 2) {
      *reinterpret_cast<volatile uint16_t *>(_mmio + a) =
          static_cast<uint16_t>(v >> (8 * done));
      done += 2;
    } else {
      *reinterpret_cast<volatile uint8_t *>(_mmio + a) =
          static_cast<uint8_t>(v >> (8 * done));
      done += 1;
    }
  }
}

void PcieTransport::start_dma() {
  /* The HAL power-cycles the chip after the rings are set up. The firmware
   * download, the first send, is the first to need DMA; RX comes later. */
  std::lock_guard<std::mutex> lk(_direct_mu);
  if (!_start_dma.exchange(false) || _fault.load())
    return;
  const char *what = check_direct(false);
  if (!what && !enable_bus_master())
    what = "bus mastering did not come on";
  if (what) {
    if (!disable_bus_master())
      fault_locked(what);
    throw std::runtime_error(std::string("PCIe direct: ") + what);
  }
  _next_check_ns.store(0);
  _dma_on.store(true);
  _logger->info("PcieTransport: direct: rings checked, bus mastering on");
}

int PcieTransport::tx_sync(uint8_t ep, uint8_t *buf, size_t len,
                           int timeout_ms) {
  if (_cfg.direct) {
    if (_start_dma.load(std::memory_order_acquire))
      start_dma();
    direct_tick();
    if (dma_fault())
      return -1;
  }
  _tx_submitted.fetch_add(1, std::memory_order_relaxed);
  int rc = _dma->tx_submit(ep, buf, len, timeout_ms);
  if (rc < 0) {
    _tx_failed.fetch_add(1, std::memory_order_relaxed);
    _tx_last_rc.store(rc, std::memory_order_relaxed);
    devourer::Ev(_logger->events(), "tx.fail").f("rc", rc).f("timeout", true);
  }
  return rc;
}

devourer::TxStats PcieTransport::tx_stats() const {
  devourer::TxStats s;
  s.submitted = _tx_submitted.load(std::memory_order_relaxed);
  s.failed = _tx_failed.load(std::memory_order_relaxed);
  s.last_error_rc = _tx_last_rc.load(std::memory_order_relaxed);
  s.last_was_timeout = s.failed != 0;
  return s;
}

} /* namespace devourer */
