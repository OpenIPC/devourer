/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/* Sequences from the kernel's mt76: mt7921/pci.c, pci_mac.c, pci_mcu.c,
 * mt792x_dma.c, dma.c. Copyright (C) 2020, 2021, 2023 MediaTek Inc.,
 * Copyright (C) 2016 Felix Fietkau <nbd@nbd.name>. Licence text: LICENSE-mt76. */

#ifndef _FILE_OFFSET_BITS
#define _FILE_OFFSET_BITS 64 /* vfio puts config space at an offset past 4 GiB */
#endif

#include "PcieBus.h"

#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include <fcntl.h>
#include <linux/vfio.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "Mt7921PciIds.h"
#include "regs.h"

namespace mt7921 {

namespace {
constexpr uint32_t kIova = 0x10000000; /* below 4 GiB: descriptors are 32-bit */
constexpr uint32_t kRemapL1 = 0xfe24c, kRemapBase = 0x40000;

constexpr size_t kMaxPacket = 65536; /* RXD0's length has 16 bits */
} /* namespace */

/* A thread fence covers the CPUs only, which on ARM can leave a device out. */
void dma_barrier() {
#if defined(__aarch64__) || (defined(__ARM_ARCH) && __ARM_ARCH >= 7)
  __asm__ __volatile__("dmb osh" ::: "memory");
#else
  __sync_synchronize();
#endif
}

bool PcieBus::map_fixed(uint32_t addr, uint32_t &off) {
  static const struct { uint32_t phys, bar, size; } map[] = {
      {0x820d0000, 0x30000, 0x10000}, {0x820ed000, 0x24800, 0x00800},
      {0x820e4000, 0x21000, 0x00400}, {0x820e7000, 0x21e00, 0x00200},
      {0x820eb000, 0x24200, 0x00400}, {0x820e2000, 0x20800, 0x00400},
      {0x820e3000, 0x20c00, 0x00400}, {0x820e5000, 0x21400, 0x00800},
      {0x00400000, 0x80000, 0x10000}, {0x00410000, 0x90000, 0x10000},
      {0x54000000, 0x02000, 0x01000}, {0x55000000, 0x03000, 0x01000},
      {0x7c000000, 0xf0000, 0x10000}, {0x7c020000, 0xd0000, 0x10000},
      {0x7c060000, 0xe0000, 0x10000}, {0x820c0000, 0x08000, 0x04000},
      {0x820c8000, 0x0c000, 0x02000}, {0x820cc000, 0x0e000, 0x01000},
      {0x820cd000, 0x0f000, 0x01000}, {0x74030000, 0x10000, 0x10000},
      {0x820e9000, 0x23400, 0x00200},
  };
  for (const auto &m : map)
    if (addr >= m.phys && addr - m.phys < m.size) {
      off = m.bar + (addr - m.phys);
      return true;
    }
  return false;
}

uint32_t PcieBus::mmio_rr(uint32_t off) const {
  return *reinterpret_cast<volatile uint32_t *>(_mmio + off);
}
void PcieBus::mmio_wr(uint32_t off, uint32_t v) {
  *reinterpret_cast<volatile uint32_t *>(_mmio + off) = v;
}

uint32_t PcieBus::bar_offset(uint32_t addr) {
  uint32_t off;
  if (map_fixed(addr, off))
    return off;
  if ((addr >= 0x18000000 && addr < 0x18c00000) ||
      (addr >= 0x70000000 && addr < 0x78000000)) {
    mmio_wr(kRemapL1, (mmio_rr(kRemapL1) & ~0xffffu) | (addr >> 16));
    (void)mmio_rr(kRemapL1); /* push the write */
    return kRemapBase + (addr & 0xffff);
  }
  log('E', "pcie: no window for register 0x%08x", addr);
  _refused = true;
  return ~0u;
}

uint32_t PcieBus::rr(uint32_t addr) {
  const uint32_t off = bar_offset(addr);
  return off == ~0u ? 0 : mmio_rr(off);
}
void PcieBus::wr(uint32_t addr, uint32_t val) {
  const uint32_t off = bar_offset(addr);
  if (off != ~0u)
    mmio_wr(off, val);
}

bool PcieBus::cfg_rw(uint32_t off, void *buf, size_t len, bool write) {
  const ssize_t n = write ? pwrite(_device, buf, len, _cfg_off + off)
                          : pread(_device, buf, len, _cfg_off + off);
  return n == static_cast<ssize_t>(len);
}

bool PcieBus::bus_master(bool on) {
  uint16_t cmd = 0;
  if (!cfg_rw(4, &cmd, 2, false) || cmd == 0xffff)
    return false;
  cmd = static_cast<uint16_t>(on ? cmd | 0x6 : (cmd | 0x2) & ~0x4);
  return cfg_rw(4, &cmd, 2, true);
}

bool PcieBus::open() {
  if (_events < 2 || _events > 4095) {
    log('E', "pcie: an event ring of %u entries", _events);
    return false;
  }
  char link[256], buf[256];
  snprintf(link, sizeof link, "/sys/bus/pci/devices/%s/iommu_group",
           _bdf.c_str());
  const ssize_t n = readlink(link, buf, sizeof buf - 1);
  if (n <= 0) {
    log('E', "pcie: %s has no IOMMU group", _bdf.c_str());
    return false;
  }
  buf[n] = 0;
  const std::string group = strrchr(buf, '/') + 1;

  _container = ::open("/dev/vfio/vfio", O_RDWR | O_CLOEXEC);
  _group = ::open(("/dev/vfio/" + group).c_str(), O_RDWR | O_CLOEXEC);
  if (_container < 0 || _group < 0) {
    log('E', "pcie: opening vfio group %s: %s (bound to vfio-pci?)",
        group.c_str(), strerror(errno));
    return false;
  }
  struct vfio_group_status st{};
  st.argsz = sizeof st;
  if (ioctl(_group, VFIO_GROUP_GET_STATUS, &st) < 0 ||
      !(st.flags & VFIO_GROUP_FLAGS_VIABLE) ||
      ioctl(_group, VFIO_GROUP_SET_CONTAINER, &_container) < 0 ||
      ioctl(_container, VFIO_SET_IOMMU, VFIO_TYPE1v2_IOMMU) < 0) {
    log('E', "pcie: vfio group %s not usable: %s", group.c_str(),
        strerror(errno));
    return false;
  }
  _device = ioctl(_group, VFIO_GROUP_GET_DEVICE_FD, _bdf.c_str());
  if (_device < 0) {
    log('E', "pcie: device fd: %s", strerror(errno));
    return false;
  }

  struct vfio_region_info reg{};
  reg.argsz = sizeof reg;
  reg.index = VFIO_PCI_CONFIG_REGION_INDEX;
  if (ioctl(_device, VFIO_DEVICE_GET_REGION_INFO, &reg) < 0)
    return false;
  _cfg_off = reg.offset;
  uint16_t vid = 0;
  if (!cfg_rw(0, &vid, 2, false) || !cfg_rw(2, &_did, 2, false) ||
      pci_chip(vid, _did) == PciChip::None) {
    log('E', "pcie: %04x:%04x is not an MT7921 or MT7922", vid, _did);
    return false;
  }
  /* Memory on, bus mastering off until the rings exist. ASPM off. */
  if (!bus_master(false))
    return false;
  uint8_t cap = 0;
  cfg_rw(0x34, &cap, 1, false);
  for (int i = 0; cap && i < 48; i++) {
    uint8_t h[2] = {};
    cfg_rw(cap, h, 2, false);
    if (h[0] == 0x10) {
      uint16_t lnk = 0;
      if (cfg_rw(cap + 0x10, &lnk, 2, false)) {
        lnk &= ~3;
        cfg_rw(cap + 0x10, &lnk, 2, true);
      }
      break;
    }
    cap = h[1];
  }

  reg = {};
  reg.argsz = sizeof reg;
  reg.index = VFIO_PCI_BAR0_REGION_INDEX;
  if (ioctl(_device, VFIO_DEVICE_GET_REGION_INFO, &reg) < 0 ||
      !(reg.flags & VFIO_REGION_INFO_FLAG_MMAP) || reg.size < 0x100000) {
    log('E', "pcie: BAR0 not usable (size 0x%llx)",
        (unsigned long long)reg.size);
    return false;
  }
  void *p = mmap(nullptr, reg.size, PROT_READ | PROT_WRITE, MAP_SHARED, _device,
                 reg.offset);
  if (p == MAP_FAILED)
    return false;
  _mmio = static_cast<volatile uint8_t *>(p);
  _mmio_len = reg.size;

  if (!rings(_device, _cfg_off))
    return false;
  struct vfio_iommu_type1_dma_map m{};
  m.argsz = sizeof m;
  m.flags = VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE;
  m.vaddr = reinterpret_cast<uintptr_t>(_slab);
  m.iova = kIova;
  m.size = _slab_len;
  if (ioctl(_container, VFIO_IOMMU_MAP_DMA, &m) < 0) {
    log('E', "pcie: DMA map: %s", strerror(errno));
    return false;
  }

  log('I', "pcie: %s %04x:%04x, BAR0 %zu KiB, IOMMU group %s", _bdf.c_str(),
      vid, _did, _mmio_len / 1024, group.c_str());
  return true;
}

bool PcieBus::rings(int cfg, uint64_t cfg_off) {
  _device = cfg;
  _cfg_off = cfg_off;
  _slab_len = 16u << 20;
  void *p = mmap(nullptr, _slab_len, PROT_READ | PROT_WRITE,
                 MAP_SHARED | MAP_ANONYMOUS, -1, 0);
  if (p == MAP_FAILED)
    return false;
  _slab = static_cast<uint8_t *>(p);
  memset(_slab, 0, _slab_len);
  /* Ring numbers and the RX sizes are the kernel's; TX is one ring for all
   * queues, the queue is in the TXD. */
  if (!carve(_tx, MT_WFDMA0_TX_RING(0), 512, 0) ||
      !carve(_fwdl, MT_WFDMA0_TX_RING(16), 128, 4096) ||
      !carve(_cmd, MT_WFDMA0_TX_RING(17), 256, 2048) ||
      !carve(_rx_event, MT_WFDMA0_RX_RING(0), _events, 2048) ||
      !carve(_rx_data, MT_WFDMA0_RX_RING(2), 1536, 2048) ||
      !carve(_rx_wa, MT_WFDMA0_RX_RING(4), 512, 2048))
    return false;
  _slots = kTxSlots;
  if (_slab_used + _slots * kSlotSize > _slab_len)
    return false;
  _slot = _slab + _slab_used;
  _slot_iova = kIova + static_cast<uint32_t>(_slab_used);
  _slab_used += _slots * kSlotSize;
  return true;
}

bool PcieBus::carve(Ring &r, uint32_t regs, uint32_t n, uint32_t buf_size) {
  const size_t need = ((n * sizeof(Desc) + 4095) & ~size_t{4095}) +
                      ((static_cast<size_t>(n) * buf_size + 4095) & ~size_t{4095});
  if (_slab_used + need > _slab_len) {
    log('E', "pcie: DMA slab too small");
    return false;
  }
  r.regs = regs;
  r.n = n;
  r.buf_size = buf_size;
  r.desc = reinterpret_cast<Desc *>(_slab + _slab_used);
  r.desc_iova = kIova + static_cast<uint32_t>(_slab_used);
  const size_t d = (n * sizeof(Desc) + 4095) & ~size_t{4095};
  r.buf = _slab + _slab_used + d;
  r.buf_iova = r.desc_iova + static_cast<uint32_t>(d);
  _slab_used += need;
  return true;
}

void PcieBus::program(Ring &r, bool rx) {
  for (uint32_t i = 0; i < r.n; i++) {
    r.desc[i].buf0 = rx ? r.buf_iova + i * r.buf_size : 0;
    r.desc[i].buf1 = 0;
    r.desc[i].info = 0;
    r.desc[i].ctrl = rx ? PREP(CTL_SD_LEN0, r.buf_size) : CTL_DMA_DONE;
  }
  dma_barrier();
  wr(r.regs + REG_CPU, 0);
  wr(r.regs + REG_DMA, 0);
  wr(r.regs + REG_SIZE, r.n);
  wr(r.regs + REG_BASE, r.desc_iova);
  r.idx = 0;
  r.part.clear();
  r.skip = false;
  if (rx)
    wr(r.regs + REG_CPU, r.n - 1);
}

bool PcieBus::ownership(bool driver) {
  for (int i = 0; i < 10; i++) {
    wr(MT_CONN_ON_LPCTL, driver ? PCIE_LPCR_HOST_CLR_OWN : PCIE_LPCR_HOST_SET_OWN);
    if (driver)
      sleep_us(2500);
    if (wait(MT_CONN_ON_LPCTL, PCIE_LPCR_HOST_OWN_SYNC,
             driver ? 0 : PCIE_LPCR_HOST_OWN_SYNC, 50))
      return true;
  }
  log('E', "pcie: %s ownership not granted (0x%08x)",
      driver ? "driver" : "firmware", rr(MT_CONN_ON_LPCTL));
  return false;
}

bool PcieBus::wfsys_reset() {
  clear(MT_WFSYS_SW_RST_B, WFSYS_SW_RST_B);
  sleep_us(50000);
  set(MT_WFSYS_SW_RST_B, WFSYS_SW_RST_B);
  if (wait(MT_WFSYS_SW_RST_B, WFSYS_SW_INIT_DONE, WFSYS_SW_INIT_DONE, 500))
    return true;
  log('E', "pcie: Wi-Fi subsystem did not come out of reset");
  return false;
}

bool PcieBus::dma_disable(bool reset) {
  clear(MT_WFDMA0_GLO_CFG,
        GLO_TX_DMA_EN | GLO_RX_DMA_EN | GLO_CSR_DISP_BASE_PTR_CHAIN_EN |
            GLO_OMIT_TX_INFO | GLO_OMIT_RX_INFO | GLO_OMIT_RX_INFO_PFET2);
  if (!wait(MT_WFDMA0_GLO_CFG, GLO_TX_DMA_BUSY | GLO_RX_DMA_BUSY, 0, 100)) {
    log('E', "pcie: DMA did not go idle (0x%08x)", rr(MT_WFDMA0_GLO_CFG));
    return false;
  }
  clear(MT_WFDMA0_GLO_CFG_EXT0, EXT0_CSR_TX_DMASHDL_EN);
  set(MT_DMASHDL_SW_CONTROL, MT_DMASHDL_BYPASS);
  if (reset) {
    clear(MT_WFDMA0_RST, MT_WFDMA0_RST_DMASHDL_ALL_RST | MT_WFDMA0_RST_LOGIC_RST);
    set(MT_WFDMA0_RST, MT_WFDMA0_RST_DMASHDL_ALL_RST | MT_WFDMA0_RST_LOGIC_RST);
  }
  return true;
}

void PcieBus::dma_enable() {
  static const struct { bool rx; uint8_t ring; uint16_t base; } prefetch[] = {
      {true, 0, 0x000}, {true, 2, 0x040}, {true, 3, 0x080}, {true, 4, 0x0c0},
      {true, 5, 0x100}, {false, 0, 0x140}, {false, 1, 0x180},
      {false, 2, 0x1c0}, {false, 3, 0x200}, {false, 4, 0x240},
      {false, 5, 0x280}, {false, 6, 0x2c0}, {false, 16, 0x340},
      {false, 17, 0x380},
  };
  for (const auto &p : prefetch)
    wr(p.rx ? MT_WFDMA0_RX_EXT(p.ring) : MT_WFDMA0_TX_EXT(p.ring),
       static_cast<uint32_t>(p.base) << 16 | 4);
  wr(MT_WFDMA0_RST_DTX_PTR, ~0u);
  wr(MT_WFDMA0_PRI_DLY_INT_CFG0, 0);
  set(MT_WFDMA0_GLO_CFG,
      GLO_TX_WB_DDONE | GLO_FIFO_LITTLE_ENDIAN | GLO_CLK_GAT_DIS |
          GLO_OMIT_TX_INFO | PREP(GLO_DMA_SIZE, 3) | GLO_FIFO_DIS_CHECK |
          GLO_RX_WB_DDONE | GLO_CSR_DISP_BASE_PTR_CHAIN_EN |
          GLO_OMIT_RX_INFO_PFET2);
  set(MT_WFDMA0_GLO_CFG, GLO_TX_DMA_EN | GLO_RX_DMA_EN);
  set(MT_WFDMA_DUMMY_CR, MT_WFDMA_NEED_REINIT);
}

bool PcieBus::start() {
  if (!ownership(false) || !ownership(true) || !wfsys_reset())
    return false;
  wr(MT_WFDMA0_HOST_INT_ENA, 0); /* everything here is polled */
  if (!dma_disable(true))
    return false;
  program(_tx, false);
  program(_fwdl, false);
  program(_cmd, false);
  memset(_cmd.buf, 0, size_t{_cmd.n} * _cmd.buf_size); /* loader_told() looks there */
  program(_rx_event, true);
  memset(_rx_event.buf, 0, size_t{_rx_event.n} * _rx_event.buf_size); /* and there */
  program(_rx_data, true);
  program(_rx_wa, true);
  _free.clear();
  _busy.assign(_slots, false);
  _tag.assign(_slots, 0);
  for (size_t i = _slots; i-- > 0;)
    _free.push_back(static_cast<uint16_t>(i));
  if (!bus_master(true))
    return false;
  _running = true;
  dma_enable();
  rom_idle();
  return !_refused;
}

/* The ROM's MCU goes idle about 1.1 ms after the reset (its power bit in
 * MT_CONN_ON_MISC drops; 24 of 24 starts of one MT7921). A first command
 * around that moment was sometimes never fetched: 7 of about 90 starts. The
 * kernel sends its first command later, and starts over if one times out. */
void PcieBus::rom_idle() {
  wait(MT_CONN_ON_MISC, MT_TOP_MISC2_FW_PWR_ON, 0, 5);
  sleep_us(1000);
}

bool PcieBus::before_firmware() {
  wr(MT_TOP_LPCR_HOST_BAND0, MT_TOP_LPCR_HOST_DRV_OWN);
  if (!wait(MT_TOP_LPCR_HOST_BAND0, MT_TOP_LPCR_HOST_FW_OWN, 0, 500)) {
    log('E', "pcie: band 0 ownership not granted");
    return false;
  }
  set(MT_PCIE_MAC_PM, MT_PCIE_MAC_PM_L0S_DIS);
  return true;
}

void PcieBus::stop() {
  if (!_running)
    return;
  _running = false;
  dma_disable(true);
  wfsys_reset();
  bus_master(false);
  sleep_us(2000);
}

bool PcieBus::out_of_reset() {
  constexpr uint32_t up = WFSYS_SW_RST_B | WFSYS_SW_INIT_DONE;
  return !(rr(MT_CONN_ON_LPCTL) & PCIE_LPCR_HOST_OWN_SYNC) &&
         (rr(MT_WFSYS_SW_RST_B) & up) == up;
}

bool PcieBus::take_over_events() {
  if (!out_of_reset())
    return false;
  Ring &r = _rx_event;
  /* The CPU index is the last entry given back, the next one the first to read. */
  r.idx = (rr(r.regs + REG_CPU) + 1) % r.n;
  r.part.clear();
  r.skip = true; /* perhaps in the middle of a packet */
  /* Emptied, but not given back before the other process died? Then the chip is
   * past this entry, and it isn't marked done. */
  if (rr(r.regs + REG_DMA) == r.idx)
    return true;
  sleep_us(1000); /* the mark may be on its way */
  if (r.desc[r.idx].ctrl & CTL_DMA_DONE)
    return true;
  r.desc[r.idx].ctrl = PREP(CTL_SD_LEN0, r.buf_size);
  dma_barrier();
  wr(r.regs + REG_CPU, r.idx);
  r.idx = (r.idx + 1) % r.n;
  return true;
}

bool PcieBus::halt() {
  _running = false;
  /* Ask for ownership only without it: a chip that is held in reset can't
   * answer, and the driver has it by then. Twice, it may just be going. */
  const auto ours = [&] {
    return !(rr(MT_CONN_ON_LPCTL) & PCIE_LPCR_HOST_OWN_SYNC);
  };
  bool ok = ours();
  sleep_us(1000);
  ok = (ok && ours()) || ownership(true);
  if (ok && !(rr(MT_WFSYS_SW_RST_B) & WFSYS_SW_RST_B)) {
    /* Held in reset, its DMA off: for the whole time, then let it go, once.
     * An MT7922 that was let go early, and asked for ownership before, never
     * gave it again until a cold boot (2 of 2). */
    sleep_us(50000);
    set(MT_WFSYS_SW_RST_B, WFSYS_SW_RST_B);
    ok = wait(MT_WFSYS_SW_RST_B, WFSYS_SW_INIT_DONE, WFSYS_SW_INIT_DONE, 500);
    if (ok)
      rom_idle();
    log(ok ? 'I' : 'E', "pcie: was held in reset; now 0x%08x, misc 0x%08x, ownership 0x%08x",
        rr(MT_WFSYS_SW_RST_B), rr(MT_CONN_ON_MISC), rr(MT_CONN_ON_LPCTL));
  } else if (ok) {
    /* It may have come out of a reset just now: nothing before that is over. */
    ok = wait(MT_WFSYS_SW_RST_B, WFSYS_SW_INIT_DONE, WFSYS_SW_INIT_DONE, 500);
    if (ok) {
      rom_idle();
      dma_disable(true);
      ok = wfsys_reset();
    }
    if (ok)
      rom_idle();
    log(ok ? 'I' : 'E', "pcie: reset; now 0x%08x, misc 0x%08x, ownership 0x%08x",
        rr(MT_WFSYS_SW_RST_B), rr(MT_CONN_ON_MISC), rr(MT_CONN_ON_LPCTL));
  }
  ok = bus_master(false) && ok;
  sleep_us(2000);
  return ok;
}

PcieBus::~PcieBus() {
  stop();
  if (_mmio)
    munmap(const_cast<uint8_t *>(_mmio), _mmio_len);
  if (_device >= 0)
    close(_device);
  if (_group >= 0)
    close(_group);
  if (_container >= 0)
    close(_container);
  if (_slab)
    munmap(_slab, _slab_len);
}

bool PcieBus::push(Ring &r, const uint8_t *buf, size_t len) {
  if (len > r.buf_size)
    return false;
  const uint32_t next = (r.idx + 1) % r.n;
  const int64_t end = now_us() + 1000000;
  while (rr(r.regs + REG_DMA) == next) /* full */
    if (now_us() > end)
      return false;
  memcpy(r.buf + static_cast<size_t>(r.idx) * r.buf_size, buf, len);
  Desc &d = r.desc[r.idx];
  d.buf0 = r.buf_iova + r.idx * r.buf_size;
  d.buf1 = 0;
  d.info = 0;
  dma_barrier();
  d.ctrl = PREP(CTL_SD_LEN0, static_cast<uint32_t>(len)) | CTL_LAST_SEC0;
  dma_barrier();
  r.idx = next;
  wr(r.regs + REG_CPU, next);
  return true;
}

PcieBus::FirmwareRing PcieBus::firmware_ring() {
  const Ring &r = _fwdl;
  return {r.regs, r.desc, r.n, rr(r.regs + REG_CPU) % r.n,
          r.buf,  r.buf_iova, static_cast<size_t>(r.n) * r.buf_size};
}

/* The queue first: right after a send the status still shows the transfer before. */
bool PcieBus::loader_idle(int ms) {
  for (const int64_t end = now_us() + ms * int64_t{1000};;) {
    const bool late = now_us() > end;
    if (rr(_fwdl.regs + REG_DMA) == rr(_fwdl.regs + REG_CPU) &&
        rr(MT_PDA_STATUS) == MT_PDA_STATUS_DONE)
      return true;
    if (late)
      return false;
    sleep_us(20);
  }
}

bool PcieBus::load(uint32_t addr, const uint8_t *data, size_t len) {
  if (!data || !len || len % 128 || len > max_load()) {
    log('E', "pcie: %zu bytes can't be loaded at once", len);
    return false;
  }
  if (!loader_idle(50)) {
    log('E', "pcie: the loader is not done with what came before (0x%08x)",
        rr(MT_PDA_STATUS));
    return false;
  }
  _fwdl.idx = rr(_fwdl.regs + REG_CPU) % _fwdl.n; /* perhaps moved through firmware_ring() */
  wr(MT_PDA_ADDR, addr);
  wr(MT_PDA_LEN, static_cast<uint32_t>(len));
  for (size_t o = 0; o < len; o += _fwdl.buf_size)
    if (!push(_fwdl, data + o, std::min<size_t>(_fwdl.buf_size, len - o)))
      return false;
  return loader_idle(500);
}

/* Has anybody armed the loader since start()? Yes if it has taken data, or a program was
 * started: a host may arm it then. Else only the ROM can, and has if it answered the
 * command to. The memory of both rings is shared with the process that sent it. */
bool PcieBus::loader_told() {
  const uint32_t cpu = rr(_cmd.regs + REG_CPU) % _cmd.n;
  const uint8_t *m = _cmd.buf + size_t{(cpu + _cmd.n - 1) % _cmd.n} * _cmd.buf_size;
  if (rr(_fwdl.regs + REG_DMA) || m[36] == CMD_FW_START)
    return true;
  if (m[36] != CMD_TARGET_ADDRESS_LEN)
    return false;
  for (const int64_t end = now_us() + 100000;;) {
    const bool late = now_us() > end;
    /* Not only the last: another event may follow. 14 back at most, for the numbers
     * repeat after 15, and round the ring's end: a small one is soon there. */
    const uint32_t n = _rx_event.n, dma = rr(_rx_event.regs + REG_DMA) % n;
    for (uint32_t k = 1; k <= std::min(n - 1, 14u); k++) {
      const uint8_t *p = _rx_event.buf + size_t{(dma + n - k) % n} * _rx_event.buf_size;
      uint32_t rxd0;
      memcpy(&rxd0, p, 4);
      if (GET(RXD0_PKT_TYPE, rxd0) == PKT_RX_EVENT && p[29] == m[39])
        return true;
    }
    if (late)
      return false;
    sleep_us(100);
  }
}

int PcieBus::finish_load(uint32_t spare) {
  if (!out_of_reset())
    return -1;
  if (loader_idle(2))
    return 0; /* and the direction stays as the program has it */
  const uint32_t before = rr(MT_PDA_STATUS);
  if (before == MT_PDA_STATUS_ARMED && !loader_told())
    return 0;
  if (before >> 8 > 1u << 20) { /* no count of bytes: 0xdead...., or all ones */
    log('E', "pcie: the loader doesn't answer (0x%08x)", before);
    return -1;
  }
  wr(MT_MCU_DMA0_GLO_CFG, rr(MT_MCU_DMA0_GLO_CFG) | MT_MCU_DMA0_FROM_HOST);
  const uint32_t cpu = rr(_fwdl.regs + REG_CPU);
  if (!wait(_fwdl.regs + REG_DMA, ~0u, cpu, 300))
    return -1;
  sleep_us(1000); /* the last entry may still be on its way through */
  const uint32_t status = rr(MT_PDA_STATUS);
  uint32_t left = status >> 8; /* bytes; below them what it is at, which differs by chip */
  if (status == MT_PDA_STATUS_DONE)
    return 0;
  if (!left && (status & 0xff) == MT_PDA_STATUS_ARMED) { /* no data yet: anew, and short */
    left = 128;
    wr(MT_PDA_ADDR, spare);
    wr(MT_PDA_LEN, left);
  }
  if (!left || left % 4 || left > 1u << 20) {
    log('E', "pcie: the loader is in a state nobody knows (0x%08x)", status);
    return -1;
  }
  _fwdl.idx = cpu % _fwdl.n;
  const std::vector<uint8_t> zeros(_fwdl.buf_size);
  for (uint32_t o = 0; o < left; o += _fwdl.buf_size)
    if (!push(_fwdl, zeros.data(), std::min(_fwdl.buf_size, left - o)))
      return -1;
  return loader_idle(500) ? static_cast<int>(left) : -1;
}

bool PcieBus::send_command(const uint8_t *buf, size_t len) {
  return push(_cmd, buf, len);
}
bool PcieBus::send_firmware(const uint8_t *buf, size_t len) {
  return push(_fwdl, buf, len);
}

bool PcieBus::send_frame(const uint32_t txd[8], const uint8_t *frame,
                         size_t len, uint32_t tag) {
  if (_free.empty() || len > kSlotSize - kSlotHead || len > 0xfff)
    return false;
  const uint32_t next = (_tx.idx + 1) % _tx.n;
  /* More descriptors than slots, so a full ring can't happen while the chip
   * keeps up; look only when the next entry isn't marked done. */
  if (!(_tx.desc[next].ctrl & CTL_DMA_DONE) && rr(_tx.regs + REG_DMA) == next)
    return false;
  const uint16_t id = _free.back();
  _free.pop_back();
  _busy[id] = true;
  _tag[id] = tag;

  uint8_t *s = _slot + static_cast<size_t>(id) * kSlotSize;
  const uint32_t iova = _slot_iova + id * kSlotSize;
  memcpy(s + kSlotHead, frame, len);
  uint32_t t[8];
  memcpy(t, txd, sizeof t);
  t[0] |= PREP(TXD0_PKT_FMT, TX_TYPE_CT) |
          PREP(TXD0_TX_BYTES, static_cast<uint32_t>(len) + 32);
  t[7] |= PREP(TXD7_TYPE, GET(TXD2_FRAME_TYPE, txd[2])) |
          PREP(TXD7_SUB_TYPE, GET(TXD2_SUB_TYPE, txd[2]));
  memcpy(s, t, 32);
  /* mt76_connac_hw_txp: four ids, then {buf0, len0, len1, buf1} twice */
  memset(s + 32, 0, 32);
  const uint16_t msdu = id | 0x8000, l = static_cast<uint16_t>(len | 0x8000);
  const uint32_t payload = iova + kSlotHead;
  memcpy(s + 32, &msdu, 2);
  memcpy(s + 40, &payload, 4);
  memcpy(s + 44, &l, 2);

  Desc &d = _tx.desc[_tx.idx];
  d.buf0 = iova;
  d.buf1 = 0;
  d.info = 0;
  dma_barrier();
  d.ctrl = PREP(CTL_SD_LEN0, kSlotHead) | CTL_LAST_SEC0;
  dma_barrier();
  _tx.idx = next;
  wr(_tx.regs + REG_CPU, next);
  return true;
}

void PcieBus::tx_free(const uint8_t *p, size_t len) {
  if (len < 8)
    return;
  uint16_t ctrl;
  memcpy(&ctrl, p + 2, 2);
  uint32_t count = ctrl & 0x3ff, wrong = 0;
  for (uint32_t i = 0; i < count && 8 + i * 4 + 4 <= len; i++) {
    uint32_t info;
    memcpy(&info, p + 8 + i * 4, 4);
    if (info & BIT(31)) { /* names the station, not a frame */
      count++;
      continue;
    }
    const uint32_t id = GET(GENMASK(30, 16), info);
    if (id < _slots && _busy[id]) {
      _busy[id] = false;
      _free.push_back(static_cast<uint16_t>(id));
      if (on_tx_done)
        on_tx_done({_tag[id], GET(TX_FREE_STATUS, info), GET(TX_FREE_COUNT, info)});
    } else {
      wrong++;
    }
  }
  if (wrong)
    log('W', "pcie: a TX-free report names %u slot(s) not in flight", wrong);
}

int PcieBus::poll_ring(Ring &r, const RxFn &fn) {
  int got = 0;
  for (uint32_t guard = 0; guard < r.n; guard++) {
    Desc &d = r.desc[r.idx];
    const uint32_t ctrl = d.ctrl;
    if (!(ctrl & CTL_DMA_DONE))
      break;
    dma_barrier();
    const uint8_t *p = r.buf + static_cast<size_t>(r.idx) * r.buf_size;
    const uint32_t len = std::min(GET(CTL_SD_LEN0, ctrl), r.buf_size);
    const bool last = ctrl & CTL_LAST_SEC0;
    const uint8_t *pkt = p;
    size_t pkt_len = len;
    if (!r.skip && (!last || !r.part.empty())) {
      if (r.part.size() + len > kMaxPacket) {
        r.part.clear();
        r.skip = true;
      } else {
        r.part.insert(r.part.end(), p, p + len);
        pkt = r.part.data();
        pkt_len = r.part.size();
      }
    }
    if (last && r.skip) {
      r.skip = false;
    } else if (last) {
      uint32_t rxd0 = 0;
      if (pkt_len >= 4)
        memcpy(&rxd0, pkt, 4);
      if (GET(RXD0_PKT_TYPE, rxd0) == PKT_TXRX_NOTIFY)
        tx_free(pkt, pkt_len);
      else
        fn(pkt, pkt_len);
      r.part.clear();
      got++;
    }
    d.ctrl = PREP(CTL_SD_LEN0, r.buf_size);
    dma_barrier();
    wr(r.regs + REG_CPU, r.idx); /* the entry just emptied is the new limit */
    r.idx = (r.idx + 1) % r.n;
  }
  return got;
}

void PcieBus::dump() {
  const struct { const char *n; Ring &r; } rings[] = {
      {"cmd", _cmd}, {"fwdl", _fwdl}, {"event", _rx_event}, {"wa", _rx_wa}};
  for (const auto &x : rings)
    log('I', "pcie: ring %-5s base %08x size %u cpu %u dma %u, ours %u, ctrl[0] %08x",
        x.n, rr(x.r.regs + REG_BASE), rr(x.r.regs + REG_SIZE),
        rr(x.r.regs + REG_CPU), rr(x.r.regs + REG_DMA), x.r.idx,
        x.r.desc[0].ctrl);
  uint16_t cmd = 0, st = 0;
  cfg_rw(4, &cmd, 2, false);
  cfg_rw(6, &st, 2, false);
  log('I', "pcie: GLO_CFG %08x INT_STA %08x MISC %08x LPCTL %08x RST_B %08x "
      "DUMMY %08x PCI cmd %04x status %04x",
      rr(MT_WFDMA0_GLO_CFG), rr(MT_WFDMA0(0x200)), rr(MT_CONN_ON_MISC),
      rr(MT_CONN_ON_LPCTL), rr(MT_WFSYS_SW_RST_B), rr(MT_WFDMA_DUMMY_CR), cmd, st);
}

int PcieBus::poll(const RxFn &fn) {
  return poll_ring(_rx_event, fn) + poll_ring(_rx_wa, fn) +
         poll_ring(_rx_data, fn);
}

} /* namespace mt7921 */
