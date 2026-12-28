/* SPDX-License-Identifier: BSD-3-Clause-Clear */
#pragma once

/* PcieBus — MT7921E / MT7922E over vfio-pci: BAR0 registers and the WFDMA0
 * descriptor rings. Polled; no interrupt is requested.
 *
 * It opens vfio itself instead of going through src/PcieTransport: that class
 * maps BAR2, addresses registers with 16 bits and picks a Realtek ring engine
 * from the device id. The container/group/slab half is the same and is the part
 * to share. */

#include <string>
#include <vector>

#include "Bus.h"

namespace mt7921 {

class PcieBus final : public Bus {
public:
  explicit PcieBus(std::string bdf) : _bdf(std::move(bdf)) {}
  ~PcieBus() override;

  bool open();
  uint16_t device_id() const { return _did; }

  uint32_t rr(uint32_t addr) override;
  void wr(uint32_t addr, uint32_t val) override;
  bool start() override;
  bool before_firmware() override;
  void after_firmware() override {}
  void stop() override;
  bool send_command(const uint8_t *buf, size_t len) override;
  bool send_firmware(const uint8_t *buf, size_t len) override;
  bool send_frame(const uint32_t txd[8], const uint8_t *frame, size_t len,
                  uint32_t tag) override;
  size_t frames_in_flight() const override { return _slots - _free.size(); }
  int poll(const RxFn &fn) override;
  void dump() override;

  /* The addresses the core uses that BAR0 has no window for. Anything not in
   * the map is refused: a read of an address nothing answers can hang the
   * Wi-Fi bus until a cold boot. */
  static bool map_fixed(uint32_t addr, uint32_t &off);

private:
  friend struct Mt7921BusTest;
  struct Desc {
    volatile uint32_t buf0, ctrl, buf1, info;
  };
  struct Ring {
    uint32_t regs = 0;
    Desc *desc = nullptr;
    uint32_t desc_iova = 0;
    uint8_t *buf = nullptr;
    uint32_t buf_iova = 0;
    uint32_t n = 0, buf_size = 0;
    uint32_t idx = 0; /* TX: next to fill. RX: next to look at. */
    std::vector<uint8_t> part; /* RX: a packet over several descriptors */
    bool skip = false;         /* RX: longer than any packet; drop to its end */
  };

  uint32_t bar_offset(uint32_t addr);
  uint32_t mmio_rr(uint32_t off) const;
  void mmio_wr(uint32_t off, uint32_t v);
  bool cfg_rw(uint32_t off, void *buf, size_t len, bool write);
  bool bus_master(bool on);
  bool carve(Ring &r, uint32_t regs, uint32_t n, uint32_t buf_size);
  void program(Ring &r, bool rx);
  bool dma_disable(bool reset);
  void dma_enable();
  bool ownership(bool driver);
  bool wfsys_reset();
  bool push(Ring &r, const uint8_t *buf, size_t len);
  int poll_ring(Ring &r, const RxFn &fn);
  void tx_free(const uint8_t *p, size_t len);

  std::string _bdf;
  int _container = -1, _group = -1, _device = -1;
  volatile uint8_t *_mmio = nullptr;
  size_t _mmio_len = 0;
  uint64_t _cfg_off = 0;
  uint16_t _did = 0;
  uint8_t *_slab = nullptr;
  size_t _slab_len = 0, _slab_used = 0;
  bool _running = false, _refused = false;

  Ring _tx, _fwdl, _cmd, _rx_event, _rx_data, _rx_wa;

  /* One slot per frame in flight: TXD + pointer block + the frame. The chip
   * gives a slot back with a TX-free event that carries its index. */
  static constexpr uint32_t kSlotSize = 4096, kSlotHead = 64;
  uint8_t *_slot = nullptr;
  uint32_t _slot_iova = 0;
  size_t _slots = 0;
  std::vector<uint16_t> _free;
  std::vector<bool> _busy;
  std::vector<uint32_t> _tag; /* of each slot in flight */
};

} /* namespace mt7921 */
