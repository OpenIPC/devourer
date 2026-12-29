#pragma once

/* Bus — the seam between the Connac2 core (Chip.cpp) and how the chip is
 * attached. MT7921 / MT7922 exist as PCIe and USB parts running the same
 * firmware interface and the same frame descriptors; everything that differs
 * between the two is behind this interface:
 *
 *   - register access: the core names registers by their address on the chip's
 *     own bus (0x7c0600f0, 0x820e5000, ...). USB sends that address as is; PCIe
 *     maps it into BAR0.
 *   - bring-up up to "ready for firmware": ownership handshake, reset, DMA.
 *   - where a command, a firmware chunk and a frame go.
 *   - the frame envelope: PCIe hands over a pointer to the payload (packet
 *     format CT, 32-byte TXD), USB carries it inline (format SF, 64-byte TXD).
 *
 * Single-threaded by contract: Mt7921Radio serialises. (PcieBus::poll_events() says
 * what may run beside it.) */

#include <cstddef>
#include <cstdint>
#include <functional>

namespace mt7921 {

/* What the chip says of a frame it is done with. `status` 0: sent, and for a
 * frame that asked for one, acknowledged. */
struct TxDone {
  uint32_t tag, status, attempts;
};

class Bus {
public:
  static constexpr size_t kTxSlots = 256; /* frames in flight at most */
  virtual ~Bus() = default;

  virtual uint32_t rr(uint32_t addr) = 0;
  virtual void wr(uint32_t addr, uint32_t val) = 0;

  /* Reset the Wi-Fi subsystem and bring DMA up. After this the ROM answers
   * commands and firmware can be sent. */
  virtual bool start() = 0;
  /* The bus-specific step between start() and the first command. */
  virtual bool before_firmware() = 0;
  virtual void after_firmware() = 0;
  /* Stop DMA and leave the chip reset. Idempotent. */
  virtual void stop() = 0;

  virtual bool send_command(const uint8_t *buf, size_t len) = 0;
  virtual bool send_firmware(const uint8_t *buf, size_t len) = 0;

  /* `txd` is the 8-dword descriptor with TX_BYTES, PKT_FMT and the
   * type/subtype copy left to the bus. False: no room, poll() and retry.
   * `tag` comes back in on_tx_done. */
  virtual bool send_frame(const uint32_t txd[8], const uint8_t *frame,
                          size_t len, uint32_t tag) = 0;
  /* Every frame the chip gives back, from inside poll(). */
  std::function<void(const TxDone &)> on_tx_done;
  /* Frames handed over and not yet given back by the chip. */
  virtual size_t frames_in_flight() const = 0;

  /* Deliver everything the chip has for us. Each call to `fn` is one packet
   * starting at its RXD. Returns the number delivered. */
  using RxFn = std::function<void(const uint8_t *, size_t)>;
  virtual int poll(const RxFn &fn) = 0;

  /* Log the state that tells a dead queue from a silent firmware. */
  virtual void dump() {}

  /* ---- helpers on top of rr/wr ---- */
  uint32_t rmw(uint32_t addr, uint32_t mask, uint32_t val) {
    const uint32_t v = (rr(addr) & ~mask) | val;
    wr(addr, v);
    return v;
  }
  void set(uint32_t addr, uint32_t bits) { rmw(addr, 0, bits); }
  void clear(uint32_t addr, uint32_t bits) { rmw(addr, bits, 0); }
  bool wait(uint32_t addr, uint32_t mask, uint32_t want, int timeout_ms);
};

/* Orders memory the device reads against the register write that follows. */
void dma_barrier();
int64_t now_us();
void sleep_us(int64_t us);
void log(char level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
/* Where log() goes; empty = stderr. One for the process: with two radios the
 * core's lines go to the logger of the one brought up last. */
void set_log(std::function<void(char level, const char *text)> fn);

} /* namespace mt7921 */
