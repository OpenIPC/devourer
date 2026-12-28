/* Headless guards for the SDIO path: the Realtek CMD address arithmetic the
 * transport uses, and the RTL8733BS host-side TX page accounting. No device,
 * no shim — every expectation is a value taken from the vendor's own
 * definitions (halmac_sdio_reg.h, halmac_sdio_8733b.c). */
#include <cstdint>
#include <cstdio>

#include "SdioTransport.h"
#include "rtl8733b/SdioTxGate8733b.h"

namespace {
int g_fail = 0;
void check(bool ok, const char *what) {
  if (!ok) {
    std::fprintf(stderr, "FAIL: %s\n", what);
    ++g_fail;
  }
}
} // namespace

int main() {
  using namespace devourer;
  using namespace rtl8733b;

  /* --- address conversion --- */
  uint32_t a = 0;
  check(sdio_addr::from_domain(0x00fc, a) && a == 0x100fc,
        "MAC register maps to device id 8");
  check(sdio_addr::from_domain(0x10260005, a) && a == 0x10005,
        "0x1026xxxx is the same MAC register space");
  check(sdio_addr::from_domain(0x10250086, a) && a == 0x0086,
        "0x1025xxxx is the SDIO-local block");
  check(sdio_addr::from_domain(0x10251086, a) && a == 0x0086,
        "SDIO-local offsets are masked to 12 bits");
  check(!sdio_addr::from_domain(0x10270000, a), "unknown domain is refused");

  /* TX FIFO address: device id in [16:13], length in 4-byte units below. */
  check(sdio_addr::tx_fifo(kSdioTxFifoHigh, 40) == ((4u << 13) | 10),
        "HIGH FIFO, 40 bytes");
  check(sdio_addr::tx_fifo(kSdioTxFifoExtra, 41) == ((7u << 13) | 11),
        "length rounds up to a 4-byte unit");
  check(sdio_addr::tx_fifo(kSdioTxFifoLow, 31744) == ((6u << 13) | 7936),
        "largest vendor TX write fits the 13-bit length field");
  check(sdio_addr::rx_fifo(0) == 0x0e000 && sdio_addr::rx_fifo(5) == 0x0e001,
        "RX FIFO address carries a 2-bit rolling sequence");

  check(sdio_addr::align_cmd53(40, 512) == 40, "sub-block CMD53 stays exact");
  check(sdio_addr::align_cmd53(512, 512) == 512, "one block stays one block");
  check(sdio_addr::align_cmd53(513, 512) == 1024,
        "multi-block CMD53 pads to whole blocks");

  /* --- queue map (HALMAC_RQPN_SDIO_8733B, normal mode) --- */
  bool ok = false;
  check(sdio_fifo_for_qsel_8733b(0x12, ok) == SdioTxFifo::Extra && ok,
        "MGNT rides the EXTRA FIFO");
  check(sdio_fifo_for_qsel_8733b(0x00, ok) == SdioTxFifo::Low && ok,
        "BE rides LOW");
  check(sdio_fifo_for_qsel_8733b(0x06, ok) == SdioTxFifo::Normal && ok,
        "VO rides NORMAL");
  check(sdio_fifo_for_qsel_8733b(0x11, ok) == SdioTxFifo::High && ok,
        "HIGH rides HIGH");
  sdio_fifo_for_qsel_8733b(0x09, ok);
  check(!ok, "an unmapped QSEL is refused");
  check(sdio_qsel_is_exempt_8733b(0x10) && sdio_qsel_is_exempt_8733b(0x13) &&
            !sdio_qsel_is_exempt_8733b(0x12),
        "only beacon and command queues bypass accounting");

  /* --- page arithmetic --- */
  check(sdio_tx_pages_8733b(128) == 1 && sdio_tx_pages_8733b(129) == 2 &&
            sdio_tx_pages_8733b(40 + 1500) == 13,
        "pages are 128 bytes, rounded up");

  /* --- free-page snapshot decode + debit --- */
  /* hiq=8 miq=8 | low=8 pub=195 | exq=8 ac_oqt=32 noac_oqt=32 | empty=0x0f */
  const uint8_t snap[13] = {0x08, 0x00, 0x08, 0x00, 0x08, 0x00, 0xc3,
                            0x00, 0x08, 0x00, 0x20, 0x20, 0x0f};
  SdioFreeSpace8733b fs;
  fs.load_free_pages(snap);
  check(fs.high == 8 && fs.normal == 8 && fs.low == 8 && fs.extra == 8 &&
            fs.pub == 195 && fs.ac_oqt == 32 && fs.non_ac_oqt == 32,
        "free-page snapshot fields");
  check(fs.ac_empty == 4, "AC-empty bitmap counted when the AC OQT is idle");

  check(fs.pages_fit(SdioTxFifo::Extra, 13), "13 pages fit 8 + 195");
  check(fs.oqt_take(0x12) && fs.non_ac_oqt == 31,
        "a management frame takes a non-AC OQT entry");
  fs.debit(SdioTxFifo::Extra, 13);
  check(fs.extra == 0 && fs.pub == 190,
        "debit drains the dedicated queue first, then public");
  fs.debit(SdioTxFifo::Extra, 13);
  check(fs.extra == 0 && fs.pub == 177, "then public alone");

  check(fs.oqt_take(0x00) && fs.ac_empty == 3 && fs.ac_oqt == 32,
        "an AC frame spends an empty-AC credit before an OQT entry");

  SdioFreeSpace8733b tight;
  tight.low = 3;
  tight.pub = 10;
  check(!tight.pages_fit(SdioTxFifo::Low, 13),
        "the gate is strictly-greater: exactly enough pages is not enough");
  check(tight.pages_fit(SdioTxFifo::Low, 12), "one page of headroom passes");
  tight.ac_oqt = 0;
  check(!tight.oqt_take(0x00), "no AC OQT entry, no admission");

  if (g_fail == 0)
    std::printf("sdio selftest: all checks passed\n");
  return g_fail == 0 ? 0 : 1;
}
