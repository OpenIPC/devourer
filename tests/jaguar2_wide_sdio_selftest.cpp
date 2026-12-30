/* Headless guards for two Jaguar2 pieces with no device behind them: the
 * baseband sub-channel value of a primary position (a frame narrower than
 * the channel is received only on the primary the baseband was told), and
 * the RTL8821CS host-side TX page accounting. Every expectation is a value
 * from the vendor's own definitions (rtw_rf.h VHT_DATA_SC_*, get_pri_ch_id,
 * halmac_sdio_8821c.c). */
#include <cstdint>
#include <cstdio>

#include "jaguar2/HalJaguar2.h"
#include "jaguar2/SdioTxGate8821c.h"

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
  using namespace jaguar2;

  /* --- primary position -> VHT_DATA_SC --- */
  check(HalJaguar2::bb_sub_channel(2, 1) == 4, "80: lowest is 20_LOWEST (4)");
  check(HalJaguar2::bb_sub_channel(2, 2) == 2, "80: second is 20_LOWER (2)");
  check(HalJaguar2::bb_sub_channel(2, 3) == 1, "80: third is 20_UPPER (1)");
  check(HalJaguar2::bb_sub_channel(2, 4) == 3, "80: highest is 20_UPPERST (3)");
  check(HalJaguar2::bb_sub_channel(1, 1) == 2, "40: lower is 20_LOWER (2)");
  check(HalJaguar2::bb_sub_channel(1, 2) == 1, "40: upper is 20_UPPER (1)");
  check(HalJaguar2::bb_sub_channel(0, 1) == 0 &&
            HalJaguar2::bb_sub_channel(2, 0) == 0 &&
            HalJaguar2::bb_sub_channel(2, 5) == 0,
        "20 MHz and an index out of range are don't-care (0)");

  /* --- queue map --- */
  bool ok = false;
  check(sdio_fifo_for_qsel_8821c(0x12, ok) == SdioTxFifo8821c::Extra && ok,
        "management rides the EXTRA FIFO");
  check(sdio_fifo_for_qsel_8821c(0x00, ok) == SdioTxFifo8821c::Low && ok,
        "BE rides LOW");
  check(sdio_fifo_for_qsel_8821c(0x06, ok) == SdioTxFifo8821c::Normal && ok,
        "VO rides NORMAL");
  check(sdio_fifo_for_qsel_8821c(0x10, ok) == SdioTxFifo8821c::High && ok,
        "beacon rides HIGH");
  sdio_fifo_for_qsel_8821c(0x09, ok);
  check(!ok, "an unmapped QSEL is refused");
  check(sdio_qsel_is_exempt_8821c(0x10) && sdio_qsel_is_exempt_8821c(0x13) &&
            !sdio_qsel_is_exempt_8821c(0x12),
        "beacon and command bypass the accounting, management does not");
  check(sdio_tx_pages_8821c(128) == 1 && sdio_tx_pages_8821c(129) == 2 &&
            sdio_tx_pages_8821c(48 + 1500) == 13,
        "page count rounds up");

  /* --- free-page snapshot: hiq=16 miq=16 | low=16 pub=375 | exq=14,
   * ac_oqt=32 noac_oqt=32 --- */
  const uint8_t snap[12] = {0x10, 0x00, 0x10, 0x00, 0x10, 0x00,
                            0x77, 0x01, 0x0e, 0x00, 0x20, 0x20};
  SdioFreeSpace8821c fs;
  fs.load_free_pages(snap);
  check(fs.high == 16 && fs.normal == 16 && fs.low == 16 && fs.extra == 14 &&
            fs.pub == 375 && fs.ac_oqt == 32 && fs.non_ac_oqt == 32,
        "free-page snapshot fields");
  check(fs.ac_empty == 0, "the page snapshot carries no empty-queue count");

  check(fs.pages_fit(SdioTxFifo8821c::Extra, 13), "13 pages fit 14 + 375");
  check(fs.oqt_take(0x12) && fs.non_ac_oqt == 31,
        "a management frame takes one non-AC entry");
  fs.debit(SdioTxFifo8821c::Extra, 13);
  check(fs.extra == 1 && fs.pub == 375, "debit drains the dedicated queue");
  fs.debit(SdioTxFifo8821c::Extra, 13);
  check(fs.extra == 0 && fs.pub == 363, "then the public pool");

  /* --- AC OQT: an empty queue is a credit; without one the whole count
   * goes and the next frame asks the chip. --- */
  check(SdioFreeSpace8821c::oqt_wants_empty(0x20200000u) &&
            !SdioFreeSpace8821c::oqt_wants_empty(0x201f0000u),
        "REG_TXPKT_EMPTY is read only with every AC entry free");
  fs.load_oqt(0x20200000u, 0x0f);
  check(fs.ac_empty == 4, "four empty AC queues counted");
  check(fs.oqt_take(0x00) && fs.ac_empty == 3 && fs.ac_oqt == 32,
        "an AC frame spends an empty-queue credit first");
  fs.load_oqt(0x201f0000u, 0x0f);
  check(fs.ac_empty == 0 && fs.ac_oqt == 31,
        "no credits unless every AC entry is free");
  check(fs.oqt_take(0x00) && fs.ac_oqt == 0,
        "the fallback spends the whole AC count");
  check(!fs.oqt_take(0x00), "so the next AC frame is refused until a re-read");
  fs.load_oqt(0x20010000u, 0);
  check(!fs.oqt_take(0x00), "one AC entry is not enough (needs two)");

  SdioFreeSpace8821c tight;
  tight.low = 3;
  tight.pub = 10;
  check(!tight.pages_fit(SdioTxFifo8821c::Low, 13),
        "the gate is strictly-greater");
  check(tight.pages_fit(SdioTxFifo8821c::Low, 12), "one page of headroom passes");

  if (g_fail == 0)
    std::printf("jaguar2 wide/sdio selftest: all checks passed\n");
  return g_fail == 0 ? 0 : 1;
}
