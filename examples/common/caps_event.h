/* Shared `adapter.caps` machine-event emitter for the demos.
 *
 * One place that serializes IRadio::GetAdapterCaps() (src/AdapterCaps.h) to
 * the JSONL event plane so rxdemo / txdemo / doctor / txpower all emit the same
 * schema — a dependent app or test script consumes one event instead of calling
 * the C++ API. Emit it right after CreateRadio (the caps are static and
 * resolved at construction — no bring-up needed). Mirrors the txpwr.caps
 * emission in examples/txpower/main.cpp: booleans as 0/1, chip_id as a hex
 * string, bandwidths + frequency spans as arrays (absent band -> null). */
#ifndef DEVOURER_CAPS_EVENT_H
#define DEVOURER_CAPS_EVENT_H

#include "AdapterCaps.h"
#include "Event.h"
#include "IRadio.h"

namespace devourer {

inline void emit_adapter_caps(EventSink &sink, IRadio *dev) {
  const AdapterCaps c = dev->GetAdapterCaps();

  /* Supported channel widths as an MHz int array (kBw* -> MHz). */
  int bw[6];
  int nbw = 0;
  if (c.bw_mask & kBw5) bw[nbw++] = 5;
  if (c.bw_mask & kBw10) bw[nbw++] = 10;
  if (c.bw_mask & kBw20) bw[nbw++] = 20;
  if (c.bw_mask & kBw40) bw[nbw++] = 40;
  if (c.bw_mask & kBw80) bw[nbw++] = 80;
  if (c.bw_mask & kBw160) bw[nbw++] = 160;

  Ev ev(sink, "adapter.caps");
  ev.f("supported", c.supported ? 1 : 0)
      .f("chip", c.chip_name)
      .f("names", c.marketing_names)
      .hexf("chip_id", c.chip_id, 2)
      .f("gen", generation_name(c.generation))
      .f("variant", c.variant)
      .f("transport", c.transport)
      .f("tx_chains", c.tx_chains)
      .f("rx_chains", c.rx_chains)
      .f("n_ss", c.tx.n_ss)
      .f("stbc", c.tx.stbc_ok ? 1 : 0)
      .f("ldpc", c.tx.ldpc_ok ? 1 : 0)
      .f("sgi", c.tx.sgi_ok ? 1 : 0)
      .f("bw_max", c.tx.bw_max_mhz)
      .arr("bw", bw, static_cast<size_t>(nbw))
      .f("txpwr_max", c.txpwr.index_max)
      .f("txpwr_step_qdb", c.txpwr.step_qdb)
      .f("txpwr_step_measured", c.txpwr.step_measured ? 1 : 0)
      .f("txpwr_min_qdb", c.txpwr.offset_min_qdb)
      .f("txpwr_max_qdb", c.txpwr.offset_max_qdb)
      .f("txpwr_rate_diffs", c.txpwr.rate_diffs ? 1 : 0)
      .f("txpwr_rate_diffs_hw", c.txpwr.rate_diffs_hw_table ? 1 : 0)
      .f("txpwr_rate_diffs_measured", c.txpwr.rate_diffs_measured ? 1 : 0);

  auto band = [&ev](const char *k, const BandRange &b) {
    if (b.valid) {
      const int v[2] = {b.min_mhz, b.max_mhz};
      ev.arr(k, v, 2);
    } else {
      ev.f(k, nullptr);
    }
  };
  band("tune_2g4", c.tune_2g4);
  band("tune_5g", c.tune_5g);
  band("char_2g4", c.characterized_2g4);
  band("char_5g", c.characterized_5g);

  /* FEC RX truth table (ldpc above is the TX side, TxCaps.ldpc_ok). */
  ev.f("ldpc_rx_ht", c.ldpc_rx_ht ? 1 : 0)
      .f("ldpc_rx_vht", c.ldpc_rx_vht ? 1 : 0)
      .f("ldpc_rx_flag", c.ldpc_rx_flag ? 1 : 0)
      .f("vht_2g4", c.vht_2g4_ok ? 1 : 0);

  ev.f("per_pkt_txpwr", c.per_packet_txpower ? 1 : 0)
      .f("per_pkt_txpwr_steps", c.per_pkt_txpwr_steps)
      .f("per_pkt_txpwr_step_qdb", c.per_pkt_txpwr_step_qdb)
      .f("per_pkt_txpwr_min_qdb", c.per_pkt_txpwr_min_qdb)
      .f("per_pkt_txpwr_max_qdb", c.per_pkt_txpwr_max_qdb)
      .f("per_pkt_txpwr_measured", c.per_pkt_txpwr_measured ? 1 : 0)
      .f("narrowband", c.narrowband_ok ? 1 : 0)
      .f("fastretune", c.fastretune_ok ? 1 : 0)
      .f("ack_responder", c.ack_responder_ok ? 1 : 0)
      .f("blockack_rx", c.blockack_rx_ok ? 1 : 0)
      .f("station_mode", c.station_mode_ok ? 1 : 0)
      .f("tx_retry_limit", c.tx_retry_limit_ok ? 1 : 0)
      .f("tx_no_agg", c.tx_no_agg_ok ? 1 : 0)
      .f("rx_mac_filters", c.rx_mac_filters_ok ? 1 : 0)
      .f("tx_ac_lifetime", c.tx_ac_lifetime_ok ? 1 : 0)
      .f("tx_be_fast_retry", c.tx_be_fast_retry_ok ? 1 : 0)
      .f("tx_be_aifs", c.tx_be_aifs_ok ? 1 : 0)
      .f("tx_response_rates", c.tx_response_rates_ok ? 1 : 0)
      .f("he_er_su", c.he_er_su_ok ? 1 : 0)
      .f("per_chain_rssi", c.per_chain_rssi ? 1 : 0)
      .f("hw_rx_tsf", c.hw_rx_timestamp ? 1 : 0)
      .f("hw_beacon_txtsf", c.hw_beacon_txtsf ? 1 : 0)
      .f("tsf_write", c.tsf_write_ok ? 1 : 0)
      .f("tbtt_follows_tsf", c.tbtt_follows_tsf ? 1 : 0)
      .f("beacon_backoff_ctl", c.beacon_backoff_ctl ? 1 : 0)
      .f("xtal_cap_max", c.xtal_cap_max);
  if (c.xtal_cap_default_known)
    ev.f("xtal_cap_default", c.xtal_cap_default);
  else
    ev.f("xtal_cap_default", nullptr); /* the EFUSE is not read yet */
}

} // namespace devourer

#endif /* DEVOURER_CAPS_EVENT_H */
