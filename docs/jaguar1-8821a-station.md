# Jaguar1 8821A path as a station: bench record

This is one die measured as an 802.11 station against a commercial AP:
- **Die:** RTL8811AU, TP-Link Archer T2U Nano, `2357:011e`. `is_rtl8821a_pid` routes it through the 8821A HAL.
- **Station core:** `src/sta/`.
- **Station identity:** `SetStationIdentity`.

It supports two claims, for this die only. The BMC rule in `RtlJaguarDevice.cpp` applies to every id `is_rtl8821a_pid` lists; the other ids, and the RTL8821AU with Bluetooth, are not measured.

The setup:
- **Host:** macOS 26.5 on Apple Silicon, USB 2.0 via a hub.
- **devourer:** `fbc4dee`. `doctor` HEALTHY: 4 EFUSE reads, 0 mismatched, firmware ready.
- **AP:** Xiaomi AX3000T, stock firmware, open SSID on channel 4 at 20 MHz, about 1 m away (−28…−34 dBm).
- **Band:** crowded, 24 BSSes audible across 2.4 and 5 GHz.
- **Traffic:** unicast open-system Authentication requests, at 1 Mb/s, one every 100 ms.
- **Settings:** `tx.retry_limit` 12 and `tx.report` 1.
- **Carrier sense:** primary CCA on, EDCCA off (`SetCcaGates(false, true)`; see the last section).

Every cell reads three independent sources:
- the chip's CCX reports;
- the AP's Authentication responses, counted on the DUT's own receive path;
- as the adversarial control, the same frames aimed at an address no station owns, `02:00:de:ad:be:ef`.

## 1. The MAC takes the ACK decision from addr1, whatever the descriptor BMC bit says

Measured with the descriptor's BMC bit held at 1 on every frame (`fbc4dee`):

| target | frames | reports flagged BMC | state 0 | retry-dropped | retries per frame | AP responses |
|---|---|---|---|---|---|---|
| AP | 20 | 20 | 20 | 0 | 0 ×20 | 20 |
| AP, station identity armed | 20 | 20 | 18 | 2 | 0 ×18, 12 ×2 | 18 |
| absent address | 20 | 20 | 0 | 20 | 12 ×20 | 0 |
| absent address, armed | 20 | 20 | 0 | 20 | 12 ×20 | 0 |
| broadcast probe requests | 20 | 20 | 20 | — | 0 ×20 | — |

With BMC held at 1, a unicast frame still waits for its ACK and still retries. Against the absent address, every frame spends all 12 retries and is reported retry-dropped. Against the AP:
- every `state 0` report has an Authentication response behind it;
- every retry-dropped one has none.

This matches what `RtlJaguarDevice.cpp` records for the 8812: the BMC bit changes only the report's `bmc` echo. With the bit held at 1, every unicast report reads as a group frame.

## 2. The same cells with BMC following addr1

| target | frames | reports flagged BMC | state 0 | retry-dropped | retries per frame | AP responses |
|---|---|---|---|---|---|---|
| AP | 20 / 30 / 30 | 0 | 19 / 30 / 28 | 1 / 0 / 2 | 0 or 12 | 21 / 31 / 28 |
| AP, armed | 20 / 30 / 30 | 0 | 20 / 28 / 30 | 0 / 2 / 0 | 0, 1 or 12 | 20 / 29 / 30 |
| absent address (both arms) | 20 | 0 | 0 | 20 | 12 ×20 | 0 |
| broadcast probe requests | 20 | **20** | 20 | — | 0 ×20 | — |

The cells are three runs of the same settings.
- **Delivery and retries:** the same as section 1, within the run-to-run scatter. The AP column can exceed the state 0 count by one or two: it counts received responses, and a retransmitted one is not told apart.
- **Reports:** unicast now reads unicast, while group frames still read BMC and are still never retried.

## 3. Station mode end to end on the die

`src/sta/` StationSm did the join, against the same AP and open SSID, with the identity armed:

| measurement | result |
|---|---|
| association, from the auth request | 15–48 ms |
| DHCP lease | 28 ms, once 3 s (why was not looked into) |
| ICMP echo to the gateway | 20/20, mean 2.0–2.3 ms |
| CCMP failures / replays / duplicates / TX failures | 0 / 0 / 0 / 0 |

The counterpart: this is ONE unit, ONE AP type, ONE channel, near field, open security, unaggregated legacy rates.

It is not `tests/realtek_station_onair.sh`. That harness needs a devourer peer, and this rig has one adapter. So `AdapterCaps::station_mode_ok` stays false on Jaguar1. This record is evidence toward it, not the gate.

WPA2 on air, 5 GHz, HT/VHT, power save and long runs are unmeasured here.

## EDCCA in station use

The root `CLAUDE.md` records EDCCA as the gate that stops Jaguar1 injection, measured on an 8812AU on an idle channel. This die reproduces it in station use on a busy channel, with the same frames and settings as above:

| gates | frames | TX reports | AP responses |
|---|---|---|---|
| primary + EDCCA (bring-up default) | 20 | 3; 8–10 on a second run | same |
| primary on, EDCCA off | 30 | 30 | 29–30 |
| both off | 20 | 20 | 20 |

The report and response counts match in every row: a frame with no TX report had no AP response either.

"Both off" was not run against a co-channel flooder here; the root file's 0.3 % in that case is the reason not to use it.

This record does not propose changing the default. It notes that a station on a crowded 2.4 GHz channel is the case the default costs most.
