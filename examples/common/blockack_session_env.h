/* DEVOURER_BLOCKACK_SESSION - drive IRadio::SetBlockAckSession from rxdemo.
 *
 * Demo-local (no DeviceConfig field): the call is made once the ACK responder
 * is armed, which a construction-time config cannot express. It stands in for
 * the ADDBA exchange the demo does not have, so a harness can send A-MPDUs at
 * an armed scoreboard (tests/kestrel_blockack_onair.sh).
 *
 *   DEVOURER_BLOCKACK_SESSION=<peer>,<tid>,<ssn>
 *     peer  the sender's unicast address (its frames' TA).
 *     tid   0..15.
 *     ssn   starting sequence number, 0..4095.
 *   Needs DEVOURER_ACK_RESPONDER.
 *
 * Event (docs/logging.md): `ba.session` {ok, peer, tid, ssn, attempts, [why]}.
 * It is called only where AdapterCaps::blockack_rx says needs_session. */
#ifndef DEVOURER_BLOCKACK_SESSION_ENV_H
#define DEVOURER_BLOCKACK_SESSION_ENV_H

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <thread>

#include "AdapterCaps.h"
#include "DeviceConfig.h"
#include "Event.h"
#include "IRadio.h"
#include "logger.h"

namespace devourer {

struct BlockAckSessionRequest {
  MacAddr peer{};
  uint8_t tid = 0;
  uint16_t ssn = 0;
};

/* Decimal digits only, at most `max`. */
inline std::optional<unsigned> blockack_parse_uint(const std::string &s,
                                                   unsigned max) {
  if (s.empty() || s.size() > 4)
    return std::nullopt;
  unsigned v = 0;
  for (const char c : s) {
    if (c < '0' || c > '9')
      return std::nullopt;
    v = v * 10 + static_cast<unsigned>(c - '0');
  }
  return v <= max ? std::optional<unsigned>(v) : std::nullopt;
}

/* nullopt when DEVOURER_BLOCKACK_SESSION is unset. `bad` is set when it is set
 * but unusable - the demo refuses to run rather than measure an unarmed
 * session as an armed one. */
inline std::optional<BlockAckSessionRequest>
blockack_session_request_from_env(const Logger_t &log, bool &bad) {
  bad = false;
  const char *e = std::getenv("DEVOURER_BLOCKACK_SESSION");
  if (e == nullptr || *e == '\0')
    return std::nullopt;
  const std::string v(e);
  const size_t c1 = v.find(',');
  const size_t c2 = c1 == std::string::npos ? c1 : v.find(',', c1 + 1);
  std::optional<MacAddr> peer;
  std::optional<unsigned> tid, ssn;
  if (c2 != std::string::npos) {
    peer = parse_mac(v.substr(0, c1));
    tid = blockack_parse_uint(v.substr(c1 + 1, c2 - c1 - 1), 15);
    ssn = blockack_parse_uint(v.substr(c2 + 1), 4095);
  }
  if (!peer || (peer->bytes[0] & 0x01u) || !tid || !ssn) {
    log->error("DEVOURER_BLOCKACK_SESSION='{}' is not <unicast peer>,"
               "<tid 0..15>,<ssn 0..4095>", e);
    bad = true;
    return std::nullopt;
  }
  const char *resp = std::getenv("DEVOURER_ACK_RESPONDER");
  if (resp == nullptr || !parse_mac(resp)) {
    log->error("DEVOURER_BLOCKACK_SESSION needs a valid "
               "DEVOURER_ACK_RESPONDER");
    bad = true;
    return std::nullopt;
  }
  return BlockAckSessionRequest{*peer, static_cast<uint8_t>(*tid),
                                static_cast<uint16_t>(*ssn)};
}

/* Arm and emit `ba.session`. A backend refuses until bring-up has armed the
 * responder, so a refusal is retried ten times, 500 ms apart; the event
 * reports the last outcome. `stop` and `rx_ended` end the wait early. */
inline bool blockack_session_run(IRadio *dev, const BlockAckSessionRequest &req,
                                 EventSink &ev, const Logger_t &log,
                                 const std::atomic<bool> &stop,
                                 const std::atomic<bool> &rx_ended) {
  const BlockAckRx rule = dev->GetAdapterCaps().blockack_rx;
  bool ok = false;
  int attempts = 0;
  const char *why = nullptr;
  if (rule != BlockAckRx::NeedsSession) {
    why = blockack_rx_name(rule);
  } else {
    while (attempts < 10 && !stop.load() && !rx_ended.load()) {
      ++attempts;
      ok = dev->SetBlockAckSession(req.peer, req.tid, req.ssn);
      if (ok)
        break;
      for (int s = 0; s < 500 && !stop.load(); s += 50)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    if (!ok)
      why = rx_ended.load() ? "rx_not_running" : "refused";
  }
  char peer[18];
  std::snprintf(peer, sizeof(peer), "%02x:%02x:%02x:%02x:%02x:%02x",
                req.peer.bytes[0], req.peer.bytes[1], req.peer.bytes[2],
                req.peer.bytes[3], req.peer.bytes[4], req.peer.bytes[5]);
  {
    Ev e(ev, "ba.session");
    e.f("ok", ok ? 1 : 0)
        .f("peer", peer)
        .f("tid", static_cast<int>(req.tid))
        .f("ssn", static_cast<int>(req.ssn))
        .f("attempts", attempts);
    if (why != nullptr)
      e.f("why", why);
  }
  if (!ok)
    log->error("DEVOURER_BLOCKACK_SESSION: not armed ({}) after {} attempt(s)",
               why, attempts);
  return ok;
}

} /* namespace devourer */

#endif /* DEVOURER_BLOCKACK_SESSION_ENV_H */
