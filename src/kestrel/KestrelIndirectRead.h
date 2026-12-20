#pragma once

#include <cstdint>

namespace kestrel {

/* Retry a failed window transfer once, reselecting the address. Only the
 * data transfer itself can distinguish a real all-ones word on USB. */
template <class Select, class Read>
bool try_read_indirect(uint32_t addr, uint32_t &out, Select &&select,
                       Read &&read) {
  for (int attempt = 0; attempt < 2; ++attempt) {
    if (!select(addr))
      return false;
    uint32_t word;
    if (read(word)) {
      out = word;
      return true;
    }
  }
  return false;
}

} // namespace kestrel
