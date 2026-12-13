#pragma once

/* The decision behind HalKestrel::try_read_mac_mem32, a read of one MAC SRAM
 * word through the indirect window (select the address, read the window) for
 * a caller that writes back what it read. Pure over the three accesses, so
 * tests/kestrel_indirect_read_selftest.cpp pins it headless.
 *
 * A failed wide read returns the transport's all-ones sentinel, and one
 * transfer can fail while the link still answers. So an all-ones word counts
 * only when the address is selected again, a second read also returns all
 * ones, and the select register then reads back that address. Otherwise it
 * is refused, which also refuses a real all-ones word on a part whose select
 * does not read back.
 *
 * Measured on one 8832CU (TP-Link TX50UH, USB 3): the select register read
 * back the address written, both before and after a data read, at the
 * responder macid's CCTL words 5 and 6 and at BA CAM entry 2, in 4 of 4
 * bring-ups (12 of 12 reads). Not measured: the 8852B, a read whose
 * transfer actually failed (none did), and a word that really is all ones
 * (none was), so the all-ones path itself has not run on hardware. */

#include <cstdint>

namespace kestrel {

/* select(addr) -> bool (the write went out), read() -> the window word,
 * read_select() -> the select register's value. */
template <class Select, class Read, class ReadSelect>
bool try_read_indirect(uint32_t addr, uint32_t &out, Select &&select,
                       Read &&read, ReadSelect &&read_select) {
  if (!select(addr))
    return false;
  out = read();
  if (out != 0xFFFFFFFFu)
    return true;
  if (!select(addr))
    return false;
  out = read();
  if (out != 0xFFFFFFFFu)
    return true; /* the first read was the failure; this one is the word */
  return read_select() == addr;
}

} // namespace kestrel
