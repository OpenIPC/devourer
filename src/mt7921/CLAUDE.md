# src/mt7921: MT7921E / MT7922E (Connac2) over PCIe

Port of the kernel's mt76. Measurements, limits and open problems:
`docs/mt7921.md`. Usage and what is not ported: the class comment in
`Mt7921Radio.h`.

- `Chip` is the core. It uses full chip addresses and knows no bus. `Bus.h` is
  the seam a USB bus would implement; `PcieBus` is the only one so far.
- `Chip` and `PcieBus` are single-threaded, but for `PcieBus::poll_events()`.
  `Mt7921Radio::_mu` serialises them;
  its pump thread is the only regular caller of `Chip::pump()`, but every command
  pumps too, so `on_frame` can run on any thread that holds `_mu`. It must only
  queue.
- **Don't read registers by trying.** An address nothing answers can hang the card
  until a cold boot. `PcieBus` refuses what is neither in mt76's window table nor
  in the two ranges its movable window serves, but those ranges have holes too.
- **After a reset, wait** (`PcieBus::start`): a command in the first millisecond
  is sometimes never answered.
- **A TX status of "ok" is not reception.** Without the station record of
  `Chip::injection_peer` an MT7921 sends HE with no packet extension, an MT7922
  loses it at many frame lengths, and every status still says "ok".
- **An ACK counts only if it goes to the chip's own address,** and a peer needs its
  own station-table entry (`Chip::peer_entry`). Both failures look like a deaf peer.
- **Temperature:** the only limit is mt76's own `DowngradeTxStreamTemp 105 115`.
  `mt7921probe --max-temp` is for the bench; don't move it here.
- **A program instead of the firmware** (`Chip::load_program`, `examples/mt7921probe`):
  if its process dies, only a second one with the same card can stop it. Without that, or
  if it touches a chip held in reset, the card can hang until it is unplugged. No stream
  through a small event ring on an MT7922: the same can happen (docs/mt7921.md, "Open").
- **For a USB bus,** `src/mt76usb/`'s control and bulk transfers fit; its register
  helpers don't (address bits 30 and 31 are flags there, registers here).
