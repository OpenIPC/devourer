/* RTL8822C: the 5 GHz TXAGC reference from the EFUSE's PG table (no device).
 * First one RTL8822CE: its base bytes for ch36 and ch140, and the indices the
 * in-kernel rtw88 showed for that card (debugfs tx_pwr_tbl, column "base", MCS7
 * at 20 MHz; OFDM is 4 above, so its difference is +2 and BW20's 0). Then made-up
 * bytes for what that card does not show: other differences and groups. */
#include <cstdio>
#include <cstring>

#include "jaguar3/TxPwrPg8822c.h"

using namespace jaguar3;

static int failures = 0;
static void expect(const char *what, int got, int want) {
  if (got == want)
    return;
  std::printf("FAIL %s: got %d, want %d\n", what, got, want);
  ++failures;
}

int main() {
  uint8_t map[0x100];
  std::memset(map, 0xFF, sizeof(map));
  expect("unprogrammed map", pg_ref_5g_8822c(map, kPg5gA, 140),
         kTxPwrUnprogrammed);

  map[0x22 + 0] = 0x54, map[0x22 + 9] = 0x4c, map[0x22 + 14] = 0x02;
  map[0x4C + 0] = 0x4e, map[0x4C + 9] = 0x4d, map[0x4C + 14] = 0x02;
  expect("RTL8822CE A ch36", pg_ref_5g_8822c(map, kPg5gA, 36), 84);
  expect("RTL8822CE B ch36", pg_ref_5g_8822c(map, kPg5gB, 36), 78);
  expect("RTL8822CE A ch140", pg_ref_5g_8822c(map, kPg5gA, 140), 76);
  expect("RTL8822CE B ch140", pg_ref_5g_8822c(map, kPg5gB, 140), 77);

  for (int g = 0; g < 14; ++g) {
    map[0x22 + g] = static_cast<uint8_t>(0x30 + g);
    map[0x4C + g] = static_cast<uint8_t>(0x50 + g);
  }
  map[0x22 + 0] = 88, map[0x22 + 9] = 80;
  map[0x4C + 0] = 74, map[0x4C + 9] = 73;
  map[0x22 + 14] = 0xE0; /* BW20 -2, OFDM 0 */
  map[0x4C + 14] = 0x24; /* BW20 +2, OFDM +4 */
  expect("A ch36", pg_ref_5g_8822c(map, kPg5gA, 36), 84);
  expect("B ch36", pg_ref_5g_8822c(map, kPg5gB, 36), 78);
  expect("A ch140", pg_ref_5g_8822c(map, kPg5gA, 140), 76);
  expect("B ch140", pg_ref_5g_8822c(map, kPg5gB, 140), 77);

  /* every channel in its kernel group: base 0x30 + group, difference -2 */
  const struct { uint8_t ch; int group; } groups[] = {
      {44, 1},   {48, 1},   {52, 2},   {56, 2},   {60, 3},   {64, 3},
      {100, 4},  {104, 4},  {108, 5},  {112, 5},  {116, 6},  {120, 6},
      {124, 7},  {128, 7},  {132, 8},  {136, 8},  {149, 10}, {153, 10},
      {157, 11}, {161, 11}, {165, 12}, {169, 12},
      {173, 13}, {177, 13}};
  for (const auto &x : groups)
    expect("group", pg_ref_5g_8822c(map, kPg5gA, x.ch), 0x30 + x.group - 4);

  expect("ch40 in ch36's group", pg_ref_5g_8822c(map, kPg5gA, 40), 84);
  expect("ch144 in ch140's group", pg_ref_5g_8822c(map, kPg5gA, 144), 76);
  expect("ch14 has no 5 GHz reference", pg_ref_5g_8822c(map, kPg5gA, 14),
         kTxPwrUnprogrammed);
  expect("2.4 GHz has no 5 GHz reference", pg_ref_5g_8822c(map, kPg5gA, 6),
         kTxPwrUnprogrammed);
  map[0x22 + 9] = 0x80;
  expect("base over 7 bits", pg_ref_5g_8822c(map, kPg5gA, 140),
         kTxPwrUnprogrammed);
  map[0x22 + 9] = 0x7f, map[0x22 + 14] = 0x70;
  expect("clamped high", pg_ref_5g_8822c(map, kPg5gA, 140), 0x7f);
  map[0x22 + 9] = 3, map[0x22 + 14] = 0x80;
  expect("clamped low", pg_ref_5g_8822c(map, kPg5gA, 140), 0);

  map[0x22 + 9] = 80, map[0x22 + 14] = 0xFF;
  expect("no difference programmed: -1, as the vendor reads it",
         pg_ref_5g_8822c(map, kPg5gA, 140), 78);

  if (failures)
    return 1;
  std::printf("txpwr_pg_8822c: ok\n");
  return 0;
}
