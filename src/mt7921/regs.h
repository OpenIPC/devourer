/* SPDX-License-Identifier: BSD-3-Clause-Clear */
/* Register addresses and descriptor fields, from the kernel's mt76
 * (mt792x_regs.h, mt7921/regs.h, mt76_connac2_mac.h). Copyright (C) 2020, 2022,
 * 2023 MediaTek Inc. Licence text: LICENSE-mt76.
 *
 * Addresses are the chip's own. Where mt76 writes a BAR0 offset (0xd4208) this
 * has the address behind it (0x7c024208), so both buses can use one name. */
#pragma once

#include <cstdint>

namespace mt7921 {

constexpr uint32_t BIT(int n) { return 1u << n; }
constexpr uint32_t GENMASK(int h, int l) {
  return (0xffffffffu >> (31 - h)) & (0xffffffffu << l);
}
constexpr uint32_t PREP(uint32_t mask, uint32_t v) {
  return (v << __builtin_ctz(mask)) & mask;
}
constexpr uint32_t GET(uint32_t mask, uint32_t v) {
  return (v & mask) >> __builtin_ctz(mask);
}

/* identity */
constexpr uint32_t MT_HW_BOUND = 0x70010020;
constexpr uint32_t MT_HW_CHIPID = 0x70010200;
constexpr uint32_t MT_HW_REV = 0x70010204;

/* ownership, power, firmware state */
constexpr uint32_t MT_CONN_ON_LPCTL = 0x7c060010;
constexpr uint32_t PCIE_LPCR_HOST_SET_OWN = BIT(0);
constexpr uint32_t PCIE_LPCR_HOST_CLR_OWN = BIT(1);
constexpr uint32_t PCIE_LPCR_HOST_OWN_SYNC = BIT(2);
constexpr uint32_t MT_CONN_ON_MISC = 0x7c0600f0;
constexpr uint32_t MT_TOP_MISC_FW_STATE = GENMASK(2, 0);
constexpr uint32_t MT_TOP_MISC2_FW_PWR_ON = BIT(0);
constexpr uint32_t MT_TOP_MISC2_FW_N9_RDY = GENMASK(1, 0);
constexpr uint32_t MT_TOP_LPCR_HOST_BAND0 = 0x18060010;
constexpr uint32_t MT_TOP_LPCR_HOST_FW_OWN = BIT(0);
constexpr uint32_t MT_TOP_LPCR_HOST_DRV_OWN = BIT(1);
constexpr uint32_t MT_WFSYS_SW_RST_B = 0x18000140;
constexpr uint32_t WFSYS_SW_RST_B = BIT(0);
constexpr uint32_t WFSYS_SW_INIT_DONE = BIT(4);
constexpr uint32_t MT_SWDEF_MODE = 0x0041f23c;

/* PCIe MAC (BAR0 0x10000) */
constexpr uint32_t MT_PCIE_MAC_INT_ENABLE = 0x74030188;
constexpr uint32_t MT_PCIE_MAC_PM = 0x74030194;
constexpr uint32_t MT_PCIE_MAC_PM_L0S_DIS = BIT(8);

/* WFDMA0 (BAR0 0xd4000) */
constexpr uint32_t MT_WFDMA0(uint32_t o) { return 0x7c024000 + o; }
constexpr uint32_t MT_WFDMA0_RST = MT_WFDMA0(0x100);
constexpr uint32_t MT_WFDMA0_RST_LOGIC_RST = BIT(4);
constexpr uint32_t MT_WFDMA0_RST_DMASHDL_ALL_RST = BIT(5);
constexpr uint32_t MT_WFDMA0_HOST_INT_ENA = MT_WFDMA0(0x204);
constexpr uint32_t MT_WFDMA0_GLO_CFG = MT_WFDMA0(0x208);
constexpr uint32_t GLO_TX_DMA_EN = BIT(0);
constexpr uint32_t GLO_TX_DMA_BUSY = BIT(1);
constexpr uint32_t GLO_RX_DMA_EN = BIT(2);
constexpr uint32_t GLO_RX_DMA_BUSY = BIT(3);
constexpr uint32_t GLO_DMA_SIZE = GENMASK(5, 4);
constexpr uint32_t GLO_TX_WB_DDONE = BIT(6);
constexpr uint32_t GLO_FIFO_DIS_CHECK = BIT(11);
constexpr uint32_t GLO_FIFO_LITTLE_ENDIAN = BIT(12);
constexpr uint32_t GLO_RX_WB_DDONE = BIT(13);
constexpr uint32_t GLO_CSR_DISP_BASE_PTR_CHAIN_EN = BIT(15);
constexpr uint32_t GLO_OMIT_RX_INFO_PFET2 = BIT(21);
constexpr uint32_t GLO_OMIT_RX_INFO = BIT(27);
constexpr uint32_t GLO_OMIT_TX_INFO = BIT(28);
constexpr uint32_t GLO_CLK_GAT_DIS = BIT(30);
constexpr uint32_t MT_WFDMA0_RST_DTX_PTR = MT_WFDMA0(0x20c);
constexpr uint32_t MT_WFDMA0_GLO_CFG_EXT0 = MT_WFDMA0(0x2b0);
constexpr uint32_t EXT0_CSR_TX_DMASHDL_EN = BIT(6);
constexpr uint32_t MT_WFDMA0_PRI_DLY_INT_CFG0 = MT_WFDMA0(0x2f0);
constexpr uint32_t MT_WFDMA0_TX_RING(int n) { return MT_WFDMA0(0x300 + n * 16); }
constexpr uint32_t MT_WFDMA0_RX_RING(int n) { return MT_WFDMA0(0x500 + n * 16); }
/* A ring's registers, and the control word of its descriptors {buf0, ctrl, buf1, info} */
constexpr uint32_t CTL_SD_LEN0 = GENMASK(29, 16);
constexpr uint32_t CTL_LAST_SEC0 = BIT(30);
constexpr uint32_t CTL_DMA_DONE = BIT(31);
constexpr uint32_t REG_BASE = 0, REG_SIZE = 4, REG_CPU = 8, REG_DMA = 12;
constexpr uint32_t MT_WFDMA0_TX_EXT(int n) { return MT_WFDMA0(0x600 + n * 4); }
constexpr uint32_t MT_WFDMA0_RX_EXT(int n) { return MT_WFDMA0(0x680 + n * 4); }
constexpr uint32_t MT_DMASHDL_SW_CONTROL = 0x7c026004;
constexpr uint32_t MT_DMASHDL_BYPASS = BIT(28);
constexpr uint32_t MT_WFDMA_DUMMY_CR = 0x54000120;
constexpr uint32_t MT_WFDMA_NEED_REINIT = BIT(1);

/* MAC, band 0 */
constexpr uint32_t MT_MDP_DCR0 = 0x820cd000;
constexpr uint32_t MT_MDP_DCR0_DAMSDU_EN = BIT(15);
constexpr uint32_t MT_MDP_DCR0_RX_HDR_TRANS_EN = BIT(19);
constexpr uint32_t MT_MDP_DCR1 = 0x820cd004;
constexpr uint32_t MT_MDP_DCR1_MAX_RX_LEN = GENMASK(15, 3);
/* Not in mt76, found on both chips (BirriaSDR names the block PDA): the loader that
 * puts a download into the chip's memory. Address and length arm it; the status is
 * 0x25 once all of it has arrived. The error word is what the ROM's checksum leaves
 * over: 0 for an image that ends in its checksum word, anything for plain data. */
constexpr uint32_t MT_PDA_ADDR = 0x54000800, MT_PDA_LEN = 0x54000804;
constexpr uint32_t MT_PDA_STATUS = 0x54000808, MT_PDA_STATUS_DONE = 0x25,
                   MT_PDA_STATUS_ARMED = 0x04; /* or never used; else from bit 8 the bytes missing */
constexpr uint32_t MT_PDA_ERROR = 0x54000814;
/* The ROM's commands to arm it and to start what it loaded */
constexpr uint8_t CMD_TARGET_ADDRESS_LEN = 0x01, CMD_FW_START = 0x02;
/* The chip's own side of the DMA; bit 2: it takes what the host sends. */
constexpr uint32_t MT_MCU_DMA0_GLO_CFG = 0x54000208, MT_MCU_DMA0_FROM_HOST = BIT(2);
constexpr uint32_t MT_WTBL_UPDATE = 0x820d4230;
constexpr uint32_t MT_WTBL_UPDATE_WLAN_IDX = GENMASK(9, 0);
constexpr uint32_t MT_WTBL_UPDATE_ADM_COUNT_CLEAR = BIT(12);
constexpr uint32_t MT_WTBL_UPDATE_BUSY = BIT(31);
constexpr uint32_t MT_TMAC(uint32_t o) { return 0x820e4000 + o; }
constexpr uint32_t MT_TMAC_CDTR = MT_TMAC(0x090);
constexpr uint32_t MT_TMAC_ODTR = MT_TMAC(0x094);
constexpr uint32_t MT_TMAC_ICR0 = MT_TMAC(0x0a4);
constexpr uint32_t MT_TMAC_CTCR0 = MT_TMAC(0x0f4);
constexpr uint32_t MT_ARB_SCR = 0x820e3080;
constexpr uint32_t MT_ARB_SCR_TX_RX_DISABLE = BIT(8) | BIT(9);
constexpr uint32_t MT_DMA_DCR0 = 0x820e7000;
constexpr uint32_t MT_DMA_DCR0_MAX_RX_LEN = GENMASK(15, 3);
constexpr uint32_t MT_DMA_DCR0_RXD_G5_EN = BIT(23);
constexpr uint32_t MT_WTBLOFF_TOP_RSCR = 0x820e9008;
constexpr uint32_t MT_MIB_SCR1 = 0x820ed004;

/* TX-free event, one word per frame */
constexpr uint32_t TX_FREE_COUNT = GENMASK(12, 0); /* times sent */
constexpr uint32_t TX_FREE_STATUS = GENMASK(14, 13);

/* TXD */
constexpr uint32_t TXD0_Q_IDX = GENMASK(31, 25);
constexpr uint32_t TXD0_PKT_FMT = GENMASK(24, 23);
constexpr uint32_t TXD0_TX_BYTES = GENMASK(15, 0);
constexpr uint32_t TX_TYPE_CT = 0, TX_TYPE_SF = 1, TX_TYPE_CMD = 2;
constexpr uint32_t LMAC_BE = 1, LMAC_ALTX0 = 0x10; /* best effort; management */
constexpr uint32_t MCU_PORT_RX_Q0 = 0x20;
constexpr uint32_t TXD1_LONG_FORMAT = BIT(31);
constexpr uint32_t TXD1_HDR_FORMAT = GENMASK(17, 16);
constexpr uint32_t HDR_FORMAT_CMD = 1, HDR_FORMAT_802_11 = 2;
constexpr uint32_t TXD1_HDR_INFO = GENMASK(15, 11);
constexpr uint32_t TXD1_WLAN_IDX = GENMASK(9, 0);
constexpr uint32_t TXD2_FIX_RATE = BIT(31);
constexpr uint32_t TXD2_POWER_OFFSET = GENMASK(29, 24);
constexpr uint32_t TXD2_FRAG = GENMASK(15, 14); /* none, first, middle, last */
constexpr uint32_t TXD2_HTC_VLD = BIT(13);
constexpr uint32_t TXD2_MULTICAST = BIT(10);
constexpr uint32_t TXD2_FRAME_TYPE = GENMASK(5, 4);
constexpr uint32_t TXD2_SUB_TYPE = GENMASK(3, 0);
constexpr uint32_t TXD3_SN_VALID = BIT(31);
constexpr uint32_t TXD3_BA_DISABLE = BIT(28);
constexpr uint32_t TXD3_SEQ = GENMASK(27, 16);
constexpr uint32_t TXD3_REM_TX_COUNT = GENMASK(15, 11);
constexpr uint32_t TX_TRIES_MAX = 30; /* of REM_TX_COUNT; mt76 sends 31 with beacons only */
constexpr uint32_t TXD3_NO_ACK = BIT(0);
constexpr uint32_t TXD5_TX_STATUS_HOST = BIT(10);
constexpr uint32_t TXD5_PID = GENMASK(7, 0);
constexpr uint32_t TXD6_TX_RATE = GENMASK(29, 16);
constexpr uint32_t TXD6_SGI = GENMASK(15, 14);
constexpr uint32_t TXD6_HELTF = GENMASK(13, 12);
constexpr uint32_t TXD6_LDPC = BIT(11);
constexpr uint32_t TXD6_FIXED_BW = BIT(2);
constexpr uint32_t TXD6_BW = GENMASK(1, 0);
constexpr uint32_t TXD7_TYPE = GENMASK(21, 20);
constexpr uint32_t TXD7_SUB_TYPE = GENMASK(19, 16);
constexpr uint32_t TXD7_SPE_IDX = GENMASK(15, 11);
constexpr uint32_t RATE_STBC = BIT(13);
constexpr uint32_t RATE_NSS = GENMASK(12, 10);
constexpr uint32_t RATE_MODE = GENMASK(9, 6);
constexpr uint32_t RATE_IDX = GENMASK(5, 0);
enum PhyMode : uint32_t {
  PHY_CCK = 0, PHY_OFDM = 1, PHY_HT = 2, PHY_HT_GF = 3, PHY_VHT = 4,
  PHY_HE_SU = 8, PHY_HE_EXT_SU = 9, PHY_HE_TB = 10, PHY_HE_MU = 11,
};

/* RXD */
constexpr uint32_t RXD0_LENGTH = GENMASK(15, 0);
constexpr uint32_t RXD0_PKT_FLAG = GENMASK(19, 16);
constexpr uint32_t RXD0_PKT_TYPE = GENMASK(31, 27);
constexpr uint32_t PKT_TXS = 0, PKT_NORMAL = 2, PKT_TXRX_NOTIFY = 6,
                   PKT_RX_EVENT = 7, PKT_NORMAL_MCU = 8;
constexpr uint32_t RXD1_GROUP_1 = BIT(11), RXD1_GROUP_2 = BIT(12),
                   RXD1_GROUP_3 = BIT(13), RXD1_GROUP_4 = BIT(14),
                   RXD1_GROUP_5 = BIT(15);
constexpr uint32_t RXD1_FCS_ERR = BIT(27);
constexpr uint32_t RXD1_BAND_IDX = BIT(28);
constexpr uint32_t RXD2_HDR_TRANS = BIT(13);
constexpr uint32_t RXD2_HDR_OFFSET = GENMASK(15, 14);
constexpr uint32_t RXD2_MAX_LEN_ERROR = BIT(24);
constexpr uint32_t RXD3_CH_FREQ = GENMASK(15, 8);
constexpr uint32_t PRXV_TX_RATE = GENMASK(6, 0);
constexpr uint32_t PRXV_NSTS = GENMASK(9, 7);
constexpr uint32_t PRXV_HT_AD_CODE = BIT(11);
constexpr uint32_t PRXV_FRAME_MODE = GENMASK(14, 12);
constexpr uint32_t PRXV_HT_SGI = GENMASK(16, 15);
constexpr uint32_t PRXV_HT_STBC = GENMASK(23, 22);
constexpr uint32_t PRXV_TX_MODE = GENMASK(27, 24);

} /* namespace mt7921 */
