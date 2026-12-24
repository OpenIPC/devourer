/* The PCIe transport's settings from the environment, for the demos (the
 * library reads none). */
#pragma once

#include <cstdlib>

#include "PcieTransport.h"

/* DEVOURER_PCIE_DIRECT=1: PcieTransport::Config::direct, a machine without an
 * IOMMU. tests/pcie_direct_run.py sets it, and the device up for it. */
inline devourer::PcieTransport::Config pcie_config_from_env() {
  devourer::PcieTransport::Config cfg;
  const char *v = std::getenv("DEVOURER_PCIE_DIRECT");
  cfg.direct = v && *v && *v != '0';
  return cfg;
}
