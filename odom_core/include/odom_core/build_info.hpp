// Build identity of odom_core, written into the M16 Boot Header.
#pragma once

#include <cstdint>

namespace uav_odom
{

struct BuildInfo
{
  bool exceptions_enabled;
  bool rtti_enabled;
  bool lockstep;
  std::uint32_t spec_revision;
};

// Flags odom_core itself was compiled with (rule 10 requires both features off).
[[nodiscard]] BuildInfo build_info();

}  // namespace uav_odom
