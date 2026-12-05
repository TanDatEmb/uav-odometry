#include "odom_core/build_info.hpp"

namespace uav_odom
{

namespace
{
constexpr std::uint32_t kSpecRevision = 126U;  // docs/spec/architecture_rev126.md
}  // namespace

BuildInfo build_info()
{
  BuildInfo info{};
#if defined(__cpp_exceptions) || defined(__EXCEPTIONS)
  info.exceptions_enabled = true;
#endif
#if defined(__cpp_rtti) || defined(__GXX_RTTI)
  info.rtti_enabled = true;
#endif
  info.lockstep = ODOM_LOCKSTEP != 0;
  info.spec_revision = kSpecRevision;
  return info;
}

}  // namespace uav_odom
