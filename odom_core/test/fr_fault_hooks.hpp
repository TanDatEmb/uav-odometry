// Storage-fault hooks for the FlightRecorder fault tests: this binary interposes readdir(),
// fsync() and stat() so faults and incident durability are observable and deterministic.
#pragma once
#include <atomic>
#include <cstddef>
#include <filesystem>

#include "odom_core/log/flight_recorder.hpp"

extern std::atomic<int> g_readdir_calls_until_fail;  // < 0: never fail
extern std::atomic<int> g_incident_fsyncs;
extern std::atomic<bool> g_fail_even_incident_fsync;  // header sync ok, close sync fails
extern std::atomic<int> g_fail_nth_incident_fsync;    // fail only this 1-based incident fsync
extern std::atomic<int> g_stat_mcap_until_fail;       // < 0: never fail

namespace fr_fault
{
std::size_t count_channel(
  const std::filesystem::path & dir, const char * prefix, uav_odom::log::LogChannel ch);
int open_incident_fds();
}  // namespace fr_fault
