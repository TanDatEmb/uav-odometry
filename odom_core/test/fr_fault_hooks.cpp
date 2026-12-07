// Storage-fault hooks for the FlightRecorder fault tests (see fr_fault_hooks.hpp).
#include "fr_fault_hooks.hpp"

#include <dirent.h>
#include <dlfcn.h>
#include <sys/stat.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <climits>
#include <string>
#include <system_error>

#include "fr_test_util.hpp"

std::atomic<int> g_readdir_calls_until_fail{-1};
std::atomic<int> g_incident_fsyncs{0};
std::atomic<bool> g_fail_even_incident_fsync{false};
std::atomic<int> g_fail_nth_incident_fsync{-1};
std::atomic<int> g_stat_mcap_until_fail{-1};

namespace
{
bool fd_is_incident(int fd)
{
  std::array<char, PATH_MAX> target{};
  const std::string link = "/proc/self/fd/" + std::to_string(fd);
  const ssize_t len = ::readlink(link.c_str(), target.data(), target.size() - 1U);
  return len > 0 && std::string(target.data(), static_cast<std::size_t>(len)).find("/incidents/") !=
                      std::string::npos;
}
}  // namespace

extern "C" struct dirent * readdir(DIR * dirp)
{
  using Fn = struct dirent * (*)(DIR *);
  static const auto real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "readdir"));
  if (g_readdir_calls_until_fail.load() >= 0 && g_readdir_calls_until_fail.fetch_sub(1) == 0) {
    errno = EIO;
    return nullptr;
  }
  return real(dirp);
}

extern "C" int fsync(int fd)
{
  using Fn = int (*)(int);
  static const auto real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "fsync"));
  if (fd_is_incident(fd)) {
    const int nth = g_incident_fsyncs.fetch_add(1) + 1;
    if ((g_fail_even_incident_fsync.load() && (nth % 2) == 0) || nth == g_fail_nth_incident_fsync) {
      errno = EIO;
      return -1;
    }
  }
  return real(fd);
}

extern "C" int stat(const char * path, struct stat * buf)
{
  using Fn = int (*)(const char *, struct stat *);
  static const auto real = reinterpret_cast<Fn>(dlsym(RTLD_NEXT, "stat"));
  const std::string name(path);
  const bool mcap = name.size() > 5U && name.compare(name.size() - 5U, 5U, ".mcap") == 0;
  if (mcap && g_stat_mcap_until_fail.load() >= 0 && g_stat_mcap_until_fail.fetch_sub(1) == 0) {
    errno = EIO;
    return -1;
  }
  return real(path, buf);
}

namespace fr_fault
{
namespace fs = std::filesystem;
using namespace uav_odom::log;
using fr_util::read_mcap_msgs;
std::size_t count_channel(const fs::path & dir, const char * prefix, LogChannel ch)
{
  std::size_t total = 0U;
  for (const auto & ent : fs::directory_iterator(dir)) {
    if (ent.path().filename().string().rfind(prefix, 0U) == 0U) {
      for (const auto & msg : read_mcap_msgs(ent.path())) {
        total += (msg.channel == static_cast<std::uint16_t>(ch)) ? 1U : 0U;
      }
    }
  }
  return total;
}

// Sustained two-lane traffic that is faster than the incident export, plus segment rotation,
// quota enforcement every tick and a 1 s fsync period, all while one incident streams out.
// Rejects all three known faulty designs: ring overwrite loses unread window records,
int open_incident_fds()
{
  int found = 0;
  for (const auto & ent : fs::directory_iterator("/proc/self/fd")) {
    std::error_code ec;
    const auto target = fs::read_symlink(ent.path(), ec).string();
    found += (!ec && target.find("/incidents/") != std::string::npos) ? 1 : 0;
  }
  return found;
}
}  // namespace fr_fault
