// Tests for McapWriter (M16, F16): Boot Header rejection, incident metadata, and kill -9 survival.
#include <gtest/gtest.h>
#include <sys/resource.h>
#include <sys/wait.h>
#include <unistd.h>

#include <array>
#include <csignal>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <string>
#include <vector>

#include "odom_core/log/mcap_writer.hpp"

namespace
{

using namespace uav_odom::log;
using uav_odom::types::ErrorCode;

constexpr std::size_t kMagicLen = 8U, kRecHdrLen = 9U, kByteBits = 8U, kFsizeBumpBytes = 10U;
constexpr std::uint8_t kOpHdr = 0x01U, kOpChan = 0x04U, kOpMsg = 0x05U, kOpMeta = 0x0CU;
constexpr std::int64_t kT1SecNs = 1'000'000'000LL, kT2SecNs = 2'000'000'000LL,
                       kTIncNs = 25'000'000'000LL, kTIncMsgNs = 20'000'000'000LL;
constexpr double kTestLatDeg = 21.0285, kTestAltM = 15.0, kTestGammaMps2 = 9.7867;

BootHeader valid_boot_header()
{
  BootHeader h{};
  h.git_commit = "deadbeef";
  h.build_flags = "-O2 -fno-exceptions";
  h.cpu_arch = "x86_64";
  h.airframe_id = "quad_x_500";
  h.lidar_serial = "MID360S_001";
  h.c_body_l_m = {0.0, 0.0, -0.05};
  h.r_body_m = 0.45;
  h.extrinsics_sha256 = "def456";
  h.m15_config_sha256 = "ghi789";
  h.px4_config_sha256 = "jkl012";
  h.git_dirty = false;
  h.origin_lat_deg = kTestLatDeg;
  h.origin_alt_m = kTestAltM;
  h.origin_gamma_mps2 = kTestGammaMps2;
  return h;
}

class TempDir
{
public:
  explicit TempDir(const std::string & tag)
  {
    path_ = std::filesystem::temp_directory_path() /
            ("wp07_mcap_" + tag + "_" + std::to_string(getpid()));
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~TempDir() { std::filesystem::remove_all(path_); }
  [[nodiscard]] const std::filesystem::path & path() const noexcept { return path_; }

private:
  std::filesystem::path path_;
};

std::uint64_t read_u64_le(const std::uint8_t * ptr)
{
  std::uint64_t val = 0U;
  for (std::size_t idx = 0U; idx < kMagicLen; ++idx) {
    val |= static_cast<std::uint64_t>(ptr[idx]) << (kByteBits * idx);
  }
  return val;
}

std::vector<std::uint8_t> read_file_bytes(const std::filesystem::path & p)
{
  std::ifstream in(p, std::ios::binary);
  return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

bool has_required_prekill_records(const std::vector<std::uint8_t> & raw)
{
  bool saw_hdr = false, saw_meta = false, saw_chan = false, saw_msg = false;
  std::size_t off = kMagicLen;
  while (off + kRecHdrLen <= raw.size()) {
    const std::uint8_t op = raw[off];
    const std::uint64_t len = read_u64_le(&raw[off + 1U]);
    off += kRecHdrLen;
    if (off + len > raw.size()) {
      return false;
    }
    saw_hdr = saw_hdr || (op == kOpHdr);
    saw_meta = saw_meta || (op == kOpMeta);
    saw_chan = saw_chan || (op == kOpChan);
    saw_msg = saw_msg || (op == kOpMsg);
    off += len;
  }
  return saw_hdr && saw_meta && saw_chan && saw_msg;
}

TEST(M16McapWriter, RejectsInvalidBootHeaderAndArgs)
{
  TempDir dir("bad_hdr");
  const auto path = (dir.path() / "bad.mcap").string();
  const McapChannelDef ch{1U, "/odom/t1", "raw"};
  McapWriter writer;

  BootHeader empty_serial = valid_boot_header();
  empty_serial.lidar_serial.clear();
  EXPECT_EQ(writer.open(path, empty_serial, &ch, 1U), ErrorCode::kBootHeaderInvalid);
  EXPECT_FALSE(writer.is_open());

  BootHeader nan_gamma = valid_boot_header();
  nan_gamma.origin_gamma_mps2 = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(writer.open(path, nan_gamma, &ch, 1U), ErrorCode::kBootHeaderInvalid);

  BootHeader zero_gamma = valid_boot_header();
  zero_gamma.origin_gamma_mps2 = 0.0;
  EXPECT_EQ(writer.open(path, zero_gamma, &ch, 1U), ErrorCode::kBootHeaderInvalid);

  BootHeader unset_ball = valid_boot_header();  // ADR-0007: r_body has no default
  unset_ball.r_body_m = 0.0;
  EXPECT_EQ(writer.open(path, unset_ball, &ch, 1U), ErrorCode::kBootHeaderInvalid);

  BootHeader unset_centre = valid_boot_header();  // caller forgot c_body: NaN default fails
  unset_centre.c_body_l_m = BootHeader{}.c_body_l_m;
  EXPECT_EQ(writer.open(path, unset_centre, &ch, 1U), ErrorCode::kBootHeaderInvalid);
  EXPECT_FALSE(BootHeader{}.is_valid());

  BootHeader nan_centre = valid_boot_header();
  nan_centre.c_body_l_m[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(writer.open(path, nan_centre, &ch, 1U), ErrorCode::kBootHeaderInvalid);

  EXPECT_EQ(writer.open("", valid_boot_header(), &ch, 1U), ErrorCode::kOutOfRange);
  EXPECT_EQ(writer.open(path, valid_boot_header(), nullptr, 1U), ErrorCode::kOutOfRange);
}

TEST(M16McapWriter, WritesValidMcapAndIncidentMeta)
{
  TempDir dir("valid");
  const auto seg_path = dir.path() / "seg_0000.mcap";
  const auto inc_path = dir.path() / "inc_0000.mcap";
  const std::array<McapChannelDef, 2> chans{{{1U, "/odom/t1", "raw"}, {2U, "/odom/t2", "raw"}}};

  McapWriter writer;
  ASSERT_EQ(
    writer.open(seg_path.string(), valid_boot_header(), chans.data(), chans.size()),
    ErrorCode::kOk);
  ASSERT_TRUE(writer.is_open());
  const std::array<std::uint8_t, 6> p0{1U, 2U, 3U, 4U, 5U, 6U};
  EXPECT_TRUE(writer.write_message(1U, 0U, kT1SecNs, p0.data(), p0.size()));
  EXPECT_TRUE(writer.write_message(2U, 1U, kT2SecNs, p0.data(), p0.size()));
  EXPECT_TRUE(writer.fsync());
  EXPECT_TRUE(writer.close());
  EXPECT_FALSE(writer.is_open());

  const auto raw = read_file_bytes(seg_path);
  EXPECT_EQ(raw.size(), writer.bytes_written());
  ASSERT_GE(raw.size(), kMagicLen * 2U);
  EXPECT_EQ(
    std::string(raw.begin(), raw.begin() + kMagicLen), std::string("\x89MCAP0\r\n", kMagicLen));
  EXPECT_EQ(std::string(raw.end() - kMagicLen, raw.end()), std::string("\x89MCAP0\r\n", kMagicLen));

  const IncidentMeta inc{7U, kTIncNs};
  ASSERT_EQ(
    writer.open(inc_path.string(), valid_boot_header(), chans.data(), chans.size(), &inc),
    ErrorCode::kOk);
  EXPECT_TRUE(writer.write_message(1U, 0U, kTIncMsgNs, p0.data(), p0.size()));
  EXPECT_TRUE(writer.close());
  const auto inc_raw = read_file_bytes(inc_path);
  const std::string inc_str(inc_raw.begin(), inc_raw.end());
  EXPECT_NE(inc_str.find("uav_odom.incident"), std::string::npos);
  EXPECT_NE(inc_str.find("25000000000"), std::string::npos);
}

TEST(M16McapWriter, Kill9PreservesSyncedPreKillMcap)
{
  TempDir dir("sigkill");
  const auto seg_path = dir.path() / "seg_0000.mcap";
  int pfd[2]{-1, -1};
  ASSERT_EQ(pipe(pfd), 0);
  const pid_t child = fork();
  ASSERT_GE(child, 0);
  if (child == 0) {
    close(pfd[0]);
    const McapChannelDef ch{1U, "/odom/t1", "raw"};
    McapWriter writer;
    if (writer.open(seg_path.string(), valid_boot_header(), &ch, 1U) != ErrorCode::kOk) {
      _exit(2);
    }
    const std::array<std::uint8_t, kMagicLen> payload{1U, 2U, 3U};
    (void)writer.write_message(1U, 0U, kT2SecNs, payload.data(), payload.size());
    (void)writer.fsync();
    const char ready = 'R';
    if (write(pfd[1], &ready, 1U) != 1) {
      _exit(3);
    }
    close(pfd[1]);
    pause();
    _exit(0);
  }
  close(pfd[1]);
  char ready = 0;
  ASSERT_EQ(read(pfd[0], &ready, 1U), 1);
  close(pfd[0]);
  ASSERT_EQ(ready, 'R');
  ASSERT_EQ(kill(child, SIGKILL), 0);
  int status = 0;
  ASSERT_EQ(waitpid(child, &status, 0), child);
  EXPECT_TRUE(WIFSIGNALED(status));

  const auto raw = read_file_bytes(seg_path);
  ASSERT_GE(raw.size(), kMagicLen * 2U);
  EXPECT_EQ(
    std::string(raw.begin(), raw.begin() + kMagicLen), std::string("\x89MCAP0\r\n", kMagicLen));
  EXPECT_TRUE(has_required_prekill_records(raw));
  EXPECT_NE(std::string(raw.begin(), raw.end()).find("MID360S_001"), std::string::npos);
}

TEST(M16McapWriter, RecoversFromPartialWriteFailure)
{
  TempDir dir("fsize");
  const auto seg_path = dir.path() / "partial.mcap";
  const McapChannelDef ch{1U, "/odom/t1", "raw"};
  McapWriter writer;
  ASSERT_EQ(writer.open(seg_path.string(), valid_boot_header(), &ch, 1U), ErrorCode::kOk);
  const std::array<std::uint8_t, kMagicLen> p0{1U, 2U, 3U};
  ASSERT_TRUE(writer.write_message(1U, 0U, kT1SecNs, p0.data(), p0.size()));

  struct sigaction ignore_act
  {
  };
  struct sigaction old_act
  {
  };
  ignore_act.sa_handler = SIG_IGN;
  ASSERT_EQ(sigaction(SIGXFSZ, &ignore_act, &old_act), 0);
  struct rlimit old_lim
  {
  };
  ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &old_lim), 0);
  const std::array<std::uint8_t, kFsizeBumpBytes * 4U> p_big{};
  struct rlimit tight_lim
  {
    writer.bytes_written() + kFsizeBumpBytes, old_lim.rlim_max
  };
  ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &tight_lim), 0);
  EXPECT_FALSE(writer.write_message(1U, 1U, kT2SecNs, p_big.data(), p_big.size()));
  EXPECT_EQ(setrlimit(RLIMIT_FSIZE, &old_lim), 0);
  EXPECT_EQ(sigaction(SIGXFSZ, &old_act, nullptr), 0);

  ASSERT_TRUE(writer.is_open());
  ASSERT_TRUE(writer.write_message(1U, 2U, kT2SecNs, p0.data(), p0.size()));
  EXPECT_TRUE(writer.close());
  const auto raw = read_file_bytes(seg_path);
  EXPECT_EQ(raw.size(), writer.bytes_written());
  EXPECT_TRUE(has_required_prekill_records(raw));
}

TEST(M16McapWriter, CloseAndReopenReportSyncFailure)
{
  TempDir dir("close_err");
  const auto seg1 = (dir.path() / "seg1.mcap").string();
  const auto seg2 = (dir.path() / "seg2.mcap").string();
  const McapChannelDef ch{1U, "/odom/t1", "raw"};
  struct sigaction ignore_act
  {
  };
  struct sigaction old_act
  {
  };
  ignore_act.sa_handler = SIG_IGN;
  ASSERT_EQ(sigaction(SIGXFSZ, &ignore_act, &old_act), 0);
  struct rlimit old_lim
  {
  };
  ASSERT_EQ(getrlimit(RLIMIT_FSIZE, &old_lim), 0);

  McapWriter writer;
  ASSERT_EQ(writer.open(seg1, valid_boot_header(), &ch, 1U), ErrorCode::kOk);
  const std::uint64_t before = writer.bytes_written();
  struct rlimit tight_lim
  {
    before, old_lim.rlim_max
  };
  ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &tight_lim), 0);
  EXPECT_FALSE(writer.close());
  EXPECT_FALSE(writer.is_open());
  EXPECT_EQ(writer.bytes_written(), before);
  EXPECT_EQ(setrlimit(RLIMIT_FSIZE, &old_lim), 0);

  ASSERT_EQ(writer.open(seg1, valid_boot_header(), &ch, 1U), ErrorCode::kOk);
  struct rlimit tight_lim2
  {
    writer.bytes_written(), old_lim.rlim_max
  };
  ASSERT_EQ(setrlimit(RLIMIT_FSIZE, &tight_lim2), 0);
  EXPECT_EQ(writer.open(seg2, valid_boot_header(), &ch, 1U), ErrorCode::kDiskQuotaExceeded);
  EXPECT_EQ(setrlimit(RLIMIT_FSIZE, &old_lim), 0);
  EXPECT_EQ(sigaction(SIGXFSZ, &old_act, nullptr), 0);
}

}  // namespace
