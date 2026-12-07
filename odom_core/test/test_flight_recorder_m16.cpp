// Regression tests for FlightRecorder M16 fixes: restart, 30s ring, ckpt, info pkt, T2/retry.
#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include "odom_core/log/flight_recorder.hpp"
#include "odom_core/types/icd_structs.hpp"
#include "odom_core/types/params_generated.hpp"

namespace
{

using namespace uav_odom::log;
using uav_odom::types::CoreTimeNs;
using uav_odom::types::ErrorCode;

BootHeader valid_hdr()
{
  BootHeader h{};
  h.git_commit = "deadbeef";
  h.build_flags = "-O2 -fno-exceptions";
  h.cpu_arch = "x86_64";
  h.airframe_id = "quad_x_500";
  h.lidar_serial = "MID360S_001";
  h.body_mask_sha256 = "abc123";
  h.extrinsics_sha256 = "def456";
  h.m15_config_sha256 = "ghi789";
  h.px4_config_sha256 = "jkl012";
  h.origin_gamma_mps2 = 9.7867;
  return h;
}

class TmpDir
{
public:
  explicit TmpDir(const std::string & tag)
  {
    path_ =
      std::filesystem::temp_directory_path() / ("wp07_m16_" + tag + "_" + std::to_string(getpid()));
    std::filesystem::remove_all(path_);
    std::filesystem::create_directories(path_);
  }
  ~TmpDir() { std::filesystem::remove_all(path_); }
  [[nodiscard]] const std::filesystem::path & path() const noexcept { return path_; }

private:
  std::filesystem::path path_;
};

std::uint64_t u64_le(const std::uint8_t * ptr)
{
  std::uint64_t val = 0U;
  for (std::size_t idx = 0U; idx < 8U; ++idx) {
    val |= static_cast<std::uint64_t>(ptr[idx]) << (8U * idx);
  }
  return val;
}

std::uint16_t u16_le(const std::uint8_t * ptr)
{
  return static_cast<std::uint16_t>(ptr[0]) | (static_cast<std::uint16_t>(ptr[1]) << 8U);
}

struct MsgRec
{
  std::uint16_t channel{0U};
  std::int64_t log_time_ns{0};
  std::vector<std::uint8_t> payload{};
};

std::vector<MsgRec> read_mcap_msgs(const std::filesystem::path & p)
{
  std::ifstream in(p, std::ios::binary);
  std::vector<std::uint8_t> raw{
    std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  std::vector<MsgRec> out;
  std::size_t off = 8U;
  while (off + 9U <= raw.size()) {
    const std::uint8_t op = raw[off];
    const std::uint64_t len = u64_le(&raw[off + 1U]);
    off += 9U;
    if (off + len > raw.size()) {
      break;
    }
    if (op == 0x05U && len >= 22U) {
      MsgRec m{};
      m.channel = u16_le(&raw[off]);
      m.log_time_ns = static_cast<std::int64_t>(u64_le(&raw[off + 6U]));
      m.payload.assign(
        raw.begin() + static_cast<std::ptrdiff_t>(off + 22U),
        raw.begin() + static_cast<std::ptrdiff_t>(off + len));
      out.push_back(std::move(m));
    }
    off += len;
  }
  return out;
}

TEST(M16FlightRecorder, Default30sRetentionAndRamBudget)
{
  TmpDir dir("30s");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);
  EXPECT_EQ(rec->allocated_tier2_ram_bytes(), FlightRecorder::full_tier2_ram_bytes());
  const double mib = static_cast<double>(rec->allocated_tier2_ram_bytes()) / (1024.0 * 1024.0);
  EXPECT_LE(mib, uav_odom::params::kTier2RamMax.value);

  const std::array<std::uint8_t, 16> imu{0x11U};
  for (int idx = 0; idx <= 7000; ++idx) {
    const std::int64_t t_ns = static_cast<std::int64_t>(idx + 200) * 5'000'000LL;  // 1s..36s
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{t_ns}, imu.data(), imu.size()),
      ErrorCode::kOk);
    if ((idx % 32) == 31) {
      while (rec->drain_once(CoreTimeNs{t_ns}) > 0U) {
      }
    }
    if (idx == 4800) {  // t = 25.0s -> window [5.0s, 35.0s] -> 6001 IMU samples
      rec->request_incident(5U, CoreTimeNs{t_ns});
    }
  }
  EXPECT_TRUE(rec->stop());
  const auto msgs = read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap");
  std::size_t imu_cnt = 0U;
  for (const auto & m : msgs) {
    if (m.channel == static_cast<std::uint16_t>(LogChannel::kTier2Imu)) {
      ++imu_cnt;
      EXPECT_GE(m.log_time_ns, 5'000'000'000LL);
      EXPECT_LE(m.log_time_ns, 35'000'000'000LL);
    }
  }
  EXPECT_EQ(imu_cnt, 6001U);
}

TEST(M16FlightRecorder, RestartPreservesExistingFiles)
{
  TmpDir dir("restart");
  const std::array<std::uint8_t, 8> p{1U, 2U};
  for (int run = 0; run < 2; ++run) {
    auto rec = std::make_unique<FlightRecorder>();
    RecorderConfig cfg{};
    cfg.output_dir = dir.path().string();
    cfg.boot_header = valid_hdr();
    cfg.tier2_rec_cap = 128U;
    cfg.tier2_ckpt_cap = 2U;
    ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);
    const std::int64_t t_trig = 5'000'000'000LL;
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{t_trig}, p.data(), p.size()),
      ErrorCode::kOk);
    rec->request_incident(1U, CoreTimeNs{t_trig});
    EXPECT_TRUE(rec->stop());
  }
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "seg_0000.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "seg_0001.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "incidents" / "inc_0000.mcap"));
  EXPECT_TRUE(std::filesystem::exists(dir.path() / "incidents" / "inc_0001.mcap"));
}

TEST(M16FlightRecorder, CheckpointPersistsOosmAndPriors)
{
  TmpDir dir("ckpt_oosm");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  auto cp = std::make_unique<T1Checkpoint>();
  cp->t_ns = CoreTimeNs{10'000'000'000LL};
  cp->pending_ack_count = 2U;
  cp->pending_priors[0].scan_id = 101U;
  cp->pending_priors[1].scan_id = 202U;
  cp->oosm_bytes = 128U;
  for (std::size_t idx = 0U; idx < 128U; ++idx) {
    cp->oosm_blob[idx] = static_cast<std::uint8_t>((idx * 7U) & 0xFFU);
  }
  ASSERT_EQ(rec->try_push_checkpoint(*cp), ErrorCode::kOk);
  rec->request_incident(4U, CoreTimeNs{10'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  for (const auto & f :
       {dir.path() / "seg_0000.mcap", dir.path() / "incidents" / "inc_0000.mcap"}) {
    const auto msgs = read_mcap_msgs(f);
    ASSERT_EQ(msgs.size(), 1U);
    ASSERT_LT(msgs[0].payload.size(), sizeof(T1Checkpoint));
    auto out = std::make_unique<T1Checkpoint>();
    std::memcpy(out.get(), msgs[0].payload.data(), msgs[0].payload.size());
    EXPECT_EQ(out->pending_ack_count, 2U);
    EXPECT_EQ(out->pending_priors[1].scan_id, 202U);
    EXPECT_EQ(out->oosm_bytes, 128U);
    EXPECT_EQ(out->oosm_blob[127], static_cast<std::uint8_t>((127U * 7U) & 0xFFU));
  }
}

TEST(M16FlightRecorder, LogsCompleteLidarInfoPacket)
{
  TmpDir dir("info_pkt");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  uav_odom::types::LidarInfoPacket pkt{};
  pkt.scan_id = 99U;
  pkt.lambda_mat[0] = 3.14159;
  pkt.lambda_mat[uav_odom::types::kInfoMatSize - 1U] = -2.5;
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Scan, CoreTimeNs{2'000'000'000LL}, &pkt, sizeof(pkt)),
    ErrorCode::kOk);
  rec->request_incident(6U, CoreTimeNs{2'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  const auto msgs = read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap");
  ASSERT_EQ(msgs.size(), 1U);
  ASSERT_EQ(msgs[0].payload.size(), sizeof(uav_odom::types::LidarInfoPacket));
  uav_odom::types::LidarInfoPacket out{};
  std::memcpy(&out, msgs[0].payload.data(), sizeof(out));
  EXPECT_EQ(out.scan_id, 99U);
  EXPECT_DOUBLE_EQ(out.lambda_mat[uav_odom::types::kInfoMatSize - 1U], -2.5);
}

TEST(M16FlightRecorder, Tier2RawExcludedFromNormalDisk)
{
  TmpDir dir("tier2_only");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{9U};
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{1'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Imu, CoreTimeNs{1'500'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT2, LogChannel::kTier2Scan, CoreTimeNs{2'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  rec->request_incident(2U, CoreTimeNs{2'000'000'000LL});
  EXPECT_TRUE(rec->stop());

  const auto seg_msgs = read_mcap_msgs(dir.path() / "seg_0000.mcap");
  EXPECT_EQ(seg_msgs.size(), 1U);
  EXPECT_EQ(seg_msgs[0].channel, static_cast<std::uint16_t>(LogChannel::kT1));
  EXPECT_EQ(read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap").size(), 3U);
}

TEST(M16FlightRecorder, BoundedDrainDoesNotStarveFsync)
{
  TmpDir dir("bounded");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 256U;
  cfg.tier2_ckpt_cap = 2U;
  cfg.max_drain_batch = 8U;
  cfg.fsync_ns = 100'000'000LL;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{3U};
  for (int idx = 1; idx <= 40; ++idx) {
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT1, LogChannel::kT1,
        CoreTimeNs{static_cast<std::int64_t>(idx) * 1'000'000LL}, p.data(), p.size()),
      ErrorCode::kOk);
  }
  rec->request_incident(8U, CoreTimeNs{50'000'000LL});
  EXPECT_EQ(rec->drain_once(CoreTimeNs{10'500'000'000LL}), 8U);
  EXPECT_EQ(rec->incident_count(), 0U);
  for (int step = 0; step < 4; ++step) {
    EXPECT_EQ(rec->drain_once(CoreTimeNs{10'600'000'000LL + (step * 100'000'000LL)}), 8U);
  }
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_EQ(rec->io_error_count(), 0U);
  EXPECT_TRUE(rec->stop());
  EXPECT_EQ(read_mcap_msgs(dir.path() / "incidents" / "inc_0000.mcap").size(), 40U);
}

TEST(M16FlightRecorder, RetriesIncidentDumpAfterFailure)
{
  TmpDir dir("retry_inc");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const std::array<std::uint8_t, 8> p{5U};
  for (int idx = 1; idx <= 4; ++idx) {
    ASSERT_EQ(
      rec->try_push_record(
        ProducerLane::kT2, LogChannel::kTier2Imu,
        CoreTimeNs{static_cast<std::int64_t>(idx) * 500'000'000LL}, p.data(), p.size()),
      ErrorCode::kOk);
  }
  rec->request_incident(9U, CoreTimeNs{2'000'000'000LL});
  const auto inc_path = dir.path() / "incidents" / "inc_0000.mcap";
  std::filesystem::create_directory(inc_path);
  EXPECT_EQ(rec->drain_once(CoreTimeNs{15'000'000'000LL}), 4U);
  EXPECT_EQ(rec->io_error_count(), 1U);
  EXPECT_EQ(rec->incident_count(), 0U);

  std::filesystem::remove(inc_path);
  EXPECT_EQ(rec->drain_once(CoreTimeNs{15'100'000'000LL}), 0U);
  EXPECT_EQ(rec->incident_count(), 1U);
  EXPECT_TRUE(std::filesystem::is_regular_file(inc_path));
  EXPECT_EQ(read_mcap_msgs(inc_path).size(), 4U);
  EXPECT_FALSE(rec->stop());
}

TEST(M16FlightRecorder, RetriesOpenAfterFailedRotation)
{
  TmpDir dir("retry_rot");
  auto rec = std::make_unique<FlightRecorder>();
  RecorderConfig cfg{};
  cfg.output_dir = dir.path().string();
  cfg.boot_header = valid_hdr();
  cfg.seg_max_bytes = 200U;
  cfg.tier2_rec_cap = 64U;
  cfg.tier2_ckpt_cap = 2U;
  ASSERT_EQ(rec->start(cfg), ErrorCode::kOk);

  const auto blocker = dir.path() / "seg_0001.mcap";
  std::filesystem::create_directory(blocker);
  const std::array<std::uint8_t, 32> p{4U};
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{1'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  (void)rec->drain_once(CoreTimeNs{1'000'000'000LL});
  EXPECT_EQ(rec->io_error_count(), 1U);

  std::filesystem::remove(blocker);
  ASSERT_EQ(
    rec->try_push_record(
      ProducerLane::kT1, LogChannel::kT1, CoreTimeNs{2'000'000'000LL}, p.data(), p.size()),
    ErrorCode::kOk);
  (void)rec->drain_once(CoreTimeNs{2'000'000'000LL});
  EXPECT_EQ(rec->segment_count(), 2U);
  EXPECT_TRUE(std::filesystem::is_regular_file(blocker));
  EXPECT_FALSE(rec->stop());
  EXPECT_EQ(read_mcap_msgs(blocker).size(), 1U);
}

}  // namespace
