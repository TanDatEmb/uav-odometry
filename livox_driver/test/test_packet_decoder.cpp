// Golden, real Mid-360S packet, and must-fail tests for livox_driver decoder & UDP tracker.
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

#include "livox_driver/packet_decoder.hpp"
namespace
{
using namespace livox_driver;
constexpr float kPiF = 3.14159265358979323846F;
constexpr std::uint64_t kPtpBaseNs = 1'795'000'000'000'000'000ULL;

// Real Mid-360S spherical packet (firmware 35.1.1.8, 996 bytes, 96 points, udp_cnt=23052,
// time_interval=4750 -> 475 us, time_type=0 unsynchronized, 21 depth-0 no-returns, 75 returns).
// Reference: collision-prevention @ 2be2538 test_spherical_packet.cpp (space-delimited hex).
const char * const kRealMid360sHex =
  "00e4038e 1260000c 5a000300 00000000 00000000 00000000 00000000 1c8efb02 99040000 50030000 "
  "5d1be73a 02005903 0000c31a f73a0200 66030000 2f1a033b 03004903 00009219 063b0200 61030000 "
  "5f1b713b 04006c03 0000c51a 7a3b0400 74030000 311a813b 04004b03 00009519 803b0200 5c030000 "
  "611bf93b 05006103 0000c71a fe3b0400 68030000 341a003c 04004b03 00009719 f93b0200 52030000 "
  "631b833c 05005703 0000c91a 823c0400 5a030000 351a7e3c 04004703 00009919 723c0200 46030000 "
  "651b0b3d 04004e03 0000cb1a 063d0400 4b030000 381afc3c 04004f03 00009c19 eb3c0200 3f030000 "
  "671b943d 05004603 0000cd1a 893d0500 4f030000 3a1a7b3d 05005003 00009f19 643d0300 32030000 "
  "691b1d3e 05003d03 0000cf1a 0c3e0500 43030000 3d1af93d 05004903 0000a119 dc3d0400 2f030000 "
  "6b1ba53e 05003303 0000d11a 8f3e0500 40030000 3f1a783e 05004003 0000a519 563e0500 23030000 "
  "6c1b2d3f 05002b03 0000d31a 133f0400 31030000 421af63e 04004003 0000a819 cf3e0500 1f030000 "
  "6e1bb63f 05001903 0000d61a 973f0500 2e030000 441a753f 05003603 0000ac19 493f0500 11030000 "
  "6f1b3e40 06001903 0000d81a 1b400500 27030000 481af43f 05003303 0000af19 c13f0500 e3000000 "
  "711bc840 0200ed00 0000da1a 9e400100 e2000000 4b1a7240 0100e500 0000b319 3a400200 e4000000 "
  "721b5041 0200de00 0000dd1a 22410100 e1000000 4e1af140 0100e600 0000b619 b3400200 00000000 "
  "731bd841 00000000 0000df1a a5410000 00000000 501a6f41 00000000 0000bb19 2d410000 00000000 "
  "751b5f42 00000000 0000e11a 28420000 00000000 541aee41 00000000 0000bf19 a6410000 4e170000 "
  "761be842 0b00c715 0000e31a ab420000 84140000 571a6d42 01008913 0000c419 21421000 f1170000 "
  "771b7143 10007016 0000e61a 2f430f00 00000000 5b1aec42 00000000 0000c819 9a420000 00000000 "
  "781bf943 00000000 0000e81a b2430000 00000000 5e1a6a43 00000000 0000cd19 14430000 e4030000 "
  "791b8044 0100dd03 0000ea1a 36440400 00000000 611ae943 00000000 0000d219 8e430000 1c040000 "
  "7b1b0945 02009903 0000ed1a b9440100 9e030000 651a6744 02006903 0000d719 07440200 df030000 "
  "7b1b8f45 00007f03 0000ef1a 3c450100 46030000 691ae744 01006803 0000dc19 81440200 00000000 "
  "7c1b1846 0000ac08 0000f11a bf450104 43030000 6d1a6545 00000a03 0000e219 fc440102 c2020000 "
  "7d1b9f46 00000000 0000f31a 43460000 00000000 711ae545 00007803 0000e719 75450000 82020000 "
  "7e1b2747 03000000 0000f61a c6460000 dd020000 751a6346 00000000 0000ed19 f0450000";

template <typename T>
void put_le(std::vector<std::uint8_t> & buf, std::size_t off, T val)
{
  std::memcpy(buf.data() + off, &val, sizeof(T));
}

std::vector<std::uint8_t> from_hex(const std::string & hex)
{
  std::vector<std::uint8_t> out;
  for (std::size_t i = 0U; i < hex.size();) {
    if (hex[i] == ' ') {
      ++i;
      continue;
    }
    out.push_back(static_cast<std::uint8_t>(std::stoul(hex.substr(i, 2U), nullptr, 16)));
    i += 2U;
  }
  return out;
}
struct SphPt
{
  std::uint32_t depth_mm;
  std::uint16_t theta, phi;
  std::uint8_t refl{0U}, tag{0U};
};

std::vector<std::uint8_t> make_pkt_buf(
  std::size_t payload_bytes, std::uint8_t data_type, std::uint8_t time_type, std::uint16_t n_pts,
  std::uint16_t interval, std::uint16_t udp_cnt, std::uint64_t ts_ns)
{
  std::vector<std::uint8_t> b(36U + payload_bytes, 0U);
  put_le<std::uint16_t>(b, 1U, static_cast<std::uint16_t>(b.size()));
  put_le<std::uint16_t>(b, 3U, interval);
  put_le<std::uint16_t>(b, 5U, n_pts);
  put_le<std::uint16_t>(b, 7U, udp_cnt);
  b[10U] = data_type;
  b[11U] = time_type;
  put_le<std::uint64_t>(b, 28U, ts_ns);
  return b;
}

std::vector<std::uint8_t> make_spherical_pkt(
  const std::vector<SphPt> & pts, std::uint8_t time_type = 1U, std::uint16_t interval = 20U,
  std::uint16_t udp_cnt = 1U, std::uint64_t ts_ns = kPtpBaseNs)
{
  auto b = make_pkt_buf(
    pts.size() * 10U, 3U, time_type, static_cast<std::uint16_t>(pts.size()), interval, udp_cnt,
    ts_ns);
  for (std::size_t i = 0U; i < pts.size(); ++i) {
    const std::size_t off = 36U + i * 10U;
    put_le<std::uint32_t>(b, off, pts[i].depth_mm);
    put_le<std::uint16_t>(b, off + 4U, pts[i].theta);
    put_le<std::uint16_t>(b, off + 6U, pts[i].phi);
    b[off + 8U] = pts[i].refl;
    b[off + 9U] = pts[i].tag;
  }
  return b;
}

template <typename Coord>
std::vector<std::uint8_t> make_cart_pkt(
  const std::vector<std::array<Coord, 3>> & pts, std::uint8_t data_type, std::uint8_t refl,
  std::uint8_t tag)
{
  const std::size_t stride = sizeof(Coord) * 3U + 2U;
  auto b = make_pkt_buf(
    pts.size() * stride, data_type, 1U, static_cast<std::uint16_t>(pts.size()), 20U, 1U,
    kPtpBaseNs);
  for (std::size_t i = 0U; i < pts.size(); ++i) {
    const std::size_t off = 36U + i * stride;
    for (std::size_t k = 0U; k < 3U; ++k) {
      put_le<Coord>(b, off + k * sizeof(Coord), pts[i][k]);
    }
    b[off + stride - 2U] = refl;
    b[off + stride - 1U] = tag;
  }
  return b;
}

std::vector<std::uint8_t> make_imu_pkt(
  const std::array<float, 6> & vals, std::uint8_t time_type = 1U, std::uint64_t ts_ns = kPtpBaseNs)
{
  auto b = make_pkt_buf(24U, 0U, time_type, 0U, 0U, 0U, ts_ns);
  for (std::size_t i = 0U; i < 6U; ++i) {
    put_le<float>(b, 36U + i * 4U, vals[i]);
  }
  return b;
}

TEST(LivoxDecoder, SphericalXyzAndNoReturn)
{
  const auto bytes = make_spherical_pkt(
    {{2000U, 9000U, 0U, 15U, 1U}, {1000U, 9000U, 9000U, 25U, 2U}, {0U, 4800U, 27000U, 0U, 0U}});
  const auto pkt = decode_point_packet(bytes.data(), bytes.size());
  ASSERT_EQ(pkt.status, DecodeStatus::kOk);
  ASSERT_TRUE(pkt.ptp_valid);
  ASSERT_EQ(pkt.points.size(), 3U);

  EXPECT_NEAR(pkt.points[0].x_m, 2.0F, 1e-5F);
  EXPECT_NEAR(pkt.points[0].y_m, 0.0F, 1e-5F);
  EXPECT_NEAR(pkt.points[0].z_m, 0.0F, 1e-5F);
  EXPECT_FLOAT_EQ(pkt.points[0].range_m, 2.0F);
  EXPECT_EQ(pkt.points[0].flags, 0U);

  EXPECT_NEAR(pkt.points[1].x_m, 0.0F, 1e-5F);
  EXPECT_NEAR(pkt.points[1].y_m, 1.0F, 1e-5F);
  EXPECT_NEAR(pkt.points[1].azimuth_rad, kPiF / 2.0F, 1e-5F);

  // Depth 0 with valid angle is kept as qualified no-return (range=0, direction preserved).
  EXPECT_FLOAT_EQ(pkt.points[2].range_m, 0.0F);
  EXPECT_FLOAT_EQ(pkt.points[2].x_m, 0.0F);
  EXPECT_NEAR(pkt.points[2].elevation_rad, 42.0F * kPiF / 180.0F, 1e-5F);
  EXPECT_NEAR(pkt.points[2].azimuth_rad, 270.0F * kPiF / 180.0F, 1e-5F);
  EXPECT_NE(pkt.points[2].flags & kFlagNoReturn, 0);
}

TEST(LivoxDecoder, CartesianHighAndLowDecode)
{
  const auto hi = make_cart_pkt<std::int32_t>({{0, 2000, 0}, {0, 0, 0}}, 1U, 42U, 3U);
  const auto p_hi = decode_point_packet(hi.data(), hi.size());
  ASSERT_EQ(p_hi.status, DecodeStatus::kOk);
  ASSERT_EQ(p_hi.points.size(), 2U);
  EXPECT_FLOAT_EQ(p_hi.points[0].y_m, 2.0F);
  EXPECT_FLOAT_EQ(p_hi.points[0].range_m, 2.0F);
  EXPECT_NEAR(p_hi.points[0].azimuth_rad, kPiF / 2.0F, 1e-5F);
  EXPECT_EQ(p_hi.points[0].reflectivity, 42U);
  EXPECT_EQ(p_hi.points[0].tag, 3U);
  // Cartesian (0,0,0) has no direction -> invalid, NOT qualified no-return.
  EXPECT_NE(p_hi.points[1].flags & kFlagInvalidAngle, 0);
  EXPECT_EQ(p_hi.points[1].flags & kFlagNoReturn, 0);

  const auto lo = make_cart_pkt<std::int16_t>({{150, 0, 0}}, 2U, 55U, 2U);  // 150 cm = 1.5 m
  const auto p_lo = decode_point_packet(lo.data(), lo.size());
  ASSERT_EQ(p_lo.status, DecodeStatus::kOk);
  EXPECT_FLOAT_EQ(p_lo.points[0].x_m, 1.5F);
  EXPECT_FLOAT_EQ(p_lo.points[0].range_m, 1.5F);
}

TEST(LivoxDecoder, RealMid360sPacketSampleAndPtpSpread)
{
  auto bytes = from_hex(kRealMid360sHex);
  ASSERT_EQ(bytes.size(), 996U);

  // Raw captured packet has time_type = 0 (unsynchronized) -> rejected as non-PTP.
  const auto raw = decode_point_packet(bytes.data(), bytes.size());
  ASSERT_EQ(raw.status, DecodeStatus::kOk);
  EXPECT_FALSE(raw.ptp_valid);
  EXPECT_EQ(raw.udp_cnt, 23052U);
  ASSERT_EQ(raw.points.size(), 96U);
  EXPECT_FLOAT_EQ(raw.points[0].range_m, 0.848F);
  EXPECT_NEAR(raw.points[0].azimuth_rad, 150.79F * kPiF / 180.0F, 1e-5F);
  EXPECT_NEAR(raw.points[0].elevation_rad, (90.0F - 70.05F) * kPiF / 180.0F, 1e-5F);

  std::size_t no_returns = 0U;
  for (const auto & pt : raw.points) {
    EXPECT_EQ(pt.timestamp_ns, 0U);  // non-PTP -> t_ns must be 0
    no_returns += ((pt.flags & kFlagNoReturn) != 0U) ? 1U : 0U;
  }
  EXPECT_EQ(no_returns, 21U);

  // Flipping time_type to PTP (1) spreads 96 points evenly across 475 us (5 us apart).
  bytes[11U] = 1U;
  const auto ptp = decode_point_packet(bytes.data(), bytes.size());
  ASSERT_TRUE(ptp.ptp_valid);
  EXPECT_EQ(ptp.points.front().timestamp_ns, 5'055'226'547'740ULL);
  EXPECT_EQ(ptp.points[1].timestamp_ns, 5'055'226'547'740ULL + 5'000ULL);
  EXPECT_EQ(ptp.points.back().timestamp_ns, 5'055'226'547'740ULL + 475'000ULL);
}

TEST(LivoxDecoder, MustFailNonPtpPacketsAreRejected)
{
  for (const std::uint8_t tt : {std::uint8_t{0}, std::uint8_t{2}, std::uint8_t{3}}) {
    const auto pts_bytes = make_spherical_pkt({{1000U, 9000U, 0U}}, tt);
    const auto pkt = decode_point_packet(pts_bytes.data(), pts_bytes.size());
    EXPECT_FALSE(pkt.ptp_valid);
    EXPECT_EQ(pkt.points[0].timestamp_ns, 0U);

    const auto imu_bytes = make_imu_pkt({0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F}, tt);
    const auto imu = decode_imu_packet(imu_bytes.data(), imu_bytes.size());
    EXPECT_FALSE(imu.ptp_valid);
    EXPECT_EQ(imu.timestamp_ns, 0U);
  }
  // Zero timestamp even with time_type=1 must also fail PTP check.
  const auto zero_ts = make_imu_pkt({0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 1.0F}, 1U, 0U);
  EXPECT_FALSE(decode_imu_packet(zero_ts.data(), zero_ts.size()).ptp_valid);
}

TEST(LivoxDecoder, ImuUnitGuardBlocksRawG)
{
  const auto bytes = make_imu_pkt({0.005F, -0.004F, 0.002F, 0.0F, 0.0F, 1.0F});
  const auto imu = decode_imu_packet(bytes.data(), bytes.size());
  ASSERT_TRUE(imu.layout_ok);
  ASSERT_TRUE(imu.ptp_valid);
  ASSERT_TRUE(imu.values_finite);

  // Single g -> m/s^2 conversion yields ||a|| = 9.80665 in [gamma - 1, gamma + 1].
  const auto accel_mps2 = convert_imu_accel_mps2(imu.accel_flu_g);
  EXPECT_NEAR(accel_mps2[2], kStdGravityMps2, 1e-5);
  EXPECT_TRUE(check_stationary_accel_norm(accel_mps2, kStdGravityMps2, kDefaultAccelBandMps2));

  // Must-fail: acceleration left in raw g (~1.0 m/s^2) is blocked!
  EXPECT_FALSE(
    check_stationary_accel_norm(imu.accel_flu_g, kStdGravityMps2, kDefaultAccelBandMps2));
  // Must-fail: double-scaled acceleration (~96.17 m/s^2) is blocked!
  const auto double_scaled = convert_imu_accel_mps2(accel_mps2);
  EXPECT_FALSE(check_stationary_accel_norm(double_scaled, kStdGravityMps2, kDefaultAccelBandMps2));
  // Must-fail: NaN acceleration is blocked!
  EXPECT_FALSE(check_stationary_accel_norm(
    {0.0, 0.0, std::numeric_limits<double>::quiet_NaN()}, kStdGravityMps2, kDefaultAccelBandMps2));
}

TEST(UdpContinuity, TracksGapsDuplicatesAndScanFlags)
{
  UdpContinuityTracker tracker, wrap;
  EXPECT_FALSE(tracker.update(10U));
  EXPECT_FALSE(tracker.update(11U));
  EXPECT_TRUE(tracker.update(13U));  // gap (12 missing)
  EXPECT_TRUE(tracker.update(13U));  // duplicate
  EXPECT_TRUE(tracker.update(9U));   // backwards
  EXPECT_FALSE(tracker.update(10U));
  EXPECT_FALSE(wrap.update(65535U));
  EXPECT_FALSE(wrap.update(0U));  // wraparound OK
  EXPECT_FALSE(wrap.update(1U));

  auto push_sph = [](
                    ScanFrameBuilder & b, std::vector<ScanBatch> & out, std::uint16_t cnt,
                    std::uint64_t ts, std::uint8_t tt = 1U) {
    const auto bytes = make_spherical_pkt({{1000U, 9000U, 0U}}, tt, 20U, cnt, ts);
    return b.push(decode_point_packet(bytes.data(), bytes.size()), out);
  };

  // Drop non-PTP packet and flag UDP gap on next valid scan (S22).
  ScanFrameBuilder builder{100'000'000ULL};
  std::vector<ScanBatch> emitted;
  EXPECT_EQ(push_sph(builder, emitted, 1U, kPtpBaseNs, 0U), 1U);
  EXPECT_TRUE(emitted.empty());
  EXPECT_EQ(push_sph(builder, emitted, 2U, kPtpBaseNs), 0U);
  EXPECT_EQ(push_sph(builder, emitted, 5U, kPtpBaseNs + 110'000'000ULL), 0U);
  ASSERT_EQ(emitted.size(), 1U);
  EXPECT_TRUE(emitted[0].udp_gap);
  EXPECT_NE(emitted[0].points.front().flags & kFlagUdpGap, 0);

  // Gap across 100 ms boundary flags BOTH closing scan tail and opening scan head.
  ScanFrameBuilder b2{100'000'000ULL};
  std::vector<ScanBatch> out2;
  EXPECT_EQ(push_sph(b2, out2, 10U, kPtpBaseNs), 0U);
  EXPECT_EQ(push_sph(b2, out2, 13U, kPtpBaseNs + 110'000'000ULL), 0U);
  EXPECT_EQ(push_sph(b2, out2, 14U, kPtpBaseNs + 220'000'000ULL), 0U);
  ASSERT_EQ(out2.size(), 2U);
  EXPECT_TRUE(out2[0].udp_gap && (out2[0].points.back().flags & kFlagUdpGap) != 0);
  EXPECT_TRUE(out2[1].udp_gap && (out2[1].points.front().flags & kFlagUdpGap) != 0);

  // Must-fail: delayed backward PTP packet (1.00, 1.10, 1.05, 1.20, 1.30) is rejected (ICD 623).
  ScanFrameBuilder b_mono{100'000'000ULL};
  std::vector<ScanBatch> out_mono;
  const std::uint64_t ts_seq[] = {
    kPtpBaseNs + 1'000'000'000ULL, kPtpBaseNs + 1'100'000'000ULL, kPtpBaseNs + 1'050'000'000ULL,
    kPtpBaseNs + 1'200'000'000ULL, kPtpBaseNs + 1'300'000'000ULL};
  for (std::uint16_t i = 0U; i < 5U; ++i) {
    EXPECT_EQ(push_sph(b_mono, out_mono, i, ts_seq[i]), 0U);
    EXPECT_EQ(b_mono.last_push_accepted, i == 2U ? 0U : 1U);
  }
  ASSERT_EQ(out_mono.size(), 3U);
  EXPECT_EQ(out_mono[0].t_start_ns, ts_seq[0]);
  EXPECT_EQ(out_mono[1].t_start_ns, ts_seq[1]);
  EXPECT_EQ(out_mono[2].t_start_ns, ts_seq[3]);
  EXPECT_TRUE(out_mono[1].udp_gap && (out_mono[1].points.back().flags & kFlagUdpGap) != 0);
  EXPECT_TRUE(out_mono[2].udp_gap && (out_mono[2].points.front().flags & kFlagUdpGap) != 0);
  EXPECT_GT(b_mono.udp_breaks, 0U);
  ScanFrameBuilder b_cap{5'000'000'000ULL};
  std::vector<ScanBatch> out_cap;
  (void)push_sph(b_cap, out_cap, 1U, kPtpBaseNs);
  (void)push_sph(b_cap, out_cap, 2U, kPtpBaseNs + 4'300'000'000ULL);
  (void)push_sph(b_cap, out_cap, 3U, kPtpBaseNs + 4'900'000'000ULL);
  ASSERT_EQ(out_cap.size(), 1U);
  EXPECT_EQ(out_cap[0].t_start_ns, kPtpBaseNs);
  EXPECT_EQ(b_cap.cur.t_start_ns, kPtpBaseNs + 4'300'000'000ULL);
  EXPECT_LT(b_cap.cur.points.back().timestamp_ns - b_cap.cur.t_start_ns, kMaxScanOffsetNs);
}
TEST(ScanFrameBuilderTest, CapsPointsOnFrozenTimestamp)
{
  EXPECT_EQ(kDefaultStaleNs, 500'000'000ULL);
  EXPECT_EQ(kDefaultScanMaxPoints, 50000U);
  EXPECT_DOUBLE_EQ(kDefaultAccelBandMps2, 1.0);
  ScanFrameBuilder b{100'000'000ULL, 0U, 0U, 4U};
  std::vector<ScanBatch> out;
  auto push2 = [&](std::uint16_t cnt, std::uint64_t ts) {
    const auto pk = make_spherical_pkt({{1000U, 9000U, 0U}, {1200U, 9000U, 100U}}, 1U, 0U, cnt, ts);
    return b.push(decode_point_packet(pk.data(), pk.size()), out);
  };
  EXPECT_EQ(push2(0U, kPtpBaseNs), 0U);
  EXPECT_EQ(b.last_push_accepted, 2U);
  EXPECT_EQ(push2(1U, kPtpBaseNs), 0U);
  EXPECT_EQ(b.last_push_accepted, 2U);
  EXPECT_EQ(push2(2U, kPtpBaseNs), 0U);
  EXPECT_TRUE(b.last_push_accepted == 0U && out.empty() && b.cur.points.size() == 4U);
  EXPECT_TRUE(b.scan_overflows == 1U && b.overflow_drops == 2U);
  EXPECT_EQ(push2(3U, kPtpBaseNs + 100'000'000ULL), 0U);
  ASSERT_EQ(b.last_push_accepted, 2U);
  ASSERT_EQ(out.size(), 1U);
  EXPECT_EQ(out[0].points.size(), 4U);
  EXPECT_TRUE(out[0].udp_gap && (out[0].points.back().flags & kFlagUdpGap) != 0);
  EXPECT_TRUE(b.cur.udp_gap && (b.cur.points.front().flags & kFlagUdpGap) != 0);
}
TEST(DeviceRegistryTest, SelectsOneLidarFailClosed)
{
  DeviceRegistry one, cfg, reuse, autosel, missing;
  EXPECT_FALSE(one.accepts(1U));
  EXPECT_TRUE(one.observe(1U, "A") && one.accepts(1U) && !one.observe(2U, "B"));
  EXPECT_TRUE(one.multi_fault && !one.accepts(1U) && !one.accepts(2U));
  cfg.primary_serial = "B";
  EXPECT_FALSE(cfg.observe(1U, "A"));
  EXPECT_TRUE(cfg.observe(2U, "B") && !cfg.multi_fault && cfg.accepts(2U) && !cfg.accepts(1U));
  reuse.primary_serial = "A";
  EXPECT_TRUE(reuse.observe(1U, "A"));
  EXPECT_FALSE(reuse.observe(1U, "B") || reuse.accepts(1U));
  EXPECT_TRUE(autosel.observe(1U, "A") && !autosel.observe(1U, "B") && autosel.multi_fault);
  missing.primary_serial = "X";
  EXPECT_FALSE(missing.observe(1U, "other") || missing.accepts(1U));
}
TEST(ConfigHandshakeTest, RetriesOnlyOnTimeoutAndFailsClosed)
{
  using Ack = ConfigHandshake::Ack;
  ConfigHandshake hs;
  EXPECT_TRUE(hs.ready());
  hs.reset();
  EXPECT_FALSE(hs.ready());
  for (std::size_t i = 0U; i < 3U; ++i) {
    EXPECT_TRUE(hs.begin(i) && hs.on_ack(i, true, false) == Ack::kDone);
  }
  EXPECT_TRUE(hs.ready() && hs.on_ack(0U, true, false) == Ack::kIgnored);
  hs.reset();
  EXPECT_TRUE(hs.begin(0U) && hs.on_ack(0U, false, true) == Ack::kRetry);
  EXPECT_TRUE(hs.begin(0U) && hs.on_ack(0U, false, true) == Ack::kRetry);
  EXPECT_TRUE(hs.begin(0U) && hs.on_ack(0U, true, false) == Ack::kDone && !hs.ready());
  hs.reset();  // Must-fail: 3rd timeout fails handshake; non-timeout error fails immediately.
  EXPECT_TRUE(hs.begin(1U) && hs.on_ack(1U, false, true) == Ack::kRetry);
  EXPECT_TRUE(hs.begin(1U) && hs.on_ack(1U, false, true) == Ack::kRetry);
  EXPECT_TRUE(hs.begin(1U) && hs.on_ack(1U, false, true) == Ack::kFailed && hs.failed);
  EXPECT_TRUE(!hs.ready() && !hs.begin(1U));
  hs.reset();
  EXPECT_TRUE(hs.begin(2U) && hs.on_ack(2U, false, false) == Ack::kFailed && !hs.ready());
  hs.reset(ConfigHandshake::kCoreMask | (1U << 3U) | (1U << 4U));
  for (std::size_t i = 0U; i < 4U; ++i) {
    EXPECT_TRUE(hs.begin(i) && hs.on_ack(i, true, false) == Ack::kDone && !hs.ready());
  }
  EXPECT_TRUE(hs.begin(4U) && hs.on_ack(4U, true, false) == Ack::kDone && hs.ready());
  EXPECT_FALSE(hs.begin(ConfigHandshake::kMaxCmds));
  EXPECT_EQ(hs.on_ack(ConfigHandshake::kMaxCmds, true, false), Ack::kIgnored);
}

std::vector<std::uint8_t> kv(std::uint16_t key, const std::vector<std::uint8_t> & value)
{
  std::vector<std::uint8_t> out{
    static_cast<std::uint8_t>(key & 0xFFU), static_cast<std::uint8_t>(key >> 8U),
    static_cast<std::uint8_t>(value.size() & 0xFFU), static_cast<std::uint8_t>(value.size() >> 8U)};
  out.insert(out.end(), value.begin(), value.end());
  return out;
}

TEST(SensorStatusTest, ParsesStateTemperatureAndHmsFromVendorLayout)
{
  // -12.34 degC = -1234 centi-degC (0xFFFFFB2E); HMS 0x01140003 = id 0x0114, level 3 (error).
  std::vector<std::uint8_t> buf;
  for (const auto & part :
       {kv(0x8006U, {0x01U}), kv(0x8007U, {0x2EU, 0xFBU, 0xFFU, 0xFFU}), kv(0x8011U, [] {
          std::vector<std::uint8_t> v(32U, 0U);
          v[0] = 0x03U;
          v[1] = 0x00U;
          v[2] = 0x14U;
          v[3] = 0x01U;
          return v;
        }())}) {
    buf.insert(buf.end(), part.begin(), part.end());
  }
  SensorStatus s;
  ASSERT_TRUE(parse_sensor_status(buf.data(), buf.size(), 3U, s));
  EXPECT_TRUE(s.seen);
  EXPECT_EQ(s.work_state, 0x01U);
  EXPECT_EQ(s.core_temp_centi, -1234);
  EXPECT_EQ(s.hms[0], 0x01140003U);
  EXPECT_EQ(worst_hms_level(s), 3U);
  EXPECT_EQ(worst_hms_level(SensorStatus{}), 0U);
}

TEST(SensorStatusTest, MustFailTruncatedOrOversizedListLeavesStatusUnchanged)
{
  auto buf = kv(0x8007U, {0x2EU, 0xFBU, 0xFFU, 0xFFU});
  SensorStatus s;
  s.core_temp_centi = 4200;
  EXPECT_FALSE(parse_sensor_status(buf.data(), buf.size() - 1U, 1U, s));
  EXPECT_FALSE(parse_sensor_status(buf.data(), buf.size(), 2U, s));
  EXPECT_FALSE(parse_sensor_status(nullptr, 0U, 1U, s));
  EXPECT_FALSE(parse_sensor_status(buf.data(), buf.size(), 0U, s));  // nothing answered
  auto wrong_len = kv(0x8007U, {0x01U, 0x02U});                      // temperature must be 4 bytes
  EXPECT_FALSE(parse_sensor_status(wrong_len.data(), wrong_len.size(), 1U, s));
  EXPECT_EQ(s.core_temp_centi, 4200);
  EXPECT_FALSE(s.seen);
}

}  // namespace
