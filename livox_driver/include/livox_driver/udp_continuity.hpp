// 16-bit UDP counter continuity tracker and 10 Hz scan accumulator (L0, S22).
#pragma once
#include <utility>

#include "livox_driver/packet_decoder.hpp"
namespace livox_driver
{
struct UdpContinuityTracker
{
  bool has_prev{false};
  std::uint16_t prev{0U};
  [[nodiscard]] bool update(std::uint16_t cnt) noexcept
  {
    const bool brk = has_prev && (cnt != static_cast<std::uint16_t>(prev + 1U));
    has_prev = true;
    prev = cnt;
    return brk;
  }
};
struct ScanBatch
{
  std::uint64_t t_start_ns{0U};
  bool udp_gap{false};
  std::vector<DecodedPoint> points;
};
struct ScanFrameBuilder
{
  std::uint64_t period_ns{100'000'000ULL}, last_ts_ns{0U}, udp_breaks{0U};
  UdpContinuityTracker tracker{};
  bool pending_break{false};
  ScanBatch cur{};
  std::size_t push(const DecodedPointPacket & pkt, std::vector<ScanBatch> & out)
  {
    const bool ok = (pkt.status == DecodeStatus::kOk), gap = ok && tracker.update(pkt.udp_cnt);
    udp_breaks += gap ? 1U : 0U;
    pending_break = pending_break || !ok || gap || !pkt.ptp_valid;
    if (!ok || !pkt.ptp_valid) {
      return ok ? pkt.points.size() : 0U;
    }
    for (DecodedPoint pt : pkt.points) {
      const bool has = !cur.points.empty(), back = has && (pt.timestamp_ns < last_ts_ns);
      if (has && (back || (pt.timestamp_ns - cur.t_start_ns >= period_ns))) {
        cur.udp_gap = cur.udp_gap || back;
        pending_break = pending_break || back;
        udp_breaks += back ? 1U : 0U;
        out.push_back(std::move(cur));
        cur = {};
      }
      cur.t_start_ns = cur.points.empty() ? pt.timestamp_ns : cur.t_start_ns;
      pt.flags = static_cast<std::uint8_t>(pt.flags | (pending_break ? kFlagUdpGap : 0U));
      cur.udp_gap = cur.udp_gap || pending_break;
      pending_break = false;
      last_ts_ns = pt.timestamp_ns;
      cur.points.push_back(pt);
    }
    return 0U;
  }
};
}  // namespace livox_driver
