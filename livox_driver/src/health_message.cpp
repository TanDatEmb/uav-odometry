// Health diagnostics and host config text of the Livox driver (no SDK calls).
#include <arpa/inet.h>

#include <string>

#include "livox_driver/livox_driver_node.hpp"

namespace livox_driver
{
DiagArr build_health_msg(
  const DriverHealth & h, const rclcpp::Time & stamp, std::uint64_t now_ns, std::uint64_t stale_ns)
{
  using DS = diagnostic_msgs::msg::DiagnosticStatus;
  auto old = [&](std::uint64_t t) { return !t || now_ns < t || now_ns - t > stale_ns; };
  const bool stale = now_ns > 0U && (old(h.last_pt_steady_ns) || old(h.last_imu_steady_ns));
  const std::pair<bool, const char *> errs[] = {
    {!h.unit_verified && h.accel_unit_faults > 0U, "accel_unit_fault"},
    {h.sdk_error, "sdk_error"},
    {h.multi_device_fault, "multi_device_fault"},
    {h.config_failed, "config_failed"}};
  const std::pair<bool, const char *> warns[] = {
    {!h.config_ready, "configuring"},
    {!h.ptp_locked, "no_ptp"},
    {stale, "stale"},
    {h.udp_breaks > 0U || h.wrong_type_pkts > 0U, "udp_gap"}};
  DiagArr arr;
  arr.header.stamp = stamp;
  auto & st = arr.status.emplace_back();
  st.set__name("livox_driver").set__hardware_id(h.serial).set__message("ok").set__level(DS::OK);
  for (const auto & [on, txt] : warns) {
    if (on) {
      st.set__message(txt).set__level(DS::WARN);
      break;
    }
  }
  for (const auto & [on, txt] : errs) {
    if (on) {
      st.set__message(txt).set__level(DS::ERROR);
      break;
    }
  }
  const auto hms_level = worst_hms_level(h.sensor);
  const bool sensor_fault = h.sensor.work_state == 0x04U || hms_level >= 3U;
  if (sensor_fault && st.level != DS::ERROR) {
    st.set__message("sensor_fault").set__level(DS::ERROR);
  }
  else if (hms_level == 2U && st.level == DS::OK) {
    st.set__message("sensor_warning").set__level(DS::WARN);
  }
  auto add = [&](const char * k, auto v) { st.values.emplace_back().set__key(k).set__value(v); };
  add("sensor_status_seen", h.sensor.seen ? "true" : "false");
  add("work_state", std::to_string(h.sensor.work_state));
  add(
    "core_temp_c", h.sensor.core_temp_centi == kTempUnknown
                     ? "unknown"
                     : std::to_string(static_cast<double>(h.sensor.core_temp_centi) / 100.0));
  std::string hms_text;
  for (const auto code : h.sensor.hms) {
    hms_text += code != 0U ? (hms_text.empty() ? "" : ",") + std::to_string(code) : "";
  }
  add("hms_codes", hms_text);
  add("ptp_locked", h.ptp_locked ? "true" : "false");
  add("stale", stale ? "true" : "false");
  add("config_ready", h.config_ready ? "true" : "false");
  const std::pair<const char *, std::uint64_t> kv[] = {
    {"point_packets", h.point_packets},
    {"imu_packets", h.imu_packets},
    {"udp_breaks", h.udp_breaks},
    {"dropped_non_ptp", h.dropped_non_ptp_pts + h.dropped_non_ptp_imu},
    {"wrong_type_pkts", h.wrong_type_pkts},
    {"scan_overflows", h.scan_overflows},
    {"accel_unit_faults", h.accel_unit_faults}};
  for (const auto & [k, v] : kv) {
    add(k, std::to_string(v));
  }
  return arr;
}
std::string host_config_json(const std::string & host_ip)
{
  in_addr addr{};
  if (inet_pton(AF_INET, host_ip.c_str(), &addr) != 1) {
    return {};
  }
  return R"({"Mid360s":{"lidar_net_info":{"cmd_data_port":56100,"push_msg_port":56200,)"
         R"("point_data_port":56300,"imu_data_port":56400,"log_data_port":56500},)"
         R"("host_net_info":[{"host_ip":")" +
         host_ip +
         R"(","multicast_ip":"224.1.1.5",)"
         R"("cmd_data_port":56101,"push_msg_port":56201,"point_data_port":56301,)"
         R"("imu_data_port":56401,"log_data_port":56501}]}})";
}
}  // namespace livox_driver
