// Sensor state, temperature and HMS answer parsing (WP-M0-15).
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "livox_driver/packet_decoder.hpp"

namespace
{

using namespace livox_driver;

std::vector<std::uint8_t> kv(std::uint16_t key, const std::vector<std::uint8_t> & value)
{
  std::vector<std::uint8_t> out{
    static_cast<std::uint8_t>(key & 0xFFU), static_cast<std::uint8_t>(key >> 8U),
    static_cast<std::uint8_t>(value.size() & 0xFFU), static_cast<std::uint8_t>(value.size() >> 8U)};
  out.insert(out.end(), value.begin(), value.end());
  return out;
}

TEST(SensorStatusTest, ParsesVendorLayout)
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

TEST(SensorStatusTest, PartialAnswerIsUsableButOtherFailuresAreNot)
{
  EXPECT_TRUE(query_answer_usable(0x00U));
  EXPECT_TRUE(query_answer_usable(0x20U));  // some key unsupported, rest answered
  for (const std::uint8_t bad : {0x01U, 0x02U, 0x03U, 0x21U, 0x23U, 0x24U}) {
    EXPECT_FALSE(query_answer_usable(bad));
  }
}

TEST(SensorStatusTest, MustFailMalformedAnswers)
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
