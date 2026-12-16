#include <gtest/gtest.h>

#include "rover1_hardware/llc_protocol.hpp"

using namespace rover1_hardware;

TEST(LlcProtocol, FrameAndUnframeRoundTrip)
{
  const std::string framed = frame("V 1200 -1200");
  EXPECT_EQ(framed.back(), '\n');
  const auto body = unframe(framed);
  ASSERT_TRUE(body.has_value());
  EXPECT_EQ(*body, "V 1200 -1200");
}

TEST(LlcProtocol, ChecksumMatchesFirmware)
{
  // "S" = 0x53, so the firmware expects "S*53"
  EXPECT_EQ(frame("S"), "S*53\n");
}

TEST(LlcProtocol, SpeedCommandRounds)
{
  EXPECT_EQ(unframe(speed_command(630.4, -630.6)).value(), "V 630 -631");
}

TEST(LlcProtocol, RejectsBadChecksum)
{
  EXPECT_FALSE(unframe("T,1,2,3,4,5,6,7,V*00\n").has_value());
  EXPECT_FALSE(unframe("T,1,2,3,4,5,6,7,V\n").has_value());  // ESP32 always sends one
  EXPECT_FALSE(unframe("garbage*Z\n").has_value());
}

TEST(LlcProtocol, ParsesTelemetry)
{
  const std::string line = frame("T,123456,-39586,40000,-6800,6790,-100,99,V");
  const auto body = unframe(line);
  ASSERT_TRUE(body.has_value());
  const auto t = parse_telemetry(*body);
  ASSERT_TRUE(t.has_value());
  EXPECT_EQ(t->ms, 123456u);
  EXPECT_EQ(t->left_count, -39586);
  EXPECT_EQ(t->right_count, 40000);
  EXPECT_DOUBLE_EQ(t->left_cps, -6800);
  EXPECT_DOUBLE_EQ(t->right_cps, 6790);
  EXPECT_DOUBLE_EQ(t->left_pct, -100);
  EXPECT_DOUBLE_EQ(t->right_pct, 99);
  EXPECT_EQ(t->mode, 'V');
}

TEST(LlcProtocol, RejectsMalformedTelemetry)
{
  EXPECT_FALSE(parse_telemetry("T,1,2,3").has_value());
  EXPECT_FALSE(parse_telemetry("T,1,x,3,4,5,6,7,V").has_value());
  EXPECT_FALSE(parse_telemetry("I,rover1 llc,0.1.0,a,b,c,d,e,f").has_value());
}

TEST(LlcProtocol, ParsesBattery)
{
  const auto body = unframe(frame("B,11834,L,1"));
  ASSERT_TRUE(body.has_value());
  const auto b = parse_battery(*body);
  ASSERT_TRUE(b.has_value());
  EXPECT_DOUBLE_EQ(b->volts, 11.834);
  EXPECT_EQ(b->state, 'L');
  EXPECT_TRUE(b->cutoff);
  EXPECT_FALSE(parse_battery("B,11834,Q,1").has_value());
  EXPECT_FALSE(parse_battery("B,x,N,1").has_value());
  EXPECT_FALSE(parse_battery("B,11834,N").has_value());
  EXPECT_FALSE(parse_battery("T,1,2,3,4,5,6,7,V").has_value());
}

TEST(LlcProtocol, LipoFraction)
{
  EXPECT_DOUBLE_EQ(lipo_cell_fraction(3.0), 0.0);
  EXPECT_DOUBLE_EQ(lipo_cell_fraction(4.2), 1.0);
  EXPECT_DOUBLE_EQ(lipo_cell_fraction(4.3), 1.0);
  EXPECT_NEAR(lipo_cell_fraction(3.77), 0.5, 1e-9);
  EXPECT_NEAR(lipo_cell_fraction(3.75), 0.45, 1e-9);
}

TEST(LlcProtocol, ParsesImu)
{
  const auto body =
    unframe(frame("Q,123456,0.7071,0.0000,0.0000,0.7071,0.0012,-0.0030,0.5000,0.120,-0.045,9.806,3"));
  ASSERT_TRUE(body.has_value());
  const auto q = parse_imu(*body);
  ASSERT_TRUE(q.has_value());
  EXPECT_EQ(q->ms, 123456u);
  EXPECT_NEAR(q->qw, std::sqrt(0.5), 1e-4);
  EXPECT_NEAR(q->qz, std::sqrt(0.5), 1e-4);
  EXPECT_NEAR(q->qw * q->qw + q->qx * q->qx + q->qy * q->qy + q->qz * q->qz, 1.0, 1e-12);
  EXPECT_DOUBLE_EQ(q->gz, 0.5);
  EXPECT_DOUBLE_EQ(q->az, 9.806);
  EXPECT_EQ(q->gyro_accuracy, 3);
  EXPECT_FALSE(parse_imu("Q,1,1,0,0,0,0,0,0,0,0,9.8").has_value());          // field missing
  EXPECT_FALSE(parse_imu("Q,1,0,0,0,0,0,0,0,0,0,9.8,3").has_value());        // zero quaternion
  EXPECT_FALSE(parse_imu("Q,1,1,0,0,0,0,x,0,0,0,9.8,3").has_value());        // not a number
  EXPECT_FALSE(parse_imu("Q,1,1,0,0,0,0,0,0,0,0,9.8,7").has_value());        // bad accuracy
  EXPECT_FALSE(parse_imu("T,1,1,0,0,0,0,0,0,0,0,9.8,3").has_value());
}
