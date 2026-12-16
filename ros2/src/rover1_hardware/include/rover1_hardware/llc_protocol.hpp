// llc_protocol.hpp - text protocol of the rover1 low-level controller (firmware/src/llc/main.cpp v0.4.0)
//
// Lines end in '\n'. The ESP32 always appends "*HH" (XOR of every character before the '*', in hex).
// This header has no ROS dependencies so it can be unit tested on its own.
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <optional>
#include <string>
#include <vector>

namespace rover1_hardware
{

// XOR of every byte, as in the firmware's sendLine() / handleLine().
inline uint8_t checksum(const std::string & body)
{
  uint8_t cs = 0;
  for (unsigned char c : body) {
    cs ^= c;
  }
  return cs;
}

// "V 1200 -1200" -> "V 1200 -1200*4B\n"
inline std::string frame(const std::string & body)
{
  char tail[8];
  std::snprintf(tail, sizeof tail, "*%02X\n", checksum(body));
  return body + tail;
}

// Wheel speed command in counts/s (forward +). The firmware parses floats, but whole counts/s are
// plenty (1 count/s = 0.07 mm/s) and keep the line short.
inline std::string speed_command(double left_cps, double right_cps)
{
  char b[48];
  std::snprintf(b, sizeof b, "V %ld %ld", std::lround(left_cps), std::lround(right_cps));
  return frame(b);
}

// Strips and checks a trailing "*HH". Returns the body, or nothing if the checksum is missing or wrong.
// (The firmware accepts lines without a checksum, but it always sends one, so we require it.)
inline std::optional<std::string> unframe(std::string line)
{
  while (!line.empty() && (line.back() == '\r' || line.back() == '\n')) {
    line.pop_back();
  }
  const auto star = line.rfind('*');
  if (star == std::string::npos || line.size() != star + 3) {
    return std::nullopt;
  }
  char * end = nullptr;
  const std::string hex = line.substr(star + 1);
  const unsigned long cs = std::strtoul(hex.c_str(), &end, 16);
  if (end != hex.c_str() + 2) {
    return std::nullopt;
  }
  std::string body = line.substr(0, star);
  if (checksum(body) != cs) {
    return std::nullopt;
  }
  return body;
}

inline std::vector<std::string> split_commas(const std::string & s)
{
  std::vector<std::string> out;
  std::string cur;
  for (char c : s) {
    if (c == ',') {
      out.push_back(cur);
      cur.clear();
    } else {
      cur.push_back(c);
    }
  }
  out.push_back(cur);
  return out;
}

// T,<ms>,<left count>,<right count>,<left c/s>,<right c/s>,<left %>,<right %>,<mode>
struct Telemetry
{
  uint32_t ms = 0;
  int64_t left_count = 0;
  int64_t right_count = 0;
  double left_cps = 0;
  double right_cps = 0;
  double left_pct = 0;
  double right_pct = 0;
  char mode = '?';  // I idle, V speed control, P open loop, W watchdog, B stopped by a critical battery
};

// Parses an unframed body. Returns nothing if it is not a well-formed T line.
inline std::optional<Telemetry> parse_telemetry(const std::string & body)
{
  const auto f = split_commas(body);
  if (f.size() != 9 || f[0] != "T" || f[8].size() != 1) {
    return std::nullopt;
  }
  Telemetry t;
  try {
    t.ms = static_cast<uint32_t>(std::stoul(f[1]));
    t.left_count = std::stoll(f[2]);
    t.right_count = std::stoll(f[3]);
    t.left_cps = std::stod(f[4]);
    t.right_cps = std::stod(f[5]);
    t.left_pct = std::stod(f[6]);
    t.right_pct = std::stod(f[7]);
  } catch (...) {
    return std::nullopt;
  }
  t.mode = f[8][0];
  return t;
}

// B,<pack mV>,<state>,<cutoff 0/1>   (firmware 0.3.0+, once a second)
// state: N normal, L low, C critical (motors stopped if cutoff is 1), X no pack or no sensor
struct BatteryReport
{
  double volts = 0;
  char state = 'X';
  bool cutoff = true;
};

inline std::optional<BatteryReport> parse_battery(const std::string & body)
{
  const auto f = split_commas(body);
  if (f.size() != 4 || f[0] != "B" || f[2].size() != 1 || (f[3] != "0" && f[3] != "1")) {
    return std::nullopt;
  }
  const char st = f[2][0];
  if (st != 'N' && st != 'L' && st != 'C' && st != 'X') {
    return std::nullopt;
  }
  BatteryReport b;
  try {
    b.volts = std::stol(f[1]) / 1000.0;
  } catch (...) {
    return std::nullopt;
  }
  b.state = st;
  b.cutoff = f[3] == "1";
  return b;
}

// Q,<ms>,<qw>,<qx>,<qy>,<qz>,<gx>,<gy>,<gz>,<ax>,<ay>,<az>,<acc>   (firmware 0.4.0, BNO085 IMU)
// Orientation = game rotation vector (no magnetometer: yaw is relative to power-up and drifts slowly),
// gyro in rad/s, accelerometer in m/s^2 including gravity, all in the IMU chip's axes.
struct ImuReport
{
  uint32_t ms = 0;
  double qw = 1, qx = 0, qy = 0, qz = 0;
  double gx = 0, gy = 0, gz = 0;
  double ax = 0, ay = 0, az = 0;
  int gyro_accuracy = 0;  // 0 unreliable .. 3 high
};

inline std::optional<ImuReport> parse_imu(const std::string & body)
{
  const auto f = split_commas(body);
  if (f.size() != 13 || f[0] != "Q") {
    return std::nullopt;
  }
  ImuReport r;
  try {
    r.ms = static_cast<uint32_t>(std::stoul(f[1]));
    double * v[] = {&r.qw, &r.qx, &r.qy, &r.qz, &r.gx, &r.gy, &r.gz, &r.ax, &r.ay, &r.az};
    for (size_t i = 0; i < 10; ++i) {
      size_t used = 0;
      *v[i] = std::stod(f[2 + i], &used);
      if (used != f[2 + i].size() || !std::isfinite(*v[i])) {
        return std::nullopt;
      }
    }
    r.gyro_accuracy = std::stoi(f[12]);
  } catch (...) {
    return std::nullopt;
  }
  const double norm = std::sqrt(r.qw * r.qw + r.qx * r.qx + r.qy * r.qy + r.qz * r.qz);
  if (norm < 0.9 || norm > 1.1 || r.gyro_accuracy < 0 || r.gyro_accuracy > 3) {
    return std::nullopt;
  }
  r.qw /= norm;
  r.qx /= norm;
  r.qy /= norm;
  r.qz /= norm;
  return r;
}

// Rough state of charge of one LiPo cell from its voltage (0..1). Resting voltages; under load it
// reads low, so treat it as a gauge, not a fuel meter.
inline double lipo_cell_fraction(double cell_v)
{
  static const double table[][2] = {
    {3.27, 0.00}, {3.61, 0.10}, {3.69, 0.20}, {3.71, 0.30}, {3.73, 0.40}, {3.77, 0.50},
    {3.79, 0.60}, {3.82, 0.70}, {3.87, 0.80}, {3.95, 0.90}, {4.20, 1.00}};
  const size_t n = sizeof table / sizeof table[0];
  if (cell_v <= table[0][0]) {
    return 0.0;
  }
  for (size_t i = 1; i < n; ++i) {
    if (cell_v <= table[i][0]) {
      const double t = (cell_v - table[i - 1][0]) / (table[i][0] - table[i - 1][0]);
      return table[i - 1][1] + t * (table[i][1] - table[i - 1][1]);
    }
  }
  return 1.0;
}

}  // namespace rover1_hardware
