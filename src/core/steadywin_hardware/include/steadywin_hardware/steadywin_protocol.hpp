// Custom CAN Communication Protocol Rev.3.07b0 -- frame codec for Steadywin
// GIM-series actuators.
//
// All multi-byte values are little-endian, standard 11-bit identifiers.
//
// Master->slave frames are sent with (0x100 | Dev_addr) so master traffic and
// slave replies are trivially separable on the bus. Slave replies ALWAYS use
// StdID == Dev_addr, which also means a loopback echo of our own frames can
// never be mistaken for telemetry.
//
// Nothing here is ever broadcast to 0x00: a rover carries two different motor
// models on one bus, and a broadcast tuning write would push the steering
// gains onto the drive motors.
#ifndef STEADYWIN_HARDWARE__STEADYWIN_PROTOCOL_HPP_
#define STEADYWIN_HARDWARE__STEADYWIN_PROTOCOL_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

namespace steadywin_hardware
{

constexpr int32_t kCountsPerRev = 16384;      // 0xA3 / 0xC2 / 0xC3 position unit
constexpr double kDegPerCount = 360.0 / static_cast<double>(kCountsPerRev);
constexpr uint32_t kTxIdFlag = 0x100;         // master->slave marker bit

enum Cmd : uint8_t
{
  kReset          = 0x00,
  kReadVersion    = 0xA0,
  kReadIq         = 0xA1,
  kReadSpeed      = 0xA2,
  kReadAngle      = 0xA3,
  kReadFast       = 0xA4,   // temp + Iq + speed + single-turn angle
  kReadStatus     = 0xAE,   // volt + current + temp + run mode + fault
  kClearFaults    = 0xAF,
  kReadMotorInfo  = 0xB0,
  kSetHome        = 0xB1,   // current position becomes zero, persisted in flash
  kMaxSpeedPos    = 0xB2,   // position-mode speed limit, 0.01 rpm
  kMaxIq          = 0xB3,   // speed/position-mode Iq limit, 0.001 A
  kIqRamp         = 0xB4,
  kAccel          = 0xB5,   // speed-mode acceleration, 0.01 rpm/s
  kPosKp          = 0xB6,
  kPosKi          = 0xB7,
  kSpdKp          = 0xB8,
  kSpdKi          = 0xB9,
  kTorque         = 0xC0,
  kSpeed          = 0xC1,
  kPosAbs         = 0xC2,
  kPosRel         = 0xC3,
  kGoHome         = 0xC4,
  kBrake          = 0xCE,
  kDisable        = 0xCF,
};

struct Frame
{
  uint32_t id{0};
  uint8_t dlc{0};
  std::array<uint8_t, 8> data{};
};

inline Frame make(uint8_t dev, std::initializer_list<uint8_t> bytes)
{
  Frame f;
  f.id = kTxIdFlag | dev;
  f.dlc = static_cast<uint8_t>(bytes.size());
  size_t i = 0;
  for (uint8_t b : bytes) {f.data[i++] = b;}
  return f;
}

inline Frame encRead(uint8_t dev, uint8_t cmd) {return make(dev, {cmd});}

template<typename T>
inline Frame encScalar(uint8_t dev, uint8_t cmd, T v)
{
  Frame f;
  f.id = kTxIdFlag | dev;
  f.dlc = 5;
  f.data[0] = cmd;
  std::memcpy(f.data.data() + 1, &v, sizeof(T));
  return f;
}

/// 0xC1, speed in rpm at the actuator output.
inline Frame encSpeedRpm(uint8_t dev, double rpm)
{
  return encScalar<int32_t>(dev, kSpeed, static_cast<int32_t>(std::lround(rpm * 100.0)));
}

/// 0xC2, absolute multi-turn position in encoder counts.
inline Frame encPosCounts(uint8_t dev, int32_t counts)
{
  return encScalar<int32_t>(dev, kPosAbs, counts);
}

inline Frame encMaxSpeedPos(uint8_t dev, double rpm)
{
  return encScalar<uint32_t>(
    dev, kMaxSpeedPos, static_cast<uint32_t>(std::lround(std::max(0.0, rpm * 100.0))));
}
inline Frame encMaxIq(uint8_t dev, double amps)
{
  return encScalar<uint32_t>(
    dev, kMaxIq, static_cast<uint32_t>(std::lround(std::max(0.0, amps * 1000.0))));
}
inline Frame encAccel(uint8_t dev, double rpm_s)
{
  return encScalar<uint32_t>(
    dev, kAccel, static_cast<uint32_t>(std::lround(std::max(0.0, rpm_s * 100.0))));
}
inline Frame encGain(uint8_t dev, uint8_t cmd, float value)
{
  return encScalar<float>(dev, cmd, value);
}

/// One decoded slave reply. Only the fields the frame actually carried are set.
struct Reply
{
  uint8_t cmd{0};
  uint8_t dev{0};
  std::optional<double> voltage_V;
  std::optional<double> bus_current_A;
  std::optional<double> iq_A;
  std::optional<int> temperature_C;
  std::optional<int> run_mode;
  std::optional<int> fault_code;
  std::optional<double> speed_rpm;
  std::optional<double> angle_deg;        // single-turn absolute
  std::optional<int32_t> multiturn_counts;
};

inline std::optional<Reply> decode(uint8_t dev, const uint8_t * d, size_t n)
{
  if (n == 0) {return std::nullopt;}
  Reply r;
  r.cmd = d[0];
  r.dev = dev;
  auto u16 = [&](size_t o) {uint16_t v; std::memcpy(&v, d + o, 2); return v;};
  auto i16 = [&](size_t o) {int16_t v; std::memcpy(&v, d + o, 2); return v;};
  auto i32 = [&](size_t o) {int32_t v; std::memcpy(&v, d + o, 4); return v;};
  auto f32 = [&](size_t o) {float v; std::memcpy(&v, d + o, 4); return v;};

  switch (d[0]) {
    case kReadStatus:
    case kDisable:
      if (n < 8) {return r;}
      r.voltage_V = u16(1) * 0.01;
      r.bus_current_A = u16(3) * 0.01;
      r.temperature_C = d[5];
      r.run_mode = d[6];
      r.fault_code = d[7];
      break;
    case kReadFast:
      if (n < 8) {return r;}
      r.temperature_C = d[1];
      r.iq_A = i16(2) * 0.001;
      r.speed_rpm = i16(4) * 0.01;
      r.angle_deg = u16(6) * kDegPerCount;
      break;
    case kReadSpeed:
    case kSpeed:
      if (n < 5) {return r;}
      r.speed_rpm = i32(1) * 0.01;
      break;
    case kReadIq:
    case kTorque:
      if (n < 5) {return r;}
      r.iq_A = i32(1) * 0.001;
      break;
    case kReadAngle:
    case kPosAbs:
    case kPosRel:
    case kGoHome:
      if (n < 7) {return r;}
      r.angle_deg = u16(1) * kDegPerCount;
      r.multiturn_counts = i32(3);
      break;
    case kClearFaults:
      if (n >= 2) {r.fault_code = d[1];}
      break;
    default:
      (void)f32;
      break;
  }
  return r;
}

inline std::vector<std::string> faultNames(int code)
{
  static const std::pair<int, const char *> kBits[] = {
    {0, "voltage"}, {1, "current"}, {2, "temperature"},
    {3, "encoder"}, {6, "hardware"}, {7, "software"}};
  std::vector<std::string> out;
  for (const auto & [bit, name] : kBits) {
    if (code & (1 << bit)) {out.emplace_back(name);}
  }
  return out;
}

}  // namespace steadywin_hardware
#endif  // STEADYWIN_HARDWARE__STEADYWIN_PROTOCOL_HPP_
