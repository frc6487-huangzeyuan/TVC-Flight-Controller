#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace tvc {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kDeg = 180.0f / kPi;
constexpr float kG = 9.80665f;

inline bool finite(float v) { return std::isfinite(v); }
inline float clamp(float v, float low, float high) { return std::clamp(v, low, high); }
inline float moveTo(float current, float target, float maxStep) {
  return current + clamp(target - current, -maxStep, maxStep);
}
inline bool between(float v, float low, float high) { return finite(v) && v >= low && v <= high; }

struct Vec2 {
  float x = 0, y = 0;
  float &operator[](int i) { return i == 0 ? x : y; }
  float operator[](int i) const { return i == 0 ? x : y; }
  Vec2 operator+(Vec2 b) const { return {x + b.x, y + b.y}; }
  Vec2 operator-(Vec2 b) const { return {x - b.x, y - b.y}; }
  Vec2 operator*(float s) const { return {x * s, y * s}; }
  float dot(Vec2 b) const { return x*b.x + y*b.y; }
  float norm() const { return std::hypot(x, y); }
};

struct Vec3 {
  float x = 0, y = 0, z = 0;
  Vec3 operator+(Vec3 b) const { return {x + b.x, y + b.y, z + b.z}; }
  Vec3 operator-(Vec3 b) const { return {x - b.x, y - b.y, z - b.z}; }
  Vec3 operator*(float s) const { return {x * s, y * s, z * s}; }
  float dot(Vec3 b) const { return x*b.x+y*b.y+z*b.z; }
  Vec3 cross(Vec3 b) const { return {y*b.z-z*b.y, z*b.x-x*b.z, x*b.y-y*b.x}; }
  float norm() const { return std::sqrt(dot(*this)); }
  Vec3 unit() const {
    const float magnitude = norm();
    return magnitude > 1e-6f ? *this * (1.0f/magnitude) : Vec3{};
  }
};

struct Map3 {
  float value[3]{};
  float pulse[3]{};

  bool valid(float lowUs, float highUs) const {
    for (int i = 0; i < 3; ++i) {
      if (!finite(value[i]) || !between(pulse[i], lowUs, highUs)) return false;
    }
    return value[0] < value[1] && value[1] < value[2] &&
        ((pulse[0] + 2 <= pulse[1] && pulse[1] + 2 <= pulse[2]) ||
         (pulse[0] - 2 >= pulse[1] && pulse[1] - 2 >= pulse[2]));
  }

  float toPulse(float v) const { return interpolate(v, value, pulse); }
  float fromPulse(float us) const { return interpolate(us, pulse, value); }

private:
  static float interpolate(float v, const float (&a)[3], const float (&b)[3]) {
    const int i = ((v <= a[1]) == (a[0] < a[2])) ? 0 : 1;
    return b[i] + clamp((v-a[i])/(a[i+1]-a[i]), 0, 1) * (b[i+1]-b[i]);
  }
};

struct Mount {
  Vec3 x{}, y{}, z{};
  Vec3 gyroBias{};
  bool valid() const {
    return std::abs(x.norm()-1) < 0.02f && std::abs(y.norm()-1) < 0.02f &&
           std::abs(z.norm()-1) < 0.02f && (x.cross(y) - z).norm() < 0.03f &&
           std::abs(x.dot(y)) < 0.02f && gyroBias.norm() < 0.25f;
  }
  Vec3 body(Vec3 sensor) const { return {sensor.dot(x), sensor.dot(y), sensor.dot(z)}; }
};

struct RawImu {
  Vec3 up;
  Vec3 gyro;
};

struct Attitude {
  Vec3 up{};
  Vec2 angleDeg{};
  Vec2 rateDps{};
  Vec3 bodyRateDps{};
  Vec2 bodyAccelerationDps2{};
  bool ready = false;
  bool gravityCorrecting = false;

  // 输入机体系角速率 °/s，输出本工程 X/Y 倾角的变化率 °/s。
  Vec2 tiltRateFromBody(Vec3 bodyRate) const {
    const Vec3 d = up.cross(bodyRate);
    return {(up.z*d.y-up.y*d.z)/(up.y*up.y+up.z*up.z),
            (-up.z*d.x+up.x*d.z)/(up.x*up.x+up.z*up.z)};
  }

  // 倾角由 atan2(upY,upZ)、atan2(-upX,upZ) 定义。
  // 外环给定两轴倾角变化率，反解机体系 X/Y 角速率，Z 使用当前陀螺值。
  Vec2 bodyRateTarget(Vec2 tiltRate) const {
    const float dx = up.y*up.y+up.z*up.z;
    const float dy = up.x*up.x+up.z*up.z;
    const float a = -up.x*up.y/dx;
    const float b = -up.x*up.y/dy;
    const float x = tiltRate.x+up.x*up.z/dx*bodyRateDps.z;
    const float y = tiltRate.y+up.y*up.z/dy*bodyRateDps.z;
    const float determinant = 1-a*b;
    return {(x-a*y)/determinant,(y-b*x)/determinant};
  }

  void update(RawImu raw, const Mount &mount, float dt, bool useGravity = true) {
    gravityCorrecting = false;
    const float accel = raw.up.norm();
    const Vec3 gyro = mount.body(raw.gyro - mount.gyroBias);
    if (!(between(accel, 0.05f, 3.3f) && gyro.norm() < 10 &&
          between(dt, 0.0001f, 0.05f))) {
      ready = false;
      return;
    }
    const bool wasReady = ready;
    const Vec3 sensed = mount.body(raw.up * (1 / accel));
    if (!ready) {
      if (!useGravity || std::abs(accel-1) > 0.12f || gyro.norm() > 0.12f) return;
      up = sensed;
      ready = gravityCorrecting = true;
    } else {
      const Vec3 predicted = (up + up.cross(gyro)*dt).unit();
      const float trust = useGravity ? clamp(1 - std::abs(accel-1)/0.22f,0,1) : 0;
      gravityCorrecting = trust > 0;
      up = (predicted + (sensed-predicted)*(trust*dt/(0.45f+dt))).unit();
    }
    const float xDen = up.y*up.y + up.z*up.z;
    const float yDen = up.x*up.x + up.z*up.z;
    if (xDen < 0.02f || yDen < 0.02f) {
      ready = false;
      return;
    }
    angleDeg = {std::atan2(up.y,up.z)*kDeg, std::atan2(-up.x,up.z)*kDeg};
    const Vec3 nextBodyRate = gyro*kDeg;
    bodyAccelerationDps2 = wasReady
        ? Vec2{(nextBodyRate.x-bodyRateDps.x)/dt,(nextBodyRate.y-bodyRateDps.y)/dt}
        : Vec2{};
    bodyRateDps = nextBodyRate;
    rateDps = tiltRateFromBody(nextBodyRate);
  }
};

inline bool solveMount(const RawImu (&pose)[6], Mount &result) {
  for (const RawImu &p : pose) {
    if (!between(p.up.norm(), 0.88f, 1.12f) || p.gyro.norm() > 0.16f) return false;
  }
  const Vec3 z = pose[0].up.unit();
  if (z.dot(pose[5].up.unit()) < std::cos(3/kDeg)) return false;
  const Vec3 dy = pose[1].up.unit()-pose[2].up.unit();
  const Vec3 dx = pose[4].up.unit()-pose[3].up.unit();
  const Vec3 x = (dx-z*dx.dot(z)).unit();
  const Vec3 y = z.cross(x).unit();
  const Vec3 yz = (dy-z*dy.dot(z)).unit();
  if (y.dot(yz) < std::cos(12/kDeg)) return false;
  const Vec3 direction[4] = {y, y*(-1), x*(-1), x};
  for (int i = 0; i < 4; ++i) {
    const Vec3 u = pose[i+1].up.unit();
    const float vertical = u.dot(z);
    const Vec3 horizontal = u-z*vertical;
    if (!between(std::atan2(horizontal.norm(),vertical)*kDeg, 8, 30) ||
        horizontal.unit().dot(direction[i]) < std::cos(12/kDeg)) return false;
  }
  const Mount candidate{x, y, z, (pose[0].gyro+pose[5].gyro)*0.5f};
  if (!candidate.valid()) return false;
  result = candidate;
  return true;
}

}  // namespace tvc
