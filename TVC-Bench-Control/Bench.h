#pragma once

#include "Control.h"

namespace tvc {

enum class Mode { Stopped, Jog, Manual, Arming, Armed, Preview, Auto, Fault };

inline const char *modeName(Mode mode) {
  switch (mode) {
    case Mode::Stopped: return "stopped";
    case Mode::Jog: return "jog";
    case Mode::Manual: return "manual";
    case Mode::Arming: return "arming";
    case Mode::Armed: return "armed";
    case Mode::Preview: return "preview";
    case Mode::Auto: return "auto";
    case Mode::Fault: return "fault";
  }
  return "unknown";
}

enum class Calibration { Direction, Gyro, Vertical };

struct MountCapture {
  RawImu samples[6]{};
  RawImu sum{};
  RawImu start{};
  int source = -1;
  int count = 0;
  int stage = 0;
  bool collecting = false;
  Calibration kind = Calibration::Direction;

  void reset() {
    sum = start = RawImu{};
    source = -1;
    count = stage = 0;
    collecting = false;
    kind = Calibration::Direction;
  }

  void begin(int index, Calibration method = Calibration::Direction) {
    reset();
    source = index;
    kind = method;
    collecting = kind != Calibration::Direction;
  }

  void feed(RawImu raw) {
    if (!collecting) return;
    if (!between(raw.up.norm(),0.88f,1.12f) || raw.gyro.norm() > 0.16f ||
        (count && (start.up-raw.up).norm() > 0.05f)) {
      count = 0;
      sum = {};
      return;
    }
    if (count == 0) start = raw;
    sum.up = sum.up + raw.up;
    sum.gyro = sum.gyro + raw.gyro;
    if (++count < 80) return;
    samples[stage++] = {sum.up*(1.0f/count),sum.gyro*(1.0f/count)};
    collecting = false;
    sum = {};
    count = 0;
  }
};

struct TravelCapture {
  int axis = -1;
  bool recorded[3]{};
  Map3 map{};

  void reset(int channel = -1) {
    axis = channel;
    for (bool &saved : recorded) saved = false;
  }

  int count() const { return int(recorded[0])+int(recorded[1])+int(recorded[2]); }
};

struct CgTravelCapture {
  bool enabled = false;
  Map3 travel{};
  int adc[3]{};
  bool recorded[3]{};

  int count() const { return int(recorded[0])+int(recorded[1])+int(recorded[2]); }
};

struct Sensor {
  RawImu raw{};
  Attitude pose{};
  uint32_t seenMs = 0;
  bool seen = false;
};

struct Bench {
  static constexpr uint32_t kLeaseMs = 900;
  static constexpr uint32_t kImuTimeoutMs = 75;
  static constexpr uint32_t kArmMs = 2500;
  static constexpr uint32_t kCgFreshMs = 120;

  Settings settings{};
  Sensor sensors[2]{};
  MountCapture capture{};
  TravelCapture travel{};
  CgTravelCapture cgTravel{};
  Control control{};
  Mode mode = Mode::Stopped;
  const char *fault = "none";
  Vec2 goal{}, manual{}, rates{};
  float pulse[4]{};
  float cgMm = 0;
  float cgTarget = 0;
  float cgCommandMm = 0;
  float cgOutputMm = 0;
  float cgCorrectionMm = 0;
  float jogLo = 0, jogHi = 0, jogTargetUs = 0;
  float limitUs = 0;
  float manualMotorUs = 0;
  float motorHoldUs = 0;
  float idleN = 0;
  float previewThrustN = 0;
  float previewArmM = 0;
  uint32_t keepMs = 0, armMs = 0, adcMs = 0;
  uint32_t thrustLastMs = 0;
  bool thrustRecent = false;
  int jogAxis = -1;
  int cgAdc = -1;
  uint32_t cgAdcMs = 0;
  uint32_t cgAdcStableSinceMs = 0;
  float cgAdcFiltered = 0;
  bool motorSignal = false;
  bool cgOn = false;
  bool cgBalance = false;
  bool cgMeasured = false;
  bool cgAdcMonitor = false;
  bool pairOn = false;
  bool forceWrite = false;

  const Sensor &active() const { return sensors[settings.imu]; }
  bool imuReady(int index, uint32_t now) const {
    const Sensor &s = sensors[index];
    return s.seen && s.pose.ready && now-s.seenMs <= kImuTimeoutMs;
  }

  bool imuReady(uint32_t now) const { return imuReady(settings.imu,now); }

  void sample(int index, RawImu raw, uint32_t now) {
    Sensor &s = sensors[index];
    s.raw = raw;
    if (capture.source == index) capture.feed(raw);
    if (s.seen && now-s.seenMs == 0) return;
    const float dt = s.seen ? (now-s.seenMs)*0.001f : 0.005f;
    if (settings.mounts[index].valid()) {
      const bool useGravity = !thrustRecent || now-thrustLastMs >= 350;
      s.pose.update(raw,settings.mounts[index],dt,useGravity);
    }
    s.seenMs = now;
    s.seen = true;
  }

  bool cgFeedbackReady(uint32_t now) const { return cgMeasured && now-adcMs <= kCgFreshMs; }
  bool cgAdcReady(uint32_t now) const { return cgAdc >= 0 && now-cgAdcMs <= kCgFreshMs; }

  void sampleCg(int adc, uint32_t now) {
    const bool continuous = cgAdcReady(now);
    const float adcDt = (now-cgAdcMs)*0.001f;
    cgAdcFiltered = continuous ? cgAdcFiltered + adcDt/(0.08f+adcDt)*(adc-cgAdcFiltered) : adc;
    if (!continuous || std::abs(cgAdcFiltered-adc) > 12) cgAdcStableSinceMs = now;
    cgAdc = adc;
    cgAdcMs = now;
    float measured;
    if (!settings.mass.measuredPosition(adc,measured)) return;
    const float dt = (now-adcMs)*0.001f;
    cgMm = cgFeedbackReady(now) ? cgMm + dt/(0.05f+dt)*(measured-cgMm) : measured;
    cgMeasured = true;
    adcMs = now;
  }

  void halt(const char *reason = nullptr) {
    if (motorSignal) pulse[2] = motorHoldUs;
    if (reason) fault = reason;
    mode = reason || mode == Mode::Fault ? Mode::Fault : Mode::Stopped;
    pairOn = false;
    cgOn = false;
    cgBalance = false;
    jogAxis = -1;
    pulse[0] = pulse[1] = pulse[3] = 0;
    control.reset();
    forceWrite = true;
  }

  bool enableManual(uint32_t now) {
    if (mode != Mode::Stopped || capture.source >= 0 ||
        !settings.servoValid(0) || !settings.servoValid(1)) return false;
    keepMs = now;
    mode = Mode::Manual;
    enablePair();
    return true;
  }

  const char *arm(uint32_t now, float throttleLimit, float idle) {
    if (mode != Mode::Manual) return "requires_manual";
    if (!settings.geometrySet) return "geometry_unset";
    if (cgOn) return "cg_output_active";
    if (!settings.motor.valid()) return "motor_calibration_required";
    if (!between(throttleLimit,settings.motor.curve.pulse[1],settings.motor.maxUs)) return "arm_limit_outside_calibration";
    if (!between(idle,0.0f,settings.motor.curve.fromPulse(throttleLimit))) return "idle_above_thrust_limit";
    if (const char *reason = poseBlock(now)) return reason;
    limitUs = throttleLimit;
    idleN = idle;
    manualMotorUs = motorHoldUs = settings.motor.neutralUs;
    pulse[2] = motorHoldUs;
    motorSignal = true;
    mode = Mode::Arming;
    keepMs = armMs = now;
    return nullptr;
  }

  bool stopMotor() {
    if (mode != Mode::Arming && mode != Mode::Armed && mode != Mode::Auto) return false;
    pulse[2] = manualMotorUs = motorHoldUs;
    manual = rates;
    control.reset();
    mode = Mode::Manual;
    forceWrite = true;
    return true;
  }

  const char *startAuto(uint32_t now) {
    if (mode != Mode::Armed) return "esc_not_armed";
    if (const char *reason = controlBlock(now)) return reason;
    if (manualMotorUs != motorHoldUs || pulse[2] != motorHoldUs) return "esc_not_at_neutral";
    if (std::abs(rates.y) > 0.25f || std::abs(manual.y) > 0.25f) return "elevation_not_at_neutral";
    control.start(settings,active().pose,goal);
    control.gimbal.angle = rates;
    mode = Mode::Auto;
    keepMs = now;
    return nullptr;
  }

  const char *startPreview(uint32_t now, float referenceN, float armM) {
    if (mode != Mode::Manual) return "requires_manual";
    if (!settings.geometrySet) return "geometry_unset";
    if (const char *reason = controlBlock(now)) return reason;
    if (!between(referenceN,0.05f,50) || !between(std::abs(armM),0.02f,1)) return "invalid_preview_model";
    control.start(settings,active().pose,goal);
    control.gimbal.angle = rates;
    previewThrustN = referenceN;
    previewArmM = armM;
    mode = Mode::Preview;
    keepMs = now;
    return nullptr;
  }

  const char *poseBlock(uint32_t now) const {
    if (!imuReady(now)) return "imu_not_ready";
    return active().pose.angleDeg.norm() >= settings.maxTiltDeg ? "tilt_limit" : nullptr;
  }

  const char *controlBlock(uint32_t now) const {
    if (const char *reason = poseBlock(now)) return reason;
    if (!goalAllowed(goal)) return "goal_outside_limit";
    return settings.gravityComp && !cgFeedbackReady(now) ? "cg_feedback_lost" : nullptr;
  }

  bool goalAllowed(Vec2 requested) const { return requested.norm() <= settings.maxTargetDeg; }

  bool driveCg(bool automatic, uint32_t now) {
    if (!(mode == Mode::Manual || mode == Mode::Armed || mode == Mode::Auto) ||
        !settings.mass.valid() || (automatic && (!cgFeedbackReady(now) || !imuReady(now)))) return false;
    if (!cgOn) {
      cgCommandMm = cgFeedbackReady(now) ? cgMm : 0;
      cgTarget = cgCommandMm;
      cgCorrectionMm = 0;
    }
    cgOn = true;
    cgBalance = automatic;
    return true;
  }

  void update(uint32_t now, float dt) {
    if (motorSignal && pulse[2] > settings.motor.curve.pulse[0]) {
      thrustRecent = true;
      thrustLastMs = now;
    }
    if (!cgFeedbackReady(now)) cgMeasured = false;
    if (mode == Mode::Stopped || mode == Mode::Fault) return;
    if (now-keepMs > kLeaseMs || !between(dt,0.0001f,0.05f)) {
      halt(now-keepMs > kLeaseMs ? "lease_timeout" : "loop_timeout");
      return;
    }
    const bool powered = mode == Mode::Arming || mode == Mode::Armed || mode == Mode::Auto;
    if (powered || mode == Mode::Preview) {
      if (const char *reason = poseBlock(now)) {
        halt(imuReady(now) ? reason : "imu_timeout");
        return;
      }
    }
    if ((((mode == Mode::Auto || mode == Mode::Preview) && settings.gravityComp) || cgBalance) && (!cgMeasured || !imuReady(now))) {
      halt(!cgMeasured ? "cg_feedback_lost" : "imu_timeout");
      return;
    }

    if (mode == Mode::Arming && now-armMs >= kArmMs) mode = Mode::Armed;
    if (mode == Mode::Jog) {
      pulse[jogAxis] = moveTo(pulse[jogAxis],jogTargetUs,350*dt);
      return;
    }
    if (mode == Mode::Preview) {
      control.goal = goal;
      control.update(settings,active().pose,cgMm,cgMeasured,0,0,dt,previewThrustN,previewArmM);
      rates = control.gimbal.angle;
    } else if (mode == Mode::Auto) {
      control.goal = goal;
      control.update(settings,active().pose,cgMm,cgMeasured,limitUs,idleN,dt);
      pulse[2] = control.currentMotorUs;
      rates = control.gimbal.angle;
    } else if (pairOn) {
      for (int i = 0; i < 2; ++i) rates[i] = moveTo(rates[i],manual[i],settings.slewDps[i]*dt);
      if (mode == Mode::Armed) pulse[2] = moveTo(pulse[2],manualMotorUs,settings.motorSlewUsS*dt);
    }
    if (pairOn) {
      for (int i = 0; i < 2; ++i) pulse[i] = settings.gimbal[i].toPulse(rates[i]);
    }
    if (cgOn) {
      if (cgBalance) cgTarget = settings.mass.balancePosition(active().pose.up);
      cgCommandMm = moveTo(cgCommandMm,cgTarget,settings.mass.speedMmS*dt);
      const Map3 &travel = settings.mass.travel;
      if (cgMeasured && std::abs(cgCommandMm-cgTarget) < 0.1f) {
        const float error = cgTarget-cgMm;
        const float low = std::max(-5.0f,travel.value[0]-cgCommandMm);
        const float high = std::min(5.0f,travel.value[2]-cgCommandMm);
        if (std::abs(error) > 0.5f) cgCorrectionMm = clamp(cgCorrectionMm+error*0.5f*dt,low,high);
      } else {
        cgCorrectionMm = moveTo(cgCorrectionMm,0,settings.mass.speedMmS*dt);
      }
      cgOutputMm = clamp(cgCommandMm+cgCorrectionMm,travel.value[0],travel.value[2]);
      pulse[3] = travel.toPulse(cgOutputMm);
    }
  }

  void enablePair() {
    manual = rates = {};
    for (int i = 0; i < 2; ++i) pulse[i] = settings.gimbal[i].pulse[1];
    pairOn = true;
  }
};

}  // namespace tvc
