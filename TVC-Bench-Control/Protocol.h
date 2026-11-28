#pragma once

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "Bench.h"

namespace tvc {

constexpr char kVersion[] = "tvc-bench-control-0.1.9";

inline uint32_t crc32(const char *text) {
  uint32_t crc = 0xffffffffu;
  for (; *text; ++text) {
    crc ^= uint8_t(*text);
    for (int i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320u : 0);
  }
  return ~crc;
}

inline bool checkFrame(char *line) {
  char *end = std::strrchr(line,'*');
  if (!end || std::strlen(end+1) != 8) return false;
  for (const char *p = end+1; *p; ++p) {
    if (!((*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f') ||
          (*p >= 'A' && *p <= 'F'))) return false;
  }
  const uint32_t expected = std::strtoul(end+1,nullptr,16);
  *end = 0;
  return crc32(line) == expected;
}

struct Commands {
  Bench &b;
  bool (*save)(const Settings &);
  bool dirty = false;
  bool (*load)(Settings &) = nullptr;
  uint32_t configRev = 1;
  uint32_t bootId = 0;

  const char *parse(char *line, uint32_t now) {
    char *context = nullptr;
    const char *verb = strtok_r(line," \t\r",&context);
    if (!verb) return "empty";
    float v[16]{};
    int n = 0;
    while (char *token = strtok_r(nullptr," \t\r",&context)) {
      char *end = nullptr;
      errno = 0;
      const float value = std::strtof(token,&end);
      if (n == 16 || *end || errno || !finite(value)) return "invalid_number";
      v[n++] = value;
    }

    if (is(verb,"stop") && n == 0) {
      b.capture.reset();
      b.halt();
      return nullptr;
    }
    if (b.mode != Mode::Stopped && b.mode != Mode::Fault && now-b.keepMs > Bench::kLeaseMs) {
      b.halt("lease_timeout");
      return "lease_timeout";
    }
    if (is(verb,"motor_stop") && n == 0) return b.stopMotor() ? nullptr : "motor_already_stopped";
    if (is(verb,"ping") && n == 0) {
      if (b.mode != Mode::Stopped && b.mode != Mode::Fault && now-b.keepMs <= Bench::kLeaseMs) {
        b.keepMs = now;
      }
      return nullptr;
    }
    if ((is(verb,"status") || is(verb,"config")) && n == 0) return nullptr;
    if (is(verb,"clear") && n == 0 && b.mode == Mode::Fault) {
      b.mode = Mode::Stopped;
      b.fault = "none";
      return nullptr;
    }
    if (is(verb,"goal") && n == 2) {
      if (!b.goalAllowed({v[0],v[1]})) return "goal_outside_limit";
      b.goal = {v[0],v[1]};
      return nullptr;
    }
    if (is(verb,"manual") && n == 0) return b.enableManual(now) ? nullptr : "need_stopped_and_gimbal_maps";
    if (is(verb,"position") && n == 2 && (b.mode == Mode::Manual || b.mode == Mode::Armed)) {
      if (!between(v[0],b.settings.gimbal[0].value[0],b.settings.gimbal[0].value[2]) ||
          !between(v[1],b.settings.gimbal[1].value[0],b.settings.gimbal[1].value[2])) return "position_outside_measured_travel";
      b.manual = {v[0],v[1]};
      return nullptr;
    }
    if (is(verb,"arm") && (n == 1 || n == 2)) {
      const float idle = n == 2 ? v[1] : b.settings.motor.idleN;
      return b.arm(now,v[0],idle);
    }
    if (is(verb,"throttle") && n == 1 && b.mode == Mode::Armed) {
      if (v[0] != b.motorHoldUs && !between(v[0],b.settings.motor.curve.pulse[0],b.limitUs)) return "throttle_outside_range";
      b.manualMotorUs = v[0];
      return nullptr;
    }
    if (is(verb,"auto") && n == 0) return b.startAuto(now);
    if (is(verb,"preview") && (n == 1 || n == 2)) {
      const float armM = n == 2 ? v[1] : b.settings.motor.armM;
      return b.startPreview(now,v[0],armM);
    }
    if (is(verb,"cg") && n == 1 &&
        between(v[0],b.settings.mass.travel.value[0],b.settings.mass.travel.value[2]) && b.driveCg(false,now)) {
      b.cgTarget = v[0];
      return nullptr;
    }
    if (is(verb,"balance") && n == 0) return b.driveCg(true,now) ? nullptr : "need_mass_model_imu_and_measured_position";
    if (is(verb,"cg_off") && n == 0) {
      if (b.mode == Mode::Jog && b.jogAxis == 3) {
        b.halt();
      } else {
        b.cgOn = b.cgBalance = false;
        b.pulse[3] = 0;
      }
      return nullptr;
    }
    if (is(verb,"jog_hold") && n == 0 && b.mode == Mode::Jog) {
      b.jogTargetUs = b.pulse[b.jogAxis];
      return nullptr;
    }
    if (is(verb,"jog") && n == 1 && b.mode == Mode::Jog) {
      if (!between(v[0],b.jogLo,b.jogHi)) return "jog_outside_operator_window";
      b.jogTargetUs = v[0];
      return nullptr;
    }
    if (is(verb,"travel_point") && n == 2 && b.mode == Mode::Jog && b.travel.axis == b.jogAxis &&
        b.travel.axis >= 0 && between(v[0],0,2) && v[0] == std::floor(v[0])) {
      const int point = int(v[0]);
      const float limit = b.jogAxis == 0 ? 180 : 60;
      if (std::abs(b.pulse[b.jogAxis]-b.jogTargetUs) > 0.1f) return "wait_until_jog_stops";
      if (!(point == 0 ? between(v[1],-limit,-0.5f) : point == 1 ? v[1] == 0 :
            between(v[1],0.5f,limit))) return "invalid_measured_angle";
      b.travel.map.value[point] = v[1];
      b.travel.map.pulse[point] = b.pulse[b.jogAxis];
      b.travel.recorded[point] = true;
      return nullptr;
    }
    if (is(verb,"cg_point") && n == 2 && b.mode == Mode::Jog && b.jogAxis == 3 &&
        b.cgTravel.enabled && between(v[0],0,2) && v[0] == std::floor(v[0])) {
      const int point = int(v[0]);
      if (std::abs(b.pulse[3]-b.jogTargetUs) > 0.1f) return "wait_until_jog_stops";
      if (!b.cgAdcReady(now) || !between(b.cgAdc,30,4065)) return "cg_adc_unavailable";
      if (now-b.cgAdcStableSinceMs < 100) return "wait_until_cg_adc_stable";
      if (!(point == 0 ? between(v[1],-500,-0.01f) : point == 1 ? v[1] == 0 :
            between(v[1],0.01f,500))) return "invalid_measured_distance";
      b.cgTravel.travel.value[point] = v[1];
      b.cgTravel.travel.pulse[point] = b.pulse[3];
      b.cgTravel.adc[point] = int(std::lround(b.cgAdcFiltered));
      b.cgTravel.recorded[point] = true;
      return nullptr;
    }
    if (is(verb,"adc_read") && n == 1 && axis(v[0]) &&
        (b.mode == Mode::Stopped || (b.mode == Mode::Jog && b.jogAxis == 3))) {
      b.cgAdcMonitor = v[0] == 1;
      return nullptr;
    }
    if (b.mode != Mode::Stopped) return "requires_stopped_or_other_arguments";
    if (is(verb,"jog_begin") && n == 4 && b.capture.source < 0) return beginJog(v,now);
    if (is(verb,"mount_begin") && n == 1 && axis(v[0]) && b.capture.source < 0) {
      b.capture.begin(int(v[0]));
      return nullptr;
    }
    if (is(verb,"mount_cancel") && n == 0) {
      b.capture.reset();
      return nullptr;
    }
    if (is(verb,"mount_next") && n == 1 && b.capture.source >= 0 &&
        b.capture.kind == Calibration::Direction && !b.capture.collecting && b.capture.stage < 6 && v[0] == b.capture.stage) {
      const Sensor &s = b.sensors[b.capture.source];
      if (!s.seen || now-s.seenMs > Bench::kImuTimeoutMs) return "imu_unavailable";
      b.capture.collecting = true;
      return nullptr;
    }
    if ((is(verb,"gyro_begin") || is(verb,"zero_begin")) && n == 1 && axis(v[0])) {
      const int index = int(v[0]);
      if (b.capture.source >= 0 || !b.settings.mounts[index].valid() ||
          !b.sensors[index].seen || now-b.sensors[index].seenMs > Bench::kImuTimeoutMs) return "need_idle_and_valid_mount";
      b.capture.begin(index,is(verb,"gyro_begin") ? Calibration::Gyro : Calibration::Vertical);
      return nullptr;
    }
    if (is(verb,"mount_save") && n == 0 && b.capture.source >= 0 && b.capture.kind != Calibration::Direction &&
        b.capture.stage == 1) {
      const int source = b.capture.source;
      Mount candidate = b.settings.mounts[source];
      const RawImu sample = b.capture.samples[0];
      if (b.capture.kind == Calibration::Vertical) {
        const Vec3 up = sample.up.unit();
        // 微调重力零点，保持安装标定给出的公共平面方向。
        if (candidate.z.dot(up) < std::cos(3/kDeg)) return "zero_requires_near_vertical";
        candidate.z = up;
        candidate.x = (candidate.x-up*candidate.x.dot(up)).unit();
        candidate.y = up.cross(candidate.x);
      }
      candidate.gyroBias = sample.gyro;
      if (!candidate.valid()) return "gyro_bias_invalid";
      return saveMount(source,candidate);
    }
    if (is(verb,"mount_save") && n == 0 && b.capture.source >= 0 && b.capture.stage == 6) {
      Mount candidate;
      if (!solveMount(b.capture.samples,candidate)) return "mount_samples_inconsistent";
      return saveMount(b.capture.source,candidate);
    }
    if (b.capture.source >= 0) return "finish_mount_first";
    if (is(verb,"travel_cancel") && n == 0) {
      b.travel.reset();
      return nullptr;
    }
    if (is(verb,"travel_save") && n == 0) {
      if (b.travel.axis < 0 || b.travel.count() != 3) return "need_three_travel_points";
      Settings next = b.settings;
      next.gimbal[b.travel.axis] = b.travel.map;
      if (!next.servoValid(b.travel.axis)) return "invalid_travel_map";
      if (!save(next)) return "nvs_write_failed";
      b.settings = next;
      ++configRev;
      b.travel.reset();
      dirty = false;
      return nullptr;
    }
    if (is(verb,"cg_cancel") && n == 0) {
      b.cgTravel = CgTravelCapture();
      return nullptr;
    }
    if (is(verb,"cg_save") && n == 1) {
      if (!b.cgTravel.enabled || b.cgTravel.count() != 3) return "need_three_cg_points";
      Settings next = b.settings;
      MassModel &mass = next.mass;
      mass.travel = b.cgTravel.travel;
      mass.speedMmS = v[0];
      mass.adcLow = b.cgTravel.adc[0];
      mass.adcMid = b.cgTravel.adc[1];
      mass.adcHigh = b.cgTravel.adc[2];
      if (!mass.valid() || !mass.feedbackConfigured()) return "invalid_cg_calibration";
      if (!save(next)) return "nvs_write_failed";
      b.settings = next;
      ++configRev;
      b.cgTravel = CgTravelCapture();
      b.cgMeasured = false;
      dirty = false;
      return nullptr;
    }
    if (is(verb,"restore") && n == 0) {
      Settings saved;
      if (!load || !load(saved)) return "no_saved_settings";
      b.settings = saved;
      ++configRev;
      b.cgMeasured = false;
      for (Sensor &sensor : b.sensors) sensor.pose = Attitude{};
      if (!b.goalAllowed(b.goal)) b.goal = Vec2{};
      dirty = false;
      return nullptr;
    }
    if (is(verb,"save") && n == 0) {
      if (!save(b.settings)) return "nvs_write_failed";
      dirty = false;
      return nullptr;
    }
    if (!configure(verb,v,n)) return "unknown_command_or_bad_config";
    ++configRev;
    dirty = true;
    return nullptr;
  }

private:
  const char *saveMount(int source, const Mount &candidate) {
    Settings next = b.settings;
    next.mounts[source] = candidate;
    if (!save(next)) return "nvs_write_failed";
    b.settings = next;
    ++configRev;
    dirty = false;
    b.sensors[source].pose = Attitude{};
    b.capture.reset();
    return nullptr;
  }

  static bool is(const char *a, const char *b) { return std::strcmp(a,b) == 0; }
  static bool axis(float v) { return v == 0 || v == 1; }
  static Map3 centered(const float *v) { return {{v[0],0,v[1]},{v[2],v[3],v[4]}}; }
  static Vec3 vector(const float *v) { return {v[0],v[1],v[2]}; }

  const char *beginJog(const float *v, uint32_t now) {
    const bool slider = v[0] == 3;
    if ((!axis(v[0]) && !slider) || !between(v[1],500,slider ? 2000 : 2500) ||
        !between(v[2],v[1]+2,slider ? 2000 : 2500) || !between(v[3],v[1],v[2])) return "bad_jog_window";
    b.jogAxis = int(v[0]);
    b.jogLo = v[1];
    b.jogHi = v[2];
    b.jogTargetUs = b.pulse[b.jogAxis] = v[3];
    if (slider) {
      b.cgTravel = CgTravelCapture();
      b.cgTravel.enabled = true;
      b.cgAdc = -1;
    } else {
      b.travel.reset(b.jogAxis);
    }
    b.keepMs = now;
    b.mode = Mode::Jog;
    return nullptr;
  }

  bool configure(const char *verb, const float (&v)[16], int n) {
    Settings &c = b.settings;
    if (is(verb,"imu") && n == 1 && axis(v[0])) {
      c.imu = int(v[0]);
    } else if (is(verb,"map") && n == 6 && axis(v[0])) {
      const int index = int(v[0]);
      Settings next = c;
      next.gimbal[index] = centered(v+1);
      if (!next.servoValid(index)) return false;
      c.gimbal[index] = next.gimbal[index];
    } else if (is(verb,"geometry") && n == 3 && between(v[0],-180,180) &&
               between(v[1],1,180) && between(v[2],1,180)) {
      c.phaseDeg = v[0];
      c.slewDps[0] = v[1];
      c.slewDps[1] = v[2];
      c.geometrySet = true;
    } else if (is(verb,"pid") && n == 8 && axis(v[0]) && axis(v[1])) {
      const Gains gains{v[2],v[3],v[4],v[5],v[6],v[7]};
      if (!gains.valid()) return false;
      (v[0] == 0 ? c.angle : c.rate)[int(v[1])] = gains;
    } else if (is(verb,"limits") && n == 4 && between(v[0],10,40) &&
               between(v[1],1,v[0]-3) && between(v[2],1,45) && between(v[3],20,600)) {
      c.maxTiltDeg = v[0];
      c.maxTargetDeg = v[1];
      c.targetSlewDps = v[2];
      c.motorSlewUsS = v[3];
    } else if (is(verb,"motor") && n == 10) {
      const Thrust candidate{{{0,v[3],v[5]},{v[1],v[2],v[4]}},v[6],v[7],v[8],v[9],v[0]};
      if (!candidate.valid() || b.motorSignal) return false;
      c.motor = candidate;
    } else if (is(verb,"mass") && n == 11) {
      MassModel next = c.mass;
      next.fixedKg = v[0];
      next.movingKg = v[1];
      next.fixedComM = vector(v+2)*0.001f;
      next.atCenterM = vector(v+5)*0.001f;
      next.axis = vector(v+8).unit();
      if (!between(next.fixedKg,0.01f,30) || !between(next.movingKg,0.001f,10) ||
          next.fixedComM.norm() >= 1 || next.atCenterM.norm() >= 1 ||
          !between(vector(v+8).norm(),0.2f,2)) return false;
      c.mass = next;
    } else if (is(verb,"cg_map") && n == 6 && between(v[0],-500,-0.01f) &&
               between(v[1],0.01f,500) && between(v[5],0.1f,500)) {
      const Map3 candidate = centered(v);
      if (!candidate.valid(500,2000)) return false;
      c.mass.travel = candidate;
      c.mass.speedMmS = v[5];
      c.mass.adcLow = c.mass.adcMid = c.mass.adcHigh = 0;
      c.gravityComp = false;
      b.cgMeasured = false;
    } else if (is(verb,"cg_adc") && n == 3) {
      for (int i = 0; i < 3; ++i) if (!between(v[i],30,4065) || v[i] != std::floor(v[i])) return false;
      MassModel next = c.mass;
      next.adcLow = int(v[0]);
      next.adcMid = int(v[1]);
      next.adcHigh = int(v[2]);
      if (!next.valid() || !next.feedbackConfigured()) return false;
      c.mass = next;
      b.cgMeasured = false;
    } else if (is(verb,"trim") && n == 2 && between(std::hypot(v[0],v[1]),0,1)) {
      c.trimNm = {v[0],v[1]};
    } else if (is(verb,"gravity") && n == 1 && axis(v[0])) {
      if (v[0] == 1 && (!c.mass.valid() || !c.mass.feedbackConfigured())) return false;
      c.gravityComp = v[0] == 1;
    } else {
      return false;
    }
    return true;
  }
};

}  // namespace tvc
