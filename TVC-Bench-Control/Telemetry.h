#pragma once

#include "Protocol.h"

namespace tvc {

inline float validOrZero(bool ready, float value) { return ready ? value : 0; }

inline int telemetry(const Bench &b, const Commands &commands, const float (&pwm)[4], int adc,
                     uint32_t now, char *out, size_t capacity) {
  const Settings &s = b.settings;
  const bool ready = b.imuReady(now);
  const bool massReady = s.mass.valid();
  const bool controlled = b.mode == Mode::Auto || b.mode == Mode::Preview;
  const bool feedback = b.cgFeedbackReady(now);
  const char *cgSource = feedback ? "measured" : b.cgOn ? "command" : "unavailable";
  const bool cgKnown = massReady && (feedback || b.cgOn);
  const float cgMm = feedback ? b.cgMm : b.cgOutputMm;
  const Vec3 com = cgKnown ? s.mass.com(cgMm)*1000 : Vec3{};
  const Vec2 gravity = cgKnown && ready ? s.mass.gravityTorque(cgMm,b.active().pose.up) : Vec2{};
  const auto &pose = b.active().pose;
  const Control &c = b.control;
  const Vec2 body0 = b.sensors[0].pose.angleDeg;
  const Vec2 body1 = b.sensors[1].pose.angleDeg;
  const bool ready0 = b.imuReady(0,now);
  const bool ready1 = b.imuReady(1,now);
  return std::snprintf(out,capacity,
      "{\"type\":\"state\",\"fw\":\"%s\",\"ms\":%lu,\"boot\":%lu,\"config_rev\":%lu,\"mode\":\"%s\",\"fault\":\"%s\","
      "\"imu\":%d,\"ready\":%s,\"seen\":[%s,%s],\"mounted\":[%s,%s],\"raw_up_g\":[[%.3f,%.3f,%.3f],[%.3f,%.3f,%.3f]],"
      "\"mount\":[%d,%d,%d,%d],\"travel\":[%d,%d],\"gimbal_cal\":[%s,%s],\"geometry_set\":%s,\"motor_cal\":%s,\"dirty\":%s,"
      "\"angle_deg\":[%.3f,%.3f],\"rate_dps\":[%.3f,%.3f],\"goal_deg\":[%.3f,%.3f],"
      "\"active_goal_deg\":[%.3f,%.3f],\"rate_goal_dps\":[%.3f,%.3f],\"body_rate_dps\":[%.3f,%.3f,%.3f],\"body_rate_goal_dps\":[%.3f,%.3f],"
      "\"imu_pose_valid\":[%s,%s],\"imu_pose_deg\":[[%.3f,%.3f],[%.3f,%.3f]],"
      "\"gravity_correction\":%s,\"angle_integral_dps\":[%.4f,%.4f],\"rate_integral_nm\":[%.4f,%.4f],"
      "\"gimbal_enabled\":%s,\"gimbal_phase_deg\":%.3f,\"gimbal_cmd_deg\":[%.3f,%.3f],\"gimbal_ideal_deg\":[%.3f,%.3f],\"pwm_written_us\":[%.2f,%.2f,%.2f,%.2f],"
      "\"torque_requested_nm\":[%.4f,%.4f],\"torque_model_nm\":[%.4f,%.4f],\"thrust_model_n\":%.3f,\"thrust_capped\":%s,\"torque_shortfall\":%s,"
      "\"cg_capture\":[%s,%d],\"cg_source\":\"%s\",\"cg_valid\":%s,\"cg_mm\":%.2f,\"cg_goal_mm\":%.2f,\"cg_adc\":%d,\"cg_axis_body\":[%.5f,%.5f,%.5f],"
      "\"com_mm\":[%.2f,%.2f,%.2f],\"gravity_model_nm\":[%.4f,%.4f],\"gravity_comp_enabled\":%s}\n",
      kVersion,static_cast<unsigned long>(now),static_cast<unsigned long>(commands.bootId),
      static_cast<unsigned long>(commands.configRev),modeName(b.mode),b.fault,s.imu,ready ? "true" : "false",
      b.sensors[0].seen && now-b.sensors[0].seenMs <= Bench::kImuTimeoutMs ? "true" : "false",
      b.sensors[1].seen && now-b.sensors[1].seenMs <= Bench::kImuTimeoutMs ? "true" : "false",
      s.mounts[0].valid() ? "true" : "false",s.mounts[1].valid() ? "true" : "false",
      b.sensors[0].raw.up.x,b.sensors[0].raw.up.y,b.sensors[0].raw.up.z,
      b.sensors[1].raw.up.x,b.sensors[1].raw.up.y,b.sensors[1].raw.up.z,
      b.capture.source,b.capture.stage,b.capture.collecting ? b.capture.count+1 : 0,static_cast<int>(b.capture.kind),b.travel.axis,b.travel.count(),
      s.servoValid(0) ? "true" : "false",s.servoValid(1) ? "true" : "false",s.geometrySet ? "true" : "false",
      s.motor.valid() ? "true" : "false",commands.dirty ? "true" : "false",
      validOrZero(ready,pose.angleDeg.x),validOrZero(ready,pose.angleDeg.y),
      validOrZero(ready,pose.rateDps.x),validOrZero(ready,pose.rateDps.y),b.goal.x,b.goal.y,
      c.target.x,c.target.y,c.rateSet.x,c.rateSet.y,
      validOrZero(ready,pose.bodyRateDps.x),validOrZero(ready,pose.bodyRateDps.y),
      validOrZero(ready,pose.bodyRateDps.z),c.bodyRateSet.x,c.bodyRateSet.y,
      ready0 ? "true" : "false",ready1 ? "true" : "false",
      validOrZero(ready0,body0.x),validOrZero(ready0,body0.y),
      validOrZero(ready1,body1.x),validOrZero(ready1,body1.y),
      ready && pose.gravityCorrecting ? "true" : "false",c.outer[0].integral,c.outer[1].integral,c.inner[0].integral,c.inner[1].integral,
      b.pairOn ? "true" : "false",s.phaseDeg,validOrZero(b.pairOn,b.rates.x),validOrZero(b.pairOn,b.rates.y),
      validOrZero(controlled,c.gimbal.ideal.x),validOrZero(controlled,c.gimbal.ideal.y),pwm[0],pwm[1],pwm[2],pwm[3],
      c.requestedNm.x,c.requestedNm.y,c.outputNm.x,c.outputNm.y,c.thrustN,
      controlled && c.thrustCapped ? "true" : "false",controlled && c.torqueShortfall ? "true" : "false",
      b.cgTravel.enabled ? "true" : "false",b.cgTravel.count(),cgSource,cgKnown ? "true" : "false",validOrZero(cgKnown,cgMm),b.cgTarget,adc,
      s.mass.axis.x,s.mass.axis.y,s.mass.axis.z,com.x,com.y,com.z,
      gravity.x,gravity.y,s.gravityComp ? "true" : "false");
}

}  // namespace tvc
