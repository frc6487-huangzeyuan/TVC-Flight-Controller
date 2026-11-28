#pragma once

#include <cstdarg>
#include "Telemetry.h"

namespace tvc {

struct ReportWriter {
  char *buffer;
  size_t capacity;
  size_t used = 0;
  bool fit = true;

  void add(const char *format, ...) {
    if (!fit) return;
    va_list args;
    va_start(args,format);
    const int count = std::vsnprintf(buffer+used,capacity-used,format,args);
    va_end(args);
    if (count < 0 || size_t(count) >= capacity-used) fit = false;
    else used += count;
  }

  void mapping(const Map3 &m) {
    add("[%.5g,%.5g,%.5g,%.5g,%.5g,%.5g]",
        m.value[0],m.value[1],m.value[2],m.pulse[0],m.pulse[1],m.pulse[2]);
  }

  void gains(const Gains &g) {
    add("[%.7g,%.7g,%.7g,%.7g,%.7g,%.7g]",g.kp,g.ki,g.kd,g.outputMax,g.integralMax,g.derivativeTau);
  }
};

inline size_t configReport(const Bench &b, char *out, size_t capacity, uint32_t boot = 0, uint32_t revision = 0) {
  const Settings &s = b.settings;
  const auto &c = s.mass;
  const auto &m = s.motor;
  ReportWriter w{out,capacity};
  w.add("{\"type\":\"config\",\"boot\":%lu,\"config_rev\":%lu,\"imu\":%d,\"geometry\":[%.7g,%.7g,%.7g],"
        "\"limits\":[%.7g,%.7g,%.7g,%.7g],\"trim\":[%.7g,%.7g],\"gravity\":%d,",
        static_cast<unsigned long>(boot),static_cast<unsigned long>(revision),s.imu,s.phaseDeg,s.slewDps[0],s.slewDps[1],s.maxTiltDeg,s.maxTargetDeg,s.targetSlewDps,
        s.motorSlewUsS,s.trimNm.x,s.trimNm.y,s.gravityComp);
  w.add("\"maps\":[");
  w.mapping(s.gimbal[0]);
  w.add(",");
  w.mapping(s.gimbal[1]);
  w.add("],\"angle\":[");
  w.gains(s.angle[0]);
  w.add(",");
  w.gains(s.angle[1]);
  w.add("],\"rate\":[");
  w.gains(s.rate[0]);
  w.add(",");
  w.gains(s.rate[1]);
  w.add("],\"motor\":[%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g],",
        m.neutralUs,m.curve.pulse[0],m.curve.pulse[1],m.curve.value[1],m.curve.pulse[2],
        m.curve.value[2],m.maxUs,m.idleN,m.tauS,m.armM);
  w.add("\"mass\":[%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g,%.7g],",
        c.fixedKg,c.movingKg,c.fixedComM.x*1000,c.fixedComM.y*1000,c.fixedComM.z*1000,
        c.atCenterM.x*1000,c.atCenterM.y*1000,c.atCenterM.z*1000,c.axis.x,c.axis.y,c.axis.z);
  w.add("\"cg_adc\":[%d,%d,%d],\"cg_map\":[%.7g,%.7g,%.7g,%.7g,%.7g,%.7g],\"mounts\":[",
        c.adcLow,c.adcMid,c.adcHigh,c.travel.value[0],c.travel.value[2],c.travel.pulse[0],
        c.travel.pulse[1],c.travel.pulse[2],c.speedMmS);
  for (int i = 0; i < 2; ++i) {
    const Mount &mount = s.mounts[i];
    w.add("%s[[%.7g,%.7g,%.7g],[%.7g,%.7g,%.7g],[%.7g,%.7g,%.7g],[%.7g,%.7g,%.7g]]",
          i ? "," : "",mount.x.x,mount.x.y,mount.x.z,mount.y.x,mount.y.y,mount.y.z,
          mount.z.x,mount.z.y,mount.z.z,mount.gyroBias.x,mount.gyroBias.y,mount.gyroBias.z);
  }
  w.add("]}\n");
  return w.fit ? w.used : 0;
}

}  // namespace tvc
