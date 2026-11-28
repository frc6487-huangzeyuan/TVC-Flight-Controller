#pragma once

#include "ControlTypes.h"

namespace tvc {

struct Gains {
  float kp, ki, kd, outputMax, integralMax, derivativeTau;
  bool valid() const {
    return between(kp,0,1000) && between(ki,0,1000) && between(kd,0,100) &&
           between(outputMax,0.001f,100) && between(integralMax,0,outputMax) &&
           between(derivativeTau,0.005f,1.0f);
  }
};

struct Pid {
  float integral = 0;
  float pending = 0;
  float raw = 0;
  float filteredDerivative = 0;

  float step(const Gains &g, float error, float measurementDerivative, float dt) {
    filteredDerivative += dt/(g.derivativeTau+dt) * (measurementDerivative-filteredDerivative);
    pending = clamp(integral + g.ki*error*dt, -g.integralMax, g.integralMax);
    raw = g.kp*error + pending - g.kd*filteredDerivative;
    return clamp(raw,-g.outputMax,g.outputMax);
  }

  void track(const Gains &g, float delivered) {
    // 只冻结会进一步推动饱和的积分；允许误差反向时退出饱和。
    if (g.ki > 0 && (pending-integral)*(raw-delivered) <= 1e-6f) integral = pending;
  }
};

struct Thrust {
  Map3 curve{};
  float maxUs = 0;
  float idleN = 0;
  float tauS = 0.15f;
  float armM = 0;
  float neutralUs = 0;

  bool valid() const {
    return curve.valid(750,2250) && curve.value[0] == 0 &&
           curve.pulse[0] < curve.pulse[1] && curve.pulse[0] > neutralUs && between(neutralUs,750,1750) &&
           between(maxUs,curve.pulse[1],curve.pulse[2]) && between(idleN,0.01f,curve.fromPulse(maxUs)) &&
           between(tauS,0.02f,2) && between(std::abs(armM),0.02f,1);
  }
};

struct MassModel {
  float fixedKg = 0;
  float movingKg = 0;
  Vec3 fixedComM{};
  Vec3 atCenterM{};
  Vec3 axis{};
  // 曲线的 value 是滑块相对参考点的毫米，pulse 是执行器的实际命令微秒。
  Map3 travel{};
  int adcLow = 0, adcMid = 0, adcHigh = 0;
  float speedMmS = 20;

  bool valid() const {
    return between(fixedKg,0.01f,30) && between(movingKg,0.001f,10) &&
           fixedComM.norm() < 1 && atCenterM.norm() < 1 &&
           std::abs(axis.norm()-1) < 0.02f && travel.valid(500,2000) &&
           between(travel.value[0],-500,-0.01f) && travel.value[1] == 0 &&
           between(travel.value[2],0.01f,500) && between(speedMmS,0.1f,500);
  }

  bool feedbackConfigured() const {
    if (!between(adcLow,30,4065) || !between(adcMid,30,4065) || !between(adcHigh,30,4065)) return false;
    return (adcLow+12 < adcMid && adcMid+12 < adcHigh) ||
           (adcLow-12 > adcMid && adcMid-12 > adcHigh);
  }

  bool measuredPosition(int adc, float &mm) const {
    if (!feedbackConfigured() || !between(adc,30,4065) || adc < std::min(adcLow,adcHigh)-40 ||
        adc > std::max(adcLow,adcHigh)+40) return false;
    const Map3 analog{ {travel.value[0], travel.value[1], travel.value[2]},
                       {float(adcLow),float(adcMid),float(adcHigh)} };
    mm = analog.fromPulse(float(adc));
    return true;
  }

  Vec3 com(float positionMm) const {
    return (fixedComM*fixedKg + (atCenterM+axis*(positionMm*0.001f))*movingKg) *
           (1/(fixedKg+movingKg));
  }

  Vec2 gravityTorque(float positionMm, Vec3 up) const {
    const Vec3 torque = com(positionMm).cross(up*(-kG*(fixedKg+movingKg)));
    return {torque.x,torque.y};
  }

  float balancePosition(Vec3 up) const {
    const Vec2 atZero = gravityTorque(0, up);
    const Vec2 slope = gravityTorque(1, up) - atZero;
    const float power = slope.dot(slope);
    return power > 1e-9f ? clamp(-atZero.dot(slope)/power,travel.value[0],travel.value[2]) : 0;
  }
};

struct Settings {
  Mount mounts[2]{};
  Map3 gimbal[2]{};
  float phaseDeg = 0;
  float slewDps[2]{55,35};
  Gains angle[2]{{3,0.35f,0.04f,20,3,0.07f},{3,0.35f,0.04f,20,3,0.07f}};
  Gains rate[2]{{0.012f,0.03f,0.0005f,0.5f,0.18f,0.04f},
                {0.012f,0.03f,0.0005f,0.5f,0.18f,0.04f}};
  Thrust motor{};
  MassModel mass{};
  int imu = 1;
  float maxTiltDeg = 28;
  float maxTargetDeg = 15;
  float targetSlewDps = 12;
  float motorSlewUsS = 180;
  Vec2 trimNm{};
  bool gravityComp = false;
  bool geometrySet = false;

  bool servoValid(int axis) const {
    const float limit = axis == 0 ? 180 : 60;
    const Map3 &m = gimbal[axis];
    return m.valid(500,2500) && m.value[1] == 0 &&
           between(m.value[0], -limit, -0.5f) && between(m.value[2],0.5f,limit) &&
           (axis != 0 || m.value[2]-m.value[0] <= 182);
  }
};

struct Gimbal {
  Vec2 angle{};
  Vec2 ideal{};
  Vec2 lateralNewton{};

  void allocate(const Settings &c, Vec2 force, float thrust, float dt) {
    const auto &az = c.gimbal[0];
    const auto &el = c.gimbal[1];
    const float phase = c.phaseDeg;
    if (force.norm() < 0.0001f || thrust < 0.0001f) {
      ideal = {angle.x,0};
    } else {
      const float direction = std::atan2(force.y,force.x)*kDeg;
      float bestCost = 1e30f;
      auto consider = [&](float a) {
        a = clamp(a,az.value[0],az.value[2]);
        const Vec2 unit{std::cos((a+phase)/kDeg),std::sin((a+phase)/kDeg)};
        const float e = elevation(force.dot(unit),thrust,el);
        const float residue = (force-unit*(thrust*std::sin(e/kDeg))).norm()/std::max(force.norm(),0.001f);
        const float cost = residue*residue + std::abs(a-angle.x)*0.00003f;
        if (cost < bestCost) {
          bestCost = cost;
          ideal = {a,e};
        }
      };
      consider(angle.x);
      consider(az.value[0]);
      consider(az.value[2]);
      // ±180° 方位与反号偏转等效，覆盖跨 ±180° 的标定相位。
      for (int k = -3; k <= 3; ++k) consider(direction-phase+180*k);
    }
    angle.x = moveTo(angle.x,ideal.x,c.slewDps[0]*dt);
    const Vec2 unit{std::cos((angle.x+phase)/kDeg),std::sin((angle.x+phase)/kDeg)};
    const float e = thrust > 0.0001f ? elevation(force.dot(unit),thrust,el) : 0;
    angle.y = moveTo(angle.y,e,c.slewDps[1]*dt);
    lateralNewton = unit * (std::sin(angle.y/kDeg)*thrust);
  }

private:
  static float elevation(float lateral, float thrust, const Map3 &el) {
    return clamp(std::asin(clamp(lateral/thrust,-1,1))*kDeg,el.value[0],el.value[2]);
  }
};

struct Control {
  Pid outer[2]{}, inner[2]{};
  Gimbal gimbal{};
  Vec2 goal{}, target{}, rateSet{}, bodyRateSet{}, requestedNm{}, outputNm{}, gravityNm{};
  float currentMotorUs = 0, thrustN = 0;
  bool thrustCapped = false;
  bool torqueShortfall = false;

  void reset() {
    for (int i = 0; i < 2; ++i) {
      outer[i] = Pid{};
      inner[i] = Pid{};
    }
    gimbal = Gimbal{};
    goal = target = rateSet = bodyRateSet = requestedNm = outputNm = gravityNm = Vec2{};
    currentMotorUs = thrustN = 0;
    thrustCapped = torqueShortfall = false;
  }

  void start(const Settings &c, const Attitude &a, Vec2 requestedGoal) {
    reset();
    goal = requestedGoal;
    target = a.angleDeg;
    currentMotorUs = c.motor.neutralUs;
  }

  void update(const Settings &c, const Attitude &a, float cgMm, bool cgMeasured,
              float throttleLimitUs, float powerFloorN, float dt, float previewN = 0, float previewArmM = 0) {
    gravityNm = c.gravityComp && cgMeasured ? c.mass.gravityTorque(cgMm,a.up) : Vec2{};
    const Vec2 correction = goal-target;
    const float maxStep = c.targetSlewDps*dt;
    target = target + correction * std::min(1.0f,maxStep/std::max(correction.norm(),0.00001f));
    Vec2 feedback;
    for (int i = 0; i < 2; ++i) {
      rateSet[i] = outer[i].step(c.angle[i],target[i]-a.angleDeg[i],a.rateDps[i],dt);
    }
    bodyRateSet = a.bodyRateTarget(rateSet);
    const Vec2 measuredBodyRate{a.bodyRateDps.x,a.bodyRateDps.y};
    for (int i = 0; i < 2; ++i) {
      feedback[i] = inner[i].step(c.rate[i],bodyRateSet[i]-measuredBodyRate[i],a.bodyAccelerationDps2[i],dt);
    }
    requestedNm = feedback+c.trimNm-gravityNm;

    const Thrust &m = c.motor;
    const float arm = previewN > 0 ? previewArmM : m.armM;
    const Vec2 force{requestedNm.y/arm,-requestedNm.x/arm};
    const auto &az = c.gimbal[0];
    const auto &el = c.gimbal[1];
    const float direction = std::atan2(force.y,force.x)*kDeg;
    float lateralRatio = 0;
    for (int k = -3; k <= 3; ++k) {
      const float a = clamp(direction-c.phaseDeg+180*k,az.value[0],az.value[2]);
      const float alignment = std::cos((a+c.phaseDeg-direction)/kDeg);
      const float range = alignment >= 0 ? el.value[2] : -el.value[0];
      lateralRatio = std::max(lateralRatio,std::abs(alignment)*std::sin(range/kDeg));
    }
    const float neededN = force.norm()/std::max(lateralRatio,0.0001f);
    if (previewN > 0) {
      thrustN = previewN;
      thrustCapped = neededN > previewN + 0.001f;
    } else {
      const float requestedN = std::max(powerFloorN,neededN);
      thrustCapped = requestedN > m.curve.fromPulse(throttleLimitUs) + 0.001f;
      const float requestedUs = requestedN > 0.0001f
          ? std::min(m.curve.toPulse(requestedN),throttleLimitUs)
          : m.neutralUs;
      currentMotorUs = moveTo(currentMotorUs,requestedUs,c.motorSlewUsS*dt);
      thrustN += dt/(m.tauS+dt)*(m.curve.fromPulse(currentMotorUs)-thrustN);
    }
    gimbal.allocate(c,force,thrustN,dt);
    outputNm = {-arm*gimbal.lateralNewton.y,arm*gimbal.lateralNewton.x};
    const float requestedMagnitude = requestedNm.norm();
    torqueShortfall = (requestedNm-outputNm).norm() > std::max(0.005f,0.1f*requestedMagnitude);

    Vec2 bodyRateDelivery = bodyRateSet;
    for (int i = 0; i < 2; ++i) {
      const float mismatch = requestedNm[i]-outputNm[i];
      inner[i].track(c.rate[i], outputNm[i]+gravityNm[i]-c.trimNm[i]);
      const bool innerLimited = std::abs(inner[i].raw-feedback[i]) > 0.00001f;
      if ((bodyRateSet[i]-measuredBodyRate[i])*mismatch > 0.000001f || innerLimited) {
        bodyRateDelivery[i] = measuredBodyRate[i];
      }
    }
    // 机体系某轴限幅可能同时影响两个倾角，返回外环前沿同一姿态变换。
    const Vec2 tiltRateDelivery = a.tiltRateFromBody({bodyRateDelivery.x,bodyRateDelivery.y,a.bodyRateDps.z});
    for (int i = 0; i < 2; ++i) outer[i].track(c.angle[i],tiltRateDelivery[i]);
  }
};

}  // namespace tvc
