#pragma once

#include <Arduino.h>
#include <Wire.h>
#include "Bench.h"

namespace hw {

constexpr uint8_t kPins[] = {4,5,6,7};
constexpr uint8_t kAddress[] = {0x68,0x69};
constexpr uint8_t kReadyPins[] = {8,2};
constexpr uint8_t kCgAdc = 1;  // 预留。只有保存 ADC 标定后才读取。
constexpr uint32_t kPwmFrequency = 50;
constexpr uint8_t kPwmBits = 14;
constexpr uint32_t kPeriodUs = 1000000/kPwmFrequency;

inline bool regWrite(uint8_t address, uint8_t reg, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

inline bool regRead(uint8_t address, uint8_t reg, uint8_t *data, uint8_t bytes) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0 || Wire.requestFrom(address,bytes) != bytes) return false;
  for (int i = 0; i < bytes; ++i) data[i] = uint8_t(Wire.read());
  return true;
}

inline bool initImu(int index) {
  const uint8_t a = kAddress[index];
  uint8_t id = 0;
  return regRead(a,0x75,&id,1) && id == 0x68 &&
         regWrite(a,0x6B,0x01) && regWrite(a,0x1A,0x03) && regWrite(a,0x19,0x04) &&
         regWrite(a,0x1B,0x08) && regWrite(a,0x1C,0x08) &&
         regWrite(a,0x37,0x20) && regWrite(a,0x38,0x01);
}

inline int16_t signedPair(const uint8_t *p) {
  return int16_t((uint16_t(p[0]) << 8) | p[1]);
}

inline bool readImu(int index, tvc::RawImu &sample) {
  uint8_t b[15]{};
  // INT_STATUS 与六轴寄存器在一次传输中读取，重复轮询不会重复计入标定。
  if (!regRead(kAddress[index],0x3A,b,sizeof(b)) || !(b[0] & 1)) return false;
  constexpr float accelScale = 1.0f/8192;
  constexpr float gyroScale = 1.0f/(65.5f*tvc::kDeg);
  sample = {{signedPair(b+1)*accelScale,signedPair(b+3)*accelScale,signedPair(b+5)*accelScale},
            {signedPair(b+9)*gyroScale,signedPair(b+11)*gyroScale,signedPair(b+13)*gyroScale}};
  return true;
}

struct Pwm {
  bool attached[4]{};
  int previous[4]{};

  bool write(int axis, float pulseUs) {
    const uint8_t pin = kPins[axis];
    if (pulseUs == 0) {
      if (!attached[axis]) return true;
      if (!ledcWrite(pin,0)) return false;
      previous[axis] = 0;
      if (!ledcDetach(pin)) return false;
      attached[axis] = false;
      pinMode(pin,OUTPUT);
      digitalWrite(pin,LOW);
      return true;
    }
    if (!attached[axis]) {
      attached[axis] = ledcAttach(pin,kPwmFrequency,kPwmBits);
      if (!attached[axis]) return false;
    }
    const int duty = lroundf(pulseUs*(1u << kPwmBits)/kPeriodUs);
    if (duty == previous[axis]) return true;
    if (!ledcWrite(pin,duty)) return false;
    previous[axis] = duty;
    return true;
  }

  float outputUs(int axis) const { return previous[axis]*float(kPeriodUs)/(1u << kPwmBits); }

  bool apply(const tvc::Bench &bench) {
    const bool stopping = bench.mode == tvc::Mode::Stopped || bench.mode == tvc::Mode::Fault;
    bool ok = true;
    const bool neutralFirst = stopping || (bench.motorSignal && bench.pulse[2] == bench.motorHoldUs);
    if (neutralFirst) ok = write(2,bench.pulse[2]);
    for (int i : {0,1,3}) {
      ok = write(i,bench.pulse[i]) && ok;
      if (!ok && !stopping) return false;
    }
    if (!neutralFirst) ok = write(2,bench.pulse[2]);
    return ok;
  }
};

}  // namespace hw
