#include "../ConfigReport.h"
#include "../CommandRouter.h"
#include <cassert>
#include <cstdio>
#include <string>

using namespace tvc;

bool saveOk = true;
Settings stored{};
bool haveStored = false;
bool storeSettings(const Settings &settings) {
  if (!saveOk) return false;
  stored = settings;
  haveStored = true;
  return true;
}
bool loadSettings(Settings &settings) {
  if (!haveStored) return false;
  settings = stored;
  return true;
}

const char *run(Commands &commands, const char *command, uint32_t ms) {
  char input[256]{};
  std::snprintf(input,sizeof(input),"%s",command);
  return commands.parse(input,ms);
}

void configureGimbal(Commands &cmd) {
  assert(run(cmd,"map 0 -35 40 2100 1791 1450",0) == nullptr);
  assert(run(cmd,"map 1 -20 30 1961 1776 1591",0) == nullptr);
  assert(run(cmd,"geometry 11 70 55",0) == nullptr);
  assert(run(cmd,"map 0 -45 50 1600 1580 1790",0) != nullptr);
}

RawImu tilt(int axis, float degrees) {
  const float a = degrees/kDeg;
  return axis == 0 ? RawImu{{0,std::sin(a),std::cos(a)},{}}
                   : RawImu{{-std::sin(a),0,std::cos(a)},{}};
}

void testMountAndMapping() {
  Bench b;
  Commands cmd{b,storeSettings,false,loadSettings};
  configureGimbal(cmd);
  const auto &az = b.settings.gimbal[0];
  assert(std::abs(az.toPulse(-17.5f)-1945.5f) < 0.001f);
  assert(std::abs(az.toPulse(20)-1620.5f) < 0.001f);
  assert(std::abs(az.fromPulse(az.toPulse(-12)) + 12) < 0.001f);
  const Mount original{{1,0,0},{0,1,0},{0,0,1},{0.01f,0,0}};
  b.settings.mounts[1] = original;
  const RawImu poses[]{tilt(0,0),tilt(0,16),tilt(0,-14),tilt(1,15),tilt(1,-16),tilt(0,0)};
  assert(run(cmd,"mount_begin 1",0) == nullptr);
  for (int i = 0; i < 6; ++i) {
    b.sample(1,poses[i],1+i*600);
    const std::string command = "mount_next "+std::to_string(i);
    assert(run(cmd,command.c_str(),2+i*600) == nullptr);
    for (int j = 0; j < 80; ++j) b.sample(1,poses[i],7+i*600+5*j);
  }
  saveOk = false;
  assert(run(cmd,"mount_save",4000) != nullptr);
  assert(b.settings.mounts[1].gyroBias.x == original.gyroBias.x && b.capture.stage == 6);
  saveOk = true;
  assert(run(cmd,"mount_save",4000) == nullptr);
  assert(b.settings.mounts[1].valid() && b.settings.mounts[1].gyroBias.x == 0 && b.capture.source < 0);
  b.sample(1,poses[0],4010);
  assert(run(cmd,"gyro_begin 1",4010) == nullptr);
  assert(run(cmd,"mount_next 0",4011) != nullptr);
  RawImu biasSample = poses[0];
  biasSample.gyro = {0.02f,-0.01f,0};
  for (int j = 0; j < 80; ++j) b.sample(1,biasSample,4015+5*j);
  assert(run(cmd,"mount_save",4420) == nullptr);
  assert(std::abs(b.settings.mounts[1].gyroBias.x-0.02f) < 1e-6f);
  b.sample(1,biasSample,4425);
  assert(run(cmd,"zero_begin 1",4425) == nullptr);
  for (int j = 0; j < 80; ++j) b.sample(1,tilt(0,2),4430+5*j);
  assert(run(cmd,"mount_save",4835) == nullptr);
  assert((b.settings.mounts[1].z-tilt(0,2).up).norm() < 0.0001f);
  assert(run(cmd,"geometry 18 70 55",4840) == nullptr && cmd.dirty);
  assert(run(cmd,"restore",4840) == nullptr && !cmd.dirty && b.settings.phaseDeg == 11);

  Mount candidate{};
  const RawImu bad[]{poses[0],poses[3],poses[4],poses[1],poses[2],poses[5]};
  assert(!solveMount(bad,candidate));
  b.settings.mounts[1] = {{1,0,0},{0,1,0},{0,0,1},{}};
  Attitude pose;
  pose.update(tilt(0,10),b.settings.mounts[1],0.005f);
  assert(std::abs(pose.angleDeg.x-10) < 0.01f);
  auto moving = tilt(0,10);
  moving.gyro.x = 20/kDeg;
  pose.update(moving,b.settings.mounts[1],0.005f);
  assert(std::abs(pose.rateDps.x-20) < 0.01f);
  assert(std::abs(pose.bodyAccelerationDps2.x-4000) < 1);
  Bench powered;
  powered.settings.mounts[1] = b.settings.mounts[1];
  powered.sample(1,tilt(0,0),5);
  powered.motorSignal = true;
  powered.settings.motor.curve.pulse[0] = 1540;
  powered.pulse[2] = 1620;
  powered.update(5,0.005f);
  powered.sample(1,tilt(0,20),10);
  assert(!powered.active().pose.gravityCorrecting && std::abs(powered.active().pose.angleDeg.x) < 0.001f);
  powered.pulse[2] = 1500;
  for (uint32_t t = 15; t < 355; t += 5) powered.sample(1,tilt(0,0),t);
  powered.sample(1,tilt(0,2),355);
  assert(powered.active().pose.gravityCorrecting);
}

void testTiltAndBodyRates() {
  const Mount identity{{1,0,0},{0,1,0},{0,0,1},{}};
  for (float x : {-18.0f,0.0f,18.0f}) {
    for (float y : {-14.0f,0.0f,14.0f}) {
      Attitude pose;
      const Vec3 up = Vec3{-std::tan(y/kDeg),std::tan(x/kDeg),1}.unit();
      pose.update({up,{}},identity,0.005f);
      pose.bodyRateDps.z = 13;
      const Vec2 desired{7,-11};
      const Vec2 body = pose.bodyRateTarget(desired);
      // 独立用重力向量的微小旋转差分核对倾角变化率。
      const Vec3 omega{body.x/kDeg,body.y/kDeg,13/kDeg};
      constexpr float dt = 0.0005f;
      const Vec3 next = (up+up.cross(omega)*dt).unit();
      const Vec2 delta{(std::atan2(next.y,next.z)-std::atan2(up.y,up.z))*kDeg/dt,
                      (std::atan2(-next.x,next.z)-std::atan2(-up.x,up.z))*kDeg/dt};
      assert(std::abs(delta.x-desired.x) < 0.015f);
      assert(std::abs(delta.y-desired.y) < 0.015f);
    }
  }

  // 内环对机体系陀螺反馈，非零姿态下的交叉角速率由外环变换承担。
  Attitude tilted;
  tilted.up = Vec3{-0.2f,0.3f,1}.unit();
  tilted.ready = true;
  tilted.angleDeg = {std::atan2(tilted.up.y,tilted.up.z)*kDeg,
                     std::atan2(-tilted.up.x,tilted.up.z)*kDeg};
  tilted.bodyRateDps = {4,-3,13};
  const Vec3 derivative = tilted.up.cross(tilted.bodyRateDps);
  tilted.rateDps = {(tilted.up.z*derivative.y-tilted.up.y*derivative.z)/
                        (tilted.up.y*tilted.up.y+tilted.up.z*tilted.up.z),
                   (-tilted.up.z*derivative.x+tilted.up.x*derivative.z)/
                        (tilted.up.x*tilted.up.x+tilted.up.z*tilted.up.z)};
  Settings settings;
  for (int axis = 0; axis < 2; ++axis) {
    settings.angle[axis] = {1,0,0,20,0,0.03f};
    settings.rate[axis] = {0.01f,0,0,0.5f,0,0.03f};
  }
  settings.gimbal[0] = {{-85,0,85},{500,1500,2500}};
  settings.gimbal[1] = {{-25,0,25},{1100,1500,1900}};
  Control controller;
  controller.start(settings,tilted,tilted.angleDeg);
  controller.update(settings,tilted,0,false,0,0,0.005f,2,0.16f);
  const Vec2 expected = tilted.bodyRateTarget({0,0});
  assert((controller.bodyRateSet-expected).norm() < 0.0001f);
  assert(std::abs(controller.requestedNm.x-0.01f*(expected.x-4)) < 0.0001f);
  assert(std::abs(controller.requestedNm.y-0.01f*(expected.y+3)) < 0.0001f);

  // 两向非零倾角时，机体系 X 的限幅也会限制 Y 倾角变化率。
  // 给 Y 内环零误差，仍不能让外环 Y 对尚未实现的耦合指令继续积分。
  Attitude coupled;
  coupled.up = Vec3{-std::tan(10/kDeg),std::tan(10/kDeg),1}.unit();
  coupled.angleDeg = {10,10};
  const float crossRate = -coupled.up.x*coupled.up.y/
                          (coupled.up.x*coupled.up.x+coupled.up.z*coupled.up.z);
  for (int axis = 0; axis < 2; ++axis) {
    settings.angle[axis] = {0,10,0,20,3,0.03f};
    settings.rate[axis] = {1,0,0,0.5f,0,0.03f};
  }
  settings.targetSlewDps = 60;
  controller.start(settings,coupled,coupled.angleDeg+Vec2{1,crossRate});
  controller.update(settings,coupled,0,false,0,0,0.02f,2,0.16f);
  assert(std::abs(controller.bodyRateSet.y) < 0.00001f);
  assert(controller.requestedNm.x-controller.outputNm.x > 0.1f);
  assert(controller.outer[0].integral == 0 && controller.outer[1].integral == 0);

  // 同一姿态和目标在行程/推力足够时，两轴积分均应正常增加。
  settings.gimbal[0].value[0] = -90;
  settings.gimbal[0].value[2] = 90;
  controller.start(settings,coupled,coupled.angleDeg+Vec2{1,crossRate});
  controller.gimbal.angle = {-90,std::asin(0.2f/0.16f/10)*kDeg};
  controller.update(settings,coupled,0,false,0,0,0.02f,10,0.16f);
  assert((controller.requestedNm-controller.outputNm).norm() < 0.00001f);
  assert(controller.outer[0].integral > 0.1f && controller.outer[1].integral > 0.001f);
}

void testGuidedTravel() {
  Bench b;
  Commands cmd{b,storeSettings};
  configureGimbal(cmd);
  assert(run(cmd,"jog_begin 0 1600 1900 1791",0) == nullptr);
  assert(run(cmd,"travel_point 1 0",0) == nullptr);
  assert(run(cmd,"jog 1900",1) == nullptr);
  assert(run(cmd,"travel_point 0 -12",1) != nullptr);
  for (uint32_t t = 5; t <= 320; t += 5) b.update(t,0.005f);
  assert(run(cmd,"travel_point 0 -12",320) == nullptr);
  assert(run(cmd,"jog 1600",321) == nullptr);
  for (uint32_t t = 325; t <= 1190; t += 5) {
    if (t % 200 == 0) assert(run(cmd,"ping",t) == nullptr);
    b.update(t,0.005f);
  }
  assert(run(cmd,"travel_point 2 18",1190) == nullptr);
  assert(run(cmd,"stop",1190) == nullptr);
  saveOk = false;
  assert(run(cmd,"travel_save",1190) != nullptr);
  assert(b.settings.gimbal[0].pulse[0] == 2100 && b.travel.count() == 3);
  saveOk = true;
  assert(run(cmd,"travel_save",1190) == nullptr);
  assert(b.settings.gimbal[0].pulse[0] == 1900 && b.settings.gimbal[0].value[2] == 18);
}

void testModesAndAllocation() {
  Bench b;
  Commands cmd{b,storeSettings};
  configureGimbal(cmd);
  assert(run(cmd,"arm 1700",0) != nullptr);
  assert(run(cmd,"jog_begin 0 1720 1850 1791",0) == nullptr);
  assert(run(cmd,"jog 2000",2) != nullptr);
  assert(run(cmd,"jog 1820",2) == nullptr);
  b.update(5,0.005f);
  assert(b.pulse[0] > 1791 && b.pulse[0] < 1820 && b.pulse[2] == 0);
  assert(run(cmd,"stop",10) == nullptr);
  assert(run(cmd,"motor 1500 1540 1650 2 1900 9 1820 0.3 0.08 0.16",10) == nullptr);
  b.settings.mounts[1] = {{1,0,0},{0,1,0},{0,0,1},{}};
  b.sample(1,tilt(0,0),20);
  assert(run(cmd,"manual",20) == nullptr);
  assert(std::string(run(cmd,"auto",20)) == "esc_not_armed");
  assert(std::string(run(cmd,"goal 30 -30",20)) == "goal_outside_limit");
  assert(std::string(run(cmd,"preview 0.01",20)) == "invalid_preview_model");
  assert(run(cmd,"goal 6 -3",20) == nullptr);
  assert(run(cmd,"preview 1.5",20) == nullptr);
  for (uint32_t t = 25; t <= 520; t += 5) {
    b.sample(1,tilt(0,0),t);
    b.update(t,0.005f);
    assert(b.pulse[2] == 0);
  }
  assert(b.mode == Mode::Preview);
  assert(b.control.rateSet.x > 0 && b.control.rateSet.y < 0);
  assert(b.control.outputNm.x > 0 && b.control.outputNm.y < 0);
  assert(std::abs(b.rates.y) > 1);
  assert(run(cmd,"stop",520) == nullptr);
  assert(run(cmd,"manual",520) == nullptr);
  assert(run(cmd,"arm 1780",520) == nullptr);
  for (uint32_t t = 525; t <= 3020; t += 5) {
    if (t % 200 == 0) assert(run(cmd,"ping",t) == nullptr);
    b.sample(1,tilt(0,0),t);
    b.update(t,0.005f);
    assert(b.pulse[2] == 1500);
  }
  assert(b.mode == Mode::Armed);
  b.rates.y = 1;
  assert(std::string(run(cmd,"auto",3020)) == "elevation_not_at_neutral");
  b.rates.y = 0;
  assert(run(cmd,"auto",3020) == nullptr);
  for (uint32_t t = 3025; t <= 3720; t += 5) {
    b.sample(1,tilt(0,0),t);
    b.update(t,0.005f);
  }
  assert(b.mode == Mode::Auto && b.pulse[2] > 1500 && b.pulse[2] <= 1780);
  assert(b.control.target.x > 5 && b.control.target.y < -2.5f);
  Control diagnostic;
  Attitude pose;
  pose.up = {0,0,1};
  diagnostic.start(b.settings,pose,{10,0});
  diagnostic.update(b.settings,pose,0,false,0,0,0.02f,0.05f,0.16f);
  assert(diagnostic.thrustCapped && diagnostic.torqueShortfall);
  assert(run(cmd,"motor_stop",3720) == nullptr && b.mode == Mode::Manual);
  assert(b.pulse[2] == 1500 && b.pairOn);
  assert(run(cmd,"ping",3921) != nullptr);
  b.sample(1,tilt(0,0),3921);
  b.update(3921,0.005f);
  assert(b.mode == Mode::Fault && std::string(b.fault) == "lease_timeout");
  assert(b.pulse[0] == 0 && b.pulse[1] == 0 && b.pulse[2] == 1500 && b.pulse[3] == 0);
  assert(run(cmd,"clear",3925) == nullptr);
  assert(run(cmd,"manual",3930) == nullptr);
  b.sample(1,tilt(0,0),3930);
  assert(run(cmd,"arm 1780",3930) != nullptr);
  for (uint32_t t = 3935; t <= 4080; t += 5) {
    b.sample(1,tilt(0,0),t);
    b.update(t,0.005f);
  }
  assert(run(cmd,"arm 1780",4080) == nullptr);
  b.update(4156,0.005f);
  assert(b.mode == Mode::Fault && std::string(b.fault) == "imu_timeout");
}

void testCgCapture() {
  Bench b;
  Commands cmd{b,storeSettings};
  assert(run(cmd,"mass 1 0.25 0 5 0 0 0 30 0 1 0",0) == nullptr);
  assert(run(cmd,"cg_map -25 25 1200 1500 1800 18",0) == nullptr);
  assert(run(cmd,"cg_adc 3200 2000 900",0) == nullptr);
  assert(run(cmd,"jog_begin 3 1410 1590 1500",0) == nullptr);
  assert(run(cmd,"cg_point 1 0",0) != nullptr);
  b.sampleCg(2000,5);
  assert(run(cmd,"cg_point 1 0",5) != nullptr);
  b.sampleCg(2018,10);
  assert(run(cmd,"cg_point 1 0",10) != nullptr);
  for (uint32_t t = 15; t <= 115; t += 5) {
    b.sampleCg(2000,t);
    b.update(t,0.005f);
  }
  assert(run(cmd,"cg_point 1 0",115) == nullptr);
  assert(run(cmd,"jog 1410",115) == nullptr);
  assert(run(cmd,"cg_point 0 -15",115) != nullptr);
  for (uint32_t t = 120; t <= 375; t += 5) b.update(t,0.005f);
  b.sampleCg(2570,380);
  assert(run(cmd,"cg_point 0 -15",380) != nullptr);
  for (uint32_t t = 385; t <= 480; t += 5) {
    b.sampleCg(2570,t);
    b.update(t,0.005f);
  }
  assert(run(cmd,"cg_point 0 -15",480) == nullptr);
  assert(run(cmd,"jog 1590",481) == nullptr);
  for (uint32_t t = 485; t <= 1100; t += 5) {
    if (t % 200 == 0) assert(run(cmd,"ping",t) == nullptr);
    if (t >= 1000) b.sampleCg(1250,t);
    b.update(t,0.005f);
  }
  assert(run(cmd,"cg_point 2 18",1100) == nullptr);
  assert(run(cmd,"cg_off",1105) == nullptr);
  assert(b.mode == Mode::Stopped && b.pulse[3] == 0 && b.cgTravel.count() == 3);
  saveOk = false;
  assert(run(cmd,"cg_save 18",1105) != nullptr);
  assert(b.cgTravel.count() == 3 && b.settings.mass.travel.value[0] == -25);
  saveOk = true;
  assert(run(cmd,"cg_save 18",1110) == nullptr);
  assert(!b.cgTravel.enabled && b.settings.mass.travel.value[0] == -15);
  assert(b.settings.mass.adcLow == 2570 && b.settings.mass.adcHigh == 1250);
  b.sampleCg(1250,1115);
  assert(b.cgFeedbackReady(1235) && !b.cgFeedbackReady(1236));
  assert(std::abs(b.cgMm-18) < 0.01f);
  b.sampleCg(0,1237);
  assert(!b.cgFeedbackReady(1237));
  b.sampleCg(2570,1240);
  assert(b.cgFeedbackReady(1240) && std::abs(b.cgMm+15) < 0.01f);
}

void testCenterOfMass() {
  Bench b;
  Commands cmd{b,storeSettings};
  assert(run(cmd,"mass 1 0.25 0 5 0 0 0 30 0 1 0",0) == nullptr);
  assert(run(cmd,"cg_map -30 30 1200 1500 1800 18",0) == nullptr);
  assert(run(cmd,"gravity 1",0) != nullptr);
  assert(run(cmd,"cg_adc 3200 2000 900",0) == nullptr);
  assert(run(cmd,"gravity 1",0) == nullptr);
  b.sampleCg(3200,5);
  assert(b.cgMeasured && std::abs(b.cgMm+30) < 0.01f);
  const Vec3 com = b.settings.mass.com(b.cgMm);
  assert(std::abs(com.y+0.002f) < 0.0001f && std::abs(com.z-0.006f) < 0.0001f);
  assert(std::abs(b.settings.mass.balancePosition({0,0,1})+20) < 0.02f);
  assert(std::abs(b.settings.mass.gravityTorque(-20,{0,0,1}).x) < 0.0001f);
  configureGimbal(cmd);
  b.settings.mounts[1] = {{1,0,0},{0,1,0},{0,0,1},{}};
  b.sample(1,tilt(0,0),5);
  assert(run(cmd,"manual",5) == nullptr);
  assert(run(cmd,"balance",5) == nullptr);
  b.update(10,0.005f);
  assert(b.cgTarget < -19 && b.cgTarget > -21 && b.pulse[3] > 1200);
  b.sample(1,tilt(0,0),130);
  b.update(130,0.005f);
  assert(b.mode == Mode::Fault && std::string(b.fault) == "cg_feedback_lost");
  const float pwm[4]{};
  char json[1450]{};
  const int size = telemetry(b,cmd,pwm,-1,130,json,sizeof(json));
  assert(size > 0 && size < int(sizeof(json)) && std::string(json).find("\"cg_valid\":false") != std::string::npos);
  std::puts(json);
}

void testProtocolAndProjection() {
  char valid[] = "status*7b00651c";
  char invalid[] = "stop*7b00651c";
  char malformed[] = "status*+b00651c";
  assert(crc32("123456789") == 0xcbf43926u);
  assert(checkFrame(valid) && std::string(valid) == "status");
  assert(!checkFrame(invalid) && !checkFrame(malformed));
  Bench b;
  Commands commands{b,storeSettings};
  configureGimbal(commands);
  Gimbal gimbal;
  const Vec2 desired{0.3f,-0.4f};
  for (int i = 0; i < 400; ++i) gimbal.allocate(b.settings,desired,3,0.005f);
  assert(b.settings.gimbal[0].value[0] <= gimbal.angle.x);
  assert(gimbal.angle.x <= b.settings.gimbal[0].value[2]);
  assert(gimbal.lateralNewton.dot(desired) > 0 && std::abs(gimbal.angle.y) > 1);

  // 当请求与中位方位垂直且正反解不可达时，仍沿能实现的方向分配。
  Settings narrow = b.settings;
  narrow.phaseDeg = 0;
  narrow.gimbal[0] = {{-5,0,7},{1800,1700,1600}};
  Gimbal sideways;
  const Vec2 lateral{0,0.5f};
  for (int i = 0; i < 200; ++i) sideways.allocate(narrow,lateral,2,0.005f);
  assert(std::abs(sideways.angle.x-7) < 0.01f);
  assert(sideways.angle.y > 1 && sideways.lateralNewton.dot(lateral) > 0);
  char config[1450]{};
  assert(configReport(b,config,sizeof(config)) > 0);
  assert(std::string(config).find("\"maps\":[[-35,0,40,2100,1791,1450]") != std::string::npos);
  std::puts(config);
}

void testCommandRouting() {
  Bench b;
  Commands commands{b,storeSettings};
  configureGimbal(commands);
  CommandRouter router{commands};
  auto dispatch = [&](const char *text, uint32_t now, int source) {
    char line[240]{};
    std::snprintf(line,sizeof(line),"%s",text);
    return router.dispatch(line,now,source);
  };
  assert(dispatch("manual",5,0) == nullptr && router.owner == 0);
  assert(std::string(dispatch("position 1 2",10,1)) == "controller_busy");
  assert(dispatch("status",10,1) == nullptr && dispatch("config",10,1) == nullptr);
  assert(b.keepMs == 5 && router.owner == 0);
  dispatch("ping",20,1);
  assert(b.keepMs == 5);
  assert(dispatch("ping",25,0) == nullptr && b.keepMs == 25);
  router.disconnected(1);
  assert(b.mode == Mode::Manual && router.owner == 0);
  assert(dispatch("stop",30,1) == nullptr && router.owner == -1 && b.mode == Mode::Stopped);
  assert(dispatch("manual",35,1) == nullptr && router.owner == 1);
  router.disconnected(1);
  assert(b.mode == Mode::Fault && router.owner == -1 && b.pulse[0] == 0);
  assert(std::string(b.fault) == "controller_disconnected");
  assert(dispatch("stop",40,0) == nullptr && b.mode == Mode::Fault);
  assert(dispatch("clear",41,1) == nullptr && b.mode == Mode::Stopped);

  CommandInput input;
  const std::string command = "manual";
  char framed[64]{};
  std::snprintf(framed,sizeof(framed),"%s*%08x\n",command.c_str(),unsigned(crc32(command.c_str())));
  for (size_t i = 0; i+1 < std::strlen(framed); ++i) assert(!input.feed(framed[i]));
  assert(input.feed('\n'));
  assert(input.execute(router,45,1) == nullptr && b.mode == Mode::Manual && router.owner == 1);
  input.reset();
  for (const char ch : std::string("stop*00000000\n")) input.feed(ch);
  assert(std::string(input.execute(router,50,0)) == "crc_mismatch");
  assert(b.mode == Mode::Manual && router.owner == 1);
}

int main() {
  testCommandRouting();
  testProtocolAndProjection();
  testMountAndMapping();
  testTiltAndBodyRates();
  testGuidedTravel();
  testModesAndAllocation();
  testCgCapture();
  testCenterOfMass();
  std::puts("PASS: measured travel, mount transaction, two loops, preview, motor stop, mass feedback.");
}
