// tvc-bench-control-0.1.9
#include <Arduino.h>
#include <Preferences.h>
#include <esp_random.h>
#include "Hardware.h"
#include "WifiTelemetry.h"
#include "ConfigReport.h"
#include "CommandRouter.h"

namespace {

constexpr uint32_t kSettingsFormat = 2;
constexpr uint32_t kPollUs = 2500;
constexpr uint32_t kControlUs = 5000;
constexpr uint32_t kTelemetryMs = 100;
constexpr uint32_t kRetryMs = 1500;

struct StoredSettings {
  uint32_t format;
  tvc::Settings value;
};

tvc::Bench bench;
hw::Pwm pwm;
hw::WifiTelemetry wifiTelemetry;
bool nvsReady = false;
bool outputsNeedRetry = false;
Preferences preferences;

bool saveSettings(const tvc::Settings &settings) {
  if (!nvsReady) return false;
  const StoredSettings record{kSettingsFormat,settings};
  return preferences.putBytes("settings",&record,sizeof(record)) == sizeof(record);
}

bool loadSettings(tvc::Settings &settings) {
  if (!nvsReady || preferences.getBytesLength("settings") != sizeof(StoredSettings)) return false;
  StoredSettings saved{};
  if (preferences.getBytes("settings",&saved,sizeof(saved)) != sizeof(saved) ||
      saved.format != kSettingsFormat || saved.value.imu < 0 || saved.value.imu > 1 ||
      (bench.motorSignal && saved.value.motor.neutralUs != bench.motorHoldUs)) return false;
  settings = saved.value;
  return true;
}

tvc::Commands commands{bench,saveSettings,false,loadSettings};
tvc::CommandRouter router{commands};
bool found[2]{};
uint32_t probeMs[2]{};
uint32_t lastPollUs = 0, lastLoopUs = 0, lastReportMs = 0;
int adc = -1;
tvc::CommandInput usbInput, wifiInput;
char tx[2048]{};
size_t txUsed = 0, txOffset = 0;
char reply[160]{};
size_t replyUsed = 0;
bool configPending = false;
char wifiReply[160]{};
size_t wifiReplyUsed = 0;
bool wifiConfigPending = false;
uint32_t wifiConnection = 0;
bool wifiWasConnected = false;
bool usbWasConnected = false;
uint32_t usbPublishedRevision = 0;

void flushTx() {
  // 一次只交给 USB CDC 能接收的字节数，避免遥测拖延控制。
  if (!Serial) return;
  if (txUsed == txOffset && replyUsed) {
    memcpy(tx,reply,replyUsed);
    txUsed = replyUsed;
    txOffset = 0;
    replyUsed = 0;
  }
  if (txUsed == txOffset && configPending) {
    txUsed = tvc::configReport(bench,tx,sizeof(tx),commands.bootId,commands.configRev);
    txOffset = 0;
    configPending = false;
    if (txUsed) usbPublishedRevision = commands.configRev;
  }
  if (txUsed == txOffset) return;
  const int available = Serial.availableForWrite();
  if (available <= 0) return;
  const size_t count = std::min<size_t>(txUsed-txOffset,std::min(available,64));
  txOffset += Serial.write(reinterpret_cast<const uint8_t *>(tx+txOffset),count);
}

void publish(uint32_t now) {
  bool usbReady = Serial && txUsed == txOffset && !replyUsed && !configPending;
  bool wifiReady = wifiTelemetry.canPublish() && !wifiReplyUsed && !wifiConfigPending;
  static char frame[2048];
  const bool usbNeedsConfig = usbReady && usbPublishedRevision != commands.configRev;
  const bool wifiNeedsConfig = wifiReady && wifiTelemetry.publishedRevision != commands.configRev;
  if (usbNeedsConfig || wifiNeedsConfig) {
    const size_t bytes = tvc::configReport(bench,frame,sizeof(frame),commands.bootId,commands.configRev);
    if (bytes) {
      if (usbNeedsConfig) {
        memcpy(tx,frame,bytes);
        txUsed = bytes;
        txOffset = 0;
        usbPublishedRevision = commands.configRev;
        usbReady = false;
      }
      if (wifiNeedsConfig) {
        wifiTelemetry.publish(frame,bytes);
        wifiTelemetry.publishedRevision = commands.configRev;
        wifiReady = false;
      }
    }
  }
  if (!usbReady && !wifiReady) return;
  const float outputs[4]{pwm.outputUs(0),pwm.outputUs(1),pwm.outputUs(2),pwm.outputUs(3)};
  const int size = tvc::telemetry(bench,commands,outputs,adc,now,frame,sizeof(frame));
  if (size <= 0 || size >= int(sizeof(frame))) return;
  if (wifiReady) wifiTelemetry.publish(frame,size);
  if (usbReady) {
    memcpy(tx,frame,size);
    txUsed = size;
    txOffset = 0;
  }
}

void applyOutputs() {
  bench.forceWrite = false;
  if (pwm.apply(bench)) {
    outputsNeedRetry = false;
    return;
  }
  bench.halt("pwm_write");
  bench.forceWrite = false;
  outputsNeedRetry = !pwm.apply(bench);
}

void handleInput(tvc::CommandInput &input, int source, uint32_t now,
                 char *response, size_t &responseUsed, bool &sendConfig) {
  const bool nonempty = input.used > 0 || input.invalid;
  const char *error = input.execute(router,now,source);
  const bool ping = strcmp(input.text,"ping") == 0;
  if (!error && strcmp(input.text,"config") == 0) sendConfig = true;
  if (nonempty && !ping) {
    const int bytes = snprintf(response,160,"{\"type\":\"ack\",\"ok\":%s,\"error\":\"%s\"}\n",
                               error ? "false" : "true",error ? error : "");
    responseUsed = bytes > 0 && bytes < 160 ? bytes : 0;
  }
  input.reset();
  if (bench.forceWrite) applyOutputs();
}

void readCommands(uint32_t now) {
  const bool usbConnected = bool(Serial);
  if (!usbConnected) {
    if (usbWasConnected) router.disconnected(0);
    usbInput.reset();
    txUsed = txOffset = replyUsed = 0;
    configPending = false;
    usbPublishedRevision = 0;
  } else if (!replyUsed) {
    for (int i = 0; i < 96 && Serial.available(); ++i) {
      if (usbInput.feed(Serial.read())) {
        handleInput(usbInput,0,now,reply,replyUsed,configPending);
        if (replyUsed) break;
      }
    }
  }
  usbWasConnected = usbConnected;

  const bool networkConnected = wifiTelemetry.connected();
  if ((!networkConnected && wifiWasConnected) || wifiConnection != wifiTelemetry.connectionId) {
    router.disconnected(1);
    wifiConnection = wifiTelemetry.connectionId;
    wifiInput.reset();
    wifiReplyUsed = 0;
    wifiConfigPending = false;
  }
  wifiWasConnected = networkConnected;
  if (!networkConnected || wifiReplyUsed) return;
  for (int i = 0; i < 96; ++i) {
    const int ch = wifiTelemetry.read();
    if (ch < 0) break;
    if (wifiInput.feed(ch)) {
      handleInput(wifiInput,1,now,wifiReply,wifiReplyUsed,wifiConfigPending);
      if (wifiReplyUsed) break;
    }
  }
}

void flushNetwork() {
  if (!wifiTelemetry.canPublish()) return;
  if (wifiReplyUsed) {
    wifiTelemetry.publish(wifiReply,wifiReplyUsed);
    wifiReplyUsed = 0;
  } else if (wifiConfigPending) {
    static char config[2048];
    const size_t bytes = tvc::configReport(bench,config,sizeof(config),commands.bootId,commands.configRev);
    if (bytes) wifiTelemetry.publish(config,bytes);
    wifiConfigPending = false;
  }
}
void readSensors(uint32_t now) {
  for (int i = 0; i < 2; ++i) {
    const bool settled = bench.mode == tvc::Mode::Stopped || bench.mode == tvc::Mode::Fault;
    const bool missing = !found[i] || !bench.sensors[i].seen || now-bench.sensors[i].seenMs > kRetryMs;
    if (settled && missing &&
        now-probeMs[i] >= kRetryMs) {
      probeMs[i] = now;
      found[i] = hw::initImu(i);
    }
    // 活动状态只轮询有数据就绪的器件。静止时也读，以兼容未接 INT 的旧样机。
    if (!found[i] || (digitalRead(hw::kReadyPins[i]) == LOW &&
        !settled)) continue;
    tvc::RawImu raw;
    if (hw::readImu(i,raw)) bench.sample(i,raw,now);
  }
}

}  // namespace

void setup() {
  for (int pin : hw::kPins) {
    pinMode(pin,OUTPUT);
    digitalWrite(pin,LOW);
  }
  commands.bootId = esp_random();
  Serial.begin(460800);
  Serial.setTxTimeoutMs(0);
  nvsReady = preferences.begin("tvc-bench",false);
  loadSettings(bench.settings);
  Wire.begin(9,10,400000);
  Wire.setTimeOut(4);
  analogReadResolution(12);
  for (int i = 0; i < 2; ++i) {
    pinMode(hw::kReadyPins[i],INPUT);
    found[i] = hw::initImu(i);
    probeMs[i] = millis();
  }
  wifiTelemetry.begin();
  lastPollUs = lastLoopUs = micros();
}

void loop() {
  const uint32_t now = millis();
  readCommands(now);
  const uint32_t us = micros();
  if (us-lastPollUs >= kPollUs) {
    lastPollUs = us;
    readSensors(now);
  }
  const uint32_t elapsed = us-lastLoopUs;
  if (elapsed >= kControlUs) {
    lastLoopUs = us;
    if (bench.cgAdcMonitor || (bench.mode == tvc::Mode::Jog && bench.jogAxis == 3) ||
        bench.settings.mass.feedbackConfigured()) {
      adc = analogRead(hw::kCgAdc);
      bench.sampleCg(adc,now);
    } else {
      adc = -1;
    }
    bench.update(now,elapsed*0.000001f);
    if (bench.mode == tvc::Mode::Fault) router.owner = -1;
    if (outputsNeedRetry || bench.forceWrite || (bench.mode != tvc::Mode::Stopped && bench.mode != tvc::Mode::Fault)) {
      applyOutputs();
    }
  }
  if (now-lastReportMs >= kTelemetryMs) {
    lastReportMs = now;
    publish(now);
  }
  flushTx();
  flushNetwork();
  wifiTelemetry.poll(now);
  delay(1);
}
