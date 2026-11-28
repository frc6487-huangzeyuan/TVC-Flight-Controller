import { showMapping } from "./servo-mapping.mjs";
import { BenchSerial } from "./serial.mjs";
import { WifiPort } from "./wifi-port.mjs";
import { showGimbal } from "./gimbal.mjs";
import { compareAngles, compareAttitude } from "./observations.mjs";

import { TrackingHistory, drawTracking } from "./tracking-view.mjs";

import { TelemetryRecording, configKey, matchingConfig } from "./recording.mjs";

const link = new BenchSerial();
const $ = (id) => document.getElementById(id);
const shapes = {
  "run-forms": [
    ["position","手动云台","方位°　俯仰°","0 0"],
    ["goal","更新姿态目标","X°　Y°","0 0"],
    ["preview","只驱动云台预览","参考推力 N　可选有符号力臂 m",""],
    ["arm","解锁电调","本次上限 µs　可选基准推力 N",""],
    ["throttle","发送手动油门","实际指令 µs",""],
    ["cg","设置滑块位置","位移 mm",""],
  ],
  "imu-forms": [
    ["imu","切换控制源","0=IMU1　1=IMU2","1"],
    ["mount_begin","开始安装标定","0=IMU1　1=IMU2","1"],
    ["gyro_begin","静止陀螺零偏","0=IMU1　1=IMU2","1"],
    ["zero_begin","微调竖直零位","0=IMU1　1=IMU2","1"],
  ],
  "travel-forms": [
    ["jog_begin","启用单轴点动","通道　下界µs　上界µs　起点µs",""],
    ["jog","调整脉宽","目标 µs",""],
    ["adc_read","读取滑块标定信号","0=关闭　1=读取","1"],
    ["cg_point","记录滑块当前点","点位 0=负端　1=中位　2=正端　实测位移 mm",""],
    ["cg_save","保存滑块标定","滑块限速 mm/s",""],
    ["travel_point","记录当前点","点位 0=负端　1=中位　2=正端　实测角度°",""],
    ["map","填写实测角度与行程","轴　负角°　正角°　负端/中位/正端 µs",""],
    ["geometry","设定机械方向","相位°　方位/俯仰限速 °/s",""],
  ],
  "param-forms": [
    ["pid","角度/角速率 PID","环　轴　Kp　Ki　Kd　输出限幅　积分限幅　滤波秒",""],
    ["limits","姿态与执行器限制","倾角上限°　目标上限°　目标限速°/s　电调限速µs/s",""],
    ["trim","两轴静态配平","X N·m　Y N·m",""],
    ["motor","电调与推力标定","停止µs　起转µs　中点µs/N　上点µs/N　允许上限µs　基准N　时常s　有符号力臂m",""],
    ["mass","质量与几何","固定/移动 kg　固定重心 XYZ mm　滑块零位 XYZ mm　滑动方向 XYZ",""],
    ["cg_map","滑块行程","负/正位移mm　负端/中位/正端 µs　速度mm/s",""],
    ["cg_adc","滑块位移反馈","负端/中心/正端 ADC 原始值",""],
    ["gravity","重力矩前馈","0=关　1=开","0"],
  ],
};
const mountSteps = ["竖直静止","+X 轴右手转动","−X 轴右手转动","+Y 轴右手转动","−Y 轴右手转动","回到竖直静止"];
let latest = null;
let cad = null;
let cadLoading = false;
let replay = null;
let frozen = null;
let frozenConfig = null;
let frozenAttitude = null;
let frozenAttitudeConfig = null;
const observations = new TelemetryRecording();
let observationCount = 0;
let frames = null;
let latestConfig = null;
let ready = false;
let busy = false;
let telemetryDeadline = 0;
const liveTracking = new TrackingHistory();
const replayTracking = new TrackingHistory();

function renderTracking() {
  if (!$("tracking-panel").open) return;
  const samples = (replay ? replayTracking : liveTracking).samples;
  const oldRecording = replay?.[0]?.legacy;
  $("tracking-source").textContent = oldRecording ? "旧版录制 · IMU 估计"
    : replay ? "离线录制 · 当前帧前 30 秒" : "实时 · 最近 30 秒";
  drawTracking($("tracking-x"),samples,0);
  drawTracking($("tracking-y"),samples,1);
}

const diagnosticText = {
  requires_manual: "此操作需要手动模式",
  geometry_unset: "请先配置机械方位相位和云台限速",
  cg_output_active: "滑块输出仍启用",
  motor_calibration_required: "缺少有效的电调和推力曲线标定",
  arm_limit_outside_calibration: "本次电调上限超出配置的范围",
  idle_above_thrust_limit: "基准推力超出本次允许范围",
  imu_not_ready: "主控 IMU 尚无新鲜有效的姿态",
  imu_timeout: "主控 IMU 姿态已失效",
  tilt_limit: "机体当前倾角已达保护上限",
  goal_outside_limit: "X/Y 合成目标超过配置上限",
  cg_feedback_lost: "缺少新鲜有效的滑块位移反馈",
  esc_not_armed: "电调尚未完成解锁",
  esc_not_at_neutral: "电调指令尚未回到停止脉宽",
  elevation_not_at_neutral: "俯仰指令尚未回到已标定中位",
  invalid_preview_model: "预览的参考推力或力臂超出范围",
  lease_timeout: "控制端续租超时",
  loop_timeout: "控制周期超时",
  pwm_write: "PWM 输出写入失败",
  controller_busy: "另一端正在控制，请先在那里停止或断开",
  controller_disconnected: "控制端已断开",
};
function notice(message) { $("notice").textContent = message; }
function numbers(values, unit) { return values?.map((x) => x.toFixed(2)).join(" / ") + " " + unit; }

async function command(value) {
  if (busy || !ready) return;
  busy = true;
  try {
    if (["manual", "jog_begin", "arm", "preview", "auto"].includes(value.split(" ")[0])) {
      link.setLease(true);
    }
    await link.send(value);
    if (value === "stop") link.setLease(false);
    notice("已确认 " + value);
    return true;
  } catch (error) {
    notice(diagnosticText[error.message] ?? error.message);
    if (error.message === "controller_busy" || !latest || ["stopped","fault"].includes(latest.mode)) link.setLease(false);
    return false;
  } finally {
    busy = false;
  }
}

function button(label, value) {
  const control = document.createElement("button");
  control.dataset.cmd = value;
  control.textContent = label;
  control.disabled = true;
  control.type = "button";
  return control;
}

for (const [id, fields] of Object.entries(shapes)) {
  for (const [verb, title, description, preset] of fields) {
    const form = document.createElement("form");
    const label = document.createElement("label");
    label.append(description);
    const input = document.createElement("input");
    input.value = preset;
    input.required = true;
    input.autocomplete = "off";
    input.maxLength = 195;
    label.append(input);
    const submit = document.createElement("button");
    submit.dataset.device = "";
    submit.disabled = true;
    submit.textContent = title;
    form.append(label, submit);
    form.onsubmit = (event) => {
      event.preventDefault();
      void command(verb + " " + input.value.trim().replace(/\s+/g, " "));
    };
    $(id).append(form);
  }
}
$("run-forms").append(button("开启滑块自动平衡","balance")," ",button("关闭滑块输出","cg_off")," ",button("仅停止电机","motor_stop"));
$("travel-forms").append(button("停止点动并保持","jog_hold")," ",button("保存三点行程","travel_save")," ",button("取消三点行程","travel_cancel")," ",button("取消滑块标定","cg_cancel"));
for (const control of document.querySelectorAll("[data-cmd]")) {
  control.onclick = () => void command(control.dataset.cmd);
}

function announceLink() {
  if (window.parent !== window) {
    window.parent.postMessage({type:"tvc-bench-link",connected:Boolean(link.port)},location.origin);
  }
}
window.addEventListener("message",(event) => {
  if (event.origin === location.origin && event.source === window.parent && event.data?.type === "tvc-bench-stop") {
    void link.disconnect();
  }
});
window.addEventListener("pagehide",() => { link.setLease(false); void link.disconnect(); });

function wireReady(value) {
  ready = value;
  for (const control of document.querySelectorAll("[data-device], [data-cmd]")) {
    control.disabled = !value;
  }
  $("capture").disabled = true;
  $("connect").disabled = Boolean(link.port);
  $("wifi-observe").disabled = Boolean(link.port);
  $("disconnect").disabled = !link.port;
  $("stop").disabled = !link.port;
  announceLink();
}

link.addEventListener("state", ({ detail: s }) => {
  if (s.fw !== "tvc-bench-control-0.1.9") return;
  clearTimeout(telemetryDeadline);
  telemetryDeadline = setTimeout(() => {
    notice("飞控遥测超时，连接已停止续租");
    void link.disconnect();
  }, 800);
  if (!ready) {
    wireReady(true);
    $("link-state").textContent = s.fw + (link.port?.kind === "wifi" ? " · Wi-Fi" : " · USB");
  }
  if (!busy && ["stopped","fault"].includes(s.mode) && latest?.mode !== s.mode) link.setLease(false);
  renderState(s);
});

function renderMapping() {
  const config = matchingConfig(latest,latestConfig);
  const text = showMapping($("servo-maps"),latest,config);
  $("pwm-angles").textContent = text ? text+" °（按标定换算）" : "—";
  $("mapping-state").textContent = config
    ? "当前启动 "+config.boot+" · 配置 "+config.config_rev+" · "+(latest?.dirty ? "含未保存参数" : "已保存参数")
    : "等待与当前遥测匹配的板载参数";
}

function renderState(s) {
  latest = s;
  renderMapping();
  liveTracking.push(s);
  if (!replay) renderTracking();
  if (!replay && $("cad-panel").open) cad?.update(s);
  if (frames) {
    frames.add(s);
    if (frames.lines.length >= 36000) downloadRecording();
  }
  $("mode").textContent = s.mode + " / " + (diagnosticText[s.fault] ?? s.fault);
  $("imu").textContent = "IMU" + (s.imu + 1) + (s.ready ? " 可用" : " 未就绪");
  $("imu-comparison").textContent = s.imu_pose_valid.map((ok,axis) =>
    "IMU" + (axis+1) + " " + (ok ? numbers(s.imu_pose_deg[axis],"°") : "—")).join(" ｜ ");
  $("freeze-angle").disabled = !s.gimbal_enabled;
  $("freeze-attitude").disabled = !s.ready;
  $("attitude").textContent = s.ready ? numbers(s.angle_deg,"°") : "—";
  $("body-rate").textContent = s.ready ? numbers(s.body_rate_goal_dps,"°/s") +
    " ｜ " + numbers(s.body_rate_dps.slice(0,2),"°/s") : "—";
  $("target").textContent = numbers(s.goal_deg,"°") + " ｜ " + numbers(s.rate_goal_dps,"°/s");
  $("gimbal").textContent = s.gimbal_enabled ? numbers(s.gimbal_cmd_deg,"°") : "—";
  showGimbal($("gimbal-view"),s);
  $("pwm").textContent = numbers(s.pwm_written_us,"µs");
  $("torque").textContent = numbers(s.torque_requested_nm,"N·m") + " ｜ " + numbers(s.torque_model_nm,"N·m");
  const diagnostics = [];
  if (s.thrust_capped) diagnostics.push(s.mode === "preview" ? "预览参考推力不足" : "请求超过本次推力上限");
  if (s.torque_shortfall) diagnostics.push("当前模型力矩与请求有明显偏差");
  $("allocation").textContent = diagnostics.join(" ｜ ") || "—";
  $("mass").textContent = s.cg_valid ? (s.cg_source === "measured" ? "反馈测量" : "指令估算") + " ｜ " + s.cg_mm.toFixed(2) + " mm ｜ " + numbers(s.com_mm,"mm") : "—";
  $("raw").textContent = JSON.stringify(s,null,2);
  const [cgCollecting,cgPoints] = s.cg_capture;
  const adc = s.cg_adc >= 0 ? " ｜ ADC " + s.cg_adc : "";
  $("cg-capture").textContent = cgCollecting
    ? "滑块已采集 " + cgPoints + "/3" + adc + (cgPoints === 3 ? "，停止输出后保存" : "")
    : "滑块标定未开始" + adc;
  const [travelAxis, travelPoints] = s.travel;
  $("travel-state").textContent = travelAxis < 0 ? "行程标定未开始"
    : (travelAxis === 0 ? "方位" : "俯仰") + " · 已采集 " + travelPoints + "/3" +
      (travelPoints === 3 ? "，停止输出后保存" : "");
  const [source, stage, progress, stationaryMode] = s.mount;
  $("capture").disabled = !ready || source < 0 || stage >= mountSteps.length || progress > 0 || stationaryMode > 0;
  $("mount").textContent = source < 0 ? "标定未开始" : (stationaryMode ? stage === 1 : stage >= mountSteps.length)
    ? "已采齐，等待保存"
    : "IMU" + (source+1) + " · " + (stationaryMode === 1 ? "保持静止，采集陀螺零偏" : stationaryMode === 2 ? "保持竖直，采集重力零位" : mountSteps[stage]) + (progress ? " · 采样 " + progress + "/80" : "");
}

function receiveConfig(config) {
  if (!configKey(config)) return;
  latestConfig = config;
  renderMapping();
  $("settings").textContent = JSON.stringify(config,null,2);
  frames?.addConfig(config);
}
link.addEventListener("config", ({ detail }) => receiveConfig(detail));
link.addEventListener("lost", () => notice("飞控连接已中断"));
link.addEventListener("disconnected", clearState);

function clearState() {
  clearTimeout(telemetryDeadline);
  wireReady(false);
  latest = null;
  latestConfig = null;
  renderMapping();
  liveTracking.clear();
  if (!replay) renderTracking();
  $("freeze-angle").disabled = true;
  $("freeze-attitude").disabled = true;
  for (const id of ["mode","imu","imu-comparison","attitude","target","body-rate","gimbal","pwm","torque","allocation","mass","raw","settings"]) {
    $(id).textContent = "—";
  }
  $("mount").textContent = "标定未开始";
  $("travel-state").textContent = "行程标定未开始";
  $("cg-capture").textContent = "滑块标定未开始";
  showGimbal($("gimbal-view"),null);
  if (!replay && $("cad-panel").open) cad?.update(null);
  $("link-state").textContent = "飞控未连接";
  if (frames) downloadRecording();
}

$("wifi-observe").onclick = async () => {
  $("connect").disabled = $("wifi-observe").disabled = true;
  const port = new WifiPort();
  try {
    await link.connect(port);
    announceLink();
    $("disconnect").disabled = $("stop").disabled = false;
    $("link-state").textContent = "已连接 Wi-Fi，等待飞控身份帧";
  } catch (error) {
    await port.close();
    notice(error.message);
    $("connect").disabled = $("wifi-observe").disabled = false;
  }
};

showGimbal($("gimbal-view"),null);
new ResizeObserver(renderTracking).observe($("tracking-panel"));
$("tracking-panel").ontoggle = renderTracking;

$("connect").onclick = async () => {
  $("connect").disabled = $("wifi-observe").disabled = true;
  try {
    if (!navigator.serial) throw new Error("请用支持 Web Serial 的桌面 Chromium 浏览器打开本地页面");
    await link.connect(await navigator.serial.requestPort());
    announceLink();
    $("disconnect").disabled = $("stop").disabled = false;
    $("link-state").textContent = "已打开串口，等待飞控身份帧";
  } catch (error) {
    notice(error.message);
    $("connect").disabled = $("wifi-observe").disabled = false;
  }
};
$("disconnect").onclick = () => void link.disconnect();
$("stop").onclick = async () => {
  link.setLease(false);
  if (busy || !ready) {
    await link.disconnect(ready);
    return;
  }
  await command("stop");
};
$("config").onclick = () => void command("config");
$("restore").onclick = async () => {
  if (await command("restore")) await command("config");
};
$("capture").onclick = () => {
  if (latest) void command("mount_next " + latest.mount[1]);
};
$("custom").onsubmit = (event) => {
  event.preventDefault();
  void command($("command").value.trim().replace(/\s+/g, " "));
};

$("cad-panel").ontoggle = async () => {
  if (!$("cad-panel").open || cadLoading) return;
  if (cad) {
    cad.update(replay ? replay[Number($("cad-frame").value)] : latest);
    return;
  }
  cadLoading = true;
  $("cad-status").textContent = "正在读取本地 CAD…";
  try {
    const { createCadView } = await import("./cad-view.mjs");
    cad = await createCadView($("cad-view"));
    cad.update(replay ? replay[Number($("cad-frame").value)] : latest);
    $("cad-status").textContent = "机体使用 IMU 姿态，云台与箭头使用指令角。绿色点为遥测中的重心估计。滑架仅在位移可用、标定轴与 CAD 导轨一致时移动。";
  } catch {
    $("cad-status").textContent = "三维视图未加载。请检查 CAD 文件及浏览器 WebGL，俯视图仍可使用。";
  } finally {
    cadLoading = false;
  }
};

$("cad-file").onchange = async (event) => {
  const file = event.target.files?.[0];
  if (!file) return;
  try {
    const { parsePoseRecording } = await import("./cad-replay.mjs");
    replay = parsePoseRecording(await file.text());
    $("cad-frame").max = String(replay.length-1);
    $("cad-frame").value = "0";
    $("cad-frame").disabled = false;
    $("cad-live").disabled = false;
    renderReplay();
  } catch (error) {
    $("cad-replay-status").textContent = error.message;
  } finally {
    event.target.value = "";
  }
};
function renderReplay() {
  if (!replay) return;
  const index = Number($("cad-frame").value);
  const frame = replay[index];
  replayTracking.clear();
  for (let i = Math.max(0,index-600); i <= index; i++) replayTracking.push(replay[i]);
  renderTracking();
  cad?.update(frame);
  const source = frame.legacy ? "旧版逻辑角，未按实物标定" : "离线录制";
  $("cad-replay-status").textContent = source + " · 帧 " + (index+1) + "/" + replay.length +
    " · 设备时间 " + frame.ms + " ms · 模式 " + frame.mode;
}
$("cad-frame").oninput = renderReplay;
$("cad-live").onclick = () => {
  replay = null;
  replayTracking.clear();
  renderTracking();
  $("cad-frame").disabled = $("cad-live").disabled = true;
  $("cad-replay-status").textContent = "";
  cad?.update(latest);
};

$("freeze-angle").onclick = () => {
  if (!latest?.gimbal_enabled) return;
  frozen = latest;
  frozenConfig = matchingConfig(frozen,latestConfig);
  $("frozen-angle").textContent = "设备时间 " + frozen.ms + " ms ｜ " +
    numbers(frozen.gimbal_cmd_deg,"°") + " ｜ " + numbers(frozen.pwm_written_us.slice(0,2),"µs");
  $("save-observation").disabled = false;
};
$("observe").onsubmit = (event) => {
  event.preventDefault();
  if (!frozen) return;
  try {
    const observation = compareAngles(frozen,[$("measured-az").valueAsNumber,$("measured-el").valueAsNumber],frozenConfig);
    appendObservation(observation,frozenConfig);
    $("observation-result").textContent = "已记录 " + observationCount +
      " 组。实测减指令 " + numbers(observation.error_deg,"°") +
      (observation.error_to_pwm_deg ? " ｜ 实测减 PWM 标定角 " + numbers(observation.error_to_pwm_deg,"°") : "");
    $("save-observation").disabled = true;
    $("frozen-angle").textContent = "—";
    frozen = frozenConfig = null;
  } catch (error) {
    $("observation-result").textContent = error.message;
  }
};
function appendObservation(observation, config) {
  observations.addConfig(config);
  observations.add(observation);
  observationCount++;
  frames?.addConfig(config);
  frames?.add(observation);
  $("export-observations").disabled = false;
}

$("freeze-attitude").onclick = () => {
  if (!latest?.ready) return;
  frozenAttitude = latest;
  frozenAttitudeConfig = matchingConfig(frozenAttitude,latestConfig);
  $("frozen-attitude").textContent = "设备时间 " + latest.ms + " ms ｜ IMU " +
    numbers(latest.angle_deg,"°") + " ｜ 目标 " + numbers(latest.goal_deg,"°");
  $("save-attitude").disabled = false;
};
$("observe-attitude").onsubmit = (event) => {
  event.preventDefault();
  if (!frozenAttitude) return;
  try {
    const observation = compareAttitude(frozenAttitude,[$("measured-x").valueAsNumber,$("measured-y").valueAsNumber]);
    appendObservation(observation,frozenAttitudeConfig);
    $("attitude-result").textContent = "实测减目标 " + numbers(observation.error_to_goal_deg,"°") +
      " ｜ 实测减 IMU " + numbers(observation.error_to_estimate_deg,"°");
    $("save-attitude").disabled = true;
    $("frozen-attitude").textContent = "—";
    frozenAttitude = frozenAttitudeConfig = null;
  } catch (error) {
    $("attitude-result").textContent = error.message;
  }
};
$("export-observations").onclick = () => downloadLines(observations.lines,"tvc-angles");

function downloadLines(data, name) {
  if (!data?.length) return;
  const url = URL.createObjectURL(new Blob([data.join("\n") + "\n"], { type: "application/x-ndjson" }));
  const target = document.createElement("a");
  target.href = url;
  target.download = name + "-" + new Date().toISOString().replaceAll(":","-") + ".ndjson";
  target.click();
  setTimeout(() => URL.revokeObjectURL(url),1000);
}

function downloadRecording() {
  const data = frames?.lines;
  frames = null;
  $("record").textContent = "开始录制";
  downloadLines(data,"tvc");
}

$("record").onclick = () => {
  if (frames) downloadRecording();
  else {
    frames = new TelemetryRecording();
    const config = matchingConfig(latest,latestConfig);
    if (config) frames.addConfig(config);
    else if (ready && !busy) void command("config");
    $("record").textContent = "下载录制";
  }
};
