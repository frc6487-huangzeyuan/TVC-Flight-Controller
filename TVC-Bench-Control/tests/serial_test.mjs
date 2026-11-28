import { measuredMap, angleAtPulse, pwmAngles } from "../tools/servo-mapping.mjs";
import assert from "node:assert/strict";
import { once } from "node:events";
import { BenchSerial, frame } from "../tools/serial.mjs";
import { horizontalCommand } from "../tools/gimbal.mjs";
import { compareAngles, compareAttitude } from "../tools/observations.mjs";

import { TelemetryRecording, configKey, matchingConfig } from "../tools/recording.mjs";

const recording = new TelemetryRecording();
const configuration = { type: "config", boot: 66, config_rev: 2, imu: 1 };
recording.addConfig(configuration);
recording.addConfig(configuration);
recording.add({type: "state", boot: 66, config_rev: 2});
recording.addConfig({ ...configuration, config_rev: 3 });
assert.deepEqual(recording.lines.map((line) => configKey(JSON.parse(line))),["66:2","66:2","66:3"]);
assert.equal(configKey({ config_rev: 3 }),null);
assert.equal(matchingConfig({ boot: 67, config_rev: 2 }, configuration),null);
assert.equal(matchingConfig({ boot: 66, config_rev: 2 }, configuration),configuration);

const reversedMap = measuredMap([-35,0,40,2100,1791,1450],0);
const forwardMap = measuredMap([-20,0,30,1591,1776,1961],1);
assert.equal(angleAtPulse(reversedMap,1791),0);
assert.equal(angleAtPulse(reversedMap,1945.5),-17.5);
assert.equal(angleAtPulse(reversedMap,1620.5),20);
assert.equal(angleAtPulse(forwardMap,1683.5),-10);
assert.equal(angleAtPulse(forwardMap,1868.5),15);
assert.equal(measuredMap([-35,0,40,2100,1791,1950],0),null);
const mappedState = { boot: 77, config_rev: 4, gimbal_enabled: true,
  gimbal_cmd_deg: [-17.5,15], pwm_written_us: [1945.5,1868.5] };
const mappedConfig = { boot: 77, config_rev: 4, maps: [[-35,0,40,2100,1791,1450],[-20,0,30,1591,1776,1961]] };
assert.deepEqual(pwmAngles(mappedState,mappedConfig),[-17.5,15]);
assert.equal(pwmAngles(mappedState,{...mappedConfig,boot:78}),null);
assert.equal(pwmAngles(mappedState,null),null);
const fromPhysical = compareAngles(mappedState,[-12,14],mappedConfig);
assert.deepEqual(fromPhysical.error_to_pwm_deg,[5.5,-1]);

const near = (a,b) => Math.abs(a-b) < 1e-10;
assert(near(horizontalCommand(0,30,90)[1],0.5));
assert(near(horizontalCommand(0,-30,90)[1],-0.5));
const snapshot = { boot: 66, config_rev: 2, ms: 310, mode: "manual", gimbal_enabled: true, gimbal_phase_deg: 8,
  gimbal_cmd_deg: [-36,5], pwm_written_us: [1933,1776,1500,0] };
const observation = compareAngles(snapshot,[-13,5]);
assert.equal(configKey(observation),"66:2");
assert.deepEqual(observation.error_deg,[23,0]);
assert.deepEqual(observation.pwm_written_us,[1933,1776]);
assert.throws(() => compareAngles(snapshot,[NaN,5]),/角度/);
const pose = { fw: "tvc-bench-control-0.1.6", boot: 67, config_rev: 2, ms: 700, mode: "auto", ready: true, imu: 1,
  goal_deg: [5,-2], angle_deg: [4.5,-1.5] };
const external = compareAttitude(pose,[4,-2]);
assert.equal(configKey(external),"67:2");
assert.deepEqual(external.error_to_estimate_deg,[-0.5,-0.5]);
assert.deepEqual(external.error_to_goal_deg,[-1,0]);
assert.throws(() => compareAttitude({ ...pose, ready: false },[4,-2]),/倾角/);
const encoder = new TextEncoder();
const decoder = new TextDecoder();
assert.equal(decoder.decode(frame("status")), "status*7b00651c\n");
assert.throws(() => frame("goal 2\narm 1600"), /格式/);

function port() {
  const writes = [];
  let controller;
  const mock = {
    writes,
    readable: new ReadableStream({ start(value) { controller = value; } }),
    writable: new WritableStream({ write(data) { writes.push(decoder.decode(data)); } }),
    async open(options) { assert.equal(options.baudRate,460800); },
    async close() { mock.closed = true; },
    enqueue(value) { controller.enqueue(encoder.encode(value)); },
    lose() { controller.close(); },
  };
  return mock;
}

const link = new BenchSerial();
const wire = port();
await link.connect(wire);
const received = once(link,"state");
wire.enqueue("{\"type\":\"sta");
wire.enqueue("te\",\"mode\":\"stopped\"}\n");
assert.equal((await received)[0].detail.mode,"stopped");
const request = link.send("config");
await assert.rejects(link.send("status"),/尚未返回/);
wire.enqueue("{\"type\":\"ack\",\"ok\":true}\n{\"type\":\"config\",\"imu\":1}\n");
const config = once(link,"config");
await request;
assert.equal((await config)[0].detail.imu,1);
const rejected = link.send("auto");
wire.enqueue("{\"type\":\"ack\",\"ok\":false,\"error\":\"elevation_not_at_neutral\"}\n");
await assert.rejects(rejected,/elevation_not_at_neutral/);
await link.disconnect();
assert(wire.closed);
assert(wire.writes.at(-1).startsWith("stop*"));

const interrupted = port();
await link.connect(interrupted);
link.setLease(true);
const disconnect = once(link,"disconnected");
interrupted.lose();
await disconnect;
assert.equal(link.port,null);
assert.equal(link.heartbeat,0);
console.log("PASS: CRC, fragmented serial input, parameter response, stop, disconnect.");
