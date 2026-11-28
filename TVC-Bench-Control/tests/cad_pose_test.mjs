import assert from "node:assert/strict";
import { readFile } from "node:fs/promises";
import { MathUtils, Quaternion, Vector3 } from "../tools/vendor/three/three.module.min.js";
import { STLLoader } from "../tools/vendor/three/STLLoader.js";
import { cadKinematics } from "../tools/cad-pose.mjs";
import { parsePoseRecording } from "../tools/cad-replay.mjs";
import { TrackingHistory, trackingSample, traceSegments } from "../tools/tracking-view.mjs";
import { horizontalCommand } from "../tools/gimbal.mjs";

const cad = new URL("../tools/cad/",import.meta.url);
const definition = JSON.parse(await readFile(new URL("assembly.json",cad),"utf8"));
const { jointAngles, carriagePosition, quaternion } = cadKinematics(definition);
const near = (a,b,tolerance = 1e-5) => assert.ok(Math.abs(a-b) <= tolerance, `${a} vs ${b}`);

function rotationChain(angles) {
  const parts = new Map();
  for (const body of definition.bodies) {
    const q = (parts.get(body.parent) || new Quaternion()).clone().multiply(quaternion(body.quaternion));
    if (body.axis) q.multiply(new Quaternion().setFromAxisAngle(
      new Vector3().fromArray(body.axis).normalize(),angles[body.name] || 0));
    parts.set(body.name,q);
  }
  return parts;
}

for (const [x,y] of [[0,0],[12,-7],[-12,7]]) {
  const state = { ready: true, angle_deg: [x,y], geometry_set: true, gimbal_enabled: true,
    gimbal_cmd_deg: [0,0], gimbal_phase_deg: 81 };
  const rotations = rotationChain(jointAngles(state));
  const ref = rotations.get("rocket_body").clone().multiply(quaternion(definition.bodyReference));
  const gravity = new Vector3(0,0,1).applyQuaternion(ref.clone().invert());
  near(MathUtils.radToDeg(Math.atan2(gravity.y,gravity.z)),x);
  near(MathUtils.radToDeg(Math.atan2(-gravity.x,gravity.z)),y);
  const thrustInBody = new Vector3().fromArray(definition.thrustDirection)
    .applyQuaternion(rotations.get("thrust_unit")).applyQuaternion(ref.clone().invert());
  near(thrustInBody.z,1);
}

for (const [azimuth,elevation,phase] of [[27,19,-12],[-27,-19,12],[45,-15,-75]]) {
  const state = { ready: false, geometry_set: true, gimbal_enabled: true,
    gimbal_cmd_deg: [azimuth,elevation], gimbal_phase_deg: phase };
  const rotations = rotationChain(jointAngles(state));
  const ref = rotations.get("rocket_body").clone().multiply(quaternion(definition.bodyReference));
  const thrustInBody = new Vector3().fromArray(definition.thrustDirection)
    .applyQuaternion(rotations.get("thrust_unit")).applyQuaternion(ref.invert());
  const [x,y] = horizontalCommand(azimuth,elevation,phase);
  near(thrustInBody.x,x);
  near(thrustInBody.y,y);
  near(thrustInBody.z,Math.cos(MathUtils.degToRad(elevation)));
}

const rail = definition.bodies.find(({ name }) => name === "balance_carriage");
const pivot = new Vector3().fromArray(rail.position);
const railModel = new Vector3().fromArray(rail.axis).normalize();
const railBody = railModel.clone().applyQuaternion(quaternion(definition.bodyReference).invert());
const travel = { cg_valid: true, cg_axis_body: railBody.toArray(), cg_mm: 18 };
near(carriagePosition(travel).sub(pivot).dot(railModel),0.018);
near(carriagePosition({ ...travel, cg_axis_body: railBody.negate().toArray() }).sub(pivot).dot(railModel),-0.018);
near(carriagePosition({ ...travel, cg_axis_body: [0,0,1] }).distanceTo(pivot),0);
near(carriagePosition({ ...travel, cg_valid: false }).distanceTo(pivot),0);

const newer = { type: "state", fw: "tvc-bench-control-0.1.1", ms: 300, mode: "preview",
  ready: true, angle_deg: [5,-4], gimbal_enabled: true, gimbal_cmd_deg: [-18,3],
  gimbal_phase_deg: 29, geometry_set: true, cg_valid: false, com_mm: [0,0,0] };
assert.deepEqual(parsePoseRecording(JSON.stringify(newer)),[newer]);
assert.throws(() => parsePoseRecording(JSON.stringify({ ...newer, angle_deg: [2] })),/缺少/);
const history = new TrackingHistory();
const target = { ...newer, goal_deg: [6,-3], active_goal_deg: [3,-1] };
for (const frame of [target, { ...target, ms: 400, ready: false }, { ...target, ms: 500 },
                     { ...target, ms: 900, mode: "manual" }]) history.push(frame);
assert.deepEqual(traceSegments(history.samples,"estimate",0),[[[300,5]],[[500,5]],[[900,5]]]);
assert.deepEqual(traceSegments(history.samples,"goal",1),[[[300,-3],[400,-3],[500,-3]],[[900,-3]]]);
assert.deepEqual(traceSegments(history.samples,"reference",0),[[[300,3],[400,3],[500,3]]]);
history.push({ ...target, ms: 1 });
assert.deepEqual(history.samples.map(({ ms }) => ms),[1]);
history.push({ ...target, ms: 32000 });
assert.deepEqual(history.samples.map(({ ms }) => ms),[32000]);
assert.equal(trackingSample({ ...target, mode: "manual" }).reference,null);

if (process.argv[2]) {
  const old = parsePoseRecording(await readFile(process.argv[2],"utf8"));
  assert.ok(old.length > 100 && old[0].legacy && old[0].ready);
  const example = old.find((frame) => frame.gimbal_enabled && Math.abs(frame.gimbal_cmd_deg[1]) > 1);
  assert.ok(example);
  assert.equal(example.cg_valid,false);
  assert.equal(trackingSample(example).goal,null);
  assert.ok(trackingSample(example).estimate);
  assert.ok(Object.values(jointAngles(example)).every(Number.isFinite));
  console.log("PASS: replayed " + old.length + " hardware recording frames.");
}

const loader = new STLLoader();
for (const body of definition.bodies) {
  const data = await readFile(new URL(body.name+".stl",cad));
  const mesh = loader.parse(data.buffer.slice(data.byteOffset,data.byteOffset+data.byteLength));
  assert.ok(mesh.getAttribute("position").count > 0,body.name);
}
console.log("PASS: six CAD meshes, upright reference, bearing angles and signed thrust direction.");
