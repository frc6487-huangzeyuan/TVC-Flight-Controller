export function parsePoseRecording(text) {
  const frames = [];
  for (const [index,line] of text.split(/\r?\n/).entries()) {
    if (!line.trim()) continue;
    let frame;
    try {
      frame = JSON.parse(line);
    } catch {
      throw new Error("录制第 " + (index+1) + " 行不是有效 JSON");
    }
    if (/^tvc-gimbal-2\.5\./.test(frame?.packet?.firmware ?? "")) {
      const older = legacyPose(frame.packet);
      if (older) frames.push(older);
      continue;
    }
    if (frame?.type !== "state" || !/^tvc-bench-control-/.test(frame.fw ?? "")) continue;
    if (!Number.isFinite(frame.ms) || !numericPair(frame.angle_deg) ||
        !numericPair(frame.gimbal_cmd_deg) || !Number.isFinite(frame.gimbal_phase_deg) ||
        !Array.isArray(frame.com_mm) || frame.com_mm.length !== 3 || !frame.com_mm.every(Number.isFinite)) {
      throw new Error("录制第 " + (index+1) + " 行缺少三维视图所需的遥测");
    }
    frames.push(frame);
  }
  if (!frames.length) throw new Error("文件中没有可读取的飞控姿态遥测");
  return frames;
}

function numericPair(value) {
  return Array.isArray(value) && value.length === 2 && value.every(Number.isFinite);
}

function legacyPose(packet) {
  if (!Number.isFinite(packet.t_us) || !packet.outputs || !packet.control) return null;
  const rotation = packet.world?.r_bw;
  const gravity = Array.isArray(rotation) ? rotation.slice(6) : [];
  const ready = !!packet.world?.valid && gravity.length === 3 && gravity.every(Number.isFinite) &&
    Math.hypot(...gravity) > 0.5;
  const reported = packet.outputs.servo_deg;
  const gimbalEnabled = !!packet.outputs.servo_enabled && numericPair(reported);
  const center = Number.isFinite(packet.control.azimuth_zero_deg) ? packet.control.azimuth_zero_deg : 180;
  const toDegrees = 180/Math.PI;
  return {
    ms: packet.t_us/1000, mode: packet.state || "unknown", ready,
    legacy: true, cg_valid: false, com_mm: [0,0,0],
    angle_deg: ready ? [Math.atan2(gravity[1],gravity[2])*toDegrees,
      Math.atan2(-gravity[0],gravity[2])*toDegrees] : [0,0],
    gimbal_enabled: gimbalEnabled,
    geometry_set: true, gimbal_phase_deg: 180,
    gimbal_cmd_deg: gimbalEnabled ? [reported[0]-center,reported[1]-135] : [0,0],
  };
}