import { pwmAngles } from "./servo-mapping.mjs";

export function compareAngles(snapshot, actual, config = null) {
  if (!snapshot?.gimbal_enabled || actual.length !== 2 ||
      !actual.every(Number.isFinite) || Math.abs(actual[0]) > 180 ||
      Math.abs(actual[1]) > 60) {
    throw new Error("请填写有效的方位与俯仰实测角度");
  }
  const command = snapshot.gimbal_cmd_deg.slice();
  const fromPwm = pwmAngles(snapshot,config);
  return {
    type: "gimbal_observation",
    fw: snapshot.fw,
    boot: snapshot.boot,
    config_rev: snapshot.config_rev,
    ms: snapshot.ms,
    mode: snapshot.mode,
    phase_deg: snapshot.gimbal_phase_deg,
    command_deg: command,
    measured_deg: actual.slice(),
    error_deg: actual.map((angle, axis) => angle-command[axis]),
    pwm_written_us: snapshot.pwm_written_us.slice(0,2),
    pwm_equivalent_deg: fromPwm,
    error_to_pwm_deg: fromPwm ? actual.map((angle,axis) => angle-fromPwm[axis]) : null,
  };
}

export function compareAttitude(snapshot, actual) {
  if (!snapshot?.ready || actual.length !== 2 ||
      !actual.every((angle) => Number.isFinite(angle) && Math.abs(angle) <= 90)) {
    throw new Error("请填写有效的 X/Y 实测倾角");
  }
  const estimate = snapshot.angle_deg.slice();
  const goal = snapshot.goal_deg.slice();
  return {
    type: "attitude_observation",
    fw: snapshot.fw,
    boot: snapshot.boot,
    config_rev: snapshot.config_rev,
    ms: snapshot.ms,
    mode: snapshot.mode,
    imu: snapshot.imu,
    goal_deg: goal,
    estimated_deg: estimate,
    measured_deg: actual.slice(),
    error_to_goal_deg: actual.map((angle, axis) => angle-goal[axis]),
    error_to_estimate_deg: actual.map((angle, axis) => angle-estimate[axis]),
  };
}