import { Quaternion, Vector3, MathUtils } from "./vendor/three/three.module.min.js";

function quaternion([w,x,y,z]) {
  return new Quaternion(x,y,z,w).normalize();
}

export function benchBearingAngles([x,y]) {
  // 角度分别由 atan2(+upY,upZ)、atan2(-upX,upZ) 导出。
  const up = new Vector3(-Math.tan(MathUtils.degToRad(y)),Math.tan(MathUtils.degToRad(x)),1).normalize();
  return [Math.atan2(-up.x,Math.hypot(up.y,up.z)),Math.atan2(-up.y,up.z)];
}

export function cadKinematics(definition) {
  const byName = new Map(definition.bodies.map((body) => [body.name,body]));
  const elevation = byName.get("thrust_unit");
  const azimuth = byName.get("azimuth_stage");
  const slide = byName.get("balance_carriage");
  const bodyToModel = quaternion(definition.bodyReference);
  const modelToBody = bodyToModel.clone().invert();
  const elevationToModel = quaternion(azimuth.quaternion).multiply(quaternion(elevation.quaternion));
  const neutralDirection = new Vector3().fromArray(definition.thrustDirection).normalize();
  const neutralSlope = new Vector3().fromArray(elevation.axis).cross(neutralDirection)
    .applyQuaternion(elevationToModel).applyQuaternion(modelToBody);
  const cadPhase = Math.atan2(neutralSlope.y,neutralSlope.x);

  function jointAngles(state) {
    const [outer,inner] = state?.ready ? benchBearingAngles(state.angle_deg) : [0,0];
    const [azimuth,elevation] = state?.gimbal_enabled ? state.gimbal_cmd_deg : [0,0];
    const phase = state?.geometry_set ? MathUtils.degToRad(state.gimbal_phase_deg)-cadPhase : 0;
    return {
      outer_frame: outer,
      rocket_body: inner,
      azimuth_stage: phase+MathUtils.degToRad(azimuth),
      thrust_unit: MathUtils.degToRad(elevation),
    };
  }

  function carriagePosition(state) {
    const origin = new Vector3().fromArray(slide.position);
    const axis = state?.cg_axis_body;
    if (!state?.cg_valid || !Array.isArray(axis) || axis.length !== 3 ||
        !axis.every(Number.isFinite) || !Number.isFinite(state.cg_mm)) return origin;
    const slideDirection = new Vector3().fromArray(slide.axis).normalize();
    const configured = new Vector3().fromArray(axis).normalize().applyQuaternion(bodyToModel);
    const alignment = configured.dot(slideDirection);
    // 只沿 CAD 导轨显示运动，方向与固件坐标不一致时保留参考位置。
    if (Math.abs(alignment) < 0.95) return origin;
    return origin.addScaledVector(slideDirection, Math.sign(alignment)*state.cg_mm/1000);
  }

  return { jointAngles, carriagePosition, quaternion };
}
