export function measuredMap(points, axis) {
  if (!Array.isArray(points) || points.length !== 6 || !points.every(Number.isFinite)) return null;
  const [low,zero,high,p0,p1,p2] = points;
  const max = axis === 0 ? 180 : 60;
  if (zero !== 0 || low < -max || low > -0.5 || high < 0.5 || high > max ||
      (axis === 0 && high-low > 182) ||
      [p0,p1,p2].some((us) => us < 500 || us > 2500) ||
      !((p0+2 <= p1 && p1+2 <= p2) || (p0-2 >= p1 && p1-2 >= p2))) return null;
  return { angles: [low,zero,high], pulses: [p0,p1,p2] };
}

export function angleAtPulse(map, us) {
  if (!Number.isFinite(us) || us <= 0) return null;
  const { angles, pulses } = map;
  const increasing = pulses[0] < pulses[2];
  const i = (us <= pulses[1]) === increasing ? 0 : 1;
  const fraction = Math.max(0,Math.min(1,(us-pulses[i])/(pulses[i+1]-pulses[i])));
  return angles[i]+fraction*(angles[i+1]-angles[i]);
}

export function pwmAngles(state, config) {
  if (!config || !state?.gimbal_enabled || !Number.isInteger(state.boot) ||
      !Number.isInteger(state.config_rev) || state.boot !== config.boot ||
      state.config_rev !== config?.config_rev) return null;
  const maps = [0,1].map((axis) => measuredMap(config.maps?.[axis],axis));
  if (maps.some((map) => !map)) return null;
  const angles = maps.map((map,axis) => angleAtPulse(map,state.pwm_written_us?.[axis]));
  return angles.every(Number.isFinite) ? angles : null;
}

export function showMapping(table, state, config) {
  table.replaceChildren();
  for (let axis = 0; axis < 2; axis++) {
    const tr = document.createElement("tr");
    const map = measuredMap(config?.maps?.[axis],axis);
    const cells = [axis === 0 ? "方位" : "俯仰"];
    if (map) {
      for (let i = 0; i < 3; i++) cells.push(map.angles[i].toFixed(2)+"° / "+map.pulses[i].toFixed(2)+" µs");
      const slopes = [0,1].map((i) => (map.pulses[i+1]-map.pulses[i])/(map.angles[i+1]-map.angles[i]));
      cells.push(slopes.map((slope) => slope.toFixed(3)).join(" / ")+" µs/°");
    } else {
      cells.push("待标定","待标定","待标定","—");
    }
    for (const text of cells) {
      const td = document.createElement("td");
      td.textContent = text;
      tr.append(td);
    }
    table.append(tr);
  }
  const angles = pwmAngles(state,config);
  return angles?.map((angle) => angle.toFixed(2)).join(" / ") ?? null;
}
