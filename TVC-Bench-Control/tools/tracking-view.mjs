const WINDOW_MS = 30000;
const MAX_GAP_MS = 250;
const traces = [
  ["estimate", "#76dfce", []],
  ["goal", "#e8b983", [6,4]],
  ["reference", "#a6aaf8", [2,4]],
];

export function trackingSample(state) {
  const pair = (value) => Array.isArray(value) && value.length === 2 && value.every(Number.isFinite)
    ? value : null;
  if (!Number.isFinite(state.ms)) return null;
  const controlled = state.mode === "auto" || state.mode === "preview";
  return {
    ms: state.ms,
    estimate: state.ready ? pair(state.angle_deg) : null,
    goal: pair(state.goal_deg),
    reference: controlled ? pair(state.active_goal_deg) : null,
  };
}

export class TrackingHistory {
  samples = [];

  push(state) {
    const sample = trackingSample(state);
    if (!sample) return;
    if (this.samples.at(-1)?.ms > sample.ms) this.clear();
    if (this.samples.at(-1)?.ms === sample.ms) this.samples.pop();
    this.samples.push(sample);
    while (this.samples[0].ms < sample.ms-WINDOW_MS || this.samples.length > 600) this.samples.shift();
  }

  clear() { this.samples.length = 0; }
}

export function traceSegments(samples, field, axis) {
  const segments = [];
  let segment;
  for (const sample of samples) {
    const value = sample[field]?.[axis];
    if (!Number.isFinite(value)) {
      segment = undefined;
      continue;
    }
    const gap = segment ? sample.ms-segment.at(-1)[0] : Infinity;
    if (gap <= 0 || gap > MAX_GAP_MS) {
      segment = [];
      segments.push(segment);
    }
    segment.push([sample.ms,value]);
  }
  return segments;
}

export function drawTracking(canvas, samples, axis) {
  const width = canvas.clientWidth;
  const height = canvas.clientHeight;
  if (!width || !height) return;
  const ratio = Math.min(window.devicePixelRatio || 1,2);
  const pixelsWide = Math.round(width*ratio);
  const pixelsHigh = Math.round(height*ratio);
  if (canvas.width !== pixelsWide || canvas.height !== pixelsHigh) {
    canvas.width = pixelsWide;
    canvas.height = pixelsHigh;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(ratio,0,0,ratio,0,0);
  ctx.clearRect(0,0,width,height);
  ctx.font = "12px system-ui";
  ctx.fillStyle = "#b2c3ce";
  if (!samples.length) {
    ctx.fillText("等待姿态数据",18,30);
    return;
  }
  const last = samples.at(-1).ms;
  const duration = Math.max(1000,last-samples[0].ms);
  const first = last-duration;
  const left = 54, top = 12, right = width-12, bottom = height-23;
  const groups = traces.map(([key,color,dash]) => [traceSegments(samples,key,axis),color,dash]);
  let limit = 1;
  for (const [segments] of groups) {
    for (const segment of segments) {
      for (const [,degree] of segment) limit = Math.max(limit,Math.abs(degree));
    }
  }
  const magnitude = 10**Math.floor(Math.log10(limit));
  limit = Math.ceil(limit/magnitude)*magnitude;
  const x = (time) => left+(right-left)*(time-first)/duration;
  const y = (degrees) => (top+bottom)/2-degrees*(bottom-top)/(2*limit);
  ctx.strokeStyle = "#394954";
  ctx.lineWidth = 1;
  for (const level of [-limit,0,limit]) {
    const row = y(level);
    ctx.beginPath();
    ctx.moveTo(left,row);
    ctx.lineTo(right,row);
    ctx.stroke();
    ctx.fillText(level + "°",9,row+4);
  }
  ctx.fillText("−" + (duration/1000).toFixed(1) + " s",left,height-5);
  ctx.textAlign = "right";
  ctx.fillText("0 s",right,height-5);
  ctx.textAlign = "start";
  for (const [segments,color,dash] of groups) {
    ctx.strokeStyle = ctx.fillStyle = color;
    ctx.setLineDash(dash);
    ctx.lineWidth = 1.6;
    for (const segment of segments) {
      ctx.beginPath();
      const [start,angle] = segment[0];
      if (segment.length === 1) {
        ctx.arc(x(start),y(angle),2,0,2*Math.PI);
        ctx.fill();
      } else {
        ctx.moveTo(x(start),y(angle));
        for (let i = 1; i < segment.length; i++) ctx.lineTo(x(segment[i][0]),y(segment[i][1]));
        ctx.stroke();
      }
    }
  }
  ctx.setLineDash([]);
}
