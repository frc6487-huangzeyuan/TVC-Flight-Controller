export function configKey(frame) {
  return Number.isInteger(frame?.boot) && Number.isInteger(frame?.config_rev)
    ? frame.boot + ":" + frame.config_rev
    : null;
}

export function matchingConfig(state, config) {
  const key = configKey(state);
  return key !== null && key === configKey(config) ? config : null;
}

export class TelemetryRecording {
  lines = [];
  configs = new Set();

  addConfig(config) {
    const key = configKey(config);
    if (key === null || this.configs.has(key)) return;
    this.configs.add(key);
    this.add(config);
  }

  add(frame) {
    this.lines.push(JSON.stringify(frame));
  }
}
