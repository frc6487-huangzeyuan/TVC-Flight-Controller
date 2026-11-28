export function frame(command) {
  if (!/^[a-z][a-z0-9_]*(?: [+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:e[+-]?\d+)?)*$/i.test(command) ||
      command.length > 220) {
    throw new Error("指令格式无效");
  }
  let crc = 0xffffffff;
  for (const byte of new TextEncoder().encode(command)) {
    crc ^= byte;
    for (let i = 0; i < 8; i++) crc = (crc >>> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
  }
  return new TextEncoder().encode(command + "*" + ((~crc) >>> 0).toString(16).padStart(8, "0") + "\n");
}

export class BenchSerial extends EventTarget {
  port = null;
  reader = null;
  writer = null;
  pending = null;
  heartbeat = 0;
  generation = 0;
  disconnecting = null;

  async connect(port) {
    if (this.port) throw new Error("飞控已连接");
    await port.open({ baudRate: 460800 });
    this.port = port;
    this.reader = port.readable.getReader();
    this.writer = port.writable.getWriter();
    this.reading = this.read(++this.generation, this.reader);
  }

  async read(generation, reader) {
    const decoder = new TextDecoder();
    let buffer = "";
    let discarding = false;
    let failure;
    try {
      while (generation === this.generation) {
        const { value, done } = await reader.read();
        if (done) break;
        for (const char of decoder.decode(value, { stream: true })) {
          if (char === "\n") {
            if (!discarding) this.receive(buffer);
            buffer = "";
            discarding = false;
          } else if (!discarding && buffer.length < 4096) {
            buffer += char;
          } else {
            discarding = true;
          }
        }
      }
    } catch (error) {
      failure = error;
    } finally {
      reader.releaseLock();
      if (this.reader === reader) this.reader = null;
      if (generation === this.generation) {
        this.dispatchEvent(new CustomEvent("lost", { detail: failure }));
        void this.disconnect(false);
      }
    }
  }

  receive(line) {
    let message;
    try {
      message = JSON.parse(line);
    } catch {
      return;
    }
    if (message?.type === "ack") {
      const current = this.pending;
      if (current) {
        this.pending = null;
        clearTimeout(current.timer);
        if (message.ok) current.resolve(message);
        else current.reject(new Error(message.error || "设备拒绝指令"));
      }
    } else if (message?.type === "state" || message?.type === "config") {
      this.dispatchEvent(new CustomEvent(message.type, { detail: message }));
    }
  }

  send(command, timeout = 1600) {
    if (!this.writer || this.disconnecting) return Promise.reject(new Error("设备未连接"));
    if (this.pending) return Promise.reject(new Error("上一条指令尚未返回"));
    const bytes = frame(command);
    return new Promise((resolve, reject) => {
      const request = { resolve, reject, timer: 0 };
      request.timer = setTimeout(() => {
        this.fail(request, new Error("设备响应超时，已停止续租"));
        void this.disconnect(false);
      }, timeout);
      this.pending = request;
      this.writer.write(bytes).catch((error) => {
        this.fail(request, error);
        void this.disconnect(false);
      });
    });
  }

  fail(request, error) {
    if (this.pending !== request) return;
    clearTimeout(request.timer);
    this.pending = null;
    request.reject(error);
  }

  setLease(enabled) {
    clearInterval(this.heartbeat);
    this.heartbeat = 0;
    if (!enabled || !this.writer) return;
    this.heartbeat = setInterval(() => {
      if (this.writer?.desiredSize > 0) {
        this.writer.write(frame("ping")).catch(() => void this.disconnect(false));
      }
    }, 200);
  }

  async disconnect(stop = true) {
    if (this.disconnecting) return this.disconnecting;
    this.setLease(false);
    const port = this.port;
    if (!port) return;
    this.disconnecting = (async () => {
      this.generation++;
      const writer = this.writer;
      this.writer = null;
      if (this.pending) this.fail(this.pending, new Error("飞控连接已关闭"));
      if (writer && stop) {
        // 即使控制器仍在发送遥测，停机也无须等待上一条 ACK。
        await Promise.race([
          writer.write(frame("stop")).catch(() => {}),
          new Promise((resolve) => setTimeout(resolve, 220)),
        ]);
      }
      if (writer) {
        if (writer.desiredSize !== null) {
          void writer.abort().catch(() => {});
        }
        writer.releaseLock();
      }
      await this.reader?.cancel().catch(() => {});
      await this.reading?.catch(() => {});
      await port.close().catch(() => {});
      this.port = null;
      this.dispatchEvent(new Event("disconnected"));
    })();
    try {
      await this.disconnecting;
    } finally {
      this.disconnecting = null;
    }
  }
}
