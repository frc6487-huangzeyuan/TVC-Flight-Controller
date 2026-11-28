// 与 Web Serial 共用流接口，命令校验、ACK 和续租由 serial.mjs 统一处理。
const endpoint = (path) => new URL(path, import.meta.url).pathname;

export class WifiPort {
  kind = "wifi";
  session = null;
  source = null;
  controller = null;

  async open() {
    this.readable = new ReadableStream({
      start: (controller) => { this.controller = controller; },
      cancel: () => { this.controller = null; },
    });
    this.writable = new WritableStream({
      write: async (bytes) => {
        if (!this.session) throw new Error("Wi-Fi 连接已关闭");
        const response = await fetch(endpoint("wifi-command/" + this.session), {
          method: "POST", body: bytes, headers: { "Content-Type": "application/octet-stream" },
        });
        if (!response.ok) throw new Error("Wi-Fi 指令发送失败 " + response.status);
      },
    });
    const encoder = new TextEncoder();
    await new Promise((resolve, reject) => {
      const source = this.source = new EventSource(endpoint("wifi-telemetry"));
      source.onmessage = ({ data }) => {
        let message;
        try { message = JSON.parse(data); } catch { return; }
        if (message.type === "transport") {
          this.session = message.session;
          resolve();
        } else {
          this.controller?.enqueue(encoder.encode(data + "\n"));
        }
      };
      source.onerror = () => {
        source.close();
        const error = new Error("Wi-Fi 连接已中断");
        this.controller?.error(error);
        this.controller = null;
        reject(error);
      };
    });
  }

  async close() {
    this.source?.close();
    this.source = null;
    this.controller?.close();
    this.controller = null;
    const session = this.session;
    this.session = null;
    if (session) {
      await fetch(endpoint("wifi-close/" + session), { method: "POST" }).catch(() => {});
    }
  }
}
