import assert from "node:assert/strict";
import { BenchSerial, frame } from "../tools/serial.mjs";
import { WifiPort } from "../tools/wifi-port.mjs";

let source;
globalThis.EventSource = class {
  constructor() {
    source = this;
    queueMicrotask(() => this.deliver({type:"transport",session:"test-session"}));
  }
  deliver(message) { this.onmessage?.({data:JSON.stringify(message)}); }
  close() { this.closed = true; }
};
const sent = [];
globalThis.fetch = async (url, options) => {
  sent.push([url,options.body]);
  if (url.includes("/wifi-command/")) {
    const command = new TextDecoder().decode(options.body).split("*")[0];
    if (command !== "ping") source.deliver({type:"ack",ok:true});
  }
  return {ok:true,status:204};
};
const link = new BenchSerial();
await link.connect(new WifiPort());
let state;
link.addEventListener("state",({detail}) => { state = detail; });
source.deliver({type:"state",boot:22,config_rev:3});
await new Promise(resolve => setTimeout(resolve,0));
assert.equal(state.boot,22);
await link.send("position -12 7");
assert(sent[0][0].endsWith("/wifi-command/test-session"));
assert.deepEqual(sent[0][1],frame("position -12 7"));
await link.disconnect();
assert.deepEqual(sent[1][1],frame("stop"));
assert(sent[2][0].endsWith("/wifi-close/test-session"));
assert(source.closed && link.port === null);

await link.connect(new WifiPort());
const disconnected = new Promise(resolve => link.addEventListener("disconnected",resolve,{once:true}));
source.onerror();
await disconnected;
assert(source.closed && link.port === null);
console.log("PASS: Wi-Fi shares CRC/ACK flow, stop-before-close, lost connection cleanup.");
