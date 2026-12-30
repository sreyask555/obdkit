// obdkit — Bun server: runs the Python BLE bridge, fans its JSON feed out over
// WebSocket, serves the dashboard and logs every reading to logs/*.jsonl.
import { join } from "path";
import { mkdirSync } from "fs";

const ROOT = import.meta.dir;
const PORT = Number(process.env.PORT ?? 3327);
const TOPIC = "feed";
const STATIC: Record<string, string> = {
  "/manifest.webmanifest": "application/manifest+json",
  "/sw.js": "text/javascript",
  "/obd/engine.js": "text/javascript",
  "/obd/web-bluetooth.js": "text/javascript",
  "/obd/capacitor-ble.js": "text/javascript",
  "/fonts/montserrat.woff2": "font/woff2",
  "/icon-192.png": "image/png",
  "/icon-512.png": "image/png",
  "/icon-maskable-512.png": "image/png",
};

// Latest message of each kind, replayed to browsers that connect later.
const snapshot = new Map<string, string>();
const values: Record<string, unknown> = {};
const rawRing: string[] = [];
let bridge: ReturnType<typeof spawnBridge> | null = null;
let stopping = false;

mkdirSync(join(ROOT, "logs"), { recursive: true });
const stamp = new Date().toISOString().replace(/[:T]/g, "-").slice(0, 19);
const log = Bun.file(join(ROOT, "logs", `session-${stamp}.jsonl`)).writer();
setInterval(() => log.flush(), 2000);

function handle(line: string) {
  let msg: any;
  try { msg = JSON.parse(line); } catch { console.log("[bridge]", line); return; }
  switch (msg.t) {
    case "raw":
      rawRing.push(line);
      if (rawRing.length > 200) rawRing.shift();
      break;
    case "data":
      Object.assign(values, msg.v);
      log.write(line + "\n");
      break;
    case "console":
      break;
    default:
      snapshot.set(msg.t, line);
      if (!["stats", "status", "trip", "plan"].includes(msg.t)) log.write(line + "\n");
      // Car or adapter gone: forget the last readings so nothing stale is replayed.
      if (msg.t === "status" && msg.state !== "running") for (const k of Object.keys(values)) delete values[k];
      if (msg.t === "status") console.log(`[obd] ${msg.state}: ${msg.detail}`);
  }
  server.publish(TOPIC, line);
}

function spawnBridge() {
  const proc = Bun.spawn([join(ROOT, ".venv/bin/python"), "-u", join(ROOT, "bridge/obd_bridge.py")], {
    stdin: "pipe", stdout: "pipe", stderr: "pipe", env: process.env,
  });
  (async () => {
    const dec = new TextDecoder();
    let buf = "";
    for await (const chunk of proc.stdout) {
      buf += dec.decode(chunk, { stream: true });
      let i: number;
      while ((i = buf.indexOf("\n")) >= 0) {
        const line = buf.slice(0, i); buf = buf.slice(i + 1);
        if (line) handle(line);
      }
    }
  })();
  (async () => {
    const dec = new TextDecoder();
    for await (const chunk of proc.stderr) process.stderr.write("[bridge] " + dec.decode(chunk));
  })();
  proc.exited.then((code) => {
    if (stopping) return;
    handle(JSON.stringify({ t: "status", state: "disconnected", detail: `Bridge exited (${code}), restarting…`, ts: Date.now() / 1000 }));
    setTimeout(() => { bridge = spawnBridge(); }, 3000);
  });
  return proc;
}

const server = Bun.serve({
  hostname: process.env.HOST ?? "127.0.0.1",   // set HOST=0.0.0.0 when hosting
  port: PORT,
  fetch(req, srv) {
    const url = new URL(req.url);
    // Without the bridge there is no feed: refusing the socket sends the page into direct mode.
    if (url.pathname === "/ws" && process.env.NO_BRIDGE) return new Response("no bridge", { status: 404 });
    if (url.pathname === "/ws") return srv.upgrade(req) ? undefined : new Response("upgrade failed", { status: 400 });
    if (url.pathname === "/") return new Response(Bun.file(join(ROOT, "public/index.html")));
    const asset = STATIC[url.pathname];
    if (asset) return new Response(Bun.file(join(ROOT, "public", url.pathname)), { headers: { "Content-Type": asset, "Cache-Control": "no-cache" } });
    return new Response("not found", { status: 404 });
  },
  websocket: {
    open(ws) {
      ws.subscribe(TOPIC);
      for (const line of snapshot.values()) ws.send(line);
      if (Object.keys(values).length) ws.send(JSON.stringify({ t: "data", ts: Date.now() / 1000, v: values, replay: true }));
      for (const line of rawRing) ws.send(line);
    },
    message(_ws, data) {
      // Browser → bridge commands (the bridge allowlists what reaches the car).
      try { JSON.parse(String(data)); } catch { return; }
      bridge?.stdin.write(String(data) + "\n");
      bridge?.stdin.flush();
    },
  },
});

// NO_BRIDGE=1 serves the page only, leaving the adapter free for the browser (?direct).
if (!process.env.NO_BRIDGE) bridge = spawnBridge();
const stop = () => { stopping = true; bridge?.kill(); log.end(); process.exit(0); };
process.on("SIGINT", stop);
process.on("SIGTERM", stop);
console.log(`obdkit dashboard → http://localhost:${PORT}`);
