// obdkit engine — ELM327 driver, OBD-II decoding and polling, in plain JavaScript.
//
// A port of bridge/obd_bridge.py that runs anywhere JavaScript does: in the
// browser (Web Bluetooth), inside a Capacitor app, or under Bun/Node. It talks
// to the adapter through a small "transport" object and reports everything by
// calling emit(message) with the same messages the Python bridge prints.
//
// A transport provides:
//   info                      { name, address, ... } shown as the adapter
//   async connect()           open the link and start notifications
//   async write(Uint8Array)   send bytes to the adapter
//   async disconnect()
//   onData = (Uint8Array) => {}    set by the engine; call it for incoming bytes
//   onDisconnect = () => {}        set by the engine; call it when the link drops
//
// Only read-only OBD modes are ever sent.

const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const now = () => Date.now() / 1000;
const HEX = /^[0-9A-F]+$/;
// What the console may send: read-only AT queries and read-only OBD modes.
const RAW_OK = /^(AT(RV|I|DP|DPN|@1|IGN|CS)|(01|02|03|06|07|09|0A)[0-9A-F]{0,6})$/;

const hexToBytes = (s) => Uint8Array.from(s.match(/../g) ?? [], (b) => parseInt(b, 16));
const hex2 = (n) => n.toString(16).toUpperCase().padStart(2, "0");
const round3 = (v) => (typeof v === "number" && !Number.isInteger(v) ? Math.round(v * 1000) / 1000 : v);
/** Indices (1-32) of the bits set in a 4-byte support bitmap. */
const bitsSet = (b) => Array.from({ length: 32 }, (_, i) => i).filter((i) => (b[i >> 3] >> (7 - (i & 7))) & 1).map((i) => i + 1);
const text = (b) => String.fromCharCode(...[...b].filter((c) => c >= 32 && c < 127)).trim();

// ---------------------------------------------------------------- PID table
// pid -> [data length, [[key suffix, name, unit, decode(bytes), min, max]]]
const pct = (d) => (d[0] * 100) / 255;
const temp = (d) => d[0] - 40;
const trim = (d) => (d[0] * 100) / 128 - 100;
const u16 = (d) => d[0] * 256 + d[1];
const lookup = (table) => (d) => table[d[0]] ?? `0x${hex2(d[0])}`;

const FUEL_SYS = { 0: "off", 1: "open loop (cold)", 2: "closed loop", 4: "open loop (load/decel)", 8: "open loop (fault)", 16: "closed loop (fault)" };
const OBD_STD = { 1: "OBD-II (CARB)", 2: "OBD (EPA)", 3: "OBD + OBD-II", 4: "OBD-I", 5: "Not OBD compliant", 6: "EOBD (Europe)",
  7: "EOBD + OBD-II", 8: "EOBD + OBD", 9: "EOBD, OBD + OBD-II", 10: "JOBD", 11: "JOBD + OBD-II", 12: "JOBD + EOBD",
  13: "JOBD, EOBD + OBD-II", 17: "EMD", 18: "EMD+", 19: "HD OBD-C", 20: "HD OBD", 21: "WWH OBD", 23: "HD EOBD-I",
  28: "Brazil OBD Phase 1", 29: "Brazil OBD Phase 2", 30: "KOBD", 31: "IOBD I", 32: "IOBD II", 33: "HD EOBD-IV" };
const FUEL_TYPE = { 1: "Gasoline", 2: "Methanol", 3: "Ethanol", 4: "Diesel", 5: "LPG", 6: "CNG", 7: "Propane", 8: "Electric",
  9: "Bifuel gasoline", 13: "Bifuel CNG", 16: "Hybrid gasoline", 19: "Hybrid diesel", 20: "Hybrid electric" };

export const PIDS = {
  0x03: [2, [["", "Fuel system status", "", lookup(FUEL_SYS), null, null]]],
  0x04: [1, [["", "Engine load", "%", pct, 0, 100]]],
  0x05: [1, [["", "Coolant temperature", "°C", temp, -40, 130]]],
  0x06: [1, [["", "Short fuel trim B1", "%", trim, -30, 30]]],
  0x07: [1, [["", "Long fuel trim B1", "%", trim, -30, 30]]],
  0x08: [1, [["", "Short fuel trim B2", "%", trim, -30, 30]]],
  0x09: [1, [["", "Long fuel trim B2", "%", trim, -30, 30]]],
  0x0a: [1, [["", "Fuel pressure", "kPa", (d) => d[0] * 3, 0, 765]]],
  0x0b: [1, [["", "Intake manifold pressure", "kPa", (d) => d[0], 0, 255]]],
  0x0c: [2, [["", "Engine speed", "rpm", (d) => u16(d) / 4, 0, 7000]]],
  0x0d: [1, [["", "Vehicle speed", "km/h", (d) => d[0], 0, 220]]],
  0x0e: [1, [["", "Timing advance", "° BTDC", (d) => d[0] / 2 - 64, -20, 60]]],
  0x0f: [1, [["", "Intake air temperature", "°C", temp, -40, 100]]],
  0x10: [2, [["", "Mass air flow", "g/s", (d) => u16(d) / 100, 0, 200]]],
  0x11: [1, [["", "Throttle position", "%", pct, 0, 100]]],
  0x1c: [1, [["", "OBD standard", "", lookup(OBD_STD), null, null]]],
  0x1f: [2, [["", "Run time since start", "s", u16, null, null]]],
  0x21: [2, [["", "Distance with MIL on", "km", u16, null, null]]],
  0x22: [2, [["", "Fuel rail pressure (rel.)", "kPa", (d) => u16(d) * 0.079, 0, 5200]]],
  0x23: [2, [["", "Fuel rail pressure", "kPa", (d) => u16(d) * 10, 0, 200000]]],
  0x2c: [1, [["", "Commanded EGR", "%", pct, 0, 100]]],
  0x2d: [1, [["", "EGR error", "%", trim, -100, 100]]],
  0x2e: [1, [["", "Commanded evap purge", "%", pct, 0, 100]]],
  0x2f: [1, [["", "Fuel level", "%", pct, 0, 100]]],
  0x30: [1, [["", "Warm-ups since codes cleared", "", (d) => d[0], null, null]]],
  0x31: [2, [["", "Distance since codes cleared", "km", u16, null, null]]],
  0x32: [2, [["", "Evap system vapor pressure", "Pa", (d) => (d[0] & 0x80 ? u16(d) - 65536 : u16(d)) / 4, -8192, 8192]]],
  0x33: [1, [["", "Barometric pressure", "kPa", (d) => d[0], 60, 110]]],
  0x42: [2, [["", "Control module voltage", "V", (d) => u16(d) / 1000, 9, 16]]],
  0x43: [2, [["", "Absolute load", "%", (d) => (u16(d) * 100) / 255, 0, 200]]],
  0x44: [2, [["", "Commanded lambda", "λ", (d) => u16(d) / 32768, 0.5, 1.5]]],
  0x45: [1, [["", "Relative throttle position", "%", pct, 0, 100]]],
  0x46: [1, [["", "Ambient air temperature", "°C", temp, -40, 60]]],
  0x47: [1, [["", "Throttle position B", "%", pct, 0, 100]]],
  0x48: [1, [["", "Throttle position C", "%", pct, 0, 100]]],
  0x49: [1, [["", "Accelerator pedal D", "%", pct, 0, 100]]],
  0x4a: [1, [["", "Accelerator pedal E", "%", pct, 0, 100]]],
  0x4b: [1, [["", "Accelerator pedal F", "%", pct, 0, 100]]],
  0x4c: [1, [["", "Commanded throttle", "%", pct, 0, 100]]],
  0x4d: [2, [["", "Time run with MIL on", "min", u16, null, null]]],
  0x4e: [2, [["", "Time since codes cleared", "min", u16, null, null]]],
  0x51: [1, [["", "Fuel type", "", lookup(FUEL_TYPE), null, null]]],
  0x52: [1, [["", "Ethanol fuel", "%", pct, 0, 100]]],
  0x59: [2, [["", "Fuel rail pressure (abs.)", "kPa", (d) => u16(d) * 10, 0, 200000]]],
  0x5a: [1, [["", "Relative accelerator pedal", "%", pct, 0, 100]]],
  0x5b: [1, [["", "Hybrid battery remaining", "%", pct, 0, 100]]],
  0x5c: [1, [["", "Engine oil temperature", "°C", temp, -40, 150]]],
  0x5d: [2, [["", "Fuel injection timing", "°", (d) => u16(d) / 128 - 210, -210, 302]]],
  0x5e: [2, [["", "Engine fuel rate", "L/h", (d) => u16(d) / 20, 0, 60]]],
  0x61: [1, [["", "Driver demand torque", "%", (d) => d[0] - 125, -125, 130]]],
  0x62: [1, [["", "Actual engine torque", "%", (d) => d[0] - 125, -125, 130]]],
  0x63: [2, [["", "Engine reference torque", "Nm", u16, null, null]]],
};
for (let i = 0; i < 8; i++) {
  const b = Math.floor(i / 4) + 1, s = (i % 4) + 1;
  // narrowband O2 sensors
  PIDS[0x14 + i] = [2, [["v", `O2 sensor B${b}S${s} voltage`, "V", (d) => d[0] / 200, 0, 1.275],
    ["t", `O2 sensor B${b}S${s} trim`, "%", (d) => (d[1] === 0xff ? null : (d[1] * 100) / 128 - 100), -30, 30]]];
  // wideband O2 sensors
  PIDS[0x24 + i] = [4, [["l", `O2 sensor ${i + 1} lambda`, "λ", (d) => u16(d) / 32768, 0.5, 1.5],
    ["v", `O2 sensor ${i + 1} voltage`, "V", (d) => u16(d.subarray(2)) / 8192, 0, 8]]];
  PIDS[0x34 + i] = [4, [["l", `O2 sensor ${i + 1} lambda`, "λ", (d) => u16(d) / 32768, 0.5, 1.5],
    ["c", `O2 sensor ${i + 1} current`, "mA", (d) => u16(d.subarray(2)) / 256 - 128, -128, 128]]];
}
["B1S1", "B2S1", "B1S2", "B2S2"].forEach((n, i) => {
  PIDS[0x3c + i] = [2, [["", `Catalyst temperature ${n}`, "°C", (d) => u16(d) / 10 - 40, -40, 1000]]];
});

const SKIP_LIVE = new Set([0x00, 0x01, 0x02, 0x13, 0x1d, 0x20, 0x40, 0x41, 0x60, 0x80, 0xa0, 0xc0, 0xe0]);
const FAST_ORDER = [0x0c, 0x0d, 0x11, 0x0b, 0x49, 0x04, 0x10, 0x0e];
const SLOW = new Set([0x1c, 0x1f, 0x21, 0x30, 0x31, 0x33, 0x46, 0x4d, 0x4e, 0x51, 0x2f, 0x63]);

const SI_TESTS = ["Catalyst", "Heated catalyst", "Evaporative system", "Secondary air", "A/C refrigerant", "O2 sensor", "O2 sensor heater", "EGR / VVT"];
const CI_TESTS = ["NMHC catalyst", "NOx / SCR", null, "Boost pressure", null, "Exhaust gas sensor", "PM filter", "EGR / VVT"];

const WMI = { MAJ: "Ford India", MA1: "Mahindra", MA3: "Maruti Suzuki", MAL: "Hyundai India", MAT: "Tata Motors",
  MBH: "Suzuki India (Nissan)", MBJ: "Toyota Kirloskar", MAK: "Honda Cars India", MEX: "Škoda / VW India", MEE: "Renault India",
  MDH: "Nissan India", MZB: "Kia India", WF0: "Ford Germany", WVW: "Volkswagen", WAU: "Audi", WBA: "BMW", WDB: "Mercedes-Benz",
  "1FA": "Ford USA", "1HG": "Honda USA", JTD: "Toyota", JHM: "Honda", KMH: "Hyundai", VF1: "Renault", ZFA: "Fiat",
  SAL: "Land Rover", TMB: "Škoda" };
const YEAR_CODES = "ABCDEFGHJKLMNPRSTVWXY123456789";
const REGION = [["A", "H", "Africa"], ["J", "R", "Asia"], ["S", "Z", "Europe"], ["1", "5", "North America"], ["6", "7", "Oceania"], ["8", "9", "South America"]];

export function decodeVin(vin) {
  const out = { wmi: vin.slice(0, 3), maker: WMI[vin.slice(0, 3)] ?? null, serial: vin.slice(11) };
  for (const [a, b, name] of REGION) if (a <= vin[0] && vin[0] <= b) out.region = name;
  if (vin[0] === "M") out.region = "A" <= vin[1] && vin[1] <= "E" ? "Asia (India)" : "Asia";
  const yr = (c) => {
    const i = YEAR_CODES.indexOf(c);
    if (i < 0) return null;
    const y = 2010 + i; // 30-year cycle; assume the 2010-2039 one
    return y <= new Date().getUTCFullYear() + 1 ? y : y - 30;
  };
  // Ford Europe/India puts the build-year code in position 11 instead of 10.
  if (["MAJ", "WF0"].includes(out.wmi)) { out.year = yr(vin[10]); out.year_note = "Ford build-year code (VIN position 11)"; }
  else { out.year = yr(vin[9]); out.year_note = "model-year code (VIN position 10)"; }
  return out;
}

const dtcCode = (b1, b2) => "PCBU"[b1 >> 6] + ((b1 >> 4) & 3) + (b1 & 0xf).toString(16).toUpperCase() + hex2(b2);

// ---------------------------------------------------------------- ELM link
class Elm {
  constructor(transport, emit) {
    this.transport = transport;
    this.emit = emit;
    this.buf = "";
    this.lat = []; // recent request latencies (s)
    this.count = 0;
    this.timedOut = false;
    this.gotPrompt = null;
    this.dec = new TextDecoder("latin1");
    transport.onData = (bytes) => {
      const s = this.dec.decode(bytes);
      this.buf += s;
      if (s.includes(">")) this.gotPrompt?.();
    };
  }

  async cmd(text, timeout = 3000) {
    this.buf = "";
    const t0 = performance.now();
    this.emit({ t: "raw", ts: now(), dir: "tx", data: text });
    const prompt = new Promise((res) => { this.gotPrompt = res; });
    await this.transport.write(new TextEncoder().encode(text + "\r"));
    let timer;
    this.timedOut = await Promise.race([prompt.then(() => false), new Promise((res) => { timer = setTimeout(() => res(true), timeout); })]);
    clearTimeout(timer);
    if (this.timedOut) await sleep(500);
    const dt = (performance.now() - t0) / 1000;
    const lines = this.buf.replaceAll(">", "").split("\r").map((l) => l.trim()).filter((l) => l && l !== text);
    this.emit({ t: "raw", ts: now(), dir: "rx", ms: Math.round(dt * 1000), data: lines.length ? lines.join(" | ") : this.timedOut ? "(timeout)" : "" });
    this.lat.push(dt);
    this.count++;
    return lines;
  }
}

// ---------------------------------------------------------------- trip + derived values
const FUELS = { petrol: [14.7, 745.0], diesel: [14.5, 832.0] };
const FUEL_UNKNOWN = "assumed until the car gives a clue";

class Trip {
  constructor() {
    this.fuel = "petrol";
    this.fuelMode = "auto"; // "auto" or "manual"
    this.fuelReason = FUEL_UNKNOWN;
    this.tSpeed = this.tFuel = null;
    this.dist = this.fuelL = 0;
    this.runS = this.idleS = 0;
    this.maxSpeed = this.maxRpm = 0;
    this.prevSpeed = null;
    this.accel = 0;
    this.lph = null;
    this.started = now();
  }

  /** Work out petrol vs diesel from whatever the car exposes. */
  detectFuel(state, compressionIgnition) {
    if (this.fuelMode !== "auto") return;
    const reported = String(state["51"] ?? "");
    const rail = state["23"] || state["59"];
    const rpm = state["0C"] || 0;
    const idle = rail && rpm > 0 && rpm < 1200;
    let fuel, why;
    if (reported.includes("Diesel") || reported.includes("Gasoline")) {
      fuel = reported.includes("Diesel") ? "diesel" : "petrol"; why = `ECU reports fuel type: ${reported}`;
    } else if (compressionIgnition) {
      fuel = "diesel"; why = "ECU reports a compression-ignition engine";
    } else if (idle && rail > 15000) {
      // petrol direct injection idles at 30-60 bar; common-rail diesel at 200+ bar
      fuel = "diesel"; why = `fuel rail at ${(rail / 100).toFixed(0)} bar at idle, which only a common-rail diesel does`;
    } else if (this.fuel === "diesel") {
      return; // keep an earlier diesel verdict (rail pressure is only judged at idle)
    } else if (idle) {
      fuel = "petrol"; why = `fuel rail at ${(rail / 100).toFixed(0)} bar at idle`;
    } else return;
    this.fuel = fuel; this.fuelReason = why;
  }

  update(vals, t, state) {
    const out = {};
    if ("5E" in vals) this.lph = vals["5E"];
    else if ("10" in vals) { const [afr, dens] = FUELS[this.fuel]; this.lph = (vals["10"] / afr / dens) * 3600; }
    if (("10" in vals || "5E" in vals) && this.lph != null) {
      const rpm = state["0C"];
      if (rpm != null && rpm < 1) this.lph = 0;
      if (this.tFuel && t - this.tFuel < 5) this.fuelL += (this.lph * (t - this.tFuel)) / 3600;
      this.tFuel = t;
      out.x_lph = round3(this.lph);
    }
    if ("0C" in vals) this.maxRpm = Math.max(this.maxRpm, vals["0C"]);
    if ("0D" in vals) {
      const v = vals["0D"];
      if (this.tSpeed && t - this.tSpeed < 5) {
        const dt = t - this.tSpeed;
        this.dist += (v * dt) / 3600;
        if ((state["0C"] || 0) > 0) { this.runS += dt; if (v < 1) this.idleS += dt; }
        if (dt > 0) this.accel = 0.5 * this.accel + 0.5 * ((v - this.prevSpeed) / 3.6 / dt);
        out.x_accel = Math.round(this.accel * 100) / 100;
      }
      this.tSpeed = t; this.prevSpeed = v;
      this.maxSpeed = Math.max(this.maxSpeed, v);
      if (this.lph != null) out.x_kmpl = this.lph > 0.05 && v > 0 ? Math.round((v / this.lph) * 100) / 100 : null;
    }
    if ("0B" in vals && state["33"] != null) out.x_boost = vals["0B"] - state["33"];
    return out;
  }

  summary() {
    return { t: "trip", fuel: this.fuel, fuel_mode: this.fuelMode, fuel_reason: this.fuelReason,
      dist_km: Math.round(this.dist * 1000) / 1000, fuel_l: Math.round(this.fuelL * 10000) / 10000,
      avg_kmpl: this.fuelL > 0.005 && this.dist > 0.05 ? Math.round((this.dist / this.fuelL) * 100) / 100 : null,
      avg_speed: this.runS > 10 ? Math.round((this.dist / (this.runS / 3600)) * 10) / 10 : null,
      run_s: Math.round(this.runS), idle_s: Math.round(this.idleS), max_speed: this.maxSpeed, max_rpm: this.maxRpm,
      session_s: Math.round(now() - this.started) };
  }
}

class EcuLost extends Error {}
class Stopped extends Error {}

// ---------------------------------------------------------------- engine
const PROTO_KEY = "obdkit.protocol";
function savedProto() {
  try { const v = globalThis.localStorage?.getItem(PROTO_KEY); return /^[1-9A-C]$/.test(v || "") ? v : null; } catch { return null; }
}
function saveProto(v) {
  try { v ? globalThis.localStorage?.setItem(PROTO_KEY, v) : globalThis.localStorage?.removeItem(PROTO_KEY); } catch { /* no storage */ }
}

export class Engine {
  /** @param transport see the top of this file  @param emit called with every message */
  constructor(transport, emit) {
    this.transport = transport;
    this.emit = emit;
    this.cmds = [];
    this.trip = new Trip();
    this.elm = null;
    this.proto = 6;
    this.state = {};
    this.ci = false;
    this.fails = 0;
    this.running = false;
    this.linkUp = false;
  }

  status(state, detail = "", extra = {}) { this.emit({ t: "status", state, detail, ...extra, ts: now() }); }

  /** Queue a command: {cmd:"raw",data}, {cmd:"dtc"}, {cmd:"fuel",fuel}, {cmd:"trip_reset"}, {cmd:"resume",search?}. */
  command(c) { this.cmds.push(c); }

  /** Connect and keep going, reconnecting after drops, until stop() is called. */
  async run() {
    this.running = true;
    this.transport.onDisconnect = () => { this.linkUp = false; this.elm?.gotPrompt?.(); };
    while (this.running) {
      try {
        this.status("connecting", `Connecting to ${this.transport.info?.name ?? "the adapter"}…`);
        await this.transport.connect();
        this.linkUp = true;
        await this.session();
      } catch (e) {
        if (!this.running) break;
        this.status("disconnected", e instanceof Stopped ? "Adapter disconnected — retrying" : `${e?.name ?? "Error"}: ${e?.message ?? e}`);
      }
      if (this.running) await sleep(3000);
    }
  }

  async stop() {
    this.running = false;
    try { await this.transport.disconnect(); } catch { /* already gone */ }
    this.status("idle", "Not connected");
  }

  /** One request to the adapter; aborts the session if the link has dropped. */
  async at(text, timeout) {
    if (!this.running || !this.linkUp) throw new Stopped();
    const lines = await this.elm.cmd(text, timeout);
    if (!this.running || !this.linkUp) throw new Stopped();
    return lines;
  }

  // ------------------------------------------------------------ parsing
  /** ELM lines (headers on, spaces off) -> [[ecu, payload bytes]]. */
  parse(lines) {
    const can = this.proto >= 6;
    const idlen = [6, 8, 11].includes(this.proto) ? 3 : 8;
    const done = [], partial = new Map();
    for (let ln of lines) {
      ln = ln.replaceAll(" ", "");
      if (!HEX.test(ln) || ln.length % 2 !== (can ? idlen % 2 : 0)) continue;
      if (can) {
        if (ln.length < idlen + 4) continue;
        const ecu = ln.slice(0, idlen), d = hexToBytes(ln.slice(idlen)), kind = d[0] >> 4;
        if (kind === 0) done.push([ecu, d.subarray(1, 1 + (d[0] & 0xf))]);
        else if (kind === 1) partial.set(ecu, { total: ((d[0] & 0xf) << 8) | d[1], data: [...d.subarray(2)] });
        else if (kind === 2 && partial.has(ecu)) partial.get(ecu).data.push(...d.subarray(1));
      } else {
        const d = hexToBytes(ln);
        if (d.length > 4) done.push([hex2(d[2]), d.subarray(3, d.length - 1)]);
      }
    }
    for (const [ecu, p] of partial) done.push([ecu, Uint8Array.from(p.data.slice(0, p.total))]);
    return done;
  }

  async obd(textCmd, timeout = 2500) {
    const lines = await this.at(textCmd, timeout);
    const want = parseInt(textCmd.slice(0, 2), 16) + 0x40;
    return [this.parse(lines).filter(([, p]) => p.length && p[0] === want), lines.join(" ")];
  }

  // ------------------------------------------------------------ session
  // Once a car's protocol is known the adapter is pinned to it. Left on automatic,
  // the ELM327 re-runs its protocol search on every unanswered request (ignition
  // off), transmitting at bus speeds the car doesn't use — which can upset the
  // instrument cluster if the key is turned on mid-search.
  async session() {
    this.elm = new Elm(this.transport, this.emit);
    this.status("init", "Initialising ELM327…");
    await this.at("ATZ", 5000);
    this.locked = savedProto();
    for (const c of ["ATE0", "ATL0", "ATS0", "ATH1", "ATAT1", `ATSP${this.locked ?? "0"}`]) await this.at(c);
    const ident = (await this.at("ATI"))[0] ?? "?";
    const desc = (await this.at("AT@1"))[0] ?? "?";
    this.adapter = { ...this.transport.info, elm: ident, description: desc };
    this.emit({ t: "adapter", ...this.adapter });
    for (let paused = ""; ;) {
      await this.waitForEcu(paused);
      try {
        await this.discover();
        await this.poll();
      } catch (e) {
        if (!(e instanceof EcuLost)) throw e;
        paused = "The car stopped answering — ignition off? Tap Connect to car when it's back on.";
      }
    }
  }

  // One attempt per tap. A silent car (ignition off) is never probed in a loop:
  // the engine goes quiet and waits for the user to ask again. Only the battery
  // voltage keeps updating, which the adapter measures itself without touching the car.
  async waitForEcu(paused = "") {
    for (;;) {
      if (!paused) {
        await this.voltage();
        this.status("init", this.locked ? "Contacting the car…" : "Searching for the car's protocol…");
        const [msgs, txt] = await this.obd("0100", 15000);
        if (msgs.length) return;
        paused = `No reply from the car (${txt || "timeout"}). Turn the ignition on, then tap Connect to car.`;
      }
      this.status("paused", paused, { pinned: !!this.locked });
      const c = await this.waitResume();
      if (c.search && this.locked) {   // a different car: forget the pinned protocol and search once
        await this.at("ATSP0");
        this.locked = null;
        saveProto(null);
      }
      paused = "";
    }
  }

  async waitResume() {
    this.resume = null;
    for (let t = 0; ; t++) {
      await this.drainCmds();
      if (this.resume) { const r = this.resume; this.resume = null; return r; }
      if (t % 20 === 0 || !this.running || !this.linkUp) await this.voltage();
      await sleep(250);
    }
  }

  async voltage() {
    const m = /([\d.]+)V/.exec((await this.at("ATRV")).join(" "));
    if (m) { this.volts = parseFloat(m[1]); this.emit({ t: "voltage", v: this.volts, ts: now() }); }
  }

  async discover() {
    this.status("init", "Discovering what the car supports…");
    const n = ((await this.at("ATDPN"))[0] ?? "6").replace(/^A+/, "");
    this.proto = HEX.test(n) ? parseInt(n, 16) : 6;
    const pin = this.proto.toString(16).toUpperCase();
    if (this.locked !== pin && /^[1-9A-C]$/.test(pin)) {
      await this.at(`ATSP${pin}`);
      this.locked = pin;
      saveProto(pin);
    }
    const pname = (await this.at("ATDP")).join(" ").replace("AUTO,", "").trim();
    this.emit({ t: "adapter", ...this.adapter, protocol: pname, protocol_num: this.proto });

    // supported mode-01 PIDs, per ECU
    const ecus = new Map(), supported = new Set();
    for (let base = 0; base <= 0xe0; base += 0x20) {
      const [msgs] = await this.obd("01" + hex2(base));
      let more = false;
      for (const [ecu, p] of msgs) {
        if (p.length < 6 || p[1] !== base) continue;
        const idx = bitsSet(p.subarray(2, 6));
        if (!ecus.has(ecu)) ecus.set(ecu, new Set());
        for (const i of idx) { ecus.get(ecu).add(base + i); supported.add(base + i); }
        more ||= idx.includes(32);
      }
      if (!more) break;
    }
    this.supported = supported;
    const sorted = [...supported].sort((a, b) => a - b);

    const veh = { t: "vehicle",
      ecus: Object.fromEntries([...ecus].map(([e, s]) => [e, [...s].sort((a, b) => a - b).map(hex2)])),
      supported: sorted.map((p) => ({ pid: hex2(p), name: PIDS[p] ? PIDS[p][1][0][1] : null })) };
    // mode 09 vehicle information
    let [msgs] = await this.obd("0900");
    const info = new Set();
    for (const [, p] of msgs) if (p.length >= 6) for (const i of bitsSet(p.subarray(2, 6))) info.add(i);
    veh.info_supported = [...info].sort((a, b) => a - b).map(hex2);

    if (info.has(0x02) || !info.size) {
      [msgs] = await this.obd("0902", 5000);
      if (msgs.length) {
        let vin = this.proto >= 6 ? text(msgs[0][1].subarray(3)) : text(msgs.flatMap(([, p]) => [...p.subarray(3)]));
        if (vin.length >= 17) { vin = vin.slice(-17); veh.vin = vin; veh.vin_info = decodeVin(vin); }
      }
    }
    if (info.has(0x04)) {
      [msgs] = await this.obd("0904", 5000);
      const cals = [];
      for (const [ecu, p] of msgs) {
        const body = p.subarray(3);
        for (let i = 0; i < body.length; i += 16) cals.push({ ecu, id: text(body.subarray(i, i + 16)) });
      }
      veh.cal_ids = cals.filter((c) => c.id);
    }
    if (info.has(0x06)) {
      [msgs] = await this.obd("0906", 5000);
      veh.cvns = [];
      for (const [ecu, p] of msgs) for (let i = 3; i + 4 <= p.length; i += 4) veh.cvns.push({ ecu, cvn: [...p.subarray(i, i + 4)].map(hex2).join("") });
    }
    if (info.has(0x0a)) {
      [msgs] = await this.obd("090A", 5000);
      veh.ecu_names = msgs.map(([ecu, p]) => ({ ecu, name: text(p.subarray(3)) }));
    }
    this.emit(veh);

    // live PID plan
    const live = sorted.filter((p) => !SKIP_LIVE.has(p));
    const fast = FAST_ORDER.filter((p) => live.includes(p)).slice(0, 3);
    const rest = live.filter((p) => !fast.includes(p) && !SLOW.has(p));
    this.slow = live.filter((p) => SLOW.has(p));
    const fields = [];
    for (const p of live) {
      if (PIDS[p]) for (const [suf, name, unit, , lo, hi] of PIDS[p][1]) fields.push({ key: hex2(p) + suf, pid: hex2(p), name, unit, min: lo, max: hi });
      else fields.push({ key: hex2(p), pid: hex2(p), name: `PID 0x${hex2(p)} (not decoded)`, unit: "hex", min: null, max: null });
    }
    if (supported.has(0x10) || supported.has(0x5e)) {
      fields.push({ key: "x_lph", name: "Fuel rate", unit: "L/h", min: 0, max: 20, derived: true });
      if (supported.has(0x0d)) fields.push({ key: "x_kmpl", name: "Instant economy", unit: "km/L", min: 0, max: 40, derived: true });
    }
    if (supported.has(0x0d)) fields.push({ key: "x_accel", name: "Acceleration", unit: "m/s²", min: -6, max: 6, derived: true });
    if (supported.has(0x0b) && supported.has(0x33)) fields.push({ key: "x_boost", name: "Boost", unit: "kPa", min: -100, max: 150, derived: true });
    this.emit({ t: "meta", fields });

    // how many PIDs can go in one request? (CAN only; this varies by adapter/ECU)
    this.group = 1;
    this.fails = 0;
    const known = [...fast, ...rest].filter((p) => PIDS[p]);
    if (this.proto >= 6) {
      for (const size of [3, 2]) {
        if (known.length >= size && (await this.readPids(known.slice(0, size), 1500)).size === size) { this.group = size; break; }
      }
    }
    this.fast = fast;
    // undecoded PIDs have unknown length, so they must travel alone
    this.rest = [];
    for (let i = 0; i < rest.length; i += this.group) {
      const chunk = rest.slice(i, i + this.group);
      if (chunk.every((p) => PIDS[p])) this.rest.push(chunk); else for (const p of chunk) this.rest.push([p]);
    }
    this.emit({ t: "plan", group: this.group, fast: fast.map(hex2), rotating: this.rest.map((c) => c.map(hex2)), slow: this.slow.map(hex2) });
  }

  /** Request up to `group` PIDs, decode, emit. Returns the set of PIDs answered. */
  async readPids(pids, timeout = 1000) {
    const [msgs, txt] = await this.obd("01" + pids.map(hex2).join(""), timeout);
    const t = now(), vals = {}, got = new Set();
    msgs.sort((a, b) => (a[0] < b[0] ? -1 : a[0] > b[0] ? 1 : 0));
    for (const [, p] of msgs) {
      let i = 1;
      while (i < p.length) {
        const pid = p[i];
        if (!pids.includes(pid) || got.has(pid)) break;
        if (PIDS[pid]) {
          const [len, flds] = PIDS[pid];
          const d = p.subarray(i + 1, i + 1 + len);
          if (d.length < len) break;
          for (const [suf, , , fn] of flds) vals[hex2(pid) + suf] = round3(fn(d));
          i += 1 + len;
        } else {
          vals[hex2(pid)] = [...p.subarray(i + 1)].map(hex2).join("");
          i = p.length;
        }
        got.add(pid);
      }
    }
    if (Object.keys(vals).length) {
      Object.assign(this.state, vals);
      this.trip.detectFuel(this.state, this.ci);
      Object.assign(vals, this.trip.update(vals, t, this.state));
      this.emit({ t: "data", ts: t, v: vals });
      this.fails = 0;
    } else if (++this.fails >= 6) throw new EcuLost(txt);
    return got;
  }

  async monitors() {
    const [msgs] = await this.obd("0101");
    for (const [ecu, p] of msgs) {
      if (p.length < 6) continue;
      const [a, b, c, d] = p.subarray(2, 6);
      const ci = (this.ci = Boolean(b & 0x08));
      const tests = [];
      ["Misfire", "Fuel system", "Components"].forEach((name, i) => { if (b & (1 << i)) tests.push({ name, complete: !(b & (1 << (i + 4))) }); });
      (ci ? CI_TESTS : SI_TESTS).forEach((name, i) => { if (name && c & (1 << i)) tests.push({ name, complete: !(d & (1 << i)) }); });
      this.emit({ t: "monitors", ecu, mil: Boolean(a & 0x80), dtc_count: a & 0x7f, ignition: ci ? "compression (diesel)" : "spark", tests, ts: now() });
      break;
    }
  }

  async dtcs() {
    const out = { t: "dtcs", ts: now() };
    for (const [mode, key] of [["03", "stored"], ["07", "pending"], ["0A", "permanent"]]) {
      const [msgs, txt] = await this.obd(mode, 3000);
      if (!msgs.length) { out[key] = txt.includes("7F") || mode === "0A" ? null : []; continue; }
      const codes = [];
      for (const [ecu, p] of msgs) {
        const body = p.subarray(this.proto >= 6 ? 2 : 1);
        for (let i = 0; i + 1 < body.length; i += 2) if (body[i] || body[i + 1]) codes.push({ code: dtcCode(body[i], body[i + 1]), ecu });
      }
      out[key] = codes;
    }
    this.emit(out);
  }

  async drainCmds() {
    while (this.cmds.length) {
      const c = this.cmds.shift();
      if (c.cmd === "raw") {
        const t = String(c.data ?? "").toUpperCase().replaceAll(" ", "");
        if (RAW_OK.test(t)) this.emit({ t: "console", cmd: t, reply: await this.at(t, 5000) });
        else this.emit({ t: "console", cmd: t, reply: ["blocked: only read-only requests (modes 01 02 03 06 07 09 0A, ATRV/ATI/ATDP/ATDPN/ATIGN) are allowed here"] });
      } else if (c.cmd === "dtc") {
        await this.dtcs();
        await this.monitors();
      } else if (c.cmd === "fuel" && (c.fuel in FUELS || c.fuel === "auto")) {
        if (c.fuel === "auto") { this.trip.fuelMode = "auto"; this.trip.fuelReason = FUEL_UNKNOWN; this.trip.detectFuel(this.state, this.ci); }
        else { this.trip.fuel = c.fuel; this.trip.fuelMode = "manual"; this.trip.fuelReason = "set by you"; }
        this.emit(this.trip.summary());
      } else if (c.cmd === "resume") {
        this.resume = c;
      } else if (c.cmd === "trip_reset") {
        const old = this.trip;
        this.trip = new Trip();
        Object.assign(this.trip, { fuel: old.fuel, fuelMode: old.fuelMode, fuelReason: old.fuelReason });
        this.emit(this.trip.summary());
      }
    }
  }

  async poll() {
    this.status("running", "Live");
    this.fails = 0;
    await this.monitors();
    await this.dtcs();
    let tCyc = now(), tVolt = tCyc, tMon = tCyc, tDtc = tCyc, tStat = 0, tSlow = 0;
    let ri = 0, si = 0, cycles = 0;
    for (;;) {
      await this.drainCmds();
      if (this.fast.length) await this.readPids(this.fast);
      if (this.rest.length) await this.readPids(this.rest[ri++ % this.rest.length]);
      if (!this.fast.length && !this.rest.length) await sleep(500);
      cycles++;
      const t = now();
      if (this.slow.length && t - tSlow > 4) { await this.readPids([this.slow[si++ % this.slow.length]]); tSlow = t; }
      if (t - tVolt > 5) { await this.voltage(); tVolt = t; }
      if (t - tMon > 15) { await this.monitors(); tMon = t; }
      if (t - tDtc > 90) { await this.dtcs(); tDtc = t; }
      if (t - tStat > 2) {
        const lat = this.elm.lat.length ? this.elm.lat : [0];
        const span = Math.max(t - tCyc, 0.001);
        this.emit({ t: "stats", rps: Math.round((lat.length / span) * 10) / 10, ms: Math.round((lat.reduce((a, b) => a + b, 0) / lat.length) * 1000),
          cycle_hz: Math.round((cycles / span) * 100) / 100, total: this.elm.count });
        this.emit(this.trip.summary());
        this.elm.lat = []; cycles = 0; tCyc = t; tStat = t;
      }
    }
  }
}
