#!/usr/bin/env python3
"""ELM327-over-BLE bridge.

Connects to a BLE ELM327 adapter (GATT serial), discovers everything the car
exposes over standard OBD-II, polls it continuously and prints JSON lines on
stdout. Reads JSON commands on stdin. Only read-only OBD modes are ever sent.
"""
import asyncio
import json
import os
import re
import sys
import threading
import time

from bleak import BleakClient, BleakScanner

NAME_HINTS = ("OBD", "ELM", "VLINK", "V-LINK", "VEEPEAK", "ICAR", "VIECAR", "KONNWEI")
SERVICE_HINTS = ("0000fff0", "0000ffe0", "000018f0", "e7810a71")
ELM_ERRORS = ("UNABLE TO CONNECT", "CAN ERROR", "BUS INIT", "BUS ERROR", "BUS BUSY",
              "NO DATA", "STOPPED", "BUFFER FULL", "FB ERROR", "DATA ERROR", "LV RESET", "?")
HEX = re.compile(r"^[0-9A-F]+$")
# What the web console may send: read-only AT queries and read-only OBD modes.
RAW_OK = re.compile(r"^(AT(RV|I|DP|DPN|@1|IGN|CS)|(01|02|03|06|07|09|0A)[0-9A-F]{0,6})$")


def emit(obj):
    sys.stdout.write(json.dumps(obj, separators=(",", ":")) + "\n")
    sys.stdout.flush()


def status(state, detail="", **extra):
    emit({"t": "status", "state": state, "detail": detail, **extra, "ts": time.time()})


# ---------------------------------------------------------------- PID table
# pid -> (data length, [(key suffix, name, unit, decode(bytes), min, max)])
def _pct(d): return d[0] * 100 / 255
def _temp(d): return d[0] - 40
def _trim(d): return d[0] * 100 / 128 - 100
def _u16(d): return d[0] * 256 + d[1]


FUEL_SYS = {0: "off", 1: "open loop (cold)", 2: "closed loop", 4: "open loop (load/decel)",
            8: "open loop (fault)", 16: "closed loop (fault)"}
OBD_STD = {1: "OBD-II (CARB)", 2: "OBD (EPA)", 3: "OBD + OBD-II", 4: "OBD-I", 5: "Not OBD compliant",
           6: "EOBD (Europe)", 7: "EOBD + OBD-II", 8: "EOBD + OBD", 9: "EOBD, OBD + OBD-II",
           10: "JOBD", 11: "JOBD + OBD-II", 12: "JOBD + EOBD", 13: "JOBD, EOBD + OBD-II",
           17: "EMD", 18: "EMD+", 19: "HD OBD-C", 20: "HD OBD", 21: "WWH OBD", 23: "HD EOBD-I",
           28: "Brazil OBD Phase 1", 29: "Brazil OBD Phase 2", 30: "KOBD", 31: "IOBD I", 32: "IOBD II",
           33: "HD EOBD-IV"}
FUEL_TYPE = {1: "Gasoline", 2: "Methanol", 3: "Ethanol", 4: "Diesel", 5: "LPG", 6: "CNG", 7: "Propane",
             8: "Electric", 9: "Bifuel gasoline", 13: "Bifuel CNG", 16: "Hybrid gasoline",
             19: "Hybrid diesel", 20: "Hybrid electric"}

PIDS = {
    0x03: (2, [("", "Fuel system status", "", lambda d: FUEL_SYS.get(d[0], f"0x{d[0]:02X}"), None, None)]),
    0x04: (1, [("", "Engine load", "%", _pct, 0, 100)]),
    0x05: (1, [("", "Coolant temperature", "°C", _temp, -40, 130)]),
    0x06: (1, [("", "Short fuel trim B1", "%", _trim, -30, 30)]),
    0x07: (1, [("", "Long fuel trim B1", "%", _trim, -30, 30)]),
    0x08: (1, [("", "Short fuel trim B2", "%", _trim, -30, 30)]),
    0x09: (1, [("", "Long fuel trim B2", "%", _trim, -30, 30)]),
    0x0A: (1, [("", "Fuel pressure", "kPa", lambda d: d[0] * 3, 0, 765)]),
    0x0B: (1, [("", "Intake manifold pressure", "kPa", lambda d: d[0], 0, 255)]),
    0x0C: (2, [("", "Engine speed", "rpm", lambda d: _u16(d) / 4, 0, 7000)]),
    0x0D: (1, [("", "Vehicle speed", "km/h", lambda d: d[0], 0, 220)]),
    0x0E: (1, [("", "Timing advance", "° BTDC", lambda d: d[0] / 2 - 64, -20, 60)]),
    0x0F: (1, [("", "Intake air temperature", "°C", _temp, -40, 100)]),
    0x10: (2, [("", "Mass air flow", "g/s", lambda d: _u16(d) / 100, 0, 200)]),
    0x11: (1, [("", "Throttle position", "%", _pct, 0, 100)]),
    0x1C: (1, [("", "OBD standard", "", lambda d: OBD_STD.get(d[0], f"0x{d[0]:02X}"), None, None)]),
    0x1F: (2, [("", "Run time since start", "s", _u16, None, None)]),
    0x21: (2, [("", "Distance with MIL on", "km", _u16, None, None)]),
    0x22: (2, [("", "Fuel rail pressure (rel.)", "kPa", lambda d: _u16(d) * 0.079, 0, 5200)]),
    0x23: (2, [("", "Fuel rail pressure", "kPa", lambda d: _u16(d) * 10, 0, 200000)]),
    0x2C: (1, [("", "Commanded EGR", "%", _pct, 0, 100)]),
    0x2D: (1, [("", "EGR error", "%", _trim, -100, 100)]),
    0x2E: (1, [("", "Commanded evap purge", "%", _pct, 0, 100)]),
    0x2F: (1, [("", "Fuel level", "%", _pct, 0, 100)]),
    0x30: (1, [("", "Warm-ups since codes cleared", "", lambda d: d[0], None, None)]),
    0x31: (2, [("", "Distance since codes cleared", "km", _u16, None, None)]),
    0x32: (2, [("", "Evap system vapor pressure", "Pa",
                lambda d: (_u16(d) - 65536 if d[0] & 0x80 else _u16(d)) / 4, -8192, 8192)]),
    0x33: (1, [("", "Barometric pressure", "kPa", lambda d: d[0], 60, 110)]),
    0x42: (2, [("", "Control module voltage", "V", lambda d: _u16(d) / 1000, 9, 16)]),
    0x43: (2, [("", "Absolute load", "%", lambda d: _u16(d) * 100 / 255, 0, 200)]),
    0x44: (2, [("", "Commanded lambda", "λ", lambda d: _u16(d) / 32768, 0.5, 1.5)]),
    0x45: (1, [("", "Relative throttle position", "%", _pct, 0, 100)]),
    0x46: (1, [("", "Ambient air temperature", "°C", _temp, -40, 60)]),
    0x47: (1, [("", "Throttle position B", "%", _pct, 0, 100)]),
    0x48: (1, [("", "Throttle position C", "%", _pct, 0, 100)]),
    0x49: (1, [("", "Accelerator pedal D", "%", _pct, 0, 100)]),
    0x4A: (1, [("", "Accelerator pedal E", "%", _pct, 0, 100)]),
    0x4B: (1, [("", "Accelerator pedal F", "%", _pct, 0, 100)]),
    0x4C: (1, [("", "Commanded throttle", "%", _pct, 0, 100)]),
    0x4D: (2, [("", "Time run with MIL on", "min", _u16, None, None)]),
    0x4E: (2, [("", "Time since codes cleared", "min", _u16, None, None)]),
    0x51: (1, [("", "Fuel type", "", lambda d: FUEL_TYPE.get(d[0], f"0x{d[0]:02X}"), None, None)]),
    0x52: (1, [("", "Ethanol fuel", "%", _pct, 0, 100)]),
    0x59: (2, [("", "Fuel rail pressure (abs.)", "kPa", lambda d: _u16(d) * 10, 0, 200000)]),
    0x5A: (1, [("", "Relative accelerator pedal", "%", _pct, 0, 100)]),
    0x5B: (1, [("", "Hybrid battery remaining", "%", _pct, 0, 100)]),
    0x5C: (1, [("", "Engine oil temperature", "°C", _temp, -40, 150)]),
    0x5D: (2, [("", "Fuel injection timing", "°", lambda d: _u16(d) / 128 - 210, -210, 302)]),
    0x5E: (2, [("", "Engine fuel rate", "L/h", lambda d: _u16(d) / 20, 0, 60)]),
    0x61: (1, [("", "Driver demand torque", "%", lambda d: d[0] - 125, -125, 130)]),
    0x62: (1, [("", "Actual engine torque", "%", lambda d: d[0] - 125, -125, 130)]),
    0x63: (2, [("", "Engine reference torque", "Nm", _u16, None, None)]),
}
for i in range(8):  # narrowband O2 sensors
    b, s = i // 4 + 1, i % 4 + 1
    PIDS[0x14 + i] = (2, [("v", f"O2 sensor B{b}S{s} voltage", "V", lambda d: d[0] / 200, 0, 1.275),
                          ("t", f"O2 sensor B{b}S{s} trim", "%",
                           lambda d: None if d[1] == 0xFF else d[1] * 100 / 128 - 100, -30, 30)])
for i in range(8):  # wideband O2 sensors
    PIDS[0x24 + i] = (4, [("l", f"O2 sensor {i + 1} lambda", "λ", lambda d: _u16(d) / 32768, 0.5, 1.5),
                          ("v", f"O2 sensor {i + 1} voltage", "V", lambda d: _u16(d[2:]) / 8192, 0, 8)])
    PIDS[0x34 + i] = (4, [("l", f"O2 sensor {i + 1} lambda", "λ", lambda d: _u16(d) / 32768, 0.5, 1.5),
                          ("c", f"O2 sensor {i + 1} current", "mA", lambda d: _u16(d[2:]) / 256 - 128, -128, 128)])
for i, n in enumerate(("B1S1", "B2S1", "B1S2", "B2S2")):
    PIDS[0x3C + i] = (2, [("", f"Catalyst temperature {n}", "°C", lambda d: _u16(d) / 10 - 40, -40, 1000)])

SKIP_LIVE = {0x00, 0x01, 0x02, 0x13, 0x1D, 0x20, 0x40, 0x41, 0x60, 0x80, 0xA0, 0xC0, 0xE0}
FAST_ORDER = [0x0C, 0x0D, 0x11, 0x0B, 0x49, 0x04, 0x10, 0x0E]
SLOW = {0x1C, 0x1F, 0x21, 0x30, 0x31, 0x33, 0x46, 0x4D, 0x4E, 0x51, 0x2F, 0x63}

SI_TESTS = ["Catalyst", "Heated catalyst", "Evaporative system", "Secondary air", "A/C refrigerant",
            "O2 sensor", "O2 sensor heater", "EGR / VVT"]
CI_TESTS = ["NMHC catalyst", "NOx / SCR", None, "Boost pressure", None, "Exhaust gas sensor",
            "PM filter", "EGR / VVT"]

WMI = {"MAJ": "Ford India", "MA1": "Mahindra", "MA3": "Maruti Suzuki", "MAL": "Hyundai India",
       "MAT": "Tata Motors", "MBH": "Suzuki India (Nissan)", "MBJ": "Toyota Kirloskar", "MAK": "Honda Cars India",
       "MEX": "Škoda / VW India", "MEE": "Renault India", "MDH": "Nissan India", "MZB": "Kia India",
       "WF0": "Ford Germany", "WVW": "Volkswagen", "WAU": "Audi", "WBA": "BMW", "WDB": "Mercedes-Benz",
       "1FA": "Ford USA", "1HG": "Honda USA", "JTD": "Toyota", "JHM": "Honda", "KMH": "Hyundai",
       "VF1": "Renault", "ZFA": "Fiat", "SAL": "Land Rover", "TMB": "Škoda"}
YEAR_CODES = "ABCDEFGHJKLMNPRSTVWXY123456789"
REGION = [("AH", "Africa"), ("JR", "Asia"), ("SZ", "Europe"), ("15", "North America"),
          ("67", "Oceania"), ("89", "South America")]


def decode_vin(vin):
    out = {"wmi": vin[:3], "maker": WMI.get(vin[:3]), "serial": vin[11:]}
    for (a, b), name in REGION:
        if a <= vin[0] <= b:
            out["region"] = name
    if vin[0] == "M":
        out["region"] = "Asia (India)" if "A" <= vin[1] <= "E" else "Asia"

    def yr(c):
        if c not in YEAR_CODES:
            return None
        y = 2010 + YEAR_CODES.index(c)  # 30-year cycle; assume the 2010-2039 one
        return y if y <= time.gmtime().tm_year + 1 else y - 30
    # Ford Europe/India puts the build-year code in position 11 instead of 10.
    if vin[:3] in ("MAJ", "WF0"):
        out["year"], out["year_note"] = yr(vin[10]), "Ford build-year code (VIN position 11)"
    else:
        out["year"], out["year_note"] = yr(vin[9]), "model-year code (VIN position 10)"
    return out


def dtc_code(b1, b2):
    return "PCBU"[b1 >> 6] + f"{(b1 >> 4) & 3}{b1 & 0xF:X}{b2:02X}"


# ---------------------------------------------------------------- ELM link
PROTO_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "logs", "protocol")


def saved_proto():
    try:
        with open(PROTO_FILE) as f:
            v = f.read().strip()
        return v if re.fullmatch(r"[1-9A-C]", v) else None
    except OSError:
        return None


def save_proto(v):
    try:
        if v:
            os.makedirs(os.path.dirname(PROTO_FILE), exist_ok=True)
            with open(PROTO_FILE, "w") as f:
                f.write(v)
        elif os.path.exists(PROTO_FILE):
            os.remove(PROTO_FILE)
    except OSError:
        pass


class Elm:
    def __init__(self, client, wchar, write_with_response):
        self.client, self.wchar, self.wresp = client, wchar, write_with_response
        self.buf = bytearray()
        self.prompt = asyncio.Event()
        self.lat = []  # recent request latencies (s)
        self.count = 0
        self.timed_out = False

    def on_notify(self, _, data):
        self.buf.extend(data)
        if b">" in data:
            self.prompt.set()

    async def cmd(self, text, timeout=3.0):
        self.buf.clear()
        self.prompt.clear()
        t0 = time.time()
        emit({"t": "raw", "ts": t0, "dir": "tx", "data": text})
        await self.client.write_gatt_char(self.wchar, (text + "\r").encode(), response=self.wresp)
        self.timed_out = False
        try:
            await asyncio.wait_for(self.prompt.wait(), timeout)
        except asyncio.TimeoutError:
            self.timed_out = True
            await asyncio.sleep(0.5)
        dt = time.time() - t0
        lines = [l.strip() for l in bytes(self.buf).decode("latin1").replace(">", "").split("\r")]
        lines = [l for l in lines if l and l != text]
        emit({"t": "raw", "ts": time.time(), "dir": "rx", "ms": round(dt * 1000),
              "data": " | ".join(lines) if lines else ("(timeout)" if self.timed_out else "")})
        self.lat.append(dt)
        self.count += 1
        return lines


class Trip:
    FUELS = {"petrol": (14.7, 745.0), "diesel": (14.5, 832.0)}

    def __init__(self):
        self.fuel = "petrol"
        self.fuel_mode = "auto"   # "auto" or "manual"
        self.fuel_reason = "assumed until the car gives a clue"
        self.t_speed = self.t_fuel = None
        self.dist = self.fuel_l = 0.0
        self.run_s = self.idle_s = 0.0
        self.max_speed = self.max_rpm = 0.0
        self.prev_speed = None
        self.accel = 0.0
        self.lph = None
        self.started = time.time()

    def detect_fuel(self, state, compression_ignition):
        """Work out petrol vs diesel from whatever the car exposes."""
        if self.fuel_mode != "auto":
            return
        reported = str(state.get("51", ""))
        rail = state.get("23") or state.get("59")
        rpm = state.get("0C") or 0
        if "Diesel" in reported or "Gasoline" in reported:
            fuel, why = ("diesel" if "Diesel" in reported else "petrol"), f"ECU reports fuel type: {reported}"
        elif compression_ignition:
            fuel, why = "diesel", "ECU reports a compression-ignition engine"
        elif rail and 0 < rpm < 1200 and rail > 15000:
            # petrol direct injection idles at 30-60 bar; common-rail diesel at 200+ bar
            fuel, why = "diesel", f"fuel rail at {rail / 100:.0f} bar at idle, which only a common-rail diesel does"
        elif self.fuel == "diesel":
            return  # keep an earlier diesel verdict (rail pressure is only judged at idle)
        elif rail and 0 < rpm < 1200:
            fuel, why = "petrol", f"fuel rail at {rail / 100:.0f} bar at idle"
        else:
            return
        self.fuel, self.fuel_reason = fuel, why

    def update(self, vals, now, state):
        out = {}
        if "5E" in vals:
            self.lph = vals["5E"]
        elif "10" in vals:
            afr, dens = self.FUELS[self.fuel]
            self.lph = vals["10"] / afr / dens * 3600
        if ("10" in vals or "5E" in vals) and self.lph is not None:
            rpm = state.get("0C")
            if rpm is not None and rpm < 1:
                self.lph = 0.0
            if self.t_fuel and now - self.t_fuel < 5:
                self.fuel_l += self.lph * (now - self.t_fuel) / 3600
            self.t_fuel = now
            out["x_lph"] = round(self.lph, 3)
        if "0C" in vals:
            self.max_rpm = max(self.max_rpm, vals["0C"])
        if "0D" in vals:
            v = vals["0D"]
            if self.t_speed and now - self.t_speed < 5:
                dt = now - self.t_speed
                self.dist += v * dt / 3600
                if (state.get("0C") or 0) > 0:
                    self.run_s += dt
                    if v < 1:
                        self.idle_s += dt
                a = (v - self.prev_speed) / 3.6 / dt
                self.accel = 0.5 * self.accel + 0.5 * a
                out["x_accel"] = round(self.accel, 2)
            self.t_speed, self.prev_speed = now, v
            self.max_speed = max(self.max_speed, v)
            if self.lph is not None:
                out["x_kmpl"] = round(v / self.lph, 2) if self.lph > 0.05 and v > 0 else None
        if "0B" in vals and state.get("33") is not None:
            out["x_boost"] = vals["0B"] - state["33"]
        return out

    def summary(self):
        return {"t": "trip", "fuel": self.fuel, "fuel_mode": self.fuel_mode, "fuel_reason": self.fuel_reason,
                "dist_km": round(self.dist, 3),
                "fuel_l": round(self.fuel_l, 4),
                "avg_kmpl": round(self.dist / self.fuel_l, 2) if self.fuel_l > 0.005 and self.dist > 0.05 else None,
                "avg_speed": round(self.dist / (self.run_s / 3600), 1) if self.run_s > 10 else None,
                "run_s": round(self.run_s), "idle_s": round(self.idle_s),
                "max_speed": self.max_speed, "max_rpm": self.max_rpm,
                "session_s": round(time.time() - self.started)}


class EcuLost(Exception):
    pass


class Bridge:
    def __init__(self):
        self.cmds = asyncio.Queue()
        self.trip = Trip()
        self.elm = None
        self.proto = 6
        self.state = {}
        self.ci = False
        self.fails = 0
        self.volts = 0.0
        self.locked = None
        self.resume = None

    # ------------------------------------------------------------ parsing
    def parse(self, lines):
        """ELM lines (headers on, spaces off) -> [(ecu, payload bytes)]."""
        can = self.proto >= 6
        idlen = 3 if self.proto in (6, 8, 11) else 8
        done, partial = [], {}
        for ln in lines:
            ln = ln.replace(" ", "")
            if not HEX.match(ln) or len(ln) % 2 != (idlen % 2 if can else 0):
                continue
            if can:
                if len(ln) < idlen + 4:
                    continue
                ecu, d = ln[:idlen], bytes.fromhex(ln[idlen:])
                kind = d[0] >> 4
                if kind == 0:
                    done.append((ecu, d[1:1 + (d[0] & 0xF)]))
                elif kind == 1:
                    partial[ecu] = [((d[0] & 0xF) << 8) | d[1], bytearray(d[2:])]
                elif kind == 2 and ecu in partial:
                    partial[ecu][1].extend(d[1:])
            else:
                d = bytes.fromhex(ln)
                if len(d) > 4:
                    done.append((f"{d[2]:02X}", d[3:-1]))
        for ecu, (total, data) in partial.items():
            done.append((ecu, bytes(data[:total])))
        return done

    async def obd(self, text, timeout=2.5):
        lines = await self.elm.cmd(text, timeout)
        msgs = self.parse(lines)
        want = int(text[:2], 16) + 0x40
        return [(e, p) for e, p in msgs if p and p[0] == want], " ".join(lines)

    # ------------------------------------------------------------ BLE
    async def find_device(self):
        addr = os.environ.get("OBD_ADDR")
        status("scanning", "Looking for the BLE OBD adapter…")
        if addr:
            return await BleakScanner.find_device_by_address(addr, timeout=10)
        found = await BleakScanner.discover(timeout=6, return_adv=True)
        best = None
        for d, adv in found.values():
            name = (adv.local_name or d.name or "").upper()
            hit = any(h in name for h in NAME_HINTS)
            svc = any(u.lower().startswith(SERVICE_HINTS) for u in adv.service_uuids)
            score = (2 if hit else 0) + (1 if svc else 0)
            if score and (best is None or (score, adv.rssi) > best[0]):
                best = ((score, adv.rssi), d, adv)
        if best:
            self.rssi = best[2].rssi
            return best[1]
        return None

    @staticmethod
    def pick_chars(client):
        notify = write = None
        for svc in client.services:
            if svc.uuid.lower().startswith(("00001800", "00001801", "0000180a")):
                continue
            for ch in svc.characteristics:
                p = ch.properties
                can_w = "write" in p or "write-without-response" in p
                if notify is None and ("notify" in p or "indicate" in p):
                    notify = ch
                    if can_w:
                        write = ch
                if write is None and can_w:
                    write = ch
            if notify and write:
                break
        return notify, write

    # ------------------------------------------------------------ session
    async def run(self):
        while True:
            try:
                await self.session()
            except Exception as e:  # BLE drop, adapter unplugged, …
                status("disconnected", f"{type(e).__name__}: {e}")
            await asyncio.sleep(3)

    async def session(self):
        self.rssi = None
        dev = await self.find_device()
        if not dev:
            status("scanning", "Adapter not found — is it plugged in and powered? Retrying…")
            return
        status("connecting", f"Connecting to {dev.name or dev.address}…")
        async with BleakClient(dev, timeout=15) as client:
            notify, write = self.pick_chars(client)
            if not notify or not write:
                status("error", "No serial-style GATT characteristics on this device")
                return
            self.elm = Elm(client, write, "write-without-response" not in write.properties)
            await client.start_notify(notify, self.elm.on_notify)
            self.ble = {"name": dev.name, "address": dev.address, "rssi": self.rssi, "mtu": client.mtu_size,
                        "notify_char": notify.uuid, "write_char": write.uuid}
            status("init", "Initialising ELM327…")
            await self.elm.cmd("ATZ", 5)
            # Pin the adapter to the car's known protocol. On automatic, the ELM327
            # re-runs its protocol search on every unanswered request (ignition off),
            # transmitting at bus speeds the car doesn't use.
            self.locked = saved_proto()
            for c in ("ATE0", "ATL0", "ATS0", "ATH1", "ATAT1", f"ATSP{self.locked or '0'}"):
                await self.elm.cmd(c)
            ident = (await self.elm.cmd("ATI") or ["?"])[0]
            desc = (await self.elm.cmd("AT@1") or ["?"])[0]
            self.ble.update(elm=ident, description=desc)
            emit({"t": "adapter", **self.ble})
            paused = ""
            while True:
                await self.wait_for_ecu(paused)
                try:
                    await self.discover()
                    await self.poll()
                except EcuLost:
                    paused = "The car stopped answering — ignition off? Tap Connect to car when it's back on."

    # One attempt per request. A silent car (ignition off) is never probed in a
    # loop: the bridge goes quiet until the user asks again. Only the battery
    # voltage keeps updating, which the adapter measures without touching the car.
    async def wait_for_ecu(self, paused=""):
        while True:
            if not paused:
                await self.voltage()
                status("init", "Contacting the car…" if self.locked else "Searching for the car's protocol…")
                msgs, txt = await self.obd("0100", 15)
                if msgs:
                    return
                paused = (f"No reply from the car ({txt or 'timeout'}). "
                          "Turn the ignition on, then tap Connect to car.")
            status("paused", paused, pinned=bool(self.locked))
            c = await self.wait_resume()
            if c.get("search") and self.locked:  # a different car: search once
                await self.elm.cmd("ATSP0")
                self.locked = None
                save_proto(None)
            paused = ""

    async def wait_resume(self):
        self.resume = None
        t = 0
        while True:
            await self.drain_cmds()
            if self.resume:
                r, self.resume = self.resume, None
                return r
            if t % 20 == 0:
                await self.voltage()
            t += 1
            await asyncio.sleep(0.25)

    async def voltage(self):
        r = await self.elm.cmd("ATRV")
        m = re.search(r"([\d.]+)V", " ".join(r))
        if m:
            self.volts = float(m.group(1))
            emit({"t": "voltage", "v": self.volts, "ts": time.time()})

    async def discover(self):
        status("init", "Discovering what the car supports…")
        n = (await self.elm.cmd("ATDPN") or ["6"])[0].lstrip("A")
        self.proto = int(n, 16) if HEX.match(n) else 6
        pin = f"{self.proto:X}"
        if self.locked != pin and re.fullmatch(r"[1-9A-C]", pin):
            await self.elm.cmd(f"ATSP{pin}")
            self.locked = pin
            save_proto(pin)
        pname = " ".join(await self.elm.cmd("ATDP")).replace("AUTO,", "").strip()
        emit({"t": "adapter", **self.ble, "protocol": pname, "protocol_num": self.proto})

        # supported mode-01 PIDs, per ECU
        ecus, supported, base = {}, set(), 0
        while base <= 0xE0:
            msgs, _ = await self.obd(f"01{base:02X}")
            more = False
            for ecu, p in msgs:
                if len(p) < 6 or p[1] != base:
                    continue
                bits = int.from_bytes(p[2:6], "big")
                pids = [base + i + 1 for i in range(32) if bits & (1 << (31 - i))]
                ecus.setdefault(ecu, set()).update(pids)
                supported.update(pids)
                more |= bool(bits & 1)
            if not more:
                break
            base += 0x20
        self.supported = supported

        veh = {"t": "vehicle", "ecus": {e: sorted(f"{p:02X}" for p in s) for e, s in ecus.items()},
               "supported": [{"pid": f"{p:02X}", "name": PIDS[p][1][0][1] if p in PIDS else None}
                             for p in sorted(supported)]}
        # mode 09 vehicle information
        msgs, _ = await self.obd("0900")
        info = set()
        for _, p in msgs:
            if len(p) >= 6:
                bits = int.from_bytes(p[2:6], "big")
                info |= {i + 1 for i in range(32) if bits & (1 << (31 - i))}
        veh["info_supported"] = sorted(f"{i:02X}" for i in info)

        def text(b):
            return "".join(chr(c) for c in b if 32 <= c < 127).strip()
        if 0x02 in info or not info:
            msgs, _ = await self.obd("0902", 5)
            if msgs:
                if self.proto >= 6:
                    vin = text(msgs[0][1][3:])
                else:
                    vin = text(b"".join(p[3:] for _, p in msgs))
                if len(vin) >= 17:
                    vin = vin[-17:]
                    veh["vin"], veh["vin_info"] = vin, decode_vin(vin)
        if 0x04 in info:
            msgs, _ = await self.obd("0904", 5)
            cals = []
            for ecu, p in msgs:
                body = p[3:] if self.proto >= 6 else p[3:]
                cals += [{"ecu": ecu, "id": text(body[i:i + 16])} for i in range(0, len(body), 16)]
            veh["cal_ids"] = [c for c in cals if c["id"]]
        if 0x06 in info:
            msgs, _ = await self.obd("0906", 5)
            veh["cvns"] = [{"ecu": e, "cvn": p[3:][i:i + 4].hex().upper()}
                           for e, p in msgs for i in range(0, len(p) - 3, 4)]
        if 0x0A in info:
            msgs, _ = await self.obd("090A", 5)
            veh["ecu_names"] = [{"ecu": e, "name": text(p[3:])} for e, p in msgs]
        emit(veh)

        # live PID plan
        live = [p for p in sorted(supported) if p not in SKIP_LIVE]
        fast = [p for p in FAST_ORDER if p in live][:3]
        rest = [p for p in live if p not in fast and p not in SLOW]
        self.slow = [p for p in live if p in SLOW]
        fields = []
        for p in live:
            if p in PIDS:
                for suf, name, unit, _, lo, hi in PIDS[p][1]:
                    fields.append({"key": f"{p:02X}{suf}", "pid": f"{p:02X}", "name": name, "unit": unit,
                                   "min": lo, "max": hi})
            else:
                fields.append({"key": f"{p:02X}", "pid": f"{p:02X}", "name": f"PID 0x{p:02X} (not decoded)",
                               "unit": "hex", "min": None, "max": None})
        if 0x10 in supported or 0x5E in supported:
            fields.append({"key": "x_lph", "name": "Fuel rate", "unit": "L/h", "min": 0, "max": 20, "derived": True})
            if 0x0D in supported:
                fields.append({"key": "x_kmpl", "name": "Instant economy", "unit": "km/L", "min": 0, "max": 40,
                               "derived": True})
        if 0x0D in supported:
            fields.append({"key": "x_accel", "name": "Acceleration", "unit": "m/s²", "min": -6, "max": 6,
                           "derived": True})
        if 0x0B in supported and 0x33 in supported:
            fields.append({"key": "x_boost", "name": "Boost", "unit": "kPa", "min": -100, "max": 150,
                           "derived": True})
        emit({"t": "meta", "fields": fields})

        # how many PIDs can go in one request? (CAN only; this varies by adapter/ECU)
        self.group = 1
        known = [p for p in fast + rest if p in PIDS]
        if self.proto >= 6:
            for n in (3, 2):
                if len(known) >= n:
                    got = await self.read_pids(known[:n], timeout=1.5)
                    if len(got) == n:
                        self.group = n
                        break
        self.fast = fast
        self.rest = [rest[i:i + self.group] for i in range(0, len(rest), self.group)]
        # undecoded PIDs have unknown length, so they must travel alone
        self.rest = [c for ch in self.rest for c in ([ch] if all(p in PIDS for p in ch) else [[p] for p in ch])]
        emit({"t": "plan", "group": self.group, "fast": [f"{p:02X}" for p in fast],
              "rotating": [[f"{p:02X}" for p in c] for c in self.rest],
              "slow": [f"{p:02X}" for p in self.slow]})

    async def read_pids(self, pids, timeout=1.0):
        """Request up to `group` PIDs, decode, emit. Returns set of PIDs answered."""
        msgs, txt = await self.obd("01" + "".join(f"{p:02X}" for p in pids), timeout)
        now, vals, got = time.time(), {}, set()
        for ecu, p in sorted(msgs):
            i = 1
            while i < len(p):
                pid = p[i]
                if pid not in pids or pid in got:
                    break
                if pid in PIDS:
                    n, flds = PIDS[pid]
                    d = p[i + 1:i + 1 + n]
                    if len(d) < n:
                        break
                    for suf, _, _, fn, _, _ in flds:
                        v = fn(d)
                        vals[f"{pid:02X}{suf}"] = round(v, 3) if isinstance(v, float) else v
                    i += 1 + n
                else:
                    vals[f"{pid:02X}"] = p[i + 1:].hex().upper()
                    i = len(p)
                got.add(pid)
        if vals:
            self.state.update(vals)
            self.trip.detect_fuel(self.state, self.ci)
            vals.update(self.trip.update(vals, now, self.state))
            emit({"t": "data", "ts": now, "v": vals})
            self.fails = 0
        else:
            self.fails += 1
            if self.fails >= 6:
                raise EcuLost(txt)
        return got

    async def monitors(self):
        msgs, _ = await self.obd("0101")
        for ecu, p in msgs:
            if len(p) < 6:
                continue
            a, b, c, d = p[2:6]
            ci = self.ci = bool(b & 0x08)
            tests = [{"name": n, "complete": not b & (1 << (i + 4))}
                     for i, n in enumerate(("Misfire", "Fuel system", "Components")) if b & (1 << i)]
            tests += [{"name": n, "complete": not d & (1 << i)}
                      for i, n in enumerate(CI_TESTS if ci else SI_TESTS) if n and c & (1 << i)]
            emit({"t": "monitors", "ecu": ecu, "mil": bool(a & 0x80), "dtc_count": a & 0x7F,
                  "ignition": "compression (diesel)" if ci else "spark", "tests": tests, "ts": time.time()})
            break

    async def dtcs(self):
        out = {"t": "dtcs", "ts": time.time()}
        for mode, key in (("03", "stored"), ("07", "pending"), ("0A", "permanent")):
            msgs, txt = await self.obd(mode, 3)
            if not msgs:
                out[key] = None if ("7F" in txt or mode == "0A") else []
                continue
            codes = []
            for ecu, p in msgs:
                body = p[2:] if self.proto >= 6 else p[1:]
                for i in range(0, len(body) - 1, 2):
                    if body[i] or body[i + 1]:
                        codes.append({"code": dtc_code(body[i], body[i + 1]), "ecu": ecu})
            out[key] = codes
        emit(out)

    async def drain_cmds(self):
        while not self.cmds.empty():
            try:
                c = json.loads(self.cmds.get_nowait())
            except ValueError:
                continue
            kind = c.get("cmd")
            if kind == "raw":
                text = str(c.get("data", "")).upper().replace(" ", "")
                if RAW_OK.match(text):
                    lines = await self.elm.cmd(text, 5)
                    emit({"t": "console", "cmd": text, "reply": lines})
                else:
                    emit({"t": "console", "cmd": text, "reply": ["blocked: only read-only requests "
                          "(modes 01 02 03 06 07 09 0A, ATRV/ATI/ATDP/ATDPN/ATIGN) are allowed here"]})
            elif kind == "dtc":
                await self.dtcs()
                await self.monitors()
            elif kind == "fuel" and (c.get("fuel") in Trip.FUELS or c.get("fuel") == "auto"):
                if c["fuel"] == "auto":
                    self.trip.fuel_mode, self.trip.fuel_reason = "auto", "assumed until the car gives a clue"
                    self.trip.detect_fuel(self.state, self.ci)
                else:
                    self.trip.fuel, self.trip.fuel_mode, self.trip.fuel_reason = c["fuel"], "manual", "set by you"
                emit(self.trip.summary())
            elif kind == "resume":
                self.resume = c
            elif kind == "trip_reset":
                old = self.trip
                self.trip = Trip()
                self.trip.fuel, self.trip.fuel_mode, self.trip.fuel_reason = old.fuel, old.fuel_mode, old.fuel_reason
                emit(self.trip.summary())

    async def poll(self):
        status("running", "Live")
        self.fails = 0
        await self.monitors()
        await self.dtcs()
        t_cyc = time.time()
        t_volt = t_mon = t_dtc = t_cyc
        t_stat = t_slow = 0.0
        ri = si = cycles = 0
        while True:
            await self.drain_cmds()
            if self.fast:
                await self.read_pids(self.fast)
            if self.rest:
                await self.read_pids(self.rest[ri % len(self.rest)])
                ri += 1
            cycles += 1
            now = time.time()
            if self.slow and now - t_slow > 4:
                await self.read_pids([self.slow[si % len(self.slow)]])
                si += 1
                t_slow = now
            if now - t_volt > 5:
                await self.voltage()
                t_volt = now
            if now - t_mon > 15:
                await self.monitors()
                t_mon = now
            if now - t_dtc > 90:
                await self.dtcs()
                t_dtc = now
            if now - t_stat > 2:
                lat = self.elm.lat or [0]
                emit({"t": "stats", "rps": round(len(lat) / (now - t_cyc), 1),
                      "ms": round(sum(lat) / len(lat) * 1000), "cycle_hz": round(cycles / (now - t_cyc), 2),
                      "total": self.elm.count})
                emit(self.trip.summary())
                self.elm.lat, cycles, t_cyc, t_stat = [], 0, now, now


def stdin_reader(loop, q):
    for line in sys.stdin:
        loop.call_soon_threadsafe(q.put_nowait, line)
    os._exit(0)  # parent went away


async def main():
    b = Bridge()
    threading.Thread(target=stdin_reader, args=(asyncio.get_running_loop(), b.cmds), daemon=True).start()
    await b.run()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
