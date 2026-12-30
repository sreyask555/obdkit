# obdkit

A live dashboard for your car, read through a Bluetooth LE ELM327 OBD-II adapter.

A small Python bridge talks to the adapter, a Bun server streams the readings to the browser, and the page shows them as they arrive. Everything runs on your own machine.

## What it shows

- **Live sensors** — every standard reading the car exposes (engine speed, speed, temperatures, pressures, air flow and so on), each with a two-minute trend line and its range.
- **Calculated values** — fuel rate, instant economy and acceleration, plus trip totals: distance, running and idling time, averages and peaks.
- **Vehicle** — VIN, manufacturer and build year, calibration ID, and which control units answer.
- **Diagnostics** — check-engine light, stored and pending fault codes, and self-test readiness.
- **Raw traffic** — every command and reply exchanged with the adapter, with a console for sending your own read-only requests.

The car decides how much there is to see. obdkit asks the car which readings it supports and shows all of them; some cars expose a dozen, others several dozen.

## Requirements

- A Bluetooth LE ELM327 adapter (the kind that works with iPhones). Classic-Bluetooth-only adapters are not supported.
- [Bun](https://bun.sh)
- Python 3.10 or newer
- Developed and tested on macOS. The Bluetooth library ([bleak](https://github.com/hbldh/bleak)) also supports Linux and Windows, but those are untested here.

## Setup

```sh
git clone https://github.com/sreyask555/obdkit.git
cd obdkit
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

The virtual environment must be at `.venv` in the project folder; the server starts the bridge from there.

## Run

1. Plug the adapter into the car's OBD-II port and turn the ignition on.
2. Start the server:

   ```sh
   bun server.ts
   ```

3. Open <http://localhost:3327>.

The adapter is found automatically by its name and Bluetooth service. On macOS, the first run asks for Bluetooth permission for your terminal app; allow it. Do not pair the adapter in system Bluetooth settings, and close any phone app that is connected to it, since the adapter accepts one connection at a time.

If the adapter drops or the ignition is switched off, the live readings fall to zero and the bridge keeps retrying until the car is back.

### Options

| Variable   | Default | Purpose                                                          |
| ---------- | ------- | ---------------------------------------------------------------- |
| `PORT`     | `3327`  | Port the dashboard is served on.                                 |
| `OBD_ADDR` | unset   | Connect to this Bluetooth address instead of scanning by name.   |

## Install as an app

In Chrome or Edge the page offers to install itself; the installed app opens in its own window. On iPhone and iPad, use Share → Add to Home Screen.

The server listens on `127.0.0.1` only, so the dashboard is reachable from the machine running it and not from other devices on the network.

## Safety

obdkit only reads. The bridge sends standard read-only OBD requests (modes 01, 02, 03, 06, 07, 09 and 0A) and a few adapter queries, and the console in the page is limited to the same list. It cannot clear fault codes or write anything to the car.

Do not watch the dashboard while driving.

## Limits

- **Refresh rate.** Each request over Bluetooth LE takes roughly 150 ms, so the fastest readings update about three times a second and the rest more slowly.
- **Fuel figures are estimates.** Unless the car reports fuel flow directly, fuel rate and economy are derived from air flow. That is reasonable for petrol engines and reads high for diesels.
- **Fuel type detection.** Petrol or diesel is taken from the car when it says so, and otherwise inferred from fuel rail pressure at idle. You can override it in the Trip section.
- **Standard data only.** Manufacturer-specific readings and passive bus sniffing are not supported.

## Logs

Every reading is appended to `logs/session-<timestamp>.jsonl`, one file per server start. These files contain your VIN and are excluded from git.

## Layout

```
bridge/obd_bridge.py   Bluetooth link, ELM327 protocol, decoding, polling
server.ts              Runs the bridge, WebSocket feed, static files, logging
public/                Dashboard page, icons, font, manifest, service worker
```

## Running without the Python bridge

The whole OBD engine also exists in JavaScript (`public/obd/engine.js`), so the page can talk to the adapter itself.

- **Chrome or Edge (Android, macOS, Windows, Linux):** open the page with `?direct` (or host `public/` as a static site), then click **Connect adapter**. Uses Web Bluetooth. `bun run web` serves the page without starting the Python bridge.
- **iPhone / iPad:** browsers there have no Web Bluetooth, so the same page is wrapped in a Capacitor app that uses native Bluetooth (`public/obd/capacitor-ble.js`).

```sh
bun install
bun run ios:sync     # copy public/ into the iOS project
bun run ios:open     # open in Xcode, pick your team under Signing, run on your phone
```

Run `bun run ios:sync` again after changing anything in `public/`.
