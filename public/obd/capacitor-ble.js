// Native Bluetooth transport for the obdkit engine, used inside the Capacitor
// app (iPhone/iPad, where browsers have no Web Bluetooth). Talks to the
// @capacitor-community/bluetooth-le plugin through the bridge Capacitor injects,
// so the page needs no bundler.

const SERVICES = ["fff0", "ffe0", "18f0", "e7810a71-73ae-499d-8c15-faa9aef0c3f2", "49535343-fe7d-4ae5-8fa9-9fafd205e455"];
const NAME_HINTS = ["OBD", "ELM", "LINK", "VEEPEAK", "ICAR", "VIECAR", "KONNWEI"];
const SCAN_MS = 6000;

const plugin = () => window.Capacitor?.Plugins?.BluetoothLe;
const short = (uuid) => { const u = uuid.toLowerCase(); return /^0000[0-9a-f]{4}-0000-1000-8000-00805f9b34fb$/.test(u) ? u.slice(4, 8) : u; };
const toHex = (bytes) => Array.from(bytes, (b) => b.toString(16).padStart(2, "0")).join("");
const fromHex = (hex) => Uint8Array.from((hex.match(/[0-9a-f]{2}/gi) || []).map((h) => parseInt(h, 16)));

function looksLikeAdapter(r) {
  const name = (r.localName || r.device?.name || "").toUpperCase();
  return NAME_HINTS.some((h) => name.includes(h)) || (r.uuids || []).some((u) => SERVICES.includes(short(u)));
}

export class CapacitorBleTransport {
  static get supported() { return !!plugin(); }

  /** Find the adapter: scan briefly and take the first one that looks like an
   *  OBD adapter; if none shows up, fall back to the system device picker. */
  static async request() {
    const ble = plugin();
    await ble.initialize();
    let found = null, listener = null;
    try {
      found = await new Promise(async (resolve, reject) => {
        const timer = setTimeout(() => resolve(null), SCAN_MS);
        try {
          listener = await ble.addListener("onScanResult", (r) => {
            if (looksLikeAdapter(r)) { clearTimeout(timer); resolve({ ...r.device, name: r.localName || r.device.name }); }
          });
          await ble.requestLEScan({ allowDuplicates: false });
        } catch (e) { clearTimeout(timer); reject(e); }
      });
    } finally {
      await listener?.remove();
      await ble.stopLEScan().catch(() => {});
    }
    return new CapacitorBleTransport(found || await ble.requestDevice({}));
  }

  constructor(device) {
    this.id = device.deviceId;
    this.onData = () => {};
    this.onDisconnect = () => {};
    this.listeners = [];
    this.info = { name: device.name || "OBD adapter", address: device.deviceId, via: "Capacitor Bluetooth" };
  }

  async connect() {
    const ble = plugin(), deviceId = this.id;
    await this.dropListeners();
    this.listeners.push(await ble.addListener(`disconnected|${deviceId}`, () => this.onDisconnect()));
    await ble.connect({ deviceId, timeout: 15000 });
    const { services } = await ble.getServices({ deviceId });
    let notify = null, write = null;
    for (const s of services) {
      for (const c of s.characteristics) {
        const p = c.properties, canWrite = p.write || p.writeWithoutResponse, ref = { service: s.uuid, characteristic: c.uuid, p };
        if (!notify && (p.notify || p.indicate)) { notify = ref; if (canWrite) write = ref; }
        if (!write && canWrite) write = ref;
      }
      if (notify && write) break;
    }
    if (!notify || !write) throw new Error("No serial-style characteristics on this device");
    this.listeners.push(await ble.addListener(
      `notification|${deviceId}|${notify.service}|${notify.characteristic}`,
      (e) => { if (e?.value) this.onData(fromHex(e.value)); }));
    await ble.startNotifications({ deviceId, service: notify.service, characteristic: notify.characteristic });
    this.target = { deviceId, service: write.service, characteristic: write.characteristic };
    this.noResponse = write.p.writeWithoutResponse;
    Object.assign(this.info, { notify_char: notify.characteristic, write_char: write.characteristic });
  }

  write(bytes) {
    const call = { ...this.target, value: toHex(bytes) };
    return this.noResponse ? plugin().writeWithoutResponse(call) : plugin().write(call);
  }

  async dropListeners() {
    for (const l of this.listeners.splice(0)) await l.remove().catch(() => {});
  }

  async disconnect() {
    await plugin().disconnect({ deviceId: this.id }).catch(() => {});
    await this.dropListeners();
  }
}
