// Web Bluetooth transport for the obdkit engine.
// Works in Chrome and Edge on Android, macOS, Windows, Linux and ChromeOS.
// Safari (and therefore every browser and PWA on iPhone/iPad) has no Web Bluetooth.

// Serial-style services used by BLE ELM327 adapters. The browser only lets a
// page touch services it names up front, so every known one is listed.
const SERVICES = [0xfff0, 0xffe0, 0x18f0, "e7810a71-73ae-499d-8c15-faa9aef0c3f2", "49535343-fe7d-4ae5-8fa9-9fafd205e455"];
const NAME_PREFIXES = ["OBD", "ELM", "V-LINK", "Vlink", "vLinker", "VEEPEAK", "Veepeak", "iCar", "Viecar", "KONNWEI", "Android-Vlink"];

export class WebBluetoothTransport {
  static get supported() { return typeof navigator !== "undefined" && !!navigator.bluetooth; }

  /** Show the browser's device chooser. Must be called from a click or tap. */
  static async request() {
    const device = await navigator.bluetooth.requestDevice({
      filters: [...SERVICES.map((s) => ({ services: [s] })), ...NAME_PREFIXES.map((namePrefix) => ({ namePrefix }))],
      optionalServices: SERVICES,
    });
    return new WebBluetoothTransport(device);
  }

  constructor(device) {
    this.device = device;
    this.onData = () => {};
    this.onDisconnect = () => {};
    this.info = { name: device.name || "OBD adapter", address: device.id, via: "Web Bluetooth" };
    device.addEventListener("gattserverdisconnected", () => this.onDisconnect());
  }

  async connect() {
    const server = await this.device.gatt.connect();
    let notify = null, write = null;
    for (const service of await server.getPrimaryServices()) {
      for (const ch of await service.getCharacteristics()) {
        const p = ch.properties, canWrite = p.write || p.writeWithoutResponse;
        if (!notify && (p.notify || p.indicate)) { notify = ch; if (canWrite) write = ch; }
        if (!write && canWrite) write = ch;
      }
      if (notify && write) break;
    }
    if (!notify || !write) throw new Error("No serial-style characteristics on this device");
    notify.addEventListener("characteristicvaluechanged", (e) => {
      const v = e.target.value;
      this.onData(new Uint8Array(v.buffer, v.byteOffset, v.byteLength));
    });
    await notify.startNotifications();
    this.writeChar = write;
    this.noResponse = write.properties.writeWithoutResponse;
    Object.assign(this.info, { notify_char: notify.uuid, write_char: write.uuid });
  }

  write(bytes) {
    return this.noResponse ? this.writeChar.writeValueWithoutResponse(bytes) : this.writeChar.writeValueWithResponse(bytes);
  }

  async disconnect() {
    if (this.device.gatt.connected) this.device.gatt.disconnect();
  }
}
