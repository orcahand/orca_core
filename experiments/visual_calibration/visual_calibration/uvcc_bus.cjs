// Preloaded into uvcc (node --require) so it sees only the USB device at one bus + port path.
// uvcc selects by vendor/product/address, but an address is unique per bus only: two cameras
// of one model on two buses (two ports of the Mac) both sit at address 1.
// ORCA_UVC_BUS: the bus number (macOS locationID >> 24); ORCA_UVC_PORTS: the port path, e.g. "1" or "1.3".
const Module = require("module");

const bus = process.env.ORCA_UVC_BUS === undefined ? null : Number(process.env.ORCA_UVC_BUS);
const ports = process.env.ORCA_UVC_PORTS ? process.env.ORCA_UVC_PORTS.split(".").map(Number) : null;

function onPort(device) {
  if (bus !== null && device.busNumber !== bus) return false;
  if (ports === null) return true;
  const path = device.portNumbers || [];
  return path.length === ports.length && path.every((p, i) => p === ports[i]);
}

const load = Module._load;
Module._load = function (request, parent, isMain) {
  const m = load.apply(this, arguments);
  if (request === "usb" && m && !m.__orcaBusFilter) {
    const all = m.getDeviceList;
    Object.defineProperty(m, "getDeviceList", {
      configurable: true, enumerable: true, get: () => () => all().filter(onPort),
    });
    Object.defineProperty(m, "__orcaBusFilter", { value: true });
  }
  return m;
};
