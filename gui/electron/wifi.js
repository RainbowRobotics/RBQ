const dbus = require('dbus-next');

const NM = 'org.freedesktop.NetworkManager';
const PROPS = 'org.freedesktop.DBus.Properties';
const DEVICE_WIFI = 2;
const AC_ACTIVATED = 2;
const AC_DEACTIVATED = 4;

let bus = null;
let busDown = null;
function sys() {
  if (bus) return bus;
  const b = dbus.systemBus();
  busDown = new Promise((_, reject) => b.on('error', (e) => {
    console.warn(`[wifi] system D-Bus: ${e.message}`);
    if (bus === b) bus = null;
    reject(new Error(`이 시스템에서 WiFi 제어를 사용할 수 없습니다 (${e.message})`));
  }));
  busDown.catch(() => {});
  return (bus = b);
}
const guarded = (fn) => (...args) => { sys(); return Promise.race([fn(...args), busDown]); };
const obj = (path) => sys().getProxyObject(NM, path);
async function get(path, iface, prop) {
  return (await (await obj(path)).getInterface(PROPS).Get(iface, prop)).value;
}
const sleep = (ms) => new Promise((r) => setTimeout(r, ms));
const ssidOf = (bytes) => Buffer.from(bytes || []).toString('utf8');

async function wifiDevice() {
  const nm = (await obj('/org/freedesktop/NetworkManager')).getInterface(NM);
  for (const d of await nm.GetDevices()) {
    if ((await get(d, `${NM}.Device`, 'DeviceType')) === DEVICE_WIFI) return d;
  }
  throw new Error('이 시스템에서 WiFi 제어를 사용할 수 없습니다');
}

async function accessPoints(dev) {
  const w = (await obj(dev)).getInterface(`${NM}.Device.Wireless`);
  const active = await get(dev, `${NM}.Device.Wireless`, 'ActiveAccessPoint');
  const out = [];
  for (const ap of await w.GetAllAccessPoints()) {
    try {
      const all = (await (await obj(ap)).getInterface(PROPS).GetAll(`${NM}.AccessPoint`));
      const ssid = ssidOf(all.Ssid.value);
      if (!ssid) continue;
      const secured = !!(all.Flags.value & 1) || all.WpaFlags.value !== 0 || all.RsnFlags.value !== 0;
      out.push({ path: ap, ssid, signal: all.Strength.value, secured, active: ap === active });
    } catch { }
  }
  return out;
}

async function savedProfiles() {
  const settings = (await obj('/org/freedesktop/NetworkManager/Settings')).getInterface(`${NM}.Settings`);
  const bySsid = new Map();
  for (const c of await settings.ListConnections()) {
    try {
      const s = await (await obj(c)).getInterface(`${NM}.Settings.Connection`).GetSettings();
      const w = s['802-11-wireless'];
      if (!w) continue;
      const ssid = ssidOf(w.ssid?.value);
      bySsid.set(ssid, [...(bySsid.get(ssid) || []), c]);
    } catch { }
  }
  return bySsid;
}

async function scan() {
  const dev = await wifiDevice();
  const w = (await obj(dev)).getInterface(`${NM}.Device.Wireless`);
  const before = await get(dev, `${NM}.Device.Wireless`, 'LastScan');
  let requested = true;
  try { await w.RequestScan({}); } catch { requested = false; }
  for (let i = 0; requested && i < 50; i++) {
    await sleep(200);
    if ((await get(dev, `${NM}.Device.Wireless`, 'LastScan')) !== before) break;
  }
  const aps = await accessPoints(dev);
  const saved = await savedProfiles();
  return aps.map(({ ssid, signal, secured, active }) => ({ ssid, signal, secured, saved: saved.has(ssid), active }));
}

const { checkIp } = require('./ipcheck');

function applyIpv4(settings, ip) {
  const v4 = { ...(settings.ipv4 || {}) };
  for (const k of ['addresses', 'address-data', 'gateway', 'routes']) delete v4[k];
  v4.method = new dbus.Variant('s', ip.mode === 'manual' ? 'manual' : 'auto');
  if (ip.mode === 'manual') {
    v4['address-data'] = new dbus.Variant('aa{sv}', [{ address: new dbus.Variant('s', ip.address), prefix: new dbus.Variant('u', ip.prefix) }]);
    if (ip.gateway) v4.gateway = new dbus.Variant('s', ip.gateway);
  }
  settings.ipv4 = v4;
  return settings;
}

async function connect(ssid, password, ipIn) {
  const ip = checkIp(ipIn);
  const dev = await wifiDevice();
  const ap = (await accessPoints(dev)).filter((a) => a.ssid === ssid).sort((a, b) => b.signal - a.signal)[0];
  if (!ap) throw new Error(`No network with SSID '${ssid}' found.`);
  const nm = (await obj('/org/freedesktop/NetworkManager')).getInterface(NM);
  const profiles = (await savedProfiles()).get(ssid) || [];
  let acPath;
  if (password == null && profiles.length) {
    if (ip) {
      const c = (await obj(profiles[0])).getInterface(`${NM}.Settings.Connection`);
      await c.Update(applyIpv4(await c.GetSettings(), ip));
    }
    acPath = await nm.ActivateConnection(profiles[0], dev, ap.path);
  } else {
    if (password != null) {
      for (const p of profiles) {
        try { await (await obj(p)).getInterface(`${NM}.Settings.Connection`).Delete(); } catch { }
      }
    }
    const conn = {
      connection: { id: new dbus.Variant('s', ssid), type: new dbus.Variant('s', '802-11-wireless') },
      '802-11-wireless': { ssid: new dbus.Variant('ay', Buffer.from(ssid)) },
    };
    if (password != null) {
      conn['802-11-wireless-security'] = {
        'key-mgmt': new dbus.Variant('s', 'wpa-psk'),
        psk: new dbus.Variant('s', password),
      };
    }
    if (ip) applyIpv4(conn, ip);
    [, acPath] = await nm.AddAndActivateConnection(conn, dev, ap.path);
  }
  for (let i = 0; i < 125; i++) {
    let state;
    try { state = await get(acPath, `${NM}.Connection.Active`, 'State'); } catch { state = AC_DEACTIVATED; }
    if (state === AC_ACTIVATED) return null;
    if (state === AC_DEACTIVATED) throw new Error(await failReason(dev));
    await sleep(200);
  }
  throw new Error('Timeout expired.');
}

const REASON_NO_IP = new Set([5, 6, 15, 16, 17]);
const REASON_IP_DUPLICATE = 64;
async function failReason(dev) {
  let reason = 0;
  try { [, reason] = await get(dev, `${NM}.Device`, 'StateReason'); } catch { }
  if (REASON_NO_IP.has(reason)) return 'IP configuration could not be obtained.';
  if (reason === REASON_IP_DUPLICATE) return 'IP address is already in use.';
  return 'Secrets were required, but not provided.';
}

async function current() {
  const dev = await wifiDevice();
  const active = (await accessPoints(dev)).find((a) => a.active);
  if (!active) return null;
  let ip;
  try {
    const cfg = await get(dev, `${NM}.Device`, 'Ip4Config');
    ip = (await get(cfg, `${NM}.IP4Config`, 'AddressData'))[0]?.address?.value;
  } catch { }
  let ipMode;
  try {
    const ac = await get(dev, `${NM}.Device`, 'ActiveConnection');
    const prof = await get(ac, `${NM}.Connection.Active`, 'Connection');
    ipMode = (await (await obj(prof)).getInterface(`${NM}.Settings.Connection`).GetSettings()).ipv4?.method?.value === 'manual' ? 'manual' : 'auto';
  } catch { }
  return { ssid: active.ssid, signal: active.signal, secured: true, saved: true, active: true, ...(ip ? { ip } : {}), ...(ipMode ? { ipMode } : {}) };
}

async function pin(keep, others) {
  const off = new Set((others || []).filter((x) => x && x !== keep));
  for (const [ssid, paths] of await savedProfiles()) {
    const want = ssid === keep ? true : off.has(ssid) ? false : null;
    if (want === null) continue;
    for (const p of paths) {
      try {
        const c = (await obj(p)).getInterface(`${NM}.Settings.Connection`);
        const s = await c.GetSettings();
        if ((s.connection.autoconnect?.value ?? true) === want) continue;
        s.connection.autoconnect = new dbus.Variant('b', want);
        await c.Update(s);
      } catch { }
    }
  }
  return null;
}

module.exports = { scan: guarded(scan), connect: guarded(connect), current: guarded(current), pin: guarded(pin), applyIpv4 };
