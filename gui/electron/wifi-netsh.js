const { execFile } = require('child_process');
const fs = require('fs');
const os = require('os');
const path = require('path');

const split = (line) => {
  const t = line.trim();
  const i = t.indexOf(':');
  return i < 0 ? null : [t.slice(0, i).trim(), t.slice(i + 1).trim()];
};
const pct = (v) => (/^\d+\s*%$/.test(v) ? parseInt(v, 10) : null);

function parseNetworks(out) {
  const nets = [];
  let cur = null;
  for (const line of out.split(/\r?\n/)) {
    const kv = split(line);
    if (!kv) continue;
    const [label, val] = kv;
    if (label.startsWith('SSID ')) {
      if (cur?.ssid) nets.push(cur);
      cur = { ssid: val, signal: null, secured: true, saved: false, active: false };
      continue;
    }
    if (!cur) continue;
    if (label === 'Authentication' || label === '인증') cur.secured = !(val === 'Open' || val === '오픈');
    if (cur.signal === null && pct(val) !== null) cur.signal = pct(val);
  }
  if (cur?.ssid) nets.push(cur);
  return nets.map((n) => ({ ...n, signal: n.signal ?? 0 }));
}

function parseInterface(out) {
  let connected = false;
  let ssid = '';
  let signal = 0;
  for (const line of out.split(/\r?\n/)) {
    const kv = split(line);
    if (!kv) continue;
    const [label, val] = kv;
    if (label === 'State' || label === '상태') connected = val === 'connected' || val === '연결됨';
    else if (/^ssid$/i.test(label)) ssid = val;
    else if ((label === 'Signal' || label === '신호') && !signal) signal = pct(val) ?? 0;
  }
  return connected && ssid ? { ssid, signal, secured: true, saved: false, active: true } : null;
}

function parseProfiles(out) {
  return new Set(out.split(/\r?\n/).filter((l) => /^\s/.test(l)).map((l) => split(l)?.[1]).filter(Boolean));
}

const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/>/g, '&gt;').replace(/"/g, '&quot;').replace(/'/g, '&apos;');

function profileXml(ssid, key) {
  const s = esc(ssid);
  const sec = key == null
    ? '<authEncryption><authentication>open</authentication><encryption>none</encryption><useOneX>false</useOneX></authEncryption>'
    : '<authEncryption><authentication>WPA2PSK</authentication><encryption>AES</encryption><useOneX>false</useOneX></authEncryption>'
      + `<sharedKey><keyType>passPhrase</keyType><protected>false</protected><keyMaterial>${esc(key)}</keyMaterial></sharedKey>`;
  return `<?xml version="1.0"?>
<WLANProfile xmlns="http://www.microsoft.com/networking/WLAN/profile/v1">
  <name>${s}</name>
  <SSIDConfig><SSID><name>${s}</name></SSID></SSIDConfig>
  <connectionType>ESS</connectionType>
  <connectionMode>manual</connectionMode>
  <MSM><security>${sec}</security></MSM>
</WLANProfile>`;
}

function decode(buf) {
  try { return new TextDecoder('utf-8', { fatal: true }).decode(buf); } catch { return new TextDecoder('euc-kr').decode(buf); }
}
function netsh(args) {
  return new Promise((resolve, reject) => {
    execFile('netsh', args, { encoding: 'buffer', windowsHide: true, timeout: 30000 }, (err, stdout, stderr) => {
      if (err) return reject(new Error(decode(stderr).trim() || decode(stdout).trim() || 'netsh 명령 실패'));
      resolve(decode(stdout));
    });
  });
}

const savedProfiles = async () => parseProfiles(await netsh(['wlan', 'show', 'profiles']));

const listed = async () => parseNetworks(await netsh(['wlan', 'show', 'networks', 'mode=bssid']));

const rescan = () => powershell(`Add-Type @'
using System; using System.Runtime.InteropServices; using System.Threading;
public static class RbqWlan {
  [StructLayout(LayoutKind.Sequential)] struct Note { public uint Source, Code; public Guid Card; public uint Size; public IntPtr Data; }
  delegate void OnNote(ref Note n, IntPtr ctx);
  [DllImport("wlanapi.dll")] static extern uint WlanOpenHandle(uint version, IntPtr r, out uint got, out IntPtr h);
  [DllImport("wlanapi.dll")] static extern uint WlanEnumInterfaces(IntPtr h, IntPtr r, out IntPtr list);
  [DllImport("wlanapi.dll")] static extern uint WlanRegisterNotification(IntPtr h, uint source, bool skipSame, OnNote cb, IntPtr ctx, IntPtr r, IntPtr prev);
  [DllImport("wlanapi.dll")] static extern uint WlanScan(IntPtr h, ref Guid card, IntPtr ssid, IntPtr ie, IntPtr r);
  static void Check(uint e) { if (e != 0) throw new System.ComponentModel.Win32Exception((int)e); }
  public static void Scan() {
    uint got; IntPtr h, list;
    Check(WlanOpenHandle(2, IntPtr.Zero, out got, out h));
    Check(WlanEnumInterfaces(h, IntPtr.Zero, out list));
    if (Marshal.ReadInt32(list) == 0) throw new Exception("no Wi-Fi adapter");
    var card = (Guid)Marshal.PtrToStructure(new IntPtr(list.ToInt64() + 8), typeof(Guid));
    var done = new ManualResetEvent(false);
    OnNote cb = delegate(ref Note n, IntPtr ctx) { if (n.Code == 7 || n.Code == 8) done.Set(); };   // scan_complete, scan_fail
    Check(WlanRegisterNotification(h, 8, false, cb, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero));
    Check(WlanScan(h, ref card, IntPtr.Zero, IntPtr.Zero, IntPtr.Zero));
    done.WaitOne(8000);
    GC.KeepAlive(cb);
  }
}
'@
[RbqWlan]::Scan()`).catch(() => {});

async function look(want) {
  let nets = await listed();
  for (let i = 0; i < (want ? 2 : 1) && !nets.some((n) => n.ssid === want); i++) { await rescan(); nets = await listed(); }
  return nets;
}

async function scan(want) {
  const nets = await look(want);
  const saved = await savedProfiles();
  return nets.map((n) => ({ ...n, saved: saved.has(n.ssid) }));
}

const { checkIp } = require('./ipcheck');

function powershell(script) {
  return new Promise((resolve, reject) => {
    const body = `$ErrorActionPreference='Stop'; $ProgressPreference='SilentlyContinue'\ntry {\n${script}\n} catch { [Console]::Error.WriteLine($_.Exception.Message); exit 1 }`;
    const enc = Buffer.from(body, 'utf16le').toString('base64');
    execFile('powershell.exe', ['-NoProfile', '-NonInteractive', '-ExecutionPolicy', 'Bypass', '-EncodedCommand', enc],
      { encoding: 'buffer', windowsHide: true, timeout: 60000 }, (err, stdout, stderr) => {
        if (err) return reject(new Error(decode(stderr).trim() || decode(stdout).trim() || 'PowerShell 실패'));
        resolve(decode(stdout).trim());
      });
  });
}
const WIFI_IF = "$a = Get-NetAdapter | Where-Object { $_.PhysicalMediaType -eq 'Native 802.11' } | Select-Object -First 1\nif (-not $a) { throw 'no Wi-Fi adapter' }\n";

const prefixToMask = (p) => [24, 16, 8, 0].map((b) => ((p === 0 ? 0 : (0xffffffff << (32 - p)) >>> 0) >>> b) & 255).join('.');
function addressArgs(ip) {
  return ip.mode === 'auto' ? 'source=dhcp'
    : `source=static address=${ip.address} mask=${prefixToMask(ip.prefix)} gateway=${ip.gateway || 'none'}`;
}
async function setAddress(ip) {
  try {
    await powershell(`${WIFI_IF}$p = Start-Process -FilePath netsh -ArgumentList ('interface ipv4 set address name=' + $a.ifIndex + ' ${addressArgs(ip)}') -Verb RunAs -WindowStyle Hidden -Wait -PassThru
if ($p.ExitCode -ne 0) { throw ('netsh exit ' + $p.ExitCode) }`);
  } catch (e) {
    if (/cancel|취소/i.test(e.message)) throw new Error('Administrator approval was declined.');
    throw e;
  }
}
function parseIpState(json) {
  const o = JSON.parse(json);
  return { ...(o.ip ? { ip: String(o.ip) } : {}), ipMode: o.dhcp === 'Disabled' ? 'manual' : 'auto' };
}
function ipStateCache(fetch, ttl = 30000, fresh = 20000) {
  let memo = null;
  let freshUntil = 0;
  return {
    async get(ssid, now) {
      if (now >= freshUntil && memo && memo.ssid === ssid && now - memo.at < ttl) return memo.v;
      const v = await fetch();
      memo = now >= freshUntil ? { ssid, at: now, v } : null;
      return v;
    },
    connected(now) { memo = null; freshUntil = now + fresh; },
  };
}

async function ipState() {
  return parseIpState(await powershell(`${WIFI_IF}$i = Get-NetIPInterface -InterfaceIndex $a.ifIndex -AddressFamily IPv4
$ip = (Get-NetIPAddress -InterfaceIndex $a.ifIndex -AddressFamily IPv4 -ErrorAction SilentlyContinue | Select-Object -First 1).IPAddress
@{ dhcp = "$($i.Dhcp)"; ip = $ip } | ConvertTo-Json -Compress`));
}

const NEED_KEY = 'Secrets were required, but not provided.';

async function connect(ssid, password, ipIn) {
  const ip = checkIp(ipIn);
  const saved = (await savedProfiles()).has(ssid);
  const seen = (await look(ssid)).find((n) => n.ssid === ssid);
  if (!seen) throw new Error(`No network with SSID '${ssid}' found.`);
  const keyed = password != null || seen.secured;
  if (password == null && !saved && keyed) throw new Error(NEED_KEY);
  ipStates.connected(Date.now());
  if (ip) await setAddress(ip);
  const wrote = password != null || !saved;
  if (wrote) {
    const file = path.join(os.tmpdir(), `rbq-wifi-profile-${process.pid}.xml`);
    fs.writeFileSync(file, profileXml(ssid, password ?? null));
    try { await netsh(['wlan', 'add', 'profile', `filename=${file}`]); } finally { fs.rmSync(file, { force: true }); }
  }
  await netsh(['wlan', 'connect', `name=${ssid}`]);
  for (let i = 0; i < 15; i++) {
    if (parseInterface(await netsh(['wlan', 'show', 'interfaces']))?.ssid === ssid) { ipStates.connected(Date.now()); return null; }
    await new Promise((r) => setTimeout(r, 1000));
  }
  if (wrote) await netsh(['wlan', 'delete', 'profile', `name=${ssid}`]).catch(() => {});
  throw new Error(keyed ? NEED_KEY : 'Timeout expired.');
}

const ipStates = ipStateCache(() => ipState());

async function current() {
  const cur = parseInterface(await netsh(['wlan', 'show', 'interfaces']));
  if (!cur) return null;
  try { return { ...cur, ...(await ipStates.get(cur.ssid, Date.now())) }; } catch { return cur; }
}

const pin = async () => null;

module.exports = { scan, connect, current, pin, parseNetworks, parseInterface, profileXml, addressArgs, parseIpState, ipStateCache };
