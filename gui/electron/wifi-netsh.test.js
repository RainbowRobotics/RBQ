const test = require('node:test');
const assert = require('node:assert');
const { parseNetworks, parseInterface, profileXml, addressArgs, parseIpState, ipStateCache } = require('./wifi-netsh');

test('망 목록 — 보안·개방·신호', () => {
  const out = 'Interface name : Wi-Fi\r\nThere are 2 networks currently visible.\r\n\r\nSSID 1 : RBQ_EXAMPLE\r\n    Network type            : Infrastructure\r\n    Authentication          : WPA2-Personal\r\n    Encryption              : CCMP\r\n    BSSID 1                 : 00:11:22:33:44:55\r\n         Signal             : 72%\r\n\r\nSSID 2 : guest\r\n    Authentication          : Open\r\n    BSSID 1                 : 66:77:88:99:aa:bb\r\n         Signal             : 40%\r\n';
  assert.deepStrictEqual(parseNetworks(out), [
    { ssid: 'RBQ_EXAMPLE', signal: 72, secured: true, saved: false, active: false },
    { ssid: 'guest', signal: 40, secured: false, saved: false, active: false },
  ]);
});

test('현재망 — 접속 중/끊김', () => {
  const on = '    Name                   : Wi-Fi\r\n    State                  : connected\r\n    SSID                   : RBQ_EXAMPLE\r\n    BSSID                  : 00:11:22:33:44:55\r\n    Signal                 : 88%\r\n';
  assert.deepStrictEqual(parseInterface(on), { ssid: 'RBQ_EXAMPLE', signal: 88, secured: true, saved: false, active: true });
  assert.strictEqual(parseInterface('    Name : Wi-Fi\r\n    State : disconnected\r\n'), null);
});

test('프로필 XML — 이스케이프·개방망엔 키 없음', () => {
  const x = profileXml('A&B', 'p<w>');
  assert.ok(x.includes('<name>A&amp;B</name>') && x.includes('<keyMaterial>p&lt;w&gt;</keyMaterial>') && x.includes('WPA2PSK'));
  const o = profileXml('guest', null);
  assert.ok(o.includes('<authentication>open</authentication>') && !o.includes('keyMaterial'));
});

test('망 목록 — 한국어(오픈·WPA2-개인)', () => {
  const out = ' \r\n인터페이스 이름: Wi-Fi \r\n현재 2개 네트워크를 볼 수 있습니다. \r\n\r\n'
    + 'SSID 1 : RBQ_EXAMPLE\r\n    네트워크 종류            : 인프라\r\n    인증          : WPA2-개인\r\n    암호화              : CCMP \r\n'
    + '    BSSID 1                 : 00:11:22:33:44:55\r\n         신호             : 72%  \r\n         무선 송수신 장치 유형         : 802.11ac\r\n         밴드               : 5 GHz\r\n         채널            : 36 \r\n\r\n'
    + 'SSID 2 : guest\r\n    네트워크 종류            : 인프라\r\n    인증          : 오픈\r\n    암호화              : 없음 \r\n'
    + '    BSSID 1                 : 66:77:88:99:aa:bb\r\n         신호             : 40%  \r\n';
  assert.deepStrictEqual(parseNetworks(out), [
    { ssid: 'RBQ_EXAMPLE', signal: 72, secured: true, saved: false, active: false },
    { ssid: 'guest', signal: 40, secured: false, saved: false, active: false },
  ]);
});

test('현재망 — 한국어 연결됨/연결하는 중/연결되지 않음', () => {
  const iface = (state) => '\r\n    이름                   : Wi-Fi\r\n    설명                   : Intel(R) Wi-Fi 6E AX211 160MHz\r\n'
    + '    GUID                   : 0f0e0d0c-0b0a-0908-0706-050403020100\r\n    물리적 주소            : 00:11:22:33:44:55\r\n'
    + `    인터페이스 유형         : 기본\r\n    상태                   : ${state}\r\n`
    + '    SSID                   : RBQ_EXAMPLE\r\n    AP BSSID               : 66:77:88:99:aa:bb\r\n'
    + '    네트워크 종류          : 인프라\r\n    송수신 장치 종류       : 802.11ac\r\n    인증                   : WPA2-개인\r\n'
    + '    수신 속도(Mbps)        : 866.7\r\n    전송 속도(Mbps)        : 866.7\r\n    신호                   : 88% \r\n';
  assert.deepStrictEqual(parseInterface(iface('연결됨')), { ssid: 'RBQ_EXAMPLE', signal: 88, secured: true, saved: false, active: true });
  assert.strictEqual(parseInterface(iface('연결하는 중')), null);
  assert.strictEqual(parseInterface(iface('연결되지 않음')), null);
});

test('고정 IP — netsh 인자', () => {
  assert.strictEqual(addressArgs({ mode: 'manual', address: '192.168.0.50', prefix: 24, gateway: '192.168.0.1' }),
    'source=static address=192.168.0.50 mask=255.255.255.0 gateway=192.168.0.1');
  assert.strictEqual(addressArgs({ mode: 'manual', address: '10.0.4.50', prefix: 16 }),
    'source=static address=10.0.4.50 mask=255.255.0.0 gateway=none');
  assert.strictEqual(addressArgs({ mode: 'auto' }), 'source=dhcp');
});

test('고정 IP — 무선 카드 상태', () => {
  assert.deepStrictEqual(parseIpState('{"dhcp":"Disabled","ip":"192.168.0.50"}'), { ip: '192.168.0.50', ipMode: 'manual' });
  assert.deepStrictEqual(parseIpState('{"dhcp":"Enabled","ip":null}'), { ipMode: 'auto' });
});

test('IP 상태 기억 — 같은 망은 ttl 동안 한 번, 망이 바뀌거나 ttl 이 지나면 다시', async () => {
  let n = 0;
  const c = ipStateCache(async () => ({ ip: `10.0.0.${++n}`, ipMode: 'auto' }), 30000, 20000);
  assert.strictEqual((await c.get('A', 0)).ip, '10.0.0.1');
  assert.strictEqual((await c.get('A', 5000)).ip, '10.0.0.1');
  assert.strictEqual((await c.get('B', 6000)).ip, '10.0.0.2');
  assert.strictEqual((await c.get('B', 40000)).ip, '10.0.0.3');
  assert.strictEqual(n, 3);
});

test('IP 상태 기억 — 연결 직후엔 기억하지 않는다(로봇 와이파이 전환이 새 주소를 기다린다)', async () => {
  let n = 0;
  const c = ipStateCache(async () => ({ ip: `10.0.0.${++n}`, ipMode: 'auto' }), 30000, 20000);
  await c.get('A', 0);
  c.connected(1000);
  assert.strictEqual((await c.get('A', 2000)).ip, '10.0.0.2');
  assert.strictEqual((await c.get('A', 3000)).ip, '10.0.0.3');
  assert.strictEqual((await c.get('A', 22000)).ip, '10.0.0.4');
  assert.strictEqual((await c.get('A', 27000)).ip, '10.0.0.4');
});

function fakeWindows(w) {
  const cp = require('child_process');
  const real = cp.execFile;
  w.calls = [];
  cp.execFile = (_exe, args, _opt, cb) => {
    const a = args.join(' ');
    w.calls.push(a.replace(/filename=.*/, 'filename'));
    const ok = (s = '') => cb(null, Buffer.from(s), Buffer.alloc(0));
    if (a === 'wlan show profiles') return ok(`\r\n인터페이스 Wi-Fi의 프로필:\r\n\r\n그룹 정책 프로필(읽기 전용)\r\n---------\r\n    <없음>\r\n\r\n사용자 프로필\r\n-------------\r\n${Object.keys(w.profiles).map((n) => `    모든 사용자 프로필 : ${n}\r\n`).join('')}`);
    if (_exe === 'powershell.exe') { w.scans = (w.scans ?? 0) + 1; if (w.miss) w.miss--; else w.stale = false; return ok(); }
    if (a.startsWith('wlan show networks')) return ok(Object.entries(w.air).filter(([n]) => !w.stale || n === w.now).map(([n, key], i) => `SSID ${i + 1} : ${n}\r\n    인증          : ${key ? 'WPA2-개인' : '오픈'}\r\n         신호             : 70%\r\n`).join('\r\n'));
    if (a === 'wlan show interfaces') return ok(w.now ? `    상태                   : 연결됨\r\n    SSID                   : ${w.now}\r\n    신호                   : 88%\r\n` : '    상태                   : 연결되지 않음\r\n');
    if (a.startsWith('wlan add profile')) {
      const xml = require('fs').readFileSync(a.split('filename=')[1], 'utf8');
      w.profiles[xml.match(/<name>(.*?)<\/name>/)[1]] = xml.match(/<keyMaterial>(.*?)<\/keyMaterial>/)?.[1] ?? null;
      return ok();
    }
    if (a.startsWith('wlan delete profile')) { delete w.profiles[a.split('name=')[1]]; return ok(); }
    if (a.startsWith('wlan connect')) {
      const n = a.split('name=')[1];
      if (w.stale && n !== w.now) return cb(new Error('?'), Buffer.from('지정된 네트워크에 연결할 수 없습니다.'), Buffer.alloc(0));
      w.now = !w.deaf && n in w.air && w.air[n] === w.profiles[n] ? n : null;
      return ok();
    }
    return cb(new Error('?'), Buffer.alloc(0), Buffer.from(`모르는 명령 ${a}`));
  };
  delete require.cache[require.resolve('./wifi-netsh')];
  try { return require('./wifi-netsh'); } finally { cp.execFile = real; }
}
const noWait = (t) => t.mock.method(global, 'setTimeout', (f) => setImmediate(f));

test('비밀번호 없이 연결 — 저장된 프로필을 그대로 쓴다(개방망으로 덮지 않는다)', async (t) => {
  noWait(t);
  const w = { air: { RBQ_EXAMPLE: 'pw123456' }, profiles: { RBQ_EXAMPLE: 'pw123456' }, now: 'office' };
  await fakeWindows(w).connect('RBQ_EXAMPLE', null);
  assert.deepStrictEqual(w.profiles, { RBQ_EXAMPLE: 'pw123456' });
  assert.strictEqual(w.now, 'RBQ_EXAMPLE');
});

test('목록 — 저장된 망은 saved(로봇을 고를 때 비밀번호 없이 옮겨 간다)', async () => {
  const w = { air: { RBQ_EXAMPLE: 'pw123456', guest: null }, profiles: { RBQ_EXAMPLE: 'pw123456', home: 'x' }, now: null };
  assert.deepStrictEqual((await fakeWindows(w).scan()).map((n) => [n.ssid, n.saved]), [['RBQ_EXAMPLE', true], ['guest', false]]);
});

test('저장 안 된 보안망을 비밀번호 없이 — 프로필을 만들지 않고 바로 실패를 알린다', async (t) => {
  noWait(t);
  const w = { air: { RBQ_EXAMPLE: 'pw123456' }, profiles: {}, now: 'office' };
  await assert.rejects(fakeWindows(w).connect('RBQ_EXAMPLE', null), /Secrets were required/);
  assert.deepStrictEqual([w.profiles, w.now], [{}, 'office']);
});

test('틀린 비밀번호 — 실패를 알리고, 이번에 만든 프로필은 치운다(다음에 저장된 망으로 보이지 않게)', async (t) => {
  noWait(t);
  const w = { air: { RBQ_EXAMPLE: 'pw123456' }, profiles: {}, now: 'office' };
  await assert.rejects(fakeWindows(w).connect('RBQ_EXAMPLE', 'wrong999'), /Secrets were required/);
  assert.deepStrictEqual(w.profiles, {});
});

test('새 망 — 맞는 비밀번호·개방망은 프로필을 만들어 붙는다', async (t) => {
  noWait(t);
  const w = { air: { RBQ_EXAMPLE: 'pw123456', guest: null }, profiles: {}, now: null };
  const m = fakeWindows(w);
  await m.connect('RBQ_EXAMPLE', 'pw123456');
  await m.connect('guest', null);
  assert.deepStrictEqual([w.profiles, w.now], [{ RBQ_EXAMPLE: 'pw123456', guest: null }, 'guest']);
});

test('저장된 망에 틀린 비밀번호 — 덮어쓴 프로필도 치운다(남으면 로봇을 고를 때 비밀번호를 묻지 않고 실패만 한다)', async (t) => {
  noWait(t);
  const w = { air: { RBQ_EXAMPLE: 'pw123456' }, profiles: { RBQ_EXAMPLE: 'pw123456' }, now: 'office' };
  await assert.rejects(fakeWindows(w).connect('RBQ_EXAMPLE', 'wrong999'), /Secrets were required/);
  assert.deepStrictEqual(w.profiles, {});
});

test('비밀번호 없는 망·안 보이는 망에 못 붙음 — 비밀번호 탓으로 알리지 않는다', async (t) => {
  noWait(t);
  const w = { air: { guest: null }, profiles: { RBQ_EXAMPLE: 'pw123456' }, now: 'office', deaf: true };
  await assert.rejects(fakeWindows(w).connect('guest', null), /Timeout expired/);
  await assert.rejects(fakeWindows(w).connect('RBQ_EXAMPLE', null), /No network with SSID/);
  assert.deepStrictEqual(w.profiles, { RBQ_EXAMPLE: 'pw123456' });
});

test('훑어도 안 보이는 망 — 프로필을 쓰지 않고 못 찾았다고 알린다(남으면 다음에 저장된 망으로 보인다)', async (t) => {
  noWait(t);
  const w = { air: { office: 'x', RBQ_EXAMPLE: 'pw123456' }, profiles: { office: 'x' }, now: 'office', stale: true, miss: 9 };
  await assert.rejects(fakeWindows(w).connect('RBQ_EXAMPLE', 'pw123456'), /No network with SSID/);
  assert.deepStrictEqual([w.profiles, w.now], [{ office: 'x' }, 'office']);
});

test('목록에서 빠진 망 — 새로 훑어 찾고, 바로 연결해도 훑은 뒤 붙는다', async (t) => {
  noWait(t);
  const w = { air: { office: 'x', RBQ_EXAMPLE: 'pw123456' }, profiles: { office: 'x', RBQ_EXAMPLE: 'pw123456' }, now: 'office', stale: true };
  const m = fakeWindows(w);
  assert.deepStrictEqual((await m.scan()).map((n) => n.ssid), ['office', 'RBQ_EXAMPLE']);
  w.stale = true;
  await m.connect('RBQ_EXAMPLE', null);
  assert.strictEqual(w.now, 'RBQ_EXAMPLE');
});

test('훑기가 찾는 망을 놓치면 한 번 더 훑는다 — 이미 보이면 훑지 않고, 정말 없으면 두 번에서 그친다', async (t) => {
  noWait(t);
  const w = { air: { office: 'x', RBQ_EXAMPLE: 'pw123456' }, profiles: { office: 'x', RBQ_EXAMPLE: 'pw123456' }, now: 'office', stale: true, miss: 1 };
  const m = fakeWindows(w);
  const names = async (want) => (await m.scan(want)).map((n) => n.ssid);
  assert.deepStrictEqual(await names('RBQ_EXAMPLE'), ['office', 'RBQ_EXAMPLE']);
  assert.strictEqual(w.scans, 2);
  assert.deepStrictEqual(await names('RBQ_EXAMPLE'), ['office', 'RBQ_EXAMPLE']);
  assert.strictEqual(w.scans, 2);
  await names('gone');
  assert.strictEqual(w.scans, 4);
  Object.assign(w, { stale: true, miss: 1 });
  await m.connect('RBQ_EXAMPLE', null);
  assert.strictEqual(w.now, 'RBQ_EXAMPLE');
});
