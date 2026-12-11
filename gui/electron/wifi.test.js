const test = require('node:test');
const assert = require('node:assert');
const net = require('node:net');
const os = require('node:os');
const path = require('node:path');
const fs = require('node:fs');
const { execFile } = require('node:child_process');

function probe(address) {
  const code = `process.on('uncaughtException', (e) => { console.log('UNCAUGHT ' + e.message); process.exit(3); });
    setTimeout(() => { console.log('HANG'); process.exit(4); }, 4000).unref();
    require('./wifi').current().then(() => console.log('OK'), (e) => console.log('REJECTED ' + e.message));`;
  return new Promise((resolve) => {
    execFile(process.execPath, ['-e', code], { cwd: __dirname, env: { ...process.env, DBUS_SYSTEM_BUS_ADDRESS: address } },
      (_err, stdout) => resolve(stdout.trim()));
  });
}

test('버스 소켓이 없다 — 예외 없이 거절', async () => {
  const out = await probe(`unix:path=${path.join(os.tmpdir(), 'rbq-no-such-bus')}`);
  assert.match(out, /^REJECTED /);
});

test('붙자마자 끊긴다(EPIPE) — 예외 없이 거절', async () => {
  const sock = path.join(os.tmpdir(), `rbq-dead-bus-${process.pid}`);
  fs.rmSync(sock, { force: true });
  const server = net.createServer((c) => c.destroy());
  await new Promise((r) => server.listen(sock, r));
  try {
    const out = await probe(`unix:path=${sock}`);
    assert.match(out, /^REJECTED /);
  } finally {
    server.close();
    fs.rmSync(sock, { force: true });
  }
});

const dbus = require('dbus-next');
const { applyIpv4 } = require('./wifi');
const { checkIp } = require('./ipcheck');
const plain = (v4) => Object.fromEntries(Object.entries(v4).map(([k, v]) => [k, k === 'address-data'
  ? v.value.map((a) => `${a.address.value}/${a.prefix.value}`) : v.value]));

test('직접 입력 — 옛 addresses·routes 를 지우고 address-data·gateway 를 넣는다, dns 는 둔다', () => {
  const s = { ipv4: { method: new dbus.Variant('s', 'auto'), addresses: new dbus.Variant('aau', []), routes: new dbus.Variant('aau', []),
    dns: new dbus.Variant('au', [16843009]) } };
  const v4 = plain(applyIpv4(s, { mode: 'manual', address: '192.168.0.50', prefix: 24, gateway: '192.168.0.1' }).ipv4);
  assert.deepStrictEqual(v4, { method: 'manual', 'address-data': ['192.168.0.50/24'], gateway: '192.168.0.1', dns: [16843009] });
});

test('자동 — 주소·게이트웨이를 지우고 DHCP 로', () => {
  const s = applyIpv4({}, { mode: 'manual', address: '10.0.4.50', prefix: 16 });
  assert.deepStrictEqual(plain(applyIpv4(s, { mode: 'auto' }).ipv4), { method: 'auto' });
});

test('렌더러가 넘긴 값 검사 — 틀리면 거절, 없으면 그대로 둠', () => {
  assert.strictEqual(checkIp(undefined), null);
  assert.deepStrictEqual(checkIp({ mode: 'auto', address: 'x' }), { mode: 'auto' });
  assert.deepStrictEqual(checkIp({ mode: 'manual', address: '192.168.0.50', prefix: 24 }),
    { mode: 'manual', address: '192.168.0.50', prefix: 24, gateway: undefined });
  for (const bad of [{ mode: 'manual', address: '192.168.0.500', prefix: 24 }, { mode: 'manual', address: '192.168.0.50', prefix: 33 },
    { mode: 'manual', address: '192.168.0.50', prefix: '24' }, { mode: 'manual', address: '192.168.0.50', prefix: 24, gateway: 'a;b' }, { mode: 'x' }]) {
    assert.throws(() => checkIp(bad), /IP 설정 값이 올바르지 않습니다/);
  }
});
