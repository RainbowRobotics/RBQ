const test = require('node:test');
const assert = require('node:assert');
const Module = require('node:module');

let decide;
const stubs = {
  electron: {
    app: { requestSingleInstanceLock: () => true, on() {}, whenReady: async () => {} },
    ipcMain: { on() {} },
    session: { defaultSession: { setPermissionRequestHandler: (h) => { decide = h; }, on() {} } },
  },
  net: { createServer: () => ({ once() { return this; }, listen() {} }) },
  './wifi': {}, './wifi-netsh': {}, './ai': {},
};
const load = Module._load;
Module._load = (id, ...rest) => stubs[id] ?? load(id, ...rest);
require('./main');
Module._load = load;

const allowed = (perm, url) => {
  let ok;
  decide({ getURL: () => url }, perm, (v) => { ok = v; });
  return ok;
};
const OURS = 'http://localhost:8090/';
const USED = ['media', 'screen-wake-lock', 'fullscreen', 'clipboard-sanitized-write'];

test('앱이 쓰는 권한은 우리 화면에만 허용한다', () => {
  for (const perm of USED) {
    assert.strictEqual(allowed(perm, OURS), true, perm);
    assert.strictEqual(allowed(perm, 'https://example.com/'), false, `${perm} 바깥 페이지`);
  }
});

test('앱이 안 쓰는 권한은 우리 화면이어도 거절한다', () => {
  for (const perm of ['geolocation', 'notifications', 'clipboard-read', 'openExternal', 'pointerLock']) {
    assert.strictEqual(allowed(perm, OURS), false, perm);
  }
});
