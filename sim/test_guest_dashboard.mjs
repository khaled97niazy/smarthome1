import assert from 'node:assert/strict';
import { readFile } from 'node:fs/promises';
import { test } from 'node:test';
import { createContext, runInContext } from 'node:vm';

const firmware = await readFile(new URL('../src/main.cpp', import.meta.url), 'utf8');
const start = firmware.indexOf('const guest = id');
const end = firmware.indexOf("refreshGuestPasses().catch(error", start);
assert.ok(start >= 0 && end > start, 'Guest dashboard script found');

test('Dashboard keeps a guest QR stable across edits and reactivation', async () => {
  const elements = new Map();
  function element(id) {
    if (!elements.has(id)) elements.set(id, {
      value: '', src: '', hidden: true, disabled: false,
      replaceChildren() {}, add() {}, removeAttribute() { this.src = ''; },
      click() { return this.onclick?.(); },
    });
    return elements.get(id);
  }

  const requests = [];
  const passes = [];
  const context = createContext({
    document: { getElementById: element },
    URLSearchParams, Date, Math, encodeURIComponent,
    Option: function Option(label, value) { Object.assign(this, { label, value }); },
    async dashboardFetch(url, options) {
      if (!options) return {
        ok: true, async json() { return { clockReady: true, passes: passes.map(pass => ({ ...pass })) }; },
      };
      assert.equal(options.method, 'POST');
      const params = new URLSearchParams(url.split('?')[1]);
      const operation = params.get('operation');
      const id = 'stable-test-id';
      const expiry = Math.floor(Date.now() / 1000) + Number(params.get('seconds'));
      requests.push(Object.fromEntries(params));
      if (operation === 'issue') {
        passes.push({ id, expiry, used: 0, active: true, repeat: false, revoked: false });
      } else {
        assert.equal(params.get('id'), id);
        if (operation === 'revoke') {
          Object.assign(passes[0], { active: false, revoked: true });
        } else {
          assert.ok(operation === 'edit' || operation === 'reactivate');
          Object.assign(passes[0], { expiry, active: true, repeat: params.get('mode') === 'repeat' });
        }
      }
      return { ok: true, async text() { return id; } };
    },
  });
  const run = script => runInContext(script, context);

  run(firmware.slice(start, end));
  await run('refreshGuestPasses()');
  await run('saveGuestPass()');
  assert.equal(requests[0].seconds, '300');
  assert.equal(requests[0].mode, 'single');
  const qrUrl = () => element('guestQr').src.split('&t=')[0];
  const issuedQr = qrUrl();
  assert.ok(issuedQr.includes('stable-test-id'));

  element('guestSeconds').value = '600';
  element('guestMode').value = 'repeat';
  await run('saveGuestPass()');
  assert.equal(requests[1].operation, 'edit');
  assert.equal(requests[1].seconds, '600');
  assert.equal(requests[1].mode, 'repeat');
  assert.equal(qrUrl(), issuedQr);

  passes[0].active = false;
  await run('refreshGuestPasses()');
  assert.equal(element('guestSubmit').textContent, 'Reactivate pass');
  await run('saveGuestPass()');
  assert.equal(requests[2].operation, 'reactivate');
  assert.equal(qrUrl(), issuedQr);

  await run('saveGuestPass(true)');
  assert.equal(requests[3].operation, 'revoke');
  assert.equal(element('guestSubmit').disabled, true);
  assert.equal(element('guestShowQr').hidden, true);
});
