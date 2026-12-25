// Compares the scenario log recorded in CODESYS (tests/scenario/codesys-log.json) with the same run in Node.
import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync, existsSync } from 'node:fs';
import { createHash } from 'node:crypto';
import { compile } from '../sim/st.mjs';
import { loadSources } from '../sim/load.mjs';

const dir = new URL('./scenario/', import.meta.url);
const scenario = readFileSync(new URL('PRG_Scenario.st', dir), 'utf8');
const files = { ...loadSources(), 'PRG_Scenario.st': scenario };

function sourceHash() {
  const h = createHash('sha256');
  for (const k of Object.keys(files).sort()) h.update(k + '\n' + files[k].replace(/\r/g, ''));
  return h.digest('hex');
}

function nodeLog() {
  const plc = compile(files);
  const scan = () => { plc.scan('PLC_PRG', 0); plc.scan('PRG_Scenario', 20); };
  while (!plc.get('PRG_Scenario.xFinished')) {
    assert.ok(plc.time < 300e3, 'scenario did not finish');
    scan();
  }
  scan();
  const n = plc.get('PRG_Scenario.iCount');
  const col = (v) => plc.get(`PRG_Scenario.${v}`).slice(0, n);
  return { station: col('aiStation'), value: col('aiValue'), scan: col('aiScan') };
}
const sequence = (log, s) => log.value.filter((_, i) => log.station[i] === s);

test('scenario in Node: all three gaits, emergency stop and dead foot sensor', () => {
  const log = nodeLog();
  assert.deepEqual(sequence(log, 1), [0, 1, 3, 0, 1, 3, 0, 1, 2, 0]);
  assert.deepEqual(sequence(log, 2), [0, 1, 0, 54, 0]);
  assert.ok(log.value.length < 400);
});

const file = new URL('codesys-log.json', dir);
test('CODESYS and Node walk through the same states to the same place', { skip: !existsSync(file) && 'no CODESYS log' }, () => {
  const ref = JSON.parse(readFileSync(file, 'utf8')), log = nodeLog();
  assert.equal(ref.sourceHash, sourceHash(), 'the ST sources changed: record the CODESYS log again');
  for (const [s, name] of [[1, 'mode'], [2, 'alarm'], [3, 'gait step'], [4, 'phase'], [5, 'navigation']]) assert.deepEqual(sequence(ref, s), sequence(log, s), `${name} sequence`);
  // REAL has 32 bits in CODESYS and 64 bits here, so positions agree only approximately
  const a = sequence(ref, 6), b = sequence(log, 6);
  assert.equal(a.length, b.length);
  a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) <= 3, `distance ${v} mm, in Node ${b[i]} mm`));
});
