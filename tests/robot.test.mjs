import test from 'node:test';
import assert from 'node:assert/strict';
import { createMachine } from '../sim/machine.mjs';
import { loadSources } from '../sim/load.mjs';

const sources = loadSources();
const G = 'PRG_Hexapod.fbGait.', P = 'PRG_Plant.';
const LEGS = [0, 1, 2, 3, 4, 5];

// Distance from the middle of the body to the edge of the support polygon, negative = outside
function margin(m) {
  const x = m.get(P + 'arBx'), y = m.get(P + 'arBy'), on = m.get(P + 'axOn');
  const feet = LEGS.filter((i) => on[i]).map((i) => [x[i], y[i]]).sort((a, b) => Math.atan2(a[1], a[0]) - Math.atan2(b[1], b[0]));
  return Math.min(...feet.map((a, i) => { const b = feet[(i + 1) % feet.length]; return (a[0] * b[1] - a[1] * b[0]) / Math.hypot(b[0] - a[0], b[1] - a[1]); }));
}

// Every test runs with these checks in every single scan
function robot({ auto = false, gait = 1, x = 0, y = 0, turn = 0 } = {}) {
  const m = createMachine(sources);
  m.set('xAuto', auto); m.set('iSetGait', gait); m.command = (a, b, c) => { m.set('rCmdX', a); m.set('rCmdY', b); m.set('rCmdTurn', c); };
  m.command(x, y, turn);
  m.least = 9;
  let held;
  m.onScan = () => {
    const at = `t = ${m.plc.time / 1000} s`;
    assert.ok(m.get(P + 'iOn') >= 3, `fewer than three feet on the ground, ${at}`);
    const d = margin(m);
    m.least = Math.min(m.least, d);
    assert.ok(d > 0.08, `support margin ${d.toFixed(3)} m, ${at}`);
    assert.ok(m.get(P + 'rSlip') < 0.003, `foot slips ${m.get(P + 'rSlip')} m, ${at}`);
    assert.ok(m.get('PRG_Hexapod.xReach'), `setpoint out of the working range, ${at}`);
    // The axes stand still as soon as the valves are closed
    const axes = JSON.stringify([m.get('I_rA2'), m.get('I_rA3')]);
    if (held && !m.get('Q_Enable')) assert.equal(axes, held, `motion with closed valves, ${at}`);
    held = m.get('Q_Enable') ? null : axes;
  };
  return m;
}
const start = (m) => m.press('I_Start');
const recover = (m) => { m.press('I_Reset'); assert.equal(m.get('iMode'), 0); start(m); assert.equal(m.get('iMode'), 1); };
const pose = (m) => ['rX', 'rY', 'rYaw'].map((v) => m.get(P + v));
const near = (a, b, tol, text) => assert.ok(Math.abs(a - b) <= tol, `${text}: ${a}, expected ${b}`);

test('kinematics: forward and inverse agree over the whole working range', () => {
  const m = createMachine({ ...sources, 'T.st': `PROGRAM T
VAR
    ik : FB_LegIK;
    fk : FB_LegFK;
    n : INT := 1; a1 : REAL; a2 : REAL; a3 : REAL;
END_VAR
fk(iLeg := n, rA1 := a1, rA2 := a2, rA3 := a3);
ik(iLeg := n, rX := fk.rX, rY := fk.rY, rZ := fk.rZ);
END_PROGRAM` });
  for (let n = 1; n <= 6; n++) for (let a1 = 1; a1 < 90; a1 += 11) for (let a2 = 1; a2 < 70; a2 += 8.5) for (let a3 = -34; a3 < 35; a3 += 8.5) {
    m.set('T.n', n); m.set('T.a1', a1); m.set('T.a2', a2); m.set('T.a3', a3);
    m.plc.scan('T', 20);
    near(m.get('T.ik.rA1'), a1, 1e-4, 'A1'); near(m.get('T.ik.rA2'), a2, 1e-4, 'A2'); near(m.get('T.ik.rA3'), a3, 1e-4, 'A3');
    assert.ok(m.get('T.ik.xReach'));
  }
  m.set('T.a2', 200); m.plc.scan('T', 20);
  assert.equal(m.get('T.ik.xReach'), false);
});

for (const [gait, name] of [[1, 'tripod'], [2, 'pairs'], [3, 'wave']]) {
  test(`${name} gait: forward, sideways, turning and all together`, () => {
    for (const [x, y, turn] of [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1], [.6, .4, .5], [-.5, .5, -1]]) {
      const m = robot({ gait, x, y, turn });
      // Open floor, without walls
      for (let k = 1; k <= 8; k++) m.set(`arH[${k}]`, 0);
      start(m);
      const p0 = pose(m);
      m.until((c) => c.get('iPhases') >= 12, 90);
      const p = pose(m), dx = p[0] - p0[0], dy = p[1] - p0[1];
      if (!turn) {
        const len = Math.hypot(dx, dy);
        assert.ok(len > .1, `distance ${len}`);
        near(dx / len, x, .03, 'direction x'); near(dy / len, y, .03, 'direction y'); near(p[2], 0, .02, 'heading');
      } else assert.ok(Math.sign(p[2]) === Math.sign(turn) && Math.abs(p[2]) > .05, `heading ${p[2]}`);
      assert.equal(m.get('iMode'), 1);
    }
  });

  for (const [step, code] of [['LIFT', 10], ['SWING', 20], ['LOWER', 30]]) test(`${name} gait: emergency stop in step ${step}`, () => {
    const m = robot({ gait, x: 1 });
    start(m);
    m.until((c) => c.get('iPhases') === 3);
    m.until((c) => c.get(G + 'iStep') === code);
    m.run(.1);
    if (m.get(G + 'iStep') !== code) m.until((c) => c.get(G + 'iStep') === code);
    m.set('I_EStopOK', false); m.scan();
    assert.equal(m.get('Q_Enable'), false);
    m.scan();
    const p = pose(m);
    m.run(3);
    pose(m).forEach((v, i) => near(v, p[i], 1e-6, 'body moves'));
    m.press('I_Reset');
    assert.equal(m.get('iMode'), 3, 'no reset while the button is pressed');
    m.set('I_EStopOK', true);
    recover(m);
    m.until((c) => c.get('iPhases') >= 8);
    assert.ok(m.get(P + 'rX') > p[0]);
  });
}

test('stop: every foot returns to its neutral place, then the robot stands', () => {
  for (const gait of [1, 2, 3]) {
    const m = robot({ gait, x: .7, turn: .5 });
    start(m);
    m.until((c) => c.get('iPhases') === 7);
    m.press('I_Stop');
    m.until((c) => c.get('iMode') === 0, 40);
    m.scan();
    assert.equal(m.get(P + 'iOn'), 6);
    for (const i of LEGS) near(Math.hypot(m.get(P + 'arBx')[i], m.get(P + 'arBy')[i]), .5, .008, 'foot radius');
  }
});

test('the gait can be changed while walking', () => {
  const m = robot({ x: 1 });
  start(m);
  for (const gait of [3, 2, 1, 3]) { m.set('iSetGait', gait); const n = m.get('iPhases'); m.until((c) => c.get('iPhases') >= n + 14, 60); }
  assert.equal(m.get(G + 'iGroups'), 6);
});

for (const gait of [1, 2, 3]) test(`climbs the plate and steps down again, gait ${gait}`, () => {
  const m = robot({ gait, x: 1 });
  // The block behind the plate would make the camera stop the robot
  m.set('arH[7]', 0);
  start(m);
  let top = 0;
  m.until((c) => { top = Math.max(top, c.get(P + 'rZ')); return c.get(P + 'rX') > 2.9; }, 260);
  assert.ok(top > .465, `highest body position ${top}`);
  near(m.get(P + 'rZ'), .42, .006, 'height after the plate');
  assert.equal(m.get('iAlarm'), 0);
});

for (const [yaw, y] of [[0, 0], [1, -1], [2.5, 1], [-2, 0]]) test(`camera steers through the area for 5 minutes, start heading ${yaw}`, () => {
  const m = robot({ auto: true });
  m.set(P + 'rYaw', yaw); m.set(P + 'rY', y);
  start(m);
  for (let i = 0; i < 300; i++) {
    m.run(1);
    assert.equal(m.get('iAlarm'), 0, `alarm at ${i} s, position ${pose(m)}`);
  }
  assert.ok(m.get(P + 'rPath') > 6, `path ${m.get(P + 'rPath')}`);
});

for (const [fault, alarm, leg, sensor] of [['xFltLift', 2, 2], ['xFltSwing', 3, 3], ['xFltFoot', 4, 5], ['xFltPressure', 6, 0]]) test(`fault ${fault} gives alarm ${alarm} at leg ${leg} and the robot recovers`, () => {
  const m = robot({ x: 1 });
  start(m);
  m.until((c) => c.get('iPhases') === 4);
  m.set(fault, true);
  m.until((c) => c.get('iMode') === 3, 20);
  assert.equal(m.get('iAlarm'), alarm);
  assert.equal(m.get('iAlarmLeg'), leg);
  m.run(2);
  m.set(fault, false); m.scan();
  recover(m);
  const n = m.get('iPhases');
  m.until((c) => c.get('iPhases') >= n + 6);
  assert.equal(m.get('iAlarm'), 0);
});

test('a raised foot that hits a wall goes back after the restart', () => {
  const m = robot({ y: 1 });
  m.set(P + 'rY', 2.2);
  start(m);
  m.until((c) => c.get('iMode') === 3, 60);
  assert.equal(m.get('iAlarm'), 5);
  m.command(0, -1, 0);
  recover(m);
  m.until((c) => c.get(P + 'rY') < 1.9, 60);
  assert.equal(m.get('iAlarm'), 0);
});

test('manual mode: the camera blocks walking into a wall, turning stays possible', () => {
  const m = robot({ x: 1 });
  m.set(P + 'rX', 4.2); m.set(P + 'rY', -0.5);
  start(m);
  m.until((c) => c.get('xBlocked'), 60);
  m.run(10);
  assert.equal(m.get(G + 'iStep'), 0);
  assert.ok(m.get(P + 'rX') < 5.4);
  m.command(0, 0, 1);
  m.until((c) => Math.abs(c.get(P + 'rYaw')) > 1, 40);
});

test('commands that change all the time', () => {
  let seed = 5; const random = () => { seed = (seed * 16807) % 2147483647; return (seed / 2147483647) * 2 - 1; };
  for (const gait of [1, 2, 3]) {
    const m = robot({ gait });
    for (let k = 1; k <= 8; k++) m.set(`arH[${k}]`, 0);
    start(m);
    for (let i = 0; i < 60; i++) { m.command(random(), random(), random()); m.run(.9); }
    assert.equal(m.get('iAlarm'), 0);
  }
});

test('an external simulation can hold every step', () => {
  const m = robot({ x: 1 });
  start(m);
  for (const step of [10, 20, 30, 10]) {
    m.set('xPhaseOK', false);
    m.until((c) => c.get(G + 'iStep') === step, 5);
    m.run(2);
    assert.equal(m.get(G + 'iStep'), step);
    m.set('xPhaseOK', true); m.scan();
  }
  // A circuit that never confirms the step gives an alarm
  m.set('xPhaseOK', false);
  m.until((c) => c.get('iMode') === 3, 10);
  assert.equal(m.get('iAlarmLeg'), 0);
});
