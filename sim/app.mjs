import { createMachine, ALARMS, MODES, CYCLE_MS } from './machine.mjs';
import { createRenderer } from './render.mjs';
import { createScene, BACKGROUND } from './scene.mjs';
import { startPanel, text, names } from './panel.mjs';

const LEGS = [0, 1, 2, 3, 4, 5], $ = (s) => document.querySelector(s);

export function startApp(sources) {
  const m = createMachine(sources);
  const r = createRenderer($('#view'));
  const scene = createScene(r, m);
  m.onScan = () => scene.step(CYCLE_MS / 1000);
  const GS = names(m, 'GS_'), NS = names(m, 'NS_'), P = (n) => m.get('PRG_Plant.' + n);

  // Seen from above: feet, support polygon and centre of the body
  const top = $('#top'), g = top.getContext('2d'), W = top.width, H = top.height, k = 150;
  const px = (x, y) => [W / 2 - y * k, H / 2 - x * k];
  function drawTop() {
    const x = P('arBx'), y = P('arBy'), on = P('axOn'), radius = m.plc.globals.HIP_RADIUS;
    g.clearRect(0, 0, W, H);
    const carry = LEGS.filter((i) => on[i]).sort((a, b) => Math.atan2(y[a], x[a]) - Math.atan2(y[b], x[b]));
    g.beginPath(); carry.forEach((i) => g.lineTo(...px(x[i], y[i]))); g.closePath();
    g.fillStyle = '#d3eadd'; g.strokeStyle = '#17804a'; g.lineWidth = 2; g.fill(); g.stroke();
    g.beginPath(); g.arc(W / 2, H / 2, .25 * k, 0, 7); g.strokeStyle = '#8f9aa0'; g.stroke();
    g.font = '600 18px system-ui,sans-serif'; g.textAlign = 'center'; g.textBaseline = 'middle';
    for (const i of LEGS) {
      const a = m.plc.globals.LEG_ANGLE[i], f = px(x[i], y[i]);
      g.beginPath(); g.moveTo(...px(radius * Math.cos(a), radius * Math.sin(a))); g.lineTo(...f); g.strokeStyle = '#1d2a30'; g.stroke();
      g.beginPath(); g.arc(...f, 15, 0, 7); g.fillStyle = on[i] ? '#17804a' : '#fff'; g.fill(); g.strokeStyle = on[i] ? '#17804a' : '#5b6a71'; g.stroke();
      g.fillStyle = on[i] ? '#fff' : '#1d2a30'; g.fillText(i + 1, f[0], f[1] + 1);
    }
    g.beginPath(); g.arc(W / 2, H / 2, 5, 0, 7); g.fillStyle = '#c21f35'; g.fill();
    // front
    g.beginPath(); g.moveTo(W / 2 - 8, H / 2 - .25 * k - 4); g.lineTo(W / 2 + 8, H / 2 - .25 * k - 4); g.lineTo(W / 2, H / 2 - .25 * k - 16); g.fill();
  }

  // Manual pad. Pressing it takes the control away from the camera
  const pad = [...document.querySelectorAll('[data-cmd]')];
  function command(b) {
    m.set('xAuto', b === $('#auto'));
    const [x, y, turn] = b === $('#auto') ? [0, 0, 0] : b.dataset.cmd.split(',').map(Number);
    m.set('rCmdX', x); m.set('rCmdY', y); m.set('rCmdTurn', turn);
    for (const o of [$('#auto'), ...pad]) o.setAttribute('aria-pressed', o === b);
  }
  for (const b of [$('#auto'), ...pad]) b.onclick = () => command(b);

  function status() {
    const mode = m.get('iMode'), a = m.get('iAlarm'), leg = m.get('iAlarmLeg'), auto = m.get('xAuto');
    text('#mode', MODES[mode]); $('#mode').dataset.mode = MODES[mode];
    text('#message', a ? `Alarm ${a}: ${ALARMS[a]}${leg ? `, leg ${leg}` : ''}. ${m.get('I_EStopOK') ? 'Clear the fault, then press Reset and Start.' : 'Release the E-STOP, then press Reset and Start.'}`
      : mode === 0 ? 'Press Start.' : mode === 2 ? 'The feet return to their neutral places.' : m.get('xBlocked') ? 'Obstacle ahead: walking forward is blocked.' : auto ? 'The camera steers.' : 'Manual commands.');
    text('#step', GS[m.get('PRG_Hexapod.fbGait.iStep')]); text('#nav', auto ? NS[m.get('PRG_Hexapod.fbNav.iState')] : 'MANUAL');
    text('#phases', m.get('iPhases')); text('#path', P('rPath').toFixed(2) + ' m');
    text('#free', m.get('I_rDist').map((d) => d.toFixed(1)).join(' / ') + ' m'); text('#slip', (P('rSlipMax') * 1000).toFixed(1) + ' mm');
    drawTop();
  }
  // The view follows the robot
  const cam = { yaw: .75, pitch: .42, dist: 3.4, target: [P('rX'), .3, -P('rY')], min: 1.6, max: 12 };
  const follow = () => { cam.target = [P('rX'), .3, -P('rY')]; return { centre: [cam.target[0], .2, cam.target[2]], extent: 2.6 }; };
  return startPanel({ sources, m, r, scene, status, bg: BACKGROUND, cam, shadow: follow });
}
