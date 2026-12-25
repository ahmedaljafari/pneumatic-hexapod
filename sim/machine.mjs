// One robot: the compiled PLC code plus a few helpers for tests and the 3D view.
import { compile } from './st.mjs';

export const CYCLE_MS = 20;
export const ALARMS = ['none', 'emergency stop', 'foot does not lift', 'foot does not reach its target', 'no ground below the foot', 'raised foot has hit an obstacle', 'no compressed air'];
export const MODES = ['STOPPED', 'RUNNING', 'STOPPING', 'ALARM'];

export function createMachine(files) {
  const plc = compile(files);
  const get = plc.get, set = plc.set;
  const m = {
    plc, get, set,
    scan() { plc.scan('PLC_PRG', CYCLE_MS); m.onScan?.(m); },
    run(seconds) { for (let i = Math.round((seconds * 1000) / CYCLE_MS); i > 0; i--) m.scan(); },
    // Scans until the condition holds, returns the time it took in seconds
    until(cond, limit = 120) {
      const t0 = plc.time;
      while (!cond(m)) {
        if (plc.time - t0 > limit * 1000) throw new Error(`condition not reached within ${limit} s: ${cond}`);
        m.scan();
      }
      return (plc.time - t0) / 1000;
    },
    press(name, scans = 5) { set(name, true); for (let i = 0; i < scans; i++) m.scan(); set(name, false); m.scan(); },
  };
  return m;
}
