// Draws the robot and its test area. Joint positions come from the measured axis values, the body pose
// and the feet from PRG_Plant. World of the plant: x forward, y left, z up, in m. View: x, z, -y.
const RGB = (h) => [16, 8, 0].map((s) => (((h >> s) & 255) / 255) ** 1.12);
const COL = {
  floor: RGB(0xd2d6d3), wall: RGB(0x8b9691), plate: RGB(0xc98f3a), block: RGB(0x5f7480), alu: RGB(0xc3cacd), dark: RGB(0x262d31), steel: RGB(0x8f9aa0),
  link: RGB(0xe07a1f), link2: RGB(0x33434b), valve: RGB(0x1f7a8c), rubber: RGB(0x1b1f22), on: RGB(0x2cc66a), off: RGB(0x59646a), red: RGB(0xd7263d), print: RGB(0xa9b0ac), ray: RGB(0xd7263d),
};
export const BACKGROUND = RGB(0xe4e8e6);
const LINK1 = .26, LINK2 = .46;      // pivot - knee and knee - foot
const LEGS = [0, 1, 2, 3, 4, 5];

export function createScene(r, m) {
  const P = (n) => m.get('PRG_Plant.' + n), G = m.plc.globals;
  const { HIP_RADIUS, PIVOT_R, PANTO, Z_LOW, R_IN, MAX_STEP } = G, ANGLE = G.LEG_ANGLE;
  const prints = [];
  let on = LEGS.map(() => true);
  const V = (x, y, z) => [x, z, -y];

  function step() {
    const now = P('axOn');
    for (const i of LEGS) if (now[i] && !on[i]) prints.push(V(P('arWx')[i], P('arWy')[i], P('arGround')[i] + .002));
    if (prints.length > 120) prints.splice(0, prints.length - 120);
    on = now.slice();
  }

  function draw() {
    const bx = P('rX'), by = P('rY'), bz = P('rZ'), yaw = P('rYaw'), c = Math.cos(yaw), s = Math.sin(yaw);
    area();
    for (const p of prints) r.cyl(p, .05, .003, COL.print, { gloss: 0, shadow: false });
    const at = (x, y, z) => V(bx + c * x - s * y, by + s * x + c * y, bz + z);
    body(at, yaw);
    for (const i of LEGS) leg(at, yaw, i);
    // Camera lanes
    const dist = m.get('I_rDist');
    for (let i = 0; i < 3; i++) {
      const y = .6 * (1 - i), free = dist[i];
      const w = (x) => V(bx + c * x - s * y, by + s * x + c * y, .006);
      if (free < 2.99) r.rod(w(.5), w(Math.max(.52, free)), .008, COL.ray, { glow: .6, shadow: false });
    }
  }

  function area() {
    r.box([2.25, -.02, 0], [30, .04, 30], COL.floor, { kind: 3, gloss: 0, shadow: false });
    const [x0, x1, y0, y1, h] = ['arX0', 'arX1', 'arY0', 'arY1', 'arH'].map((n) => m.get(n));
    for (let k = 0; k < x0.length; k++) if (h[k] > 0) r.box(V((x0[k] + x1[k]) / 2, (y0[k] + y1[k]) / 2, h[k] / 2), [x1[k] - x0[k], h[k], y1[k] - y0[k]], k < 4 ? COL.wall : h[k] > MAX_STEP ? COL.block : COL.plate, { gloss: .04 });
  }

  function body(at, yaw) {
    // Lower support plate and upper plate on spacers
    r.cyl(at(0, 0, 0), .5, .014, COL.alu, { gloss: .3 });
    r.cyl(at(0, 0, .235), .34, .01, COL.alu, { gloss: .3 });
    for (const i of LEGS) { const a = ANGLE[i] + Math.PI / 6; r.rod(at(.14 * Math.cos(a), .14 * Math.sin(a), 0), at(.14 * Math.cos(a), .14 * Math.sin(a), .235), .014, COL.steel); }
    // Valve terminal, one valve for each axis, and controller
    r.box(at(-.02, 0, .045), [.12, .07, .17], COL.dark, { yaw });
    for (let k = 0; k < 6; k++) r.box(at(-.02, -.07 + k * .028, .088), [.1, .02, .022], COL.valve, { yaw });
    r.box(at(-.01, 0, .275), [.19, .07, .13], COL.link2, { yaw, gloss: .25 });
    const mode = m.get('iMode');
    r.cyl(at(-.06, 0, .325), .03, .03, mode === 3 ? COL.red : mode ? COL.on : COL.off, { glow: m.get('Q_LampRun') || m.get('Q_LampAlarm') ? 1 : 0 });
    // Camera, looks forward
    r.rod(at(.12, 0, .24), at(.12, 0, .3), .02, COL.steel);
    r.box(at(.135, 0, .325), [.07, .06, .11], COL.dark, { yaw, gloss: .3 });
    for (const y of [-.03, .03]) r.rod(at(.165, y, .325), at(.185, y, .325), .032, COL.valve, { gloss: .6 });
  }

  function leg(at, yaw, i) {
    const a0 = ANGLE[i], a = a0 + (m.get('I_rA3')[i] * Math.PI) / 180;
    const hx = HIP_RADIUS * Math.cos(a0), hy = HIP_RADIUS * Math.sin(a0);
    // Point in the plane of the leg: distance from the hip axis, height, sideways
    const q = ([d, z], side = 0) => at(hx + d * Math.cos(a) - side * Math.sin(a), hy + d * Math.sin(a) + side * Math.cos(a), z);
    const F = [R_IN + (m.get('I_rA2')[i] * PANTO) / 1000, Z_LOW + (m.get('I_rA1')[i] * PANTO) / 1000], O = [PIVOT_R, 0];
    // Knee: intersection of two circles, the outer one
    const dx = F[0] - O[0], dz = F[1] - O[1], d = Math.hypot(dx, dz);
    const t = (d * d + LINK1 * LINK1 - LINK2 * LINK2) / (2 * d), h = Math.sqrt(Math.max(0, LINK1 * LINK1 - t * t));
    const Kn = [O[0] + (t * dx - h * dz) / d, O[1] + (t * dz + h * dx) / d];
    const mix = (u, v, k) => [u[0] + (v[0] - u[0]) * k, u[1] + (v[1] - u[1]) * k];
    const A = mix(O, Kn, 1 / PANTO), Q = mix(O, F, 1 / PANTO), C = mix(Kn, F, 1 / PANTO);
    const bar = (u, v, w, color, side = 0) => r.rod(q(u, side), q(v, side), w, color, { gloss: .25 });
    const pin = (u, w = .06) => r.rod(q(u, -w / 2), q(u, w / 2), .016, COL.steel);

    // Swivel drive below the plate, vertical cylinder on the radial slide above it
    r.cyl(at(hx, hy, -.022), .085, .03, COL.dark);
    r.rod(q([0, -.03]), q(O), .03, COL.dark);
    r.cyl(at(hx, hy, .014), .075, .014, COL.steel);
    r.rod(q([-.03, .03]), q([.13, .03]), .018, COL.dark);
    r.rod(q([Q[0], .045]), q([Q[0], .185]), .044, COL.alu, { gloss: .5 });
    for (const z of [.045, .185]) r.rod(q([Q[0], z - .008]), q([Q[0], z + .008]), .052, COL.dark);
    r.rod(q([Q[0], .04]), q(Q), .012, COL.steel, { gloss: .6 });

    for (const side of [-.018, .018]) { bar(O, Kn, .017, COL.link, side); bar(Q, C, .011, COL.link2, side); }
    bar(A, Q, .012, COL.link2); bar(Kn, F, .022, COL.link);
    for (const u of [O, Kn, A, Q, C]) pin(u);
    const touch = m.get('S_Foot')[i];
    r.cyl(q([F[0], F[1] + .012]), .055, .024, COL.rubber, { gloss: 0 });
    r.cyl(q([F[0], F[1] + .032]), .036, .016, touch ? COL.on : COL.off, { glow: touch ? .8 : 0 });
  }
  return { step, draw };
}
