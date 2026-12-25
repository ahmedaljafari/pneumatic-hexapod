# Pneumatic hexapod

A PLC program in Structured Text that lets a six-legged pneumatic robot walk, turn, climb a step and avoid obstacles. A 3D simulation runs **the same source files** in the browser.

![Walking over a plate and turning away from a block, 5x speed](docs/demo.gif)

18 pneumatic axes, inverse kinematics, three gaits with ground contact, and a simple camera navigation, all in the PLC. CODESYS compiles the `.st` files, and a small compiler in this repository translates them to JavaScript for the 3D view and the automated tests. There is no second, hand-written copy of the logic.

**Try it:** [open the simulation in your browser](https://ahmedaljafari.github.io/pneumatic-hexapod/), or download [docs/index.html](docs/index.html). It is one file, without libraries or a server. Press **Start** and the camera steers. Use the pad to steer yourself, change the gait while the robot walks, or tick a fault.

**Video:** [watch one linked run](https://ahmedaljafari.github.io/pneumatic-hexapod/video.mp4) (65 s, no sound). The circuit was recorded in FluidSIM 6 while it was linked to the PLC program in CODESYS. The 3D view replays the signals logged in the same run.

[![Video: 3D simulation and FluidSIM circuit in the same run](docs/video.jpg)](https://ahmedaljafari.github.io/pneumatic-hexapod/video.mp4)

## How it walks

1. The gait generator raises one group of legs. The other feet stay on the ground and carry the robot.
2. The raised feet swing forward. In the same time the carrying feet push the body forward, all with exactly the same motion, so that none of them slips.
3. The raised feet go down until **each one reports contact**. A foot on a step simply stops earlier.
4. Only then may the next group lift.

| Gait | Legs in the air | |
|---|---|---|
| Tripod | 3 | fast |
| Pairs | 2 opposite legs | |
| Wave | 1 | slow, most stable |

Direction, turning rate and gait can change at any time. If a foot is already near the end of its range after such a change, the program shortens the next step.

## Architecture

```mermaid
flowchart LR
  subgraph ST["plc/src (Structured Text)"]
    C["PRG_Hexapod<br>modes, alarms, steering"] --> N["FB_Navigator<br>camera distances"]
    C --> G["FB_Gait<br>foot positions"]
    C --> I["FB_LegIK, FB_LegFK<br>kinematics"]
    M["PRG_Plant<br>robot and terrain model"]
  end
  ST --> X[CODESYS project]
  ST --> J["sim/st.mjs<br>ST to JavaScript"]
  J --> T[Automated tests]
  J --> V[3D simulation]
```

| Path | Content |
|---|---|
| `plc/src` | PLC program and robot model |
| `plc/Hexapod.project` | CODESYS project built from `plc/src` |
| `plc/Hexapod.xml` | The same program as PLCopen XML |
| `plc/Hexapod_FluidSIM.circ` | Pneumatic and electrical circuit for FluidSIM 6 |
| `plc/fluidsim` | Link between the program and the circuit, CODESYS only |
| `sim` | ST compiler, WebGL2 renderer, 3D scene, operator panel |
| `tests` | Automated tests and the scenario that also runs in CODESYS |
| `tools` | Build, capture, CODESYS and FluidSIM scripts |

### Leg kinematics

Every leg is a pantograph with the ratio 4: the foot copies the motion of a point near the body, four times larger. A vertical cylinder and a horizontal slide move this point, and a swivel drive turns the whole leg. The pantograph separates height and distance, so each axis has its own short formula:

| Axis | Drive | Range | Formula |
|---|---|---|---|
| A1 height | vertical cylinder | 0 to 90 mm | `(z + 0.56 m) / 4` |
| A2 distance | radial slide | 0 to 70 mm | `(sqrt(u² + v²) - 0.16 m) / 4` |
| A3 swing | swivel drive | ±35° | `atan(v / u)` |

`u` and `v` are the foot position seen from the hip, along and across the neutral direction of the leg, `z` its height relative to the support plate.

### Navigation

The camera model reports the free distance in three parallel lanes, together as wide as the robot, to everything higher than 0.1 m. Lower obstacles are climbed. The robot walks straight ahead until a lane is shorter than 0.85 m, then turns to the side with more room until all lanes are free for 1.4 m.

### Alarms

An alarm closes all valves in the same scan, and every axis holds its position. After Reset and Start the gait continues where it stopped.

| Alarm | Cause |
|---|---|
| 1 | Emergency stop |
| 2 | Foot does not leave the ground within 3 s |
| 3 | Foot does not reach its target within 3 s |
| 4 | No ground below the foot, or contact sensor dead |
| 5 | Raised foot has hit something. After the restart the group goes back first |
| 6 | No compressed air |

Alarms 2 to 5 also report the leg.

### Inputs and outputs

| Inputs | | Outputs | |
|---|---|---|---|
| `I_Start`, `I_Stop`, `I_Reset` | Push buttons | `Q_Enable` | FALSE closes all valves |
| `I_EStopOK` | Emergency stop status, FALSE = pressed | `Q_rA1[1..6]` | Setpoint, vertical cylinder, mm |
| `S_PressureOK` | Pressure switch | `Q_rA2[1..6]` | Setpoint, radial slide, mm |
| `S_Foot[1..6]` | Contact sensor of each foot | `Q_rA3[1..6]` | Setpoint, swivel drive, degrees |
| `I_rA1`, `I_rA2`, `I_rA3` | Measured axis positions | `Q_LampRun`, `Q_LampAlarm` | Lamps |
| `I_rDist[1..3]` | Camera: free distance left, ahead, right | | |

## Run it

**Simulation:** open `docs/index.html`.

**Tests and build** (Node.js 20 or newer, no packages to install):

```
npm test
npm run build
```

**CODESYS** (made with V3.5 SP11 Patch 4): open `plc/Hexapod.project`, choose *Online > Simulation*, log in and start the program. Set `GVL_IO.I_Start` to TRUE and back to FALSE, like a push button. For manual steering set `xAuto` in `GVL_HMI` to FALSE and write `rCmdX`, `rCmdY` and `rCmdTurn` (-1 to 1). To rebuild the project from the source files:

```
pwsh tools/codesys.ps1 build
```

## FluidSIM circuit

![The circuit during a linked run](docs/fluidsim.png)

`plc/Hexapod_FluidSIM.circ` shows the pneumatics of the tripod gait in a simplified form: one lift and one swing cylinder for each of the two leg groups, A (legs 1, 3, 5) and B (legs 2, 4, 6), on 5/3 valves with closed centre. The control program stays in CODESYS. The two programs exchange four bytes over OPC:

| Byte in `GVL_FluidSIM` | Direction | Content, bit 0 first |
|---|---|---|
| `bFromFluid1` | to CODESYS | START, STOP, RESET, E-STOP OK, `1S1` A down, `1S2` A up, `3S1` B down, `3S2` B up |
| `bFromFluid2` | to CODESYS | `2S1` A back, `2S2` A forward, `4S1` B back, `4S2` B forward, bit 7 = circuit is running |
| `bToFluid1` | to FluidSIM | A up, A down, B up, B down, A forward, A back, B forward, B back |
| `bToFluid2` | to FluidSIM | lamps run, alarm |

A gait step ends only when the robot model and the cylinders in the circuit have both finished it. The circuit moves between end positions. It does not simulate the 18 positioning axes with proportional valves. While it is connected, the program uses the tripod gait, and the time limit of a step rises from 3 s to 15 s, because the OPC link can pause for a few seconds.

To run both together you need FluidSIM 6, the CODESYS OPC DA server and a soft PLC:

1. The OPC server needs a PLC named `PLC_GW3` that points to your soft PLC (gateway interface, address 127.0.0.1).
2. In CODESYS open `plc/Hexapod.project`, clear *Online > Simulation*, select the soft PLC, log in and start.
3. In FluidSIM open the circuit and start the simulation. Wait until it runs in real time.
4. Hold START until the run lamp comes on, usually two to five seconds. Hold RESET in the same way until the alarm lamp goes off. OPC does not transfer short presses.

Without FluidSIM the project runs with its own machine model. After the circuit has stopped, the PLC keeps the last values it received. Choose *Online > Reset warm* before you go on without FluidSIM.

`python tools/fluidsim_build.py` generates the circuit again. It takes the symbols from the examples of an installed FluidSIM 6.

## Tests

These conditions are checked in **every scan** of every walking test:

- at least three feet are on the ground,
- the centre of the body stays at least 80 mm inside the support polygon,
- no carrying foot slips by more than 3 mm,
- every setpoint is within the range of its axis,
- slide and swivel drives stand still when the valves are closed.

The tests walk in eight directions with all three gaits, climb the plate, change commands and gaits at random, and let the camera steer for five minutes from four different starting points. They press the emergency stop in every step of every gait, trigger every fault, and check the recovery. A separate test compares forward and inverse kinematics over the whole range.

One scenario, over the plate with all three gaits, an emergency stop and a dead foot sensor, also runs inside the CODESYS simulation, which records every change of state. The test compares this log with the JavaScript run: the state sequences must be identical, and the distance walked must agree within 3 mm, because `REAL` has 32 bits in CODESYS and 64 bits in JavaScript. The log carries a hash of the source files, so it cannot go out of date unnoticed. To record it again:

```
pwsh tools/codesys.ps1 scenario
```

A second CODESYS run checks the FluidSIM link without FluidSIM. `PRG_LinkTest` plays the part of the circuit, with an output delay of 10 scans, and goes through an emergency stop, Reset, Start and twelve more gait phases:

```
pwsh tools/codesys.ps1 link
```

## Limits

- Simulated only. The program has not run on a real robot or a hardware PLC.
- The robot model is kinematic: no masses, no air pressure, no friction limit. The body is always level. The tests show static stability with the centre of mass assumed in the middle of the body. They say nothing about whether the cylinders are strong enough.
- The delays and speeds of the axes are assumptions, not measurements. Real pneumatic positioning axes are less exact and depend on load and pressure.
- The camera is replaced by three calculated distances. Image processing is not part of this project.
- The navigation avoids obstacles. It has no map and no destination.
- The software emergency stop is not a safety function. A real robot needs a risk assessment and a safety circuit in hardware.
- The linked run was checked by hand on one PC with the soft PLC of CODESYS: 11 gait phases without an alarm, an emergency stop, Reset and Start. The faults were not tried with FluidSIM.
- The OPC link is slow and can pause for some seconds. Reading many variables online in CODESYS at the same time can hold it up for more than 15 s, and the program then stops with an alarm.

- `sim/st.mjs` supports only the part of Structured Text that this project uses and rejects everything else.

## Source

The idea comes from Stefan Hesse, *99 Examples of Pneumatic Applications*, Blue Digest on Automation, Festo, 2000, Example 29, p. 43: a six-legged research robot with 18 driven axes, pantograph legs and a camera. The program, the dimensions, the robot model and the 3D scene are not from the book. The book lists single pilot valves and flow control valves for the drives. This project uses positioning axes with proportional valves instead, because feet that push the body together need coordinated positions. The drives are also arranged differently: here a vertical cylinder and a horizontal slide move the pantograph. This project is not affiliated with Festo.

## License

[MIT](LICENSE)
