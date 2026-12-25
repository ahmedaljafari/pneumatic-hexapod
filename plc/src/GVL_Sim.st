(* Fault injection and the obstacles of the test area. *)
VAR_GLOBAL
    xFltLift     : BOOL;     // vertical cylinder of leg 2 is stuck
    xFltSwing    : BOOL;     // swivel drive of leg 3 is stuck
    xFltFoot     : BOOL;     // contact sensor of leg 5 is dead
    xFltPressure : BOOL;     // compressed air is missing

    // Set by a pneumatic simulation: FALSE holds the gait in its current step
    xPhaseOK     : BOOL := TRUE;

    // Obstacles: rectangles in the world, m. 1..4 walls, 5..6 plates to climb, 7..8 blocks to avoid
    WORLD_N      : INT := 8;
    arX0         : ARRAY[1..8] OF REAL := [-1.6, -1.6, -1.6, 6.0, 1.1, 3.2, 3.6, 0.9];
    arX1         : ARRAY[1..8] OF REAL := [6.1, 6.1, -1.5, 6.1, 2.0, 4.4, 4.2, 1.5];
    arY0         : ARRAY[1..8] OF REAL := [-3.1, 3.0, -3.1, -3.1, -0.9, -2.3, 0.45, 1.7];
    arY1         : ARRAY[1..8] OF REAL := [-3.0, 3.1, 3.1, 3.1, 0.9, -1.5, 1.2, 2.2];
    arH          : ARRAY[1..8] OF REAL := [0.35, 0.35, 0.35, 0.35, 0.08, 0.06, 0.45, 0.45];
END_VAR
