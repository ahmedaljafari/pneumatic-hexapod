(* Runs before PLC_PRG. With FluidSIM connected, the push buttons come from the circuit, and a gait step ends
   only when the cylinders in the circuit have finished it too. The circuit contains one lift cylinder and one
   swing cylinder for each of the two tripods A (legs 1, 3, 5) and B (legs 2, 4, 6), so the gait is always
   the tripod gait. Feet, ground and camera stay in PRG_Plant. *)
PROGRAM PRG_FluidSIM
VAR
    xLinked       : BOOL;
    xWasConnected : BOOL;
    xA            : BOOL;        // tripod A is the raised group
    xLift         : BOOL;
    xSwing        : BOOL;
    xLower        : BOOL;
END_VAR

xLinked := bFromFluid2.7;
xA      := PRG_Hexapod.fbGait.iGroup = 1;
xLift   := Q_Enable AND PRG_Hexapod.fbGait.iStep = GS_LIFT;
xSwing  := Q_Enable AND PRG_Hexapod.fbGait.iStep = GS_SWING;
xLower  := Q_Enable AND PRG_Hexapod.fbGait.iStep = GS_LOWER;

IF xLinked THEN
    tStepLimit := T#15S;                     // the OPC link can stop for a few seconds
    iSetGait   := GAIT_TRIPOD;
    I_Start    := bFromFluid1.0;
    I_Stop     := bFromFluid1.1;
    I_Reset    := bFromFluid1.2;
    I_EStopOK  := bFromFluid1.3;             // normally closed contact
    // Lift: 1S1 A down, 1S2 A up, 3S1 B down, 3S2 B up. Swing: 2S1 A back, 2S2 A front, 4S1 B back, 4S2 B front
    xPhaseOK   := FALSE;
    IF xLift THEN
        xPhaseOK := (xA AND bFromFluid1.5) OR (NOT xA AND bFromFluid1.7);
    ELSIF xSwing THEN
        xPhaseOK := (xA AND bFromFluid2.1 AND bFromFluid2.2) OR (NOT xA AND bFromFluid2.0 AND bFromFluid2.3);
    ELSIF xLower THEN
        xPhaseOK := (xA AND bFromFluid1.4) OR (NOT xA AND bFromFluid1.6);
    END_IF
ELSIF xWasConnected THEN
    I_Start    := FALSE;
    I_Stop     := FALSE;
    I_Reset    := FALSE;
    I_EStopOK  := TRUE;
    xPhaseOK   := TRUE;
    tStepLimit := T#3S;
END_IF
xWasConnected := xLinked;

// Both coils of a 5/3 valve off: the cylinder is shut in and stops
bToFluid1.0 := xLift AND xA;                 // A up
bToFluid1.1 := xLower AND xA;                // A down
bToFluid1.2 := xLift AND NOT xA;             // B up
bToFluid1.3 := xLower AND NOT xA;            // B down
bToFluid1.4 := xSwing AND xA;                // A forward
bToFluid1.5 := xSwing AND NOT xA;            // A back: tripod A pushes the body
bToFluid1.6 := xSwing AND NOT xA;            // B forward
bToFluid1.7 := xSwing AND xA;                // B back
bToFluid2.0 := Q_LampRun;
bToFluid2.1 := Q_LampAlarm;
END_PROGRAM
