(* CODESYS only: plays the part of the FluidSIM circuit. Four cylinders follow bToFluid1, the sensors are
   returned in bFromFluid1 and 2. Like over OPC, the values are exchanged only every 10 cycles. *)
PROGRAM PRG_LinkTest
VAR
    iPhase    : INT := 0;
    iWait     : INT := 0;
    iTick     : INT := 0;
    iAlarmMax : INT := 0;
    iBefore   : INT;
    xFinished : BOOL;
    xOk       : BOOL;
    xStart    : BOOL;
    xReset    : BOOL;
    xEStopOK  : BOOL := TRUE;
    bOut      : BYTE;
    arPos     : ARRAY[1..4] OF REAL := [0.0, 0.0, 0.3, 0.6];   // lift A, lift B, swing A, swing B: 0..1
END_VAR

// Cylinders
IF bOut.0 THEN arPos[1] := MIN(1.0, arPos[1] + 0.03); END_IF
IF bOut.1 THEN arPos[1] := MAX(0.0, arPos[1] - 0.03); END_IF
IF bOut.2 THEN arPos[2] := MIN(1.0, arPos[2] + 0.03); END_IF
IF bOut.3 THEN arPos[2] := MAX(0.0, arPos[2] - 0.03); END_IF
IF bOut.4 THEN arPos[3] := MIN(1.0, arPos[3] + 0.015); END_IF
IF bOut.5 THEN arPos[3] := MAX(0.0, arPos[3] - 0.015); END_IF
IF bOut.6 THEN arPos[4] := MIN(1.0, arPos[4] + 0.015); END_IF
IF bOut.7 THEN arPos[4] := MAX(0.0, arPos[4] - 0.015); END_IF

iTick := iTick + 1;
IF iTick >= 10 THEN
    iTick := 0;
    bOut  := bToFluid1;
    bFromFluid1.0 := xStart;
    bFromFluid1.1 := FALSE;
    bFromFluid1.2 := xReset;
    bFromFluid1.3 := xEStopOK;
    bFromFluid1.4 := arPos[1] < 0.01;
    bFromFluid1.5 := arPos[1] > 0.99;
    bFromFluid1.6 := arPos[2] < 0.01;
    bFromFluid1.7 := arPos[2] > 0.99;
    bFromFluid2.0 := arPos[3] < 0.01;
    bFromFluid2.1 := arPos[3] > 0.99;
    bFromFluid2.2 := arPos[4] < 0.01;
    bFromFluid2.3 := arPos[4] > 0.99;
    bFromFluid2.7 := TRUE;
END_IF

IF iPhase <> 3 AND iPhase <> 4 THEN
    iAlarmMax := MAX(iAlarmMax, iAlarm);
END_IF
iWait := iWait + 1;
CASE iPhase OF
    0:
        IF iWait > 50 THEN xStart := TRUE; iPhase := 1; END_IF
    1:
        IF iMode = MODE_RUNNING THEN xStart := FALSE; iPhase := 2; END_IF
    2:  // emergency stop in the middle of a swing
        IF iPhases >= 3 AND bOut.4 THEN xEStopOK := FALSE; iWait := 0; iPhase := 3; END_IF
    3:
        IF iWait > 60 THEN xEStopOK := TRUE; xReset := TRUE; iWait := 0; iPhase := 4; END_IF
    4:
        IF iMode = MODE_STOPPED THEN xReset := FALSE; xStart := TRUE; iBefore := iPhases; iPhase := 5; END_IF
    5:
        IF iMode = MODE_RUNNING THEN xStart := FALSE; iPhase := 6; END_IF
    6:
        IF iPhases >= iBefore + 12 THEN
            xOk := iAlarmMax = 0 AND PRG_Plant.iFalls = 0 AND PRG_Plant.rSlipMax < 0.005;
            xFinished := TRUE;
            iPhase := 7;
        END_IF
END_CASE
END_PROGRAM
