(* Test scenario that runs both in CODESYS and in Node: over the plate with all three gaits, with an
   emergency stop and a dead foot sensor. Every change of a state is logged. *)
PROGRAM PRG_Scenario
VAR
    iPhase    : INT := 0;
    iWait     : INT := 0;
    xFinished : BOOL;
    iScan     : INT := 0;
    aiStation : ARRAY[1..400] OF INT;    // 1 mode, 2 alarm + 10 * leg, 3 gait step + raised group, 4 phases, 5 navigation, 6 position
    aiValue   : ARRAY[1..400] OF INT;    // position: distance walked in mm at every 5th phase
    aiScan    : ARRAY[1..400] OF INT;
    iCount    : INT := 0;
    aiNow     : ARRAY[1..6] OF INT;
    aiLast    : ARRAY[1..6] OF INT := [-1, -1, -1, -1, -1, -1];
    i         : INT;
END_VAR

aiNow[1] := iMode;
aiNow[2] := iAlarm + 10 * iAlarmLeg;
aiNow[3] := PRG_Hexapod.fbGait.iStep + PRG_Hexapod.fbGait.iGroup;
aiNow[4] := iPhases;
aiNow[5] := PRG_Hexapod.fbNav.iState;
IF iPhases MOD 5 = 0 AND iPhases <> aiLast[4] THEN
    aiNow[6] := TRUNC_INT(PRG_Plant.rPath * 1000.0);
END_IF
FOR i := 1 TO 6 DO
    IF aiNow[i] <> aiLast[i] AND iCount < 400 THEN
        iCount := iCount + 1;
        aiStation[iCount] := i;
        aiValue[iCount]   := aiNow[i];
        aiScan[iCount]    := iScan;
        aiLast[i] := aiNow[i];
    END_IF
END_FOR
IF NOT xFinished THEN
    iScan := iScan + 1;
END_IF

CASE iPhase OF
    0:
        I_Start := TRUE;
        iPhase  := 1;
    1, 5, 9:
        IF iMode = MODE_RUNNING THEN
            I_Start := FALSE;
            iPhase  := iPhase + 1;
        END_IF
    2:  // emergency stop in the middle of a swing, on the way up to the plate
        IF iPhases = 10 AND PRG_Hexapod.fbGait.iStep = GS_SWING THEN
            iWait := iWait + 1;
            IF iWait = 15 THEN
                I_EStopOK := FALSE;
                iPhase    := 3;
            END_IF
        END_IF
    3:
        iWait := iWait + 1;
        IF iWait > 65 THEN
            I_EStopOK := TRUE;
            I_Reset   := TRUE;
            iSetGait  := GAIT_PAIRS;
            iPhase    := 4;
        END_IF
    4, 8:
        IF iMode = MODE_STOPPED THEN
            I_Reset := FALSE;
            I_Start := TRUE;
            iPhase  := iPhase + 1;
        END_IF
    6:  // the contact sensor of leg 5 fails: the foot goes down as far as it can, then the alarm
        IF iPhases = 18 THEN
            xFltFoot := TRUE;
        END_IF
        IF iMode = MODE_ALARM THEN
            xFltFoot := FALSE;
            iPhase   := 7;
        END_IF
    7:
        I_Reset  := TRUE;
        iSetGait := GAIT_WAVE;
        iPhase   := 8;
    10:
        IF iPhases = 28 THEN
            I_Stop := TRUE;
            iPhase := 11;
        END_IF
    11:
        IF iMode = MODE_STOPPED THEN
            I_Stop    := FALSE;
            xFinished := TRUE;
            iPhase    := 12;
        END_IF
END_CASE
END_PROGRAM
