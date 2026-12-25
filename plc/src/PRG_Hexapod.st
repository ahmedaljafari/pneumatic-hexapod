(* Robot control: modes, alarms, steering, gait and kinematics. *)
PROGRAM PRG_Hexapod
VAR
    fbGait     : FB_Gait;
    fbNav      : FB_Navigator;
    fbIK       : FB_LegIK;
    fbFK       : FB_LegFK;
    rtStart    : R_TRIG;
    rtReset    : R_TRIG;
    xEnable    : BOOL;
    arFx       : ARRAY[1..6] OF REAL;     // measured foot positions, body frame
    arFy       : ARRAY[1..6] OF REAL;
    arFz       : ARRAY[1..6] OF REAL;
    rDirX      : REAL;
    rDirY      : REAL;
    rTurn      : REAL;
    xReach     : BOOL;                    // all setpoints within the working range
    tonLampOn  : TON;
    tonLampOff : TON;
    i          : INT;
END_VAR
VAR CONSTANT
    D_BLOCK    : REAL := 0.8;             // manual mode: no walking forward below this distance
END_VAR

rtStart(CLK := I_Start);
rtReset(CLK := I_Reset);

// 1. Modes
IF iAlarm = AL_NONE THEN
    IF NOT I_EStopOK THEN
        iAlarm    := AL_ESTOP;
        iAlarmLeg := 0;
    ELSIF NOT S_PressureOK THEN
        iAlarm    := AL_PRESSURE;
        iAlarmLeg := 0;
    END_IF
END_IF
IF iAlarm <> AL_NONE THEN
    iMode := MODE_ALARM;
    IF rtReset.Q AND I_EStopOK AND S_PressureOK THEN
        iAlarm    := AL_NONE;
        iAlarmLeg := 0;
        iMode     := MODE_STOPPED;
    END_IF
ELSIF I_Stop THEN
    IF iMode = MODE_RUNNING THEN
        iMode := MODE_STOPPING;
    END_IF
ELSIF rtStart.Q THEN
    iMode := MODE_RUNNING;
END_IF
xEnable := iMode = MODE_RUNNING OR iMode = MODE_STOPPING;

// 2. Measured foot positions
FOR i := 1 TO 6 DO
    fbFK(iLeg := i, rA1 := I_rA1[i], rA2 := I_rA2[i], rA3 := I_rA3[i]);
    arFx[i] := fbFK.rX;
    arFy[i] := fbFK.rY;
    arFz[i] := fbFK.rZ;
END_FOR

// 3. Steering: camera or operator
fbNav(xRun := xAuto AND iMode = MODE_RUNNING);
xBlocked := FALSE;
IF xAuto THEN
    rDirX := fbNav.rDirX;
    rDirY := 0.0;
    rTurn := fbNav.rTurn;
ELSE
    rDirX := LIMIT(-1.0, rCmdX, 1.0);
    rDirY := LIMIT(-1.0, rCmdY, 1.0);
    rTurn := LIMIT(-1.0, rCmdTurn, 1.0);
    IF rDirX > 0.0 AND MIN(I_rDist[2], MIN(I_rDist[1], I_rDist[3])) < D_BLOCK THEN
        rDirX    := 0.0;
        xBlocked := TRUE;
    END_IF
END_IF

// 4. Gait
fbGait(xEnable := xEnable,
       xWalk   := iMode = MODE_RUNNING AND ABS(rDirX) + ABS(rDirY) + ABS(rTurn) > 0.05,
       iGait   := iSetGait,
       rDirX   := rDirX,
       rDirY   := rDirY,
       rTurn   := rTurn,
       arFx    := arFx,
       arFy    := arFy,
       arFz    := arFz);
IF fbGait.xPhase THEN
    iPhases := iPhases + 1;
    IF iPhases >= 30000 THEN
        iPhases := 0;
    END_IF
END_IF
IF iMode = MODE_STOPPING AND fbGait.iStep = GS_STAND THEN
    iMode := MODE_STOPPED;
END_IF

// 5. Alarms: the first one closes the valves in the same scan
IF fbGait.iAlarm <> AL_NONE THEN
    iAlarm    := fbGait.iAlarm;
    iAlarmLeg := fbGait.iAlarmLeg;
    iMode     := MODE_ALARM;
END_IF
Q_Enable := iMode = MODE_RUNNING OR iMode = MODE_STOPPING;

// 6. Setpoints of the 18 axes
xReach := TRUE;
FOR i := 1 TO 6 DO
    fbIK(iLeg := i, rX := fbGait.arX[i], rY := fbGait.arY[i], rZ := fbGait.arZ[i]);
    Q_rA1[i] := fbIK.rA1;
    Q_rA2[i] := fbIK.rA2;
    Q_rA3[i] := fbIK.rA3;
    xReach   := xReach AND fbIK.xReach;
END_FOR

// 7. Signal lamps
tonLampOn(IN := NOT tonLampOff.Q, PT := T#500MS);
tonLampOff(IN := tonLampOn.Q, PT := T#500MS);
Q_LampRun   := Q_Enable;
Q_LampAlarm := iMode = MODE_ALARM AND NOT tonLampOn.Q;
END_PROGRAM
