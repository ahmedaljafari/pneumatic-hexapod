(* Robot model for simulation. Fixed step of 20 ms, units m and s.
   The 18 axes follow their setpoints with a delay. A foot on the ground stays where it is, so the body
   moves only because the carrying legs move: its position is the best fit of all feet on the ground.
   The body is always level. Three legs are needed to raise it. *)
PROGRAM PRG_Plant
VAR CONSTANT
    T_STEP   : REAL := 0.02;
    GAIN     : REAL := 14.0;     // 1/s, position controller of an axis
    V_A1     : REAL := 125.0;    // mm/s
    V_A2     : REAL := 200.0;    // mm/s
    V_A3     : REAL := 150.0;    // degrees/s
    LANE     : REAL := 0.6;      // the camera looks along three parallel lanes
    RANGE    : REAL := 3.0;
END_VAR
VAR
    xInit    : BOOL;
    rX       : REAL := -0.5;     // body in the world
    rY       : REAL := 0.0;
    rZ       : REAL := 0.42;
    rYaw     : REAL := 0.0;
    arBx     : ARRAY[1..6] OF REAL;      // feet in the body frame
    arBy     : ARRAY[1..6] OF REAL;
    arBz     : ARRAY[1..6] OF REAL;
    arWx     : ARRAY[1..6] OF REAL;      // feet in the world. On the ground: fixed since touchdown
    arWy     : ARRAY[1..6] OF REAL;
    arGround : ARRAY[1..6] OF REAL;      // ground height below the foot
    axOn     : ARRAY[1..6] OF BOOL;
    arNeed   : ARRAY[1..6] OF REAL;      // body height that this leg asks for
    rSlip    : REAL;             // largest distance between a carrying foot and its place, now
    rSlipMax : REAL;             // ... since the start
    iOn      : INT;              // feet on the ground
    iFalls   : INT;              // scans with fewer than three
    rPath    : REAL;             // distance walked
    fbFK     : FB_LegFK;
    rBcx     : REAL;
    rBcy     : REAL;
    rWcx     : REAL;
    rWcy     : REAL;
    rNum     : REAL;
    rDen     : REAL;
    rC       : REAL;
    rS       : REAL;
    rU       : REAL;
    rV       : REAL;
    rTop     : REAL;
    iTop     : INT;
    axUsed   : ARRAY[1..6] OF BOOL;
    rNear    : REAL;
    rFar     : REAL;
    rT1      : REAL;
    rT2      : REAL;
    i        : INT;
    k        : INT;
END_VAR

// 1. Axes
FOR i := 1 TO 6 DO
    IF NOT xInit THEN
        I_rA1[i] := (Z_LOW + BODY_HEIGHT) / PANTO * -1000.0;
        I_rA2[i] := (FOOT_RADIUS - R_IN) / PANTO * 1000.0;
        I_rA3[i] := 0.0;
    ELSIF Q_Enable AND NOT xFltPressure THEN
        IF NOT (xFltLift AND i = 2) THEN
            I_rA1[i] := I_rA1[i] + LIMIT(-V_A1, (Q_rA1[i] - I_rA1[i]) * GAIN, V_A1) * T_STEP;
        END_IF
        I_rA2[i] := I_rA2[i] + LIMIT(-V_A2, (Q_rA2[i] - I_rA2[i]) * GAIN, V_A2) * T_STEP;
        IF NOT (xFltSwing AND i = 3) THEN
            I_rA3[i] := I_rA3[i] + LIMIT(-V_A3, (Q_rA3[i] - I_rA3[i]) * GAIN, V_A3) * T_STEP;
        END_IF
    END_IF
    fbFK(iLeg := i, rA1 := I_rA1[i], rA2 := I_rA2[i], rA3 := I_rA3[i]);
    arBx[i] := fbFK.rX;
    arBy[i] := fbFK.rY;
    arBz[i] := fbFK.rZ;
END_FOR

// 2. Body position: best fit of the feet on the ground
rC := COS(rYaw);
rS := SIN(rYaw);
IF NOT xInit THEN
    FOR i := 1 TO 6 DO
        axOn[i] := TRUE;
        arWx[i] := rX + rC * arBx[i] - rS * arBy[i];
        arWy[i] := rY + rS * arBx[i] + rC * arBy[i];
    END_FOR
    xInit := TRUE;
END_IF
iOn  := 0;
rBcx := 0.0;
rBcy := 0.0;
rWcx := 0.0;
rWcy := 0.0;
FOR i := 1 TO 6 DO
    IF axOn[i] THEN
        iOn  := iOn + 1;
        rBcx := rBcx + arBx[i];
        rBcy := rBcy + arBy[i];
        rWcx := rWcx + arWx[i];
        rWcy := rWcy + arWy[i];
    END_IF
END_FOR
IF iOn >= 3 THEN
    rBcx := rBcx / iOn;
    rBcy := rBcy / iOn;
    rWcx := rWcx / iOn;
    rWcy := rWcy / iOn;
    rNum := 0.0;
    rDen := 0.0;
    FOR i := 1 TO 6 DO
        IF axOn[i] THEN
            rU   := rC * (arBx[i] - rBcx) - rS * (arBy[i] - rBcy);
            rV   := rS * (arBx[i] - rBcx) + rC * (arBy[i] - rBcy);
            rNum := rNum + rU * (arWy[i] - rWcy) - rV * (arWx[i] - rWcx);
            rDen := rDen + rU * (arWx[i] - rWcx) + rV * (arWy[i] - rWcy);
        END_IF
    END_FOR
    rYaw := rYaw + ATAN(rNum / rDen);
    IF rYaw > 3.1415927 THEN
        rYaw := rYaw - 6.2831853;
    ELSIF rYaw < -3.1415927 THEN
        rYaw := rYaw + 6.2831853;
    END_IF
    rC    := COS(rYaw);
    rS    := SIN(rYaw);
    rU    := rWcx - (rC * rBcx - rS * rBcy);
    rV    := rWcy - (rS * rBcx + rC * rBcy);
    rPath := rPath + SQRT((rU - rX) * (rU - rX) + (rV - rY) * (rV - rY));
    rX    := rU;
    rY    := rV;
ELSE
    iFalls := MIN(30000, iFalls + 1);
END_IF
rSlip := 0.0;
FOR i := 1 TO 6 DO
    rU := rX + rC * arBx[i] - rS * arBy[i];
    rV := rY + rS * arBx[i] + rC * arBy[i];
    IF axOn[i] THEN
        rSlip := MAX(rSlip, SQRT((rU - arWx[i]) * (rU - arWx[i]) + (rV - arWy[i]) * (rV - arWy[i])));
    ELSE
        arWx[i] := rU;
        arWy[i] := rV;
    END_IF
    arGround[i] := 0.0;
    FOR k := 1 TO WORLD_N DO
        IF arWx[i] > arX0[k] AND arWx[i] < arX1[k] AND arWy[i] > arY0[k] AND arWy[i] < arY1[k] THEN
            arGround[i] := MAX(arGround[i], arH[k]);
        END_IF
    END_FOR
    arNeed[i] := arGround[i] - arBz[i];
    axUsed[i] := NOT axOn[i];
END_FOR
rSlipMax := MAX(rSlipMax, rSlip);

// 3. Body height: the third highest leg decides. A single leg that pushes more than the others stalls
IF iOn >= 3 THEN
    FOR k := 1 TO 3 DO
        iTop := 0;
        rTop := -9.0;
        FOR i := 1 TO 6 DO
            IF NOT axUsed[i] AND arNeed[i] > rTop THEN
                rTop := arNeed[i];
                iTop := i;
            END_IF
        END_FOR
        axUsed[iTop] := TRUE;
    END_FOR
    rZ := rTop;
END_IF
FOR i := 1 TO 6 DO
    IF axOn[i] AND arNeed[i] < rZ - 0.004 THEN
        axOn[i] := FALSE;                            // foot has left the ground
    ELSIF arNeed[i] >= rZ AND arGround[i] < 0.3 THEN
        axOn[i]  := TRUE;
        arBz[i]  := arGround[i] - rZ;                // the ground stops the foot
        I_rA1[i] := (arBz[i] - Z_LOW) / PANTO * 1000.0;
    END_IF
    // A raised foot that runs into a wall gives a contact signal as well
    S_Foot[i] := axOn[i] OR rZ + arBz[i] < arGround[i];
END_FOR
IF xFltFoot THEN
    S_Foot[5] := FALSE;
END_IF
S_PressureOK := NOT xFltPressure;

// 4. Camera: free distance to everything higher than MAX_STEP, in three lanes
FOR i := 1 TO 3 DO
    rU := rX - rS * LANE * (2 - i);
    rV := rY + rC * LANE * (2 - i);
    I_rDist[i] := RANGE;
    FOR k := 1 TO WORLD_N DO
        IF arH[k] > MAX_STEP THEN
            rNear := -99.0;
            rFar  := 99.0;
            IF ABS(rC) > 0.0001 THEN
                rT1   := (arX0[k] - rU) / rC;
                rT2   := (arX1[k] - rU) / rC;
                rNear := MAX(rNear, MIN(rT1, rT2));
                rFar  := MIN(rFar, MAX(rT1, rT2));
            ELSIF rU < arX0[k] OR rU > arX1[k] THEN
                rFar := -99.0;
            END_IF
            IF ABS(rS) > 0.0001 THEN
                rT1   := (arY0[k] - rV) / rS;
                rT2   := (arY1[k] - rV) / rS;
                rNear := MAX(rNear, MIN(rT1, rT2));
                rFar  := MIN(rFar, MAX(rT1, rT2));
            ELSIF rV < arY0[k] OR rV > arY1[k] THEN
                rFar := -99.0;
            END_IF
            IF rFar > 0.0 AND rNear <= rFar THEN
                I_rDist[i] := MIN(I_rDist[i], MAX(0.0, rNear));
            END_IF
        END_IF
    END_FOR
END_FOR
END_PROGRAM
