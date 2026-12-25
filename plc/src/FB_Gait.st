(* Gait generator. The legs form groups. One group is raised at a time and moves forward while the other
   feet push the body. The next group may lift only after every foot of this one has reported contact.
   All positions are foot positions in the body frame. *)
FUNCTION_BLOCK FB_Gait
VAR_INPUT
    xEnable   : BOOL;        // FALSE freezes the gait
    xWalk     : BOOL;        // FALSE: return to the neutral stance and stand
    iGait     : INT;
    rDirX     : REAL;        // -1..1
    rDirY     : REAL;
    rTurn     : REAL;
    arFx      : ARRAY[1..6] OF REAL;     // measured positions
    arFy      : ARRAY[1..6] OF REAL;
    arFz      : ARRAY[1..6] OF REAL;
END_VAR
VAR_OUTPUT
    arX       : ARRAY[1..6] OF REAL;     // setpoints
    arY       : ARRAY[1..6] OF REAL;
    arZ       : ARRAY[1..6] OF REAL := [-0.42, -0.42, -0.42, -0.42, -0.42, -0.42];
    iStep     : INT := 0;
    iGroup    : INT := 1;    // group that is or was raised last
    iGroups   : INT := 2;
    axSwing   : ARRAY[1..6] OF BOOL;     // leg belongs to the raised group
    xPhase    : BOOL;        // one scan: a group has landed
    iAlarm    : INT;
    iAlarmLeg : INT;
END_VAR
VAR CONSTANT
    T_STEP    : REAL := 0.02;
    T_SWING   : REAL := 0.7;     // s
    HALF_STEP : REAL := 0.06;    // largest distance of a foot from neutral, m
    HALF_TURN : REAL := 0.12;    // the same as an angle around the body, rad
    REACH     : REAL := 0.07;    // no carrying foot may be further from neutral than this, m
    V_LIFT    : REAL := 0.35;    // m/s
    V_LOWER   : REAL := 0.25;
    Z_DEEPEST : REAL := -0.53;
END_VAR
VAR
    xInit     : BOOL;
    iSettle   : INT;         // groups that already stand in the neutral position
    iActGait  : INT := 1;
    rStepX    : REAL;        // body motion during this phase
    rStepY    : REAL;
    rStepA    : REAL;
    rTime     : REAL;        // progress of the swing, 0..1
    rPart     : REAL;        // smoothed progress
    rOldPart  : REAL;
    rSign     : REAL := 1.0; // -1: the swing runs backwards after a collision
    arFromX   : ARRAY[1..6] OF REAL;
    arFromY   : ARRAY[1..6] OF REAL;
    arToX     : ARRAY[1..6] OF REAL;
    arToY     : ARRAY[1..6] OF REAL;
    axDown    : ARRAY[1..6] OF BOOL;
    iTimed    : INT := -1;
    tonStep   : TON;
    rScale    : REAL;
    rHalf     : REAL;
    rNx       : REAL;
    rNy       : REAL;
    rDx       : REAL;
    rDy       : REAL;
    rDa       : REAL;
    rDz       : REAL;
    xFits     : BOOL;
    k         : INT;
    iBusy     : INT;         // leg that is not ready yet
    i         : INT;
END_VAR

xPhase := FALSE;
iAlarm := AL_NONE;
IF NOT xInit THEN
    FOR i := 1 TO 6 DO
        arX[i] := (HIP_RADIUS + FOOT_RADIUS) * COS(LEG_ANGLE[i]);
        arY[i] := (HIP_RADIUS + FOOT_RADIUS) * SIN(LEG_ANGLE[i]);
    END_FOR
    xInit := TRUE;
END_IF

tonStep(IN := xEnable AND iStep = iTimed AND iStep <> GS_STAND, PT := tStepLimit);
iTimed := iStep;

IF xEnable THEN
    iBusy := 0;
    CASE iStep OF
        GS_STAND:
            IF xWalk THEN
                iSettle := 0;
                iGroup  := 0;
                iStep   := GS_LOWER;         // the block at the end selects the first group
            END_IF

        GS_LIFT:
            FOR i := 1 TO 6 DO
                IF axSwing[i] THEN
                    arZ[i] := MIN(LIFT_HEIGHT - BODY_HEIGHT, arZ[i] + V_LIFT * T_STEP);
                    IF arFz[i] < LIFT_HEIGHT - BODY_HEIGHT - 0.01 OR S_Foot[i] THEN
                        iBusy := i;
                    END_IF
                END_IF
            END_FOR
            IF iBusy = 0 AND xPhaseOK THEN
                rTime := 0.0;
                rPart := 0.0;
                rSign := 1.0;
                iStep := GS_SWING;
            END_IF

        GS_SWING:
            rTime    := LIMIT(0.0, rTime + rSign * T_STEP / T_SWING, 1.0);
            rOldPart := rPart;
            rPart    := rTime * rTime * (3.0 - 2.0 * rTime);
            // Carrying feet: exactly the opposite of the body motion, the same for all, so nothing slips
            rDx := rStepX * (rPart - rOldPart);
            rDy := rStepY * (rPart - rOldPart);
            rDa := rStepA * (rPart - rOldPart);
            // Body height: the mean of the carrying feet returns slowly to the nominal height
            rDz    := 0.0;
            rScale := 0.0;
            FOR i := 1 TO 6 DO
                IF NOT axSwing[i] THEN
                    rDz    := rDz - BODY_HEIGHT - arZ[i];
                    rScale := rScale + 1.0;
                END_IF
            END_FOR
            rDz := LIMIT(-0.0012, rDz / rScale, 0.0012);
            FOR i := 1 TO 6 DO
                IF axSwing[i] THEN
                    arX[i] := arFromX[i] + (arToX[i] - arFromX[i]) * rPart;
                    arY[i] := arFromY[i] + (arToY[i] - arFromY[i]) * rPart;
                    IF ABS(arFx[i] - arX[i]) > 0.006 OR ABS(arFy[i] - arY[i]) > 0.006 THEN
                        iBusy := i;
                    END_IF
                    IF S_Foot[i] AND rSign > 0.0 THEN
                        rSign     := -1.0;           // after the restart the group goes back
                        iAlarm    := AL_COLLISION;
                        iAlarmLeg := i;
                    END_IF
                ELSE
                    rNx    := arX[i] - rDx;
                    rNy    := arY[i] - rDy;
                    arX[i] := rNx * COS(rDa) + rNy * SIN(rDa);
                    arY[i] := rNy * COS(rDa) - rNx * SIN(rDa);
                    arZ[i] := arZ[i] + rDz;
                END_IF
            END_FOR
            IF ((rSign > 0.0 AND rTime >= 1.0) OR (rSign < 0.0 AND rTime <= 0.0)) AND iBusy = 0 AND xPhaseOK THEN
                FOR i := 1 TO 6 DO
                    axDown[i] := NOT axSwing[i];
                END_FOR
                iStep := GS_LOWER;
            END_IF

        GS_LOWER:
            FOR i := 1 TO 6 DO
                IF iGroup > 0 AND NOT axDown[i] THEN
                    IF S_Foot[i] THEN
                        arZ[i]    := arFz[i];        // stop here, whatever the height is
                        axDown[i] := TRUE;
                    ELSIF arZ[i] <= Z_DEEPEST THEN
                        iBusy     := i;
                        iAlarm    := AL_NO_GROUND;
                        iAlarmLeg := i;
                    ELSE
                        iBusy  := i;
                        arZ[i] := arZ[i] - V_LOWER * T_STEP;
                    END_IF
                END_IF
            END_FOR
            IF iBusy = 0 AND (xPhaseOK OR iGroup = 0) THEN
                xPhase := iGroup > 0;
                IF iGroup > 0 AND NOT xWalk THEN
                    iSettle := iSettle + 1;
                ELSE
                    iSettle := 0;
                END_IF
                IF iSettle > iGroups THEN
                    iStep := GS_STAND;               // every group has made one step to neutral
                ELSE
                    // Next group. The gait changes only at the start of a cycle
                    iGroup := iGroup + 1;
                    IF iGroup > iGroups OR iGroup = 1 THEN
                        iGroup   := 1;
                        iActGait := iGait;
                        CASE iActGait OF
                            GAIT_PAIRS: iGroups := 3;
                            GAIT_WAVE:  iGroups := 6;
                        ELSE
                            iGroups := 2;
                        END_CASE
                    END_IF
                    // Body motion of this phase. A foot is carried for iGroups - 1 phases
                    rHalf  := INT_TO_REAL(iGroups - 1) / 2.0;
                    rScale := MAX(1.0, SQRT(rDirX * rDirX + rDirY * rDirY) + ABS(rTurn));
                    rStepX := 0.0;
                    rStepY := 0.0;
                    rStepA := 0.0;
                    IF xWalk THEN
                        rStepX := rDirX / rScale * HALF_STEP / rHalf;
                        rStepY := rDirY / rScale * HALF_STEP / rHalf;
                        rStepA := rTurn / rScale * HALF_TURN / rHalf;
                    END_IF
                    FOR i := 1 TO 6 DO
                        axSwing[i] := (i - 1) MOD iGroups = iGroup - 1;
                    END_FOR
                    FOR i := 1 TO 6 DO
                        arFromX[i] := arX[i];
                        arFromY[i] := arY[i];
                        rNx      := (HIP_RADIUS + FOOT_RADIUS) * COS(LEG_ANGLE[i]);
                        rNy      := (HIP_RADIUS + FOOT_RADIUS) * SIN(LEG_ANGLE[i]);
                        rDa      := rStepA * rHalf;
                        arToX[i] := rNx * COS(rDa) - rNy * SIN(rDa) + rStepX * rHalf;
                        arToY[i] := rNy * COS(rDa) + rNx * SIN(rDa) + rStepY * rHalf;
                    END_FOR
                    // After a change of direction or gait a carrying foot may already be near its limit:
                    // shorten the step until all of them stay within reach. The raised feet still go to
                    // their new places, so the next steps are longer again
                    xFits := FALSE;
                    FOR k := 1 TO 12 DO
                        IF NOT xFits THEN
                            xFits := TRUE;
                            FOR i := 1 TO 6 DO
                                IF NOT axSwing[i] THEN
                                    rNx := arX[i] - rStepX;
                                    rNy := arY[i] - rStepY;
                                    rDx := rNx * COS(rStepA) + rNy * SIN(rStepA) - (HIP_RADIUS + FOOT_RADIUS) * COS(LEG_ANGLE[i]);
                                    rDy := rNy * COS(rStepA) - rNx * SIN(rStepA) - (HIP_RADIUS + FOOT_RADIUS) * SIN(LEG_ANGLE[i]);
                                    IF rDx * rDx + rDy * rDy > REACH * REACH THEN
                                        xFits := FALSE;
                                    END_IF
                                END_IF
                            END_FOR
                            IF NOT xFits THEN
                                rStepX := rStepX * 0.75;
                                rStepY := rStepY * 0.75;
                                rStepA := rStepA * 0.75;
                            END_IF
                        END_IF
                    END_FOR
                    IF NOT xFits THEN
                        rStepX := 0.0;
                        rStepY := 0.0;
                        rStepA := 0.0;
                    END_IF
                    iStep := GS_LIFT;
                END_IF
            END_IF
    END_CASE

    // Supervision: the step is not finished in time. Leg 0: an external simulation has not confirmed it
    IF tonStep.Q AND iStep = iTimed AND iAlarm = AL_NONE THEN
        iAlarmLeg := iBusy;
        CASE iStep OF
            GS_LIFT:  iAlarm := AL_LIFT;
            GS_SWING: iAlarm := AL_SWING;
            GS_LOWER: iAlarm := AL_NO_GROUND;
        END_CASE
    END_IF
END_IF
END_FUNCTION_BLOCK
