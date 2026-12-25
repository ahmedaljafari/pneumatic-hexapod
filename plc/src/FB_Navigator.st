(* Walks straight ahead and turns away from obstacles that are too high to climb.
   The camera reports the free distance in three parallel lanes as wide as the robot. *)
FUNCTION_BLOCK FB_Navigator
VAR_INPUT
    xRun   : BOOL;
END_VAR
VAR_OUTPUT
    rDirX  : REAL;
    rTurn  : REAL;
    iState : INT := 0;
END_VAR
VAR CONSTANT
    D_TURN : REAL := 0.85;    // from the middle of the robot
    D_FREE : REAL := 1.4;
END_VAR
VAR
    rSide  : REAL := 1.0;
    rNear  : REAL;
END_VAR

rDirX := 0.0;
rTurn := 0.0;
rNear := MIN(I_rDist[2], MIN(I_rDist[1], I_rDist[3]));
IF xRun THEN
    CASE iState OF
        NS_WALK:
            rDirX := 1.0;
            IF rNear < D_TURN THEN
                rSide := 1.0;                        // left, unless the right lane is longer
                IF I_rDist[3] > I_rDist[1] THEN
                    rSide := -1.0;
                END_IF
                iState := NS_TURN;
            END_IF
        NS_TURN:
            rTurn := rSide;
            IF rNear > D_FREE THEN
                iState := NS_WALK;
            END_IF
    END_CASE
ELSE
    iState := NS_WALK;
END_IF
END_FUNCTION_BLOCK
