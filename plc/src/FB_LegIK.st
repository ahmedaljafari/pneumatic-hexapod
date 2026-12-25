(* Inverse kinematics of one leg: foot position in the body frame -> axis values.
   The pantograph separates height and distance, so each axis has its own formula. *)
FUNCTION_BLOCK FB_LegIK
VAR_INPUT
    iLeg   : INT;
    rX     : REAL;
    rY     : REAL;
    rZ     : REAL;
END_VAR
VAR_OUTPUT
    rA1    : REAL;       // mm
    rA2    : REAL;       // mm
    rA3    : REAL;       // degrees
    xReach : BOOL;       // position can be reached
END_VAR
VAR
    rU     : REAL;       // along the neutral direction of the leg, from the hip
    rV     : REAL;       // across
END_VAR

rU  := rX * COS(LEG_ANGLE[iLeg]) + rY * SIN(LEG_ANGLE[iLeg]) - HIP_RADIUS;
rV  := rY * COS(LEG_ANGLE[iLeg]) - rX * SIN(LEG_ANGLE[iLeg]);
rA1 := (rZ - Z_LOW) / PANTO * 1000.0;
rA2 := (SQRT(rU * rU + rV * rV) - R_IN) / PANTO * 1000.0;
rA3 := 90.0;
IF rU > 0.01 THEN
    rA3 := ATAN(rV / rU) * 57.2957795;
END_IF
xReach := rA1 >= 0.0 AND rA1 <= A1_MAX AND rA2 >= 0.0 AND rA2 <= A2_MAX AND ABS(rA3) <= A3_MAX;
rA1 := LIMIT(0.0, rA1, A1_MAX);
rA2 := LIMIT(0.0, rA2, A2_MAX);
rA3 := LIMIT(-A3_MAX, rA3, A3_MAX);
END_FUNCTION_BLOCK
