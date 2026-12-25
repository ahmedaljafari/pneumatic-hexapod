(* Forward kinematics of one leg: axis values -> foot position in the body frame. *)
FUNCTION_BLOCK FB_LegFK
VAR_INPUT
    iLeg : INT;
    rA1  : REAL;
    rA2  : REAL;
    rA3  : REAL;
END_VAR
VAR_OUTPUT
    rX   : REAL;
    rY   : REAL;
    rZ   : REAL;
END_VAR
VAR
    rR   : REAL;
    rW   : REAL;
END_VAR

rR := R_IN + rA2 * PANTO / 1000.0;
rW := LEG_ANGLE[iLeg] + rA3 / 57.2957795;
rX := HIP_RADIUS * COS(LEG_ANGLE[iLeg]) + rR * COS(rW);
rY := HIP_RADIUS * SIN(LEG_ANGLE[iLeg]) + rR * SIN(rW);
rZ := Z_LOW + rA1 * PANTO / 1000.0;
END_FUNCTION_BLOCK
