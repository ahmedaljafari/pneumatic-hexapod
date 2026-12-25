(* Process image. On a real machine these variables are mapped to the I/O modules. *)
VAR_GLOBAL
    // Operator panel
    I_Start      : BOOL;
    I_Stop       : BOOL;
    I_Reset      : BOOL;
    I_EStopOK    : BOOL := TRUE;              // normally closed, FALSE = pressed

    // Sensors
    S_PressureOK : BOOL := TRUE;
    S_Foot       : ARRAY[1..6] OF BOOL;       // foot touches the ground
    I_rA1        : ARRAY[1..6] OF REAL;       // vertical cylinder, mm
    I_rA2        : ARRAY[1..6] OF REAL;       // radial slide, mm
    I_rA3        : ARRAY[1..6] OF REAL;       // swivel drive, degrees
    I_rDist      : ARRAY[1..3] OF REAL := [9.0, 9.0, 9.0];   // camera: free distance left, ahead, right, m

    // Actuators: setpoints for positioning axes with proportional valves
    Q_Enable     : BOOL;                      // FALSE closes all valves
    Q_rA1        : ARRAY[1..6] OF REAL;
    Q_rA2        : ARRAY[1..6] OF REAL;
    Q_rA3        : ARRAY[1..6] OF REAL;
    Q_LampRun    : BOOL;
    Q_LampAlarm  : BOOL;                      // flashing
END_VAR
