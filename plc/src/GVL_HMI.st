(* Commands and status. *)
VAR_GLOBAL
    xAuto       : BOOL := TRUE;    // TRUE: the camera steers, FALSE: manual commands
    iSetGait    : INT := 1;
    rCmdX       : REAL := 0.0;     // manual, -1..1: forward
    rCmdY       : REAL := 0.0;     // left
    rCmdTurn    : REAL := 0.0;     // counter-clockwise

    iMode       : INT := 0;
    iAlarm      : INT := 0;
    iAlarmLeg   : INT := 0;        // leg that caused the alarm, 0 = none
    iPhases     : INT := 0;        // completed gait phases
    xBlocked    : BOOL;            // manual forward command suppressed by the camera
    tStepLimit  : TIME := T#3S;    // longest time for one gait step

    xSimulation : BOOL := TRUE;    // TRUE: PRG_Plant moves the robot
END_VAR
