(* Codes and dimensions of the robot. Shared by the PLC program, the tests and the 3D view. *)
VAR_GLOBAL CONSTANT
    // Operating modes
    MODE_STOPPED  : INT := 0;
    MODE_RUNNING  : INT := 1;
    MODE_STOPPING : INT := 2;    // puts every foot back to its neutral place, then stops
    MODE_ALARM    : INT := 3;    // all axes hold their position

    // Gait steps
    GS_STAND      : INT := 0;
    GS_LIFT       : INT := 10;   // the feet of one group go up, the others carry
    GS_SWING      : INT := 20;   // the raised feet go forward, the others push the body
    GS_LOWER      : INT := 30;   // the raised feet go down until each one touches the ground

    // Gaits
    GAIT_TRIPOD   : INT := 1;    // 2 groups of 3 legs, fast
    GAIT_PAIRS    : INT := 2;    // 3 groups of 2 opposite legs
    GAIT_WAVE     : INT := 3;    // 6 groups of 1 leg, slow and most stable

    // Navigation states
    NS_WALK       : INT := 0;
    NS_TURN       : INT := 10;

    // Alarms, the first one is latched
    AL_NONE       : INT := 0;
    AL_ESTOP      : INT := 1;
    AL_LIFT       : INT := 2;    // foot does not leave the ground
    AL_SWING      : INT := 3;    // foot does not reach its target
    AL_NO_GROUND  : INT := 4;    // no contact down to the lowest position
    AL_COLLISION  : INT := 5;    // raised foot has hit something
    AL_PRESSURE   : INT := 6;

    // Robot, m and rad. x forward, y left, z up, origin in the middle of the support plate.
    // Leg coordinates: A1 height, A2 distance from the hip, A3 swing angle
    HIP_RADIUS    : REAL := 0.2;
    FOOT_RADIUS   : REAL := 0.3;     // neutral distance hip - foot
    BODY_HEIGHT   : REAL := 0.42;    // support plate above the ground
    PIVOT_R       : REAL := 0.03;    // fixed point of the pantograph, in front of the hip axis
    PANTO         : REAL := 4.0;     // ratio of the pantograph: 10 mm at the cylinder = 40 mm at the foot
    Z_LOW         : REAL := -0.56;   // foot height at A1 = 0
    R_IN          : REAL := 0.16;    // foot distance at A2 = 0
    A1_MAX        : REAL := 90.0;    // mm
    A2_MAX        : REAL := 70.0;    // mm
    A3_MAX        : REAL := 35.0;    // degrees to both sides

    LIFT_HEIGHT   : REAL := 0.13;    // foot above the neutral ground level
    MAX_STEP      : REAL := 0.1;     // the camera reports only what is higher
    LEG_ANGLE     : ARRAY[1..6] OF REAL := [0.5235988, 1.5707963, 2.6179939, 3.6651914, 4.7123890, 5.7595865];
END_VAR
