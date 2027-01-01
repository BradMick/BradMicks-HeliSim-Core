/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Blade Element Theory ////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Core reads numRotors and loops. What each row is: AIRCRAFT_GUIDE, "The blade element rotor".

    //rotor speed, of 100%: normal low, normal high, high rotor, maximum
    nrLimits[] = {0.95, 1.00, 1.05, 1.065};

    numRotors = 2;
    class Rotors {
        class Rotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            animSource       = "rotorH";
            numBlades        = 5;
            pivot[]          = {0.000, -0.019, 0.601}; //m
            rotation[]       = {-3.0, 0.0, 0.0};       //deg
            mastLength       = 0.358;     //m
            gearRatio        = 12.612;

            airfoil          = "AH-6J Main Rotor Table";
            bladeRadius      = 4.168;     //m
            bladeChord       = 0.1715;    //m
            bladeMass        = 12.610;    //kg
            bladeRootAngle   = 6.75;      //deg
            bladeTwist       = -9;        //deg
            hingeOffsetRatio = 0.032;     //of bladeRadius
            droopAngle       = 3.0;       //deg
            delta3           = 0.0;       //deg per deg

            pitchMin         =  -7.0;     //deg
            pitchMax         =  17.0;
            rollMin          =  -8.5;
            rollMax          =   5.5;
            collMin          =   0.0;
            collMax          =  14.3;

            pitchRate        = 90;        //deg/s
            rollRate         = 105;

            groundEffect     = 2.6367;

            //kt, factor
            torqueCorrection[] =
            {
             {  0, 1.0017}
            ,{ 10, 0.9718}
            ,{ 20, 0.9214}
            ,{ 30, 0.8549}
            ,{ 40, 0.7491}
            ,{ 50, 0.7247}
            ,{ 60, 0.6952}
            ,{ 70, 0.6376}
            ,{ 80, 0.6499}
            ,{ 90, 0.6589}
            ,{100, 0.7320}
            ,{110, 0.7172}
            ,{120, 0.7913}
            ,{130, 0.8562}
            };
            sideForceHeight  = 0.000;    //m
            //kt, share
            sideForceCorrection[] =
            {
             {  0, 0.23830}
            ,{ 40, 0.83434}
            ,{ 70, 0.70473}
            ,{ 90, 0.68169}
            ,{100, 0.70958}
            ,{120, 0.75645}
            ,{130, 0.79936}
            };
        };

        class Rotor02 {
            type             = "tail";
            direction        = "ccw";
            damageRole       = "tailRotor";
            animSource       = "rotorV";
            numBlades        = 2;
            pivot[]          = {0.000, -4.900, 0.059}; //m
            rotation[]       = {0.0, 90.0, 0.0};         //deg
            mastLength       = -0.260;    //m
            gearRatio        = 2.112;

            airfoil          = "NACA 0012 Mach Table";
            bladeRadius      = 0.724;     //m
            bladeChord       = 0.1346;    //m
            bladeMass        = 0.500;     //kg
            bladeRootAngle   = 0.0;       //deg
            bladeTwist       = -8.6;      //deg
            hingeOffsetRatio = 0.0;       //of bladeRadius
            droopAngle       = 0.0;       //deg
            delta3           = 0.5;       //deg per deg

            pitchMin         =   0.0;     //deg
            pitchMax         =   0.0;
            rollMin          =   0.0;
            rollMax          =   0.0;
            collMin          =   0.0;
            collMax          =  27.0;

            yawRate          = 60;        //deg/s
        };
    };
