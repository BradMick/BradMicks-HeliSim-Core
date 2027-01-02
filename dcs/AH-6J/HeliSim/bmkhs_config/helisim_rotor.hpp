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
            numElements      = 4;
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

            groundEffect     = 2.0234;

            //kt, factor
            torqueCorrection[] =
            {
             {  0, 1.0000}
            ,{ 10, 1.0007}
            ,{ 20, 0.9939}
            ,{ 30, 0.9700}
            ,{ 40, 0.8985}
            ,{ 50, 0.8852}
            ,{ 60, 0.8480}
            ,{ 70, 0.7745}
            ,{ 80, 0.7652}
            ,{ 90, 0.7784}
            ,{100, 0.8444}
            ,{110, 0.8116}
            ,{120, 0.8540}
            ,{130, 0.8627}
            };
            sideForceHeight  = 0.000;    //m
            //kt, share
            sideForceCorrection[] =
            {
             {  0, 0.29039}
            ,{ 40, 0.84691}
            ,{ 70, 0.74924}
            ,{ 90, 0.72413}
            ,{100, 0.73819}
            ,{120, 0.77705}
            ,{130, 0.80923}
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

            airfoil          = "AH-6J Tail Rotor Table";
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
