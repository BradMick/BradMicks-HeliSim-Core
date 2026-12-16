/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//TODO(OH6A): the Bo 105's rotors, placed on the Bo 105. The OH-6A: 4-blade main, 8.03 m
//diameter, 484 rpm; 2-blade tail rotor on the left, 3120 rpm. Hubs placed with the nudge;
//gear ratios set from 6000 rpm engine output.
//A rotor is a hub at a position turning blades of a given size, so its geometry, its blade
//and what it does with the controls are defined together here. Core reads numSimpleRotors
//and loops; nothing downstream indexes by rotor NUMBER.
//
//The simple model works four fixed blade positions and scales by blade count, so the lift
//and drag tables carry what the rotor does rather than deriving it per blade element.
//
//  type         - "main" or "tail". What the rotor IS, so Core never assumes rotor 0 is
//                 the main one.
//  direction    - "ccw" or "cw", seen from above.
//  numBlades    - the four modelled positions are scaled to this.
//  pivot[]      - hub position, {lateral, longitudinal, vertical} in m,
//                 right-positive / nose-positive / up-positive
//  rotation[]   - disc orientation, {pitch, roll, yaw} in deg
//  mastLength   - m along the disc's own up axis, from pivot to hub
//  gearRatio    - rotor to engine shaft; shared with the transmission model
//  torqueTau    - s, torque filter time constant
//  damageRole   - the hitpoint role that destroys this rotor. A rotor that declares none
//                 cannot be destroyed.
//
//  BLADE
//  bladeRadius  - m
//  bladeChord   - m
//  bladeMass    - kg, one blade
//
//  DISC TILT - min / mid / max in deg, interpolated from the centred stick. A rotor whose
//  disc does not tilt declares zeroes.
//
//  coneAngle    - deg at full collective. Coning lifts the tips, so the thrust position
//                 moves inboard and the disc carries a vertical arm.
//  flapBackRollMax / flapBackPitchMax - deg at an advance ratio of 1.0. The advancing blade
//                 lifts more than the retreating one, so the disc tilts as speed builds.
//                 Applied as blade flap, which moves both the thrust position and its
//                 direction - it is NOT also applied to the lift coefficient.
//  rollLiftCoef / pitchLiftCoef - the cyclic lift coefficient, independent of the
//                 collective's. This is what makes the fore/aft and left/right blades carry
//                 different lift, so the pitch and roll moments come out of real forces at
//                 real positions rather than being applied as a torque.
//  gndEffValue  - thrust multiplier on the deck, fading to 1.0 by one rotor diameter up.
//                 A rotor that does not sit in ground effect declares 1.0.
//  reacTqScalar - scales the tangential blade drag that produces the yaw reaction. The same
//                 drag drives the transmission, which this does not touch.
//  autoTorque   - autorotation driving torque per fpm of descent. Main rotor only.
//
//  liftCoefTable / dragCoefTable - rows are the control axis that loads this rotor
//  (collective for a main, pedal for a tail), columns are the airspeeds in the header row,
//  kt. The drag table carries induced and profile together, and its airspeed columns carry
//  how they vary with speed - that is what the transmission feels.

    numSimpleRotors = 2;
    //Rotor limits, Nr - {normal low, normal high, high rotor, maximum}; below and above normal is transient.
    nrLimits[] = {0.98, 1.02, 1.05, 1.10};
    //Pivots moved into the DCS AH-6J model's frame: + {0.000, -0.860, 0.468} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            numBlades        = 4;
            pivot[]          = { 0.000, 0.000, 0.188};
            rotation[]       = {-3.00, 0.00, 0.00};    //mast tilted 3 deg forward
            mastLength       = 0.66;      //m
            gearRatio        = 12.397;    //6000 / 484 rpm
            torqueTau        = 0.10;      //s

            bladeRadius      = 4.015;     //m, 26.33 ft diameter
            bladeChord       = 0.1715;    //m, 6.75 in
            bladeMass        = 7.500;     //kg, 16.5 lb

            pitchFlapMin     = -10.0;     //deg
            pitchFlapMid     =   0.0;
            pitchFlapMax     =  20.0;
            rollFlapMin      = -10.5;
            rollFlapMid      =   0.0;
            rollFlapMax      =   7.0;

            coneAngle        = 12.0;  //deg at full collective
            flapBackRollMax  = 15.0;  //deg per unit advance ratio
            flapBackPitchMax =  9.0;  //deg per unit advance ratio
            rollLiftCoef     = 0.0137;  //ratefit.py: 60 deg/s at full stick in the hover
            pitchLiftCoef    = 0.0;     //60 deg/s needs -0.0699 (ratefit.py); 0, the disc tilt carries pitch
            gndEffValue      = 1.225;
            reacTqScalar     = 0.50;
            autoTorque       = 0.0279;    //per fpm of descent - Nr 1.15 at 85 kt, level, lever down, 2,200 lb
            //sidefit.py: OH-6A -2.5 deg sideslip (2-3 deg left, USAASTA 71-03), wings level, 40-140 kt
            sideForceCorrection[] = {
                {  0,  0.0000},
                { 40,  0.0319},
                { 60,  0.0358},
                { 80,  0.0461},
                {100,  0.0700},
                {120,  0.1093},
                {140,  0.1487}
            };

            //rotortables.py --bc 0 0 0 --cg 0 0 0 --hover 2200lb:62 2550lb:76 2640lb:80 --curve 0:62 10:56 20:48
            //  30:40 40:35 50:32 60:31 70:31 80:34 90:38 100:44 110:50 120:60 130:71 140:82 150:93 160:104 --mr 115.
            //  140-160 kt extended along the chart's last slope. Front drag 0.278 kept (python/dev/fits/ah6j.txt).
            liftCoefTable[] = {
                        {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000,  0.0323,  0.0350,  0.0394,  0.0459,  0.0524,  0.0597,  0.0649,  0.0693,  0.0651,  0.0591,  0.0504,  0.0439,  0.0371,  0.0346,  0.0332,  0.0350,  0.0432,  0.0597}
                        ,{0.850,  0.3044,  0.3306,  0.3713,  0.4329,  0.4947,  0.5631,  0.6127,  0.6534,  0.6143,  0.5577,  0.4753,  0.4137,  0.3499,  0.3263,  0.3130,  0.3305,  0.4080,  0.5632}
                        ,{0.900,  0.2913,  0.3164,  0.3553,  0.4143,  0.4734,  0.5389,  0.5864,  0.6253,  0.5879,  0.5337,  0.4549,  0.3959,  0.3348,  0.3123,  0.2995,  0.3163,  0.3905,  0.5390}
                        ,{0.950,  0.2687,  0.2919,  0.3279,  0.3823,  0.4368,  0.4972,  0.5410,  0.5770,  0.5424,  0.4924,  0.4197,  0.3653,  0.3089,  0.2881,  0.2764,  0.2918,  0.3603,  0.4973}
                        ,{1.000,  0.2331,  0.2533,  0.2844,  0.3316,  0.3790,  0.4313,  0.4693,  0.5005,  0.4706,  0.4272,  0.3641,  0.3169,  0.2680,  0.2499,  0.2397,  0.2532,  0.3125,  0.4314}
                        };
            dragCoefTable[] = {
                        {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000,  0.0037,  0.0019,  0.0009,  0.0006,  0.0003,  0.0002,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001,  0.0001}
                        ,{0.685,  0.0225,  0.0222,  0.0218,  0.0214,  0.0214,  0.0214,  0.0214,  0.0214,  0.0214,  0.0214,  0.0214,  0.0214,  0.0223,  0.0243,  0.0262,  0.0302,  0.0387,  0.0387}
                        ,{0.814,  0.0280,  0.0276,  0.0272,  0.0267,  0.0266,  0.0266,  0.0266,  0.0266,  0.0266,  0.0266,  0.0266,  0.0266,  0.0278,  0.0302,  0.0327,  0.0376,  0.0482,  0.0482}
                        ,{0.850,  0.0297,  0.0293,  0.0288,  0.0283,  0.0282,  0.0282,  0.0282,  0.0282,  0.0282,  0.0282,  0.0282,  0.0282,  0.0295,  0.0321,  0.0346,  0.0399,  0.0511,  0.0511}
                        ,{0.900,  0.0386,  0.0381,  0.0375,  0.0368,  0.0367,  0.0367,  0.0367,  0.0367,  0.0367,  0.0367,  0.0367,  0.0367,  0.0383,  0.0417,  0.0450,  0.0518,  0.0664,  0.0664}
                        ,{0.950,  0.0535,  0.0528,  0.0519,  0.0509,  0.0508,  0.0508,  0.0508,  0.0508,  0.0508,  0.0508,  0.0508,  0.0508,  0.0531,  0.0577,  0.0623,  0.0718,  0.0920,  0.0920}
                        ,{1.000,  0.0772,  0.0762,  0.0749,  0.0736,  0.0734,  0.0734,  0.0734,  0.0734,  0.0734,  0.0734,  0.0734,  0.0734,  0.0767,  0.0834,  0.0900,  0.1037,  0.1329,  0.1329}
                        };
        };

        class SimpleRotor02 {
            type             = "tail";
            direction        = "ccw";
            damageRole       = "tailRotor";
            numBlades        = 2;
            pivot[]          = {-0.850,-5.037,-0.207};
            rotation[]       = {0.00, -90.00,  0.000};
            mastLength       = -0.56;     //m
            gearRatio        = 1.923;     //6000 / 3120 rpm
            torqueTau        = 0.10;      //s

            bladeRadius      = 0.648;     //m, 4.25 ft diameter
            bladeChord       = 0.1346;    //m, 5.3 in
            bladeMass        = 0.500;     //kg, 1.1 lb

            //The tail disc does not tilt - pedal changes its pitch, not its plane.
            pitchFlapMin     = 0.0;
            pitchFlapMid     = 0.0;
            pitchFlapMax     = 0.0;
            rollFlapMin      = 0.0;
            rollFlapMid      = 0.0;
            rollFlapMax      = 0.0;

            coneAngle        = 0.0;
            flapBackRollMax  = 0.0;
            flapBackPitchMax = 0.0;
            rollLiftCoef     = 0.0;
            pitchLiftCoef    = 0.0;
            gndEffValue      = 1.0;
            reacTqScalar     = 0.25;
            autoTorque       = 0.0;

            //Pedal through controlMap is the table key; rows are left / mid / right. The main
            //rotor turns counter-clockwise, so left pedal carries the torque.
            controlMap[] = {
                {-1.00, -1.0000},
                {-0.75, -0.8875},
                {-0.50, -0.6250},
                {-0.25, -0.2700},
                { 0.00,  0.0000},
                { 0.25,  0.3900},
                { 0.50,  0.7000},
                { 0.75,  0.8900},
                { 1.00,  1.0000}
            };
            //-----------Pedal----0-------20------40------70------90------100-----120-----130-----140 kt
            //Lift x 0.0973 (2026-12-14): the 2,200 lb OGE hover at -0.50 pedal.
            liftCoefTable[] = {
                        {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, -0.1571, -0.1727, -0.1864, -0.2045, -0.2153, -0.2204, -0.2302, -0.2348, -0.2394}
                        ,{ 0.00,  0.0000,  0.0000,  0.0000,  0.0000,  0.0000,  0.0000,  0.0000,  0.0000,  0.0000}
                        ,{ 1.00,  0.1571,  0.1727,  0.1864,  0.2045,  0.2153,  0.2204,  0.2302,  0.2348,  0.2394}
                        };
            //-----------Pedal----0-------20------40------70------90------100-----120-----130-----140 kt
            //Each column's lift-to-drag line kept: the tail takes the power it did at the same thrust.
            dragCoefTable[] = {
                        {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00,  0.0320,  0.0320,  0.0320,  0.0320,  0.0320,  0.0320,  0.0320,  0.0320,  0.0320}
                        ,{ 0.00,  0.0273,  0.0273,  0.0273,  0.0273,  0.0273,  0.0273,  0.0273,  0.0273,  0.0273}
                        ,{ 1.00,  0.0255,  0.0255,  0.0255,  0.0255,  0.0255,  0.0255,  0.0255,  0.0255,  0.0255}
                        };
        };
    };
