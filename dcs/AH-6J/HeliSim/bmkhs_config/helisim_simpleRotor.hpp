/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The OH-6A: 4-blade main, 8.03 m diameter, 484 rpm; 2-blade tail rotor on the left, 3120 rpm.
//Hubs from fm.p3d's rotor points, not the game's 3D model; gear ratios set from 6000 rpm engine output.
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
//  pitchLiftCoefTable / rollLiftCoefTable - main rotors only: the cyclic's lift coefficient by
//                 stick (rows) and airspeed (columns, kt). The stick times it is added to the
//                 blades' lift, whatever the collective. This is what makes
//                 the fore/aft and left/right blades carry different lift, so the pitch and
//                 roll moments come out of real forces at real positions.
//  gndEffValue  - thrust multiplier on the deck, fading to 1.0 by one rotor diameter up.
//                 A rotor that does not sit in ground effect declares 1.0.
//  reacTqScalar - scales the tangential blade drag that produces the yaw reaction. The same
//                 drag drives the transmission, which this does not touch.
//
//  liftCoefTable / dragCoefTable - rows are the control axis that loads this rotor
//  (collective for a main, pedal for a tail), columns are the airspeeds in the header row,
//  kt. The drag table carries induced and profile together, and its airspeed columns carry
//  how they vary with speed - that is what the transmission feels.

    numSimpleRotors = 2;
    //Rotor limits, Nr - {normal low, normal high, high rotor, maximum}; below and above normal is transient.
    //Gross mass the main rotor tables were fitted at - 2,200 lb. Core adjusts lift for weight from it.
    fitGrossMass = 998; //kg
    nrLimits[] = {0.98, 1.02, 1.05, 1.10};
    //Pivots moved into the DCS AH-6J model's frame: + {0.003, -0.814, 0.555} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            numBlades        = 4;
            //Hub on fm.p3d's, FS 100: {0.000, 0.000, 0.958} here. The pivot sits 0.019 aft of fm.p3d's so the leaned mast reaches it.
            pivot[]          = {0.000, -0.019, 0.601};
            rotation[]       = {-3.00, 0.00, 0.00};   //mast 3 deg forward, CR-3144 Table II-1 (PDF p34); upright in the 3D model
            mastLength       = 0.358;     //m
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

            coneAngle        = 3.7;   //deg at full collective: 2.5 in the hover, CR-3144 Table II-1 (PDF p34) blade inertia 63.49 kg m2
            gndEffValue      = 1.225;
            reacTqScalar     = 1.00;
            autoTorque       = 0.0399;    //per fpm of descent - the user's value, 2026-12-16. Not flown.

            //Rows are the stick, + forward and + left; the blades' lift changes by the stick times the cell.
            //ratefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-15: 80 deg/s pitch and 100
            //  roll at full stick each way, 0 to 130 kt. Settled with the rotor and tail tables below. Flown 2026-12-16. Forward in the
            //  hover is at the least a cell may be and reaches 94. 140 kt is 130's. Needs Core's damping of 2026-12-15 20:54.
            pitchLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0587, 0.0022, 0.0634, 0.0837, 0.0994, 0.0926, 0.0909, 0.0880, 0.0880}
                        ,{ 0.00, 0.0020, 0.0022, 0.0466, 0.0811, 0.0994, 0.0926, 0.0909, 0.0880, 0.0880}
                        ,{ 1.00, 0.0020, 0.0122, 0.0466, 0.0811, 0.1188, 0.1377, 0.1788, 0.1996, 0.1996}
                        };
            rollLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0260, 0.0246, 0.0259, 0.0355, 0.0420, 0.0430, 0.0439, 0.0466, 0.0466}
                        ,{ 0.00, 0.0260, 0.0246, 0.0259, 0.0355, 0.0420, 0.0430, 0.0439, 0.0466, 0.0466}
                        ,{ 1.00, 0.0491, 0.0483, 0.0500, 0.0611, 0.0711, 0.0745, 0.0827, 0.0905, 0.0905}
                        };

            //rotortables.py --bc 0.003 -0.074 2.365 --cg 0.054 0.837 -0.555 --hover 2200lb:62 2550lb:76 2640lb:80
            //  --curve 0:62 10:56 20:48 30:40 40:35 50:32 60:31 70:31 80:34 90:38 100:44 110:50 120:60 130:71
            //  140:82 150:93 160:104 --mr 115, 2026-12-15, on the cyclic above. Flown 2026-12-16.
            //140-160 kt extended along the chart's last slope. No --cruise-pitch.
            liftCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0318, 0.0354, 0.0413, 0.0491, 0.0568, 0.0646, 0.0704, 0.0761, 0.0744, 0.0707, 0.0634, 0.0582, 0.0518, 0.0514, 0.0528, 0.0551, 0.0589, 0.0667}
                        ,{0.850, 0.3000, 0.3339, 0.3898, 0.4636, 0.5362, 0.6098, 0.6645, 0.7175, 0.7019, 0.6672, 0.5980, 0.5492, 0.4887, 0.4850, 0.4980, 0.5195, 0.5560, 0.6289}
                        ,{0.900, 0.2871, 0.3195, 0.3731, 0.4436, 0.5131, 0.5836, 0.6359, 0.6866, 0.6717, 0.6385, 0.5723, 0.5256, 0.4677, 0.4642, 0.4766, 0.4972, 0.5321, 0.6019}
                        ,{0.950, 0.2649, 0.2948, 0.3442, 0.4093, 0.4735, 0.5384, 0.5867, 0.6335, 0.6197, 0.5891, 0.5280, 0.4849, 0.4315, 0.4283, 0.4397, 0.4587, 0.4909, 0.5554}
                        ,{1.000, 0.2298, 0.2557, 0.2986, 0.3551, 0.4107, 0.4671, 0.5090, 0.5496, 0.5376, 0.5111, 0.4581, 0.4207, 0.3743, 0.3715, 0.3814, 0.3979, 0.4259, 0.4818}
                        };
            dragCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
                        ,{0.689, 0.0221, 0.0218, 0.0214, 0.0211, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0219, 0.0239, 0.0258, 0.0277, 0.0296, 0.0296}
                        ,{0.815, 0.0276, 0.0273, 0.0268, 0.0263, 0.0262, 0.0262, 0.0262, 0.0262, 0.0262, 0.0262, 0.0262, 0.0262, 0.0274, 0.0298, 0.0322, 0.0346, 0.0370, 0.0370}
                        ,{0.850, 0.0293, 0.0289, 0.0284, 0.0279, 0.0278, 0.0278, 0.0278, 0.0278, 0.0278, 0.0278, 0.0278, 0.0278, 0.0291, 0.0316, 0.0342, 0.0367, 0.0392, 0.0392}
                        ,{0.900, 0.0381, 0.0376, 0.0370, 0.0363, 0.0362, 0.0362, 0.0362, 0.0362, 0.0362, 0.0362, 0.0362, 0.0362, 0.0378, 0.0411, 0.0444, 0.0477, 0.0510, 0.0510}
                        ,{0.950, 0.0527, 0.0521, 0.0512, 0.0503, 0.0501, 0.0501, 0.0501, 0.0501, 0.0501, 0.0501, 0.0501, 0.0501, 0.0524, 0.0570, 0.0615, 0.0661, 0.0706, 0.0706}
                        ,{1.000, 0.0762, 0.0752, 0.0739, 0.0726, 0.0724, 0.0724, 0.0724, 0.0724, 0.0724, 0.0724, 0.0724, 0.0724, 0.0757, 0.0823, 0.0888, 0.0954, 0.1020, 0.1020}
                        };
        };

        class SimpleRotor02 {
            type             = "tail";
            direction        = "ccw";
            damageRole       = "tailRotor";
            numBlades        = 2;
            pivot[]          = {0.000, -4.600, 0.009};   //fm.p3d's tailRotorPivot and tailRotorMast
            rotation[]       = {0.00, -90.00,  0.000};
            mastLength       = 0.260;     //m, left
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
            gndEffValue      = 1.0;
            reacTqScalar     = 1.00;
            autoTorque       = 0.0;

            //Rows are the pedal, -1 full left to 1 full right; left carries the main rotor's torque.
            //tailfit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-15: 60 deg/s hot and
            //  heavy in the hover and at every airspeed, 40% pedal margin in the hover. Second pass, on the main rotor
            //  above. Flown 2026-12-16. Half pedal right is weak at 20 to 40 kt. Paste all or none.
            liftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00,-0.4255,-0.3145,-0.3940,-0.5995,-0.7923,-0.8809,-1.0900,-1.2034,-1.2198}
                        ,{-0.20,-0.2098,-0.2095,-0.2286,-0.3051,-0.3938,-0.4343,-0.4977,-0.5030,-0.5193}
                        ,{ 0.20,-0.1485,-0.1570,-0.1458,-0.1579,-0.1946,-0.2110,-0.2219,-0.1527,-0.1691}
                        ,{ 0.40,-0.1242,-0.1359,-0.1044,-0.0843,-0.0950,-0.0994,-0.0182, 0.0441, 0.0278}
                        ,{ 1.00,-0.0688,-0.0723, 0.0204, 0.2832, 0.4391, 0.4977, 0.5930, 0.6292, 0.6129}
                        };
            dragCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0402, 0.0358, 0.0373, 0.0415, 0.0440, 0.0467, 0.0499, 0.0507, 0.0523}
                        ,{-0.20, 0.0337, 0.0330, 0.0331, 0.0344, 0.0356, 0.0368, 0.0376, 0.0373, 0.0378}
                        ,{ 0.20, 0.0318, 0.0316, 0.0310, 0.0309, 0.0315, 0.0318, 0.0321, 0.0310, 0.0314}
                        ,{ 0.40, 0.0310, 0.0310, 0.0300, 0.0292, 0.0296, 0.0297, 0.0296, 0.0301, 0.0307}
                        ,{ 1.00, 0.0294, 0.0297, 0.0278, 0.0271, 0.0276, 0.0282, 0.0294, 0.0301, 0.0307}
                        };
        };
    };
