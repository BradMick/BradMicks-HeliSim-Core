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
            //ratefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-18: 80 deg/s pitch and 100
            //  roll at full stick each way, 0 to 130 kt. Settled with the rotor and tail tables below. NOT FLOWN. Forward in the
            //  hover is at the least a cell may be and reaches 94. 140 kt is 130's. Needs Core's damping of 2026-12-15 20:54.
            pitchLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0588, 0.0020, 0.0613, 0.0783, 0.0919, 0.0819, 0.0764, 0.0666, 0.0666}
                        ,{ 0.00, 0.0020, 0.0020, 0.0428, 0.0666, 0.0919, 0.0819, 0.0764, 0.0666, 0.0666}
                        ,{ 1.00, 0.0020, 0.0117, 0.0428, 0.0666, 0.0994, 0.1147, 0.1462, 0.1569, 0.1569}
                        };
            rollLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0262, 0.0246, 0.0260, 0.0353, 0.0433, 0.0447, 0.0450, 0.0473, 0.0473}
                        ,{ 0.00, 0.0262, 0.0246, 0.0260, 0.0353, 0.0433, 0.0447, 0.0450, 0.0473, 0.0473}
                        ,{ 1.00, 0.0490, 0.0483, 0.0501, 0.0621, 0.0751, 0.0798, 0.0893, 0.0976, 0.0976}
                        };

            //rotortables.py --bc 0.003 -0.074 2.365 --cg 0.054 0.837 -0.555 --hover 2200lb:62 2550lb:76 2640lb:80
            //  --curve 0:62 10:56 20:48 30:40 40:35 50:32 60:31 70:31 80:34 90:38 100:44 110:50 120:60 130:71
            //  140:82 150:93 160:104 --mr 115, 2026-12-18, on the cyclic above. NOT FLOWN.
            //140-160 kt extended along the chart's last slope. No --cruise-pitch.
            liftCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0318, 0.0355, 0.0417, 0.0496, 0.0575, 0.0659, 0.0725, 0.0794, 0.0789, 0.0767, 0.0696, 0.0641, 0.0566, 0.0560, 0.0587, 0.0627, 0.0694, 0.0829}
                        ,{0.850, 0.3000, 0.3352, 0.3934, 0.4684, 0.5426, 0.6215, 0.6841, 0.7488, 0.7443, 0.7239, 0.6570, 0.6045, 0.5344, 0.5282, 0.5538, 0.5915, 0.6551, 0.7822}
                        ,{0.900, 0.2871, 0.3208, 0.3765, 0.4482, 0.5193, 0.5948, 0.6547, 0.7166, 0.7123, 0.6928, 0.6288, 0.5785, 0.5114, 0.5055, 0.5300, 0.5661, 0.6269, 0.7486}
                        ,{0.950, 0.2649, 0.2960, 0.3474, 0.4136, 0.4791, 0.5488, 0.6041, 0.6612, 0.6572, 0.6392, 0.5801, 0.5338, 0.4718, 0.4664, 0.4890, 0.5223, 0.5784, 0.6907}
                        ,{1.000, 0.2298, 0.2568, 0.3014, 0.3588, 0.4157, 0.4761, 0.5241, 0.5736, 0.5701, 0.5545, 0.5033, 0.4630, 0.4093, 0.4046, 0.4242, 0.4531, 0.5018, 0.5992}
                        };
            dragCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
                        ,{0.689, 0.0223, 0.0220, 0.0217, 0.0213, 0.0212, 0.0212, 0.0212, 0.0212, 0.0212, 0.0212, 0.0212, 0.0212, 0.0222, 0.0241, 0.0260, 0.0280, 0.0299, 0.0299}
                        ,{0.815, 0.0278, 0.0275, 0.0270, 0.0265, 0.0265, 0.0265, 0.0265, 0.0265, 0.0265, 0.0265, 0.0265, 0.0265, 0.0277, 0.0301, 0.0325, 0.0349, 0.0373, 0.0373}
                        ,{0.850, 0.0295, 0.0292, 0.0287, 0.0282, 0.0281, 0.0281, 0.0281, 0.0281, 0.0281, 0.0281, 0.0281, 0.0281, 0.0293, 0.0319, 0.0345, 0.0370, 0.0396, 0.0396}
                        ,{0.900, 0.0384, 0.0379, 0.0373, 0.0366, 0.0365, 0.0365, 0.0365, 0.0365, 0.0365, 0.0365, 0.0365, 0.0365, 0.0381, 0.0415, 0.0448, 0.0481, 0.0514, 0.0514}
                        ,{0.950, 0.0532, 0.0525, 0.0516, 0.0507, 0.0505, 0.0505, 0.0505, 0.0505, 0.0505, 0.0505, 0.0505, 0.0505, 0.0528, 0.0574, 0.0620, 0.0666, 0.0712, 0.0712}
                        ,{1.000, 0.0768, 0.0758, 0.0745, 0.0732, 0.0730, 0.0730, 0.0730, 0.0730, 0.0730, 0.0730, 0.0730, 0.0730, 0.0763, 0.0829, 0.0896, 0.0962, 0.1029, 0.1029}
                        };
            //sidefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-18. Negative: pushes right. NOT FLOWN.
            sideForceCorrection[] = {    //{in-plane airspeed kt, fraction of thrust}
                {  0, -0.0124},
                {100, -0.0113},
                {130, -0.0008}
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
            //tailfit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-17. The stops are the rows flown
            //  2026-12-16: 60 deg/s in the rig hot and heavy in the hover and from 20 to 130 kt, 53 right at 30. Zero puts level
            //  flight at the expected pedal, 0.20 left in the hover (the author's) and 0.37 right at 100 kt. Flown 2026-12-17.
            //  Half pedal right is weak at 20 to 40 kt. Paste all or none.
            liftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00,-0.4277,-0.3156,-0.3638,-0.5210,-0.7025,-0.7975,-0.9920,-1.0959,-1.1075}
                        ,{ 0.00, 0.1127,-0.1703,-0.1832,-0.2584,-0.3468,-0.3897,-0.3728,-0.3068,-0.3184}
                        ,{ 1.00, 0.6532,-0.1086, 0.0139, 0.1882, 0.3087, 0.3793, 0.5046, 0.5437, 0.5321}
                        };
            dragCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0402, 0.0358, 0.0365, 0.0396, 0.0421, 0.0448, 0.0479, 0.0486, 0.0500}
                        ,{ 0.00, 0.0294, 0.0320, 0.0320, 0.0340, 0.0356, 0.0369, 0.0358, 0.0343, 0.0347}
                        ,{ 1.00, 0.0294, 0.0306, 0.0281, 0.0283, 0.0289, 0.0294, 0.0300, 0.0305, 0.0311}
                        };
        };
    };
