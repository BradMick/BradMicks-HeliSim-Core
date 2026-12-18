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
            //No sideForceCorrection[]: sidefit.py, 2026-12-17, -0.0130 / -0.0111 / +0.0008 at 0 / 100 / 130 kt swings sign.

            //Rows are the stick, + forward and + left; the blades' lift changes by the stick times the cell.
            //ratefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-17, with the fuselage CM column:
            //  80 deg/s pitch and 100 roll at full stick each way, 0 to 130 kt. Settled with the rotor and tail tables below. NOT FLOWN.
            //  Forward in the hover is at the least a cell may be and reaches 94. 140 kt is 130's. Needs Core's CM column.
            pitchLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0587, 0.0021, 0.0623, 0.0786, 0.0908, 0.0824, 0.0764, 0.0704, 0.0704}
                        ,{ 0.00, 0.0020, 0.0021, 0.0429, 0.0671, 0.0908, 0.0824, 0.0764, 0.0704, 0.0704}
                        ,{ 1.00, 0.0020, 0.0118, 0.0429, 0.0671, 0.0990, 0.1140, 0.1444, 0.1570, 0.1570}
                        };
            rollLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0260, 0.0246, 0.0259, 0.0359, 0.0434, 0.0447, 0.0460, 0.0490, 0.0490}
                        ,{ 0.00, 0.0260, 0.0246, 0.0259, 0.0359, 0.0434, 0.0447, 0.0460, 0.0490, 0.0490}
                        ,{ 1.00, 0.0491, 0.0483, 0.0500, 0.0618, 0.0738, 0.0783, 0.0887, 0.0979, 0.0979}
                        };

            //rotortables.py --bc 0.003 -0.074 2.365 --cg 0.054 0.837 -0.555 --hover 2200lb:62 2550lb:76 2640lb:80
            //  --curve 0:62 10:56 20:48 30:40 40:35 50:32 60:31 70:31 80:34 90:38 100:44 110:50 120:60 130:71
            //  140:82 150:93 160:104 --mr 115, 2026-12-17, on the cyclic above, with the fuselage CM column. NOT FLOWN.
            //140-160 kt extended along the chart's last slope. No --cruise-pitch.
            liftCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0318, 0.0354, 0.0414, 0.0493, 0.0571, 0.0654, 0.0719, 0.0787, 0.0782, 0.0759, 0.0689, 0.0633, 0.0559, 0.0558, 0.0585, 0.0625, 0.0693, 0.0829}
                        ,{0.850, 0.3000, 0.3342, 0.3907, 0.4650, 0.5384, 0.6167, 0.6787, 0.7426, 0.7377, 0.7163, 0.6499, 0.5975, 0.5277, 0.5264, 0.5519, 0.5897, 0.6539, 0.7825}
                        ,{0.900, 0.2871, 0.3198, 0.3739, 0.4450, 0.5153, 0.5902, 0.6495, 0.7107, 0.7060, 0.6855, 0.6220, 0.5718, 0.5050, 0.5038, 0.5282, 0.5643, 0.6258, 0.7488}
                        ,{0.950, 0.2649, 0.2951, 0.3450, 0.4106, 0.4754, 0.5446, 0.5993, 0.6557, 0.6514, 0.6325, 0.5739, 0.5276, 0.4660, 0.4648, 0.4873, 0.5207, 0.5774, 0.6909}
                        ,{1.000, 0.2298, 0.2560, 0.2993, 0.3562, 0.4124, 0.4724, 0.5199, 0.5688, 0.5651, 0.5487, 0.4978, 0.4577, 0.4042, 0.4032, 0.4228, 0.4517, 0.5009, 0.5994}
                        };
            dragCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
                        ,{0.689, 0.0221, 0.0219, 0.0215, 0.0211, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0210, 0.0220, 0.0239, 0.0258, 0.0277, 0.0297, 0.0297}
                        ,{0.815, 0.0277, 0.0273, 0.0268, 0.0264, 0.0263, 0.0263, 0.0263, 0.0263, 0.0263, 0.0263, 0.0263, 0.0263, 0.0275, 0.0299, 0.0323, 0.0346, 0.0370, 0.0370}
                        ,{0.850, 0.0294, 0.0290, 0.0285, 0.0280, 0.0279, 0.0279, 0.0279, 0.0279, 0.0279, 0.0279, 0.0279, 0.0279, 0.0292, 0.0317, 0.0342, 0.0368, 0.0393, 0.0393}
                        ,{0.900, 0.0382, 0.0377, 0.0370, 0.0364, 0.0363, 0.0363, 0.0363, 0.0363, 0.0363, 0.0363, 0.0363, 0.0363, 0.0379, 0.0412, 0.0445, 0.0478, 0.0511, 0.0511}
                        ,{0.950, 0.0528, 0.0522, 0.0513, 0.0504, 0.0502, 0.0502, 0.0502, 0.0502, 0.0502, 0.0502, 0.0502, 0.0502, 0.0525, 0.0571, 0.0616, 0.0662, 0.0708, 0.0708}
                        ,{1.000, 0.0763, 0.0754, 0.0741, 0.0727, 0.0725, 0.0725, 0.0725, 0.0725, 0.0725, 0.0725, 0.0725, 0.0725, 0.0758, 0.0824, 0.0890, 0.0956, 0.1022, 0.1022}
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
            //  flight at the expected pedal, 0.20 left in the hover (the author's) and 0.37 right at 100 kt. Second pass on the
            //  fuselage CM column, 2026-12-17: the zero row and 140 kt moved. NOT FLOWN.
            //  Half pedal right is weak at 20 to 40 kt. Paste all or none.
            liftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00,-0.4266,-0.3145,-0.3940,-0.5995,-0.7923,-0.8809,-1.0900,-1.2034,-1.2148}
                        ,{ 0.00,-0.1555,-0.1788,-0.1869,-0.3165,-0.4266,-0.4581,-0.4059,-0.3248,-0.3362}
                        ,{ 1.00,-0.0683,-0.0723, 0.0204, 0.2832, 0.4391, 0.4977, 0.5930, 0.6292, 0.6178}
                        };
            dragCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0402, 0.0358, 0.0373, 0.0415, 0.0440, 0.0467, 0.0499, 0.0507, 0.0522}
                        ,{ 0.00, 0.0320, 0.0322, 0.0321, 0.0347, 0.0364, 0.0375, 0.0361, 0.0344, 0.0348}
                        ,{ 1.00, 0.0294, 0.0297, 0.0278, 0.0271, 0.0276, 0.0282, 0.0294, 0.0301, 0.0307}
                        };
        };
    };
