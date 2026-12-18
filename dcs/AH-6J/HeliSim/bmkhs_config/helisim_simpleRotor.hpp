/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J on the OH-6A pack (2026-12-17, flown 2026-12-18): 5-blade main, 8.34 m diameter, 477 rpm; 2-blade tail rotor
//on the left, 1.45 m, 3120 rpm (the OH-6A's).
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
    //Gross mass the main rotor tables are fitted at - 3,000 lb, the user's for the AH-6J 2026-12-17. Core adjusts lift for weight
    //from it. The tables below are fitted at it.
    fitGrossMass = 1361; //kg
    //AH-6J Fig 5-1: low at the 95% engine-out audio, 99-100% continuous, 106.5% maximum; high rotor the OH-6A's.
    nrLimits[] = {0.95, 1.00, 1.05, 1.065};
    //Pivots moved into the DCS AH-6J model's frame: + {0.003, -0.814, 0.555} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            numBlades        = 5;         //MD 530F Technical Description; AH-6J
            //Hub on fm.p3d's, {-0.003, 0.814, 0.403}. The pivot sits 0.019 aft of fm.p3d's so the leaned mast reaches it.
            pivot[]          = {0.000, -0.019, 0.601};
            rotation[]       = {-3.00, 0.00, 0.00};   //mast 3 deg forward, CR-3144 Table II-1 (PDF p34); upright in the 3D model
            mastLength       = 0.358;     //m
            gearRatio        = 12.579;    //6000 / 477 rpm, 100% N2, MD 530F Plus RFM CSP-FF-1 2-6 (OH-6A 484)
            torqueTau        = 0.10;      //s

            bladeRadius      = 4.168;     //m, 27.35 ft diameter, MD 530F Plus RFM CSP-FF-1 fig 1-1 (p1-14)
            bladeChord       = 0.1715;    //m, 6.75 in, the OH-6A's: the 530F's not found
            bladeMass        = 7.500;     //kg, 16.5 lb, the OH-6A's: the 530F's not found

            pitchFlapMin     = -10.0;     //deg
            pitchFlapMid     =   0.0;
            pitchFlapMax     =  20.0;
            rollFlapMin      = -10.5;
            rollFlapMid      =   0.0;
            rollFlapMax      =   7.0;

            coneAngle        = 4.88;  //deg at full collective: 2.75 in the hover (1,361 kg, 477 rpm, CR-3144's blade inertia x R^2, 68.42 kg m2) over the 0.564 hover collective; flown 2026-12-18
            gndEffValue      = 1.225;
            reacTqScalar     = 1.00;
            autoTorque       = 0.0399;    //per fpm of descent - the user's value, 2026-12-16. Not flown.

            //Rows are the stick, + forward and + left; the blades' lift changes by the stick times the cell.
            //ratefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, the AH-6J, 2026-12-17: 80 deg/s pitch
            //  and 100 roll at full stick each way, 0 to 130 kt. Settled with the rotor tables in four rounds, unchanged after the
            //  tail. Flown 2026-12-18. Forward in the hover is at the least a cell may be and reaches 94. 140 kt is 130's.
            pitchLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0541, 0.0020, 0.0681, 0.0660, 0.0779, 0.0642, 0.0550, 0.0322, 0.0322}
                        ,{ 0.00, 0.0020, 0.0020, 0.0434, 0.0660, 0.0779, 0.0642, 0.0550, 0.0322, 0.0322}
                        ,{ 1.00, 0.0020, 0.0116, 0.0434, 0.0702, 0.1086, 0.1260, 0.1670, 0.1950, 0.1950}
                        };
            rollLiftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0274, 0.0269, 0.0285, 0.0407, 0.0505, 0.0517, 0.0652, 0.0726, 0.0726}
                        ,{ 0.00, 0.0274, 0.0269, 0.0285, 0.0407, 0.0505, 0.0517, 0.0652, 0.0726, 0.0726}
                        ,{ 1.00, 0.0492, 0.0500, 0.0528, 0.0668, 0.0780, 0.0797, 0.0952, 0.1038, 0.1038}
                        };

            //rotortables.py --targets python/dev/fits/ah6j_targets.txt --bc 0.003 -0.074 2.365 --cg 0.054 0.837 -0.555
            //  --hover 3000lb:47 3500lb:58 3950lb:70 4277lb:80 --curve 0:47 10:44 20:38 30:32 40:27 50:26 60:26 70:26 80:29 90:33
            //  100:41 110:47 120:59 130:74 140:89 150:104 160:119 --mr 94: the AH-6J, 2026-12-18, at the expected pedal, the order
            //  again from step 2 on the 0012 tail. NOT FLOWN.
            //140-160 kt extended along the chart's last slope. 4,277 lb is past the chart (ah6j.txt).
            liftCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0380, 0.0401, 0.0449, 0.0514, 0.0602, 0.0648, 0.0681, 0.0734, 0.0721, 0.0696, 0.0628, 0.0683, 0.0664, 0.0665, 0.0723, 0.0794, 0.0921, 0.1175}
                        ,{0.850, 0.3582, 0.3783, 0.4236, 0.4852, 0.5682, 0.6109, 0.6425, 0.6922, 0.6803, 0.6564, 0.5927, 0.6442, 0.6261, 0.6278, 0.6818, 0.7490, 0.8686, 1.1081}
                        ,{0.900, 0.3428, 0.3620, 0.4054, 0.4643, 0.5438, 0.5846, 0.6149, 0.6625, 0.6510, 0.6282, 0.5672, 0.6165, 0.5991, 0.6008, 0.6525, 0.7168, 0.8313, 1.0605}
                        ,{0.950, 0.3163, 0.3340, 0.3741, 0.4284, 0.5017, 0.5394, 0.5674, 0.6112, 0.6007, 0.5796, 0.5234, 0.5688, 0.5528, 0.5544, 0.6020, 0.6614, 0.7670, 0.9785}
                        ,{1.000, 0.2744, 0.2898, 0.3245, 0.3716, 0.4353, 0.4679, 0.4922, 0.5303, 0.5211, 0.5028, 0.4540, 0.4934, 0.4796, 0.4809, 0.5223, 0.5737, 0.6654, 0.8488}
                        };
            dragCoefTable[] = {
                        {"A/S",     0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
                        ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
                        ,{0.564, 0.0264, 0.0261, 0.0255, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0265, 0.0288, 0.0311, 0.0334, 0.0358, 0.0381, 0.0404, 0.0404}
                        ,{0.675, 0.0335, 0.0331, 0.0323, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0336, 0.0365, 0.0395, 0.0424, 0.0454, 0.0483, 0.0513, 0.0513}
                        ,{0.775, 0.0412, 0.0407, 0.0397, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0413, 0.0449, 0.0485, 0.0522, 0.0558, 0.0594, 0.0631, 0.0631}
                        ,{0.850, 0.0478, 0.0472, 0.0461, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0479, 0.0521, 0.0563, 0.0606, 0.0648, 0.0690, 0.0732, 0.0732}
                        ,{0.900, 0.0621, 0.0614, 0.0600, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0623, 0.0678, 0.0732, 0.0787, 0.0842, 0.0897, 0.0951, 0.0951}
                        ,{0.950, 0.0860, 0.0850, 0.0830, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0862, 0.0938, 0.1014, 0.1090, 0.1166, 0.1242, 0.1317, 0.1317}
                        ,{1.000, 0.1242, 0.1228, 0.1199, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1246, 0.1355, 0.1465, 0.1574, 0.1684, 0.1793, 0.1903, 0.1903}
                        };

            //No sideForceCorrection[]: sidefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-18,
            //-0.0032 / +0.0202 / +0.0570 at 0 / 100 / 130 kt swings sign (ah6j.txt). NOT FLOWN.
        };

        class SimpleRotor02 {
            type             = "tail";
            direction        = "ccw";
            damageRole       = "tailRotor";
            numBlades        = 2;
            pivot[]          = {0.000, -4.900, 0.059};   //ah6j.p3d's tailRotorPivot and tailRotorMast: 0.300 aft, 0.050 up of fm.p3d's
            rotation[]       = {0.00, -90.00,  0.000};
            mastLength       = 0.260;     //m, left
            gearRatio        = 1.923;     //6000 / 3120 rpm, the OH-6A's; the AH-6J's not found, the user's 2026-12-17
            torqueTau        = 0.10;      //s

            bladeRadius      = 0.724;     //m, 4.75 ft diameter, MD 530F Plus RFM CSP-FF-1 fig 1-1 (p1-14)
            bladeChord       = 0.1346;    //m, 5.3 in, the OH-6A's: the 530F's not found
            bladeMass        = 0.500;     //kg, 1.1 lb, the OH-6A's: the 530F's not found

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

            //Rows are the pedal, -1 full left to 1 full right; left carries the main rotor's torque, full right is reverse thrust.
            //tailfit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, the AH-6J, 2026-12-18: the NACA 0012 on
            //  +23 / -13 deg of blade pitch, each column scaled and its pitch shifted so the trim sits on the expected pedal and
            //  full left gives 60 deg/s. Refit on the order again from step 2, 2026-12-18. NOT FLOWN. Paste all or none.
            liftCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00,-0.3167,-0.3631,-0.3695,-0.5315,-0.7075,-0.8394,-1.1077,-1.3344,-1.6073}
                        ,{-0.50,-0.2178,-0.3631,-0.3695,-0.4897,-0.6442,-0.7644,-0.9627,-1.1014,-1.3267}
                        ,{ 0.00,-0.0840,-0.2561,-0.2561,-0.2973,-0.3838,-0.4555,-0.5302,-0.5508,-0.6634}
                        ,{ 0.50,-0.0000,-0.1019,-0.0998,-0.0848,-0.1036,-0.1230,-0.1100,-0.0747,-0.0900}
                        ,{ 1.00, 0.0805,-0.0006,-0.0002, 0.0175, 0.0292, 0.0346, 0.0873, 0.1683, 0.2027}
                        };
            dragCoefTable[] = {
                         {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
                        ,{-1.00, 0.0726, 0.0832, 0.0847, 0.1218, 0.1622, 0.1924, 0.2539, 0.3059, 0.3684}
                        ,{-0.50, 0.0393, 0.0832, 0.0847, 0.1061, 0.1383, 0.1641, 0.1998, 0.2198, 0.2647}
                        ,{ 0.00, 0.0104, 0.0467, 0.0464, 0.0489, 0.0623, 0.0739, 0.0814, 0.0793, 0.0955}
                        ,{ 0.50, 0.0013, 0.0128, 0.0124, 0.0094, 0.0113, 0.0135, 0.0120, 0.0093, 0.0112}
                        ,{ 1.00, 0.0098, 0.0015, 0.0015, 0.0029, 0.0042, 0.0050, 0.0098, 0.0182, 0.0220}
                        };
        };
    };
