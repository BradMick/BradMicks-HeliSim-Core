/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J: 5-blade main, 8.34 m diameter, 477 rpm; 2-blade tail rotor on the left, 1.45 m, 2848 rpm.
//Cyclic, side force and tail tables fitted 2026-12-24 for this pack's mass, inertia and speeds. The main rotor's are the 12-18 fit's, still
//on the TM's torque chart. Flown in DCS 2026-12-24. Record: Core's python/dev/fits/ah6j.txt.
//Hubs from fm.p3d's rotor points, not the game's 3D model; gear ratios set from 6016 rpm engine output (all three speeds the user's, 2026-12-24).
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
    //Pivots moved into the DCS AH-6J model's frame: + {0.001, -0.814, 0.555} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            numBlades        = 5;         //MD 530F Technical Description; AH-6J
            //Hub on fm.p3d's, {-0.001, 0.814, 0.403}. The pivot sits 0.019 aft of fm.p3d's so the leaned mast reaches it.
            pivot[]          = {0.000, -0.019, 0.601};
            rotation[]       = {-3.00, 0.00, 0.00};   //mast 3 deg forward, CR-3144 Table II-1 (PDF p34); upright in the 3D model
            mastLength       = 0.358;     //m
            gearRatio        = 12.612;    //6016 / 477 rpm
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
            //ratefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24: 80 deg/s pitch and 100 roll at full
            //  stick each way, 0 to 130 kt; forward in the hover is at the least a cell may be and reaches 93, aft at 20 kt 87. Flown in DCS 2026-12-24.
            pitchLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0531, 0.0020, 0.0681, 0.0626, 0.0732, 0.0575, 0.0542, 0.0231, 0.0093}
            ,{ 0.00, 0.0020, 0.0020, 0.0430, 0.0626, 0.0732, 0.0575, 0.0542, 0.0231, 0.0093}
            ,{ 1.00, 0.0020, 0.0121, 0.0430, 0.0755, 0.1106, 0.1290, 0.1739, 0.2036, 0.2338}
            };
            rollLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0361, 0.0351, 0.0362, 0.0451, 0.0531, 0.0545, 0.0697, 0.0772, 0.0930}
            ,{ 0.00, 0.0361, 0.0351, 0.0362, 0.0451, 0.0531, 0.0545, 0.0697, 0.0772, 0.0930}
            ,{ 1.00, 0.0396, 0.0410, 0.0435, 0.0536, 0.0627, 0.0647, 0.0815, 0.0901, 0.1079}
            };

            //rotortables.py --targets python/dev/fits/ah6j_targets.txt --bc 0.003 -0.074 2.365 --cg 0.054 0.837 -0.555
            //  --hover 3000lb:47 3500lb:58 3950lb:70 4277lb:80 --curve 0:47 10:44 20:38 30:32 40:27 50:26 60:26 70:26 80:29 90:33
            //  100:41 110:47 120:59 130:74 140:89 150:104 160:119 --mr 94: the AH-6J, 2026-12-18, at the expected pedal, the order
            //  again from step 2 on the 0012 tail. Flown in DCS 2026-12-24.
            //140-160 kt extended along the chart's last slope. 4,277 lb is past the chart (ah6j.txt).
            liftCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0380, 0.0401, 0.0449, 0.0514, 0.0602, 0.0648, 0.0681, 0.0734, 0.0721, 0.0696, 0.0628, 0.0683, 0.0664, 0.0665, 0.0723, 0.0794, 0.0921, 0.1175}
            ,{0.850, 0.3582, 0.3783, 0.4236, 0.4852, 0.5682, 0.6109, 0.6425, 0.6922, 0.6803, 0.6564, 0.5927, 0.6442, 0.6261, 0.6278, 0.6818, 0.7490, 0.8686, 1.1081}
            ,{0.900, 0.3428, 0.3620, 0.4054, 0.4643, 0.5438, 0.5846, 0.6149, 0.6625, 0.6510, 0.6282, 0.5672, 0.6165, 0.5991, 0.6008, 0.6525, 0.7168, 0.8313, 1.0605}
            ,{0.950, 0.3163, 0.3340, 0.3741, 0.4284, 0.5017, 0.5394, 0.5674, 0.6112, 0.6007, 0.5796, 0.5234, 0.5688, 0.5528, 0.5544, 0.6020, 0.6614, 0.7670, 0.9785}
            ,{1.000, 0.2744, 0.2898, 0.3245, 0.3716, 0.4353, 0.4679, 0.4922, 0.5303, 0.5211, 0.5028, 0.4540, 0.4934, 0.4796, 0.4809, 0.5223, 0.5737, 0.6654, 0.8488}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
            ,{0.564, 0.0264, 0.0261, 0.0255, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0251, 0.0265, 0.0288, 0.0311, 0.0334, 0.0358, 0.0381, 0.0404, 0.0404}
            ,{0.675, 0.0335, 0.0331, 0.0323, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0318, 0.0336, 0.0365, 0.0395, 0.0424, 0.0454, 0.0483, 0.0513, 0.0513}
            ,{0.775, 0.0412, 0.0407, 0.0397, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0391, 0.0413, 0.0449, 0.0485, 0.0522, 0.0558, 0.0594, 0.0631, 0.0631}
            ,{0.850, 0.0478, 0.0472, 0.0461, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0454, 0.0479, 0.0521, 0.0563, 0.0606, 0.0648, 0.0690, 0.0732, 0.0732}
            ,{0.900, 0.0621, 0.0614, 0.0600, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0590, 0.0623, 0.0678, 0.0732, 0.0787, 0.0842, 0.0897, 0.0951, 0.0951}
            ,{0.950, 0.0860, 0.0850, 0.0830, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0817, 0.0862, 0.0938, 0.1014, 0.1090, 0.1166, 0.1242, 0.1317, 0.1317}
            ,{1.000, 0.1242, 0.1228, 0.1199, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1180, 0.1246, 0.1355, 0.1465, 0.1574, 0.1684, 0.1793, 0.1903, 0.1903}
            };

            //sidefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24. Positive: pushes left. Flown in DCS 2026-12-24.
            sideForceCorrection[] =
            {
             //{in-plane airspeed kt, fraction of thrust}
             {  0, 0.02092}
            ,{100, 0.03472}
            ,{130, 0.06688}
            };
        };

        class SimpleRotor02 {
            type             = "tail";
            direction        = "ccw";
            damageRole       = "tailRotor";
            numBlades        = 2;
            pivot[]          = {0.000, -4.900, 0.059};   //fm.p3d's tailRotorPivot and tailRotorMast: 0.300 aft, 0.050 up of the OH-6A's
            rotation[]       = {0.00, -90.00,  0.000};
            mastLength       = 0.260;     //m, left
            gearRatio        = 2.112;     //6016 / 2848 rpm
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
            //tailfit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24: full left 60 deg/s in the hover, zero
            //  cancels the torque on the ground, level flight on the user's pedal curve, neutral at 80 kt, 0.25 left at 130. Flown in DCS 2026-12-24.
            //  Out of left pedal in a hover above about 1,600 kg.
            liftCoefTable[] =
            {
             {"A/S",       0,      20,      40,      70,      90,     100,     120,     130,     140}
            ,{-1.00, -0.3635, -0.4167, -0.4241, -0.6100, -0.8120, -0.9634, -1.2713, -1.5315, -1.8447}
            ,{ 0.00, -0.0400, -0.1326, -0.1622, -0.1857, -0.1641, -0.1546, -0.1116, -0.0781, -0.1102}
            ,{ 1.00,  0.2835,  0.1516,  0.0996,  0.2386,  0.4839,  0.6542,  1.0481,  1.3752,  1.6243}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0884, 0.1016, 0.1032, 0.1515, 0.2020, 0.2396, 0.3155, 0.3794, 0.4569}
            ,{ 0.00, 0.0056, 0.0196, 0.0260, 0.0282, 0.0224, 0.0192, 0.0123, 0.0098, 0.0146}
            ,{ 1.00, 0.0313, 0.0017, 0.0017, 0.0030, 0.0043, 0.0051, 0.0098, 0.0624, 0.0745}
            };
        };
    };
