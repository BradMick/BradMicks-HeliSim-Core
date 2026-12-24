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
            //ratefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-24: 80 deg/s pitch and 100
            //  roll at full stick each way, 0 to 140 kt. Settled with the rotor and tail tables below. Flown in Arma 2026-12-24. Forward in the
            //  hover is at the least a cell may be and reaches 94. Needs Core's damping of 2026-12-15 20:54.
            pitchLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0588, 0.0020, 0.0612, 0.0784, 0.0920, 0.0819, 0.0767, 0.0667, 0.0653}
            ,{ 0.00, 0.0020, 0.0020, 0.0428, 0.0666, 0.0920, 0.0819, 0.0767, 0.0667, 0.0653}
            ,{ 1.00, 0.0020, 0.0117, 0.0428, 0.0666, 0.0993, 0.1144, 0.1387, 0.1569, 0.1643}
            };
            rollLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0261, 0.0246, 0.0260, 0.0357, 0.0439, 0.0452, 0.0447, 0.0486, 0.0507}
            ,{ 0.00, 0.0261, 0.0246, 0.0260, 0.0357, 0.0439, 0.0452, 0.0447, 0.0486, 0.0507}
            ,{ 1.00, 0.0492, 0.0483, 0.0501, 0.0621, 0.0751, 0.0798, 0.0894, 0.0971, 0.1085}
            };

            //rotortables.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-24, on the cyclic above:
            //  the -10's 2,200 lb torque, 0 to 130 kt; 140 to 160 kt extended along the chart's last slope. Flown in Arma 2026-12-24.
            liftCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0318, 0.0352, 0.0409, 0.0485, 0.0561, 0.0639, 0.0701, 0.0763, 0.0757, 0.0732, 0.0666, 0.0622, 0.0554, 0.0561, 0.0587, 0.0627, 0.0696, 0.0834}
            ,{0.850, 0.3000, 0.3325, 0.3859, 0.4580, 0.5290, 0.6033, 0.6611, 0.7198, 0.7138, 0.6910, 0.6279, 0.5870, 0.5223, 0.5294, 0.5538, 0.5919, 0.6568, 0.7864}
            ,{0.900, 0.2871, 0.3182, 0.3693, 0.4383, 0.5062, 0.5773, 0.6326, 0.6889, 0.6831, 0.6613, 0.6009, 0.5618, 0.4998, 0.5066, 0.5300, 0.5665, 0.6285, 0.7526}
            ,{0.950, 0.2649, 0.2936, 0.3407, 0.4044, 0.4671, 0.5327, 0.5837, 0.6356, 0.6303, 0.6102, 0.5544, 0.5183, 0.4612, 0.4674, 0.4890, 0.5227, 0.5799, 0.6944}
            ,{1.000, 0.2298, 0.2547, 0.2956, 0.3508, 0.4052, 0.4621, 0.5064, 0.5514, 0.5468, 0.5293, 0.4810, 0.4496, 0.4001, 0.4055, 0.4242, 0.4534, 0.5031, 0.6024}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
            ,{0.688, 0.0219, 0.0216, 0.0212, 0.0208, 0.0208, 0.0208, 0.0208, 0.0208, 0.0208, 0.0208, 0.0208, 0.0208, 0.0217, 0.0236, 0.0255, 0.0274, 0.0293, 0.0293}
            ,{0.814, 0.0273, 0.0270, 0.0265, 0.0260, 0.0260, 0.0260, 0.0260, 0.0260, 0.0260, 0.0260, 0.0260, 0.0260, 0.0271, 0.0295, 0.0319, 0.0342, 0.0366, 0.0366}
            ,{0.850, 0.0291, 0.0287, 0.0282, 0.0277, 0.0276, 0.0276, 0.0276, 0.0276, 0.0276, 0.0276, 0.0276, 0.0276, 0.0289, 0.0314, 0.0339, 0.0364, 0.0389, 0.0389}
            ,{0.900, 0.0378, 0.0373, 0.0366, 0.0360, 0.0359, 0.0359, 0.0359, 0.0359, 0.0359, 0.0359, 0.0359, 0.0359, 0.0375, 0.0408, 0.0441, 0.0473, 0.0506, 0.0506}
            ,{0.950, 0.0523, 0.0516, 0.0507, 0.0499, 0.0497, 0.0497, 0.0497, 0.0497, 0.0497, 0.0497, 0.0497, 0.0497, 0.0520, 0.0565, 0.0610, 0.0655, 0.0700, 0.0700}
            ,{1.000, 0.0756, 0.0746, 0.0733, 0.0720, 0.0718, 0.0718, 0.0718, 0.0718, 0.0718, 0.0718, 0.0718, 0.0718, 0.0750, 0.0816, 0.0881, 0.0946, 0.1012, 0.1012}
            };
            //sidefit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-24. Negative: pushes right. Flown in Arma 2026-12-24.
            sideForceCorrection[] =
            {
             //{in-plane airspeed kt, fraction of thrust}
             {  0, -0.01348}
            ,{100, -0.01020}
            ,{130, -0.00139}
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
            //tailfit.py --targets python/dev/fits/oh6a_targets.txt --wings-level-from 200, 2026-12-24: full left 60 deg/s in the
            //  hover, zero cancels the torque on the ground, level flight on the targets file's pedalCurve, the user's: neutral at
            //  80 kt, 0.25 left at 130. Flown in Arma 2026-12-24.
            liftCoefTable[] =
            {
             {"A/S",       0,      10,      20,      30,      40,      70,      80,      90,     100,     110,     120,     130,     140}
            ,{-1.00, -0.2769, -0.2406, -0.2043, -0.2200, -0.2356, -0.3373, -0.3961, -0.4549, -0.5163, -0.5793, -0.6422, -0.7095, -0.7281}
            ,{ 0.00, -0.0354, -0.1237, -0.1321, -0.1098, -0.1083, -0.1034, -0.0950, -0.0769, -0.0544, -0.0212,  0.0044,  0.0397,  0.0312}
            ,{ 1.00,  0.2061, -0.0069, -0.0600,  0.0004,  0.0189,  0.1304,  0.2062,  0.3012,  0.4074,  0.5370,  0.6510,  0.7888,  0.7905}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     70,     80,     90,    100,    110,    120,    130,    140}
            ,{-1.00, 0.0372, 0.0351, 0.0329, 0.0331, 0.0333, 0.0357, 0.0367, 0.0376, 0.0394, 0.0403, 0.0412, 0.0418, 0.0426}
            ,{ 0.00, 0.0324, 0.0326, 0.0311, 0.0307, 0.0305, 0.0320, 0.0326, 0.0329, 0.0339, 0.0356, 0.0366, 0.0410, 0.0418}
            ,{ 1.00, 0.0295, 0.0310, 0.0306, 0.0296, 0.0285, 0.0292, 0.0295, 0.0297, 0.0308, 0.0316, 0.0320, 0.0402, 0.0410}
            };
        };
    };
