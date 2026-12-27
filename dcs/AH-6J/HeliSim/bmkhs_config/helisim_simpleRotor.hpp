/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J: 5-blade main, 8.34 m diameter, 477 rpm; 2-blade tail rotor on the left, 1.45 m, 2848 rpm.
//Every table fitted 2026-12-26 for this pack's mass, inertia, balance and speeds. NOT FLOWN. Record: Core's python/dev/fits/ah6j.txt.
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
//  gndEffValue  - thrust multiplier with the hub at the ground, fading to 1.0 with the hub one rotor diameter up.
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
    //The user's: low at the 95% engine-out audio, 99-100% continuous, 106.5% maximum; high rotor the OH-6A's.
    nrLimits[] = {0.95, 1.00, 1.05, 1.065};
    //Pivots moved into the DCS AH-6J model's frame: + {0.001, -0.814, 0.555} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            direction        = "ccw";
            damageRole       = "mainRotor";
            numBlades        = 5;         //the AH-6J's
            //Hub on fm.p3d's, {-0.001, 0.814, 0.403}. The pivot sits 0.019 aft of fm.p3d's so the leaned mast reaches it.
            pivot[]          = {0.000, -0.019, 0.601};
            rotation[]       = {-3.00, 0.00, 0.00};   //mast 3 deg forward, CR-3144 Table II-1 (PDF p34); upright in the 3D model
            mastLength       = 0.358;     //m
            gearRatio        = 12.612;    //6016 / 477 rpm
            torqueTau        = 0.10;      //s

            bladeRadius      = 4.168;     //m, 27.35 ft diameter
            bladeChord       = 0.1715;    //m, 6.75 in, the OH-6A's: the 530F's not found
            bladeMass        = 7.500;     //kg, 16.5 lb, the OH-6A's: the 530F's not found

            pitchFlapMin     = -10.0;     //deg
            pitchFlapMid     =   0.0;
            pitchFlapMax     =  20.0;
            rollFlapMin      = -10.5;
            rollFlapMid      =   0.0;
            rollFlapMax      =   7.0;

            coneAngle        = 4.45;  //deg at full collective: 2.75 in the hover (1,361 kg, 477 rpm, CR-3144's blade inertia x R^2, 68.42 kg m2) over the 0.618 hover collective
            gndEffValue      = 1.331; //1.225 on the skids, the OH-6A's, the hub 2.68 m up. TODO(AH6J): its own, from torque in ground effect
            reacTqScalar     = 1.00;
            autoTorque       = 0.0399;    //per fpm of descent - the user's value, 2026-12-16. Not flown.

            //Rows are the stick, + forward and + left; the blades' lift changes by the stick times the cell.
            //ratefit.py, --wings-level-from 40, 2026-12-26: full stick turns it 75 deg/s in pitch and roll, no SAS, the same at every speed, 0 to 130 kt; 140 takes 130's. Flown 2026-12-26.
            pitchLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0294, 0.0241, 0.0321, 0.0582, 0.0810, 0.0911, 0.1079, 0.1097, 0.1097}
            ,{ 0.00, 0.0294, 0.0241, 0.0321, 0.0582, 0.0810, 0.0911, 0.1079, 0.1097, 0.1097}
            ,{ 1.00, 0.0294, 0.0241, 0.0321, 0.0582, 0.0810, 0.0911, 0.1079, 0.1097, 0.1097}
            };
            rollLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0202, 0.0206, 0.0206, 0.0269, 0.0329, 0.0350, 0.0409, 0.0412, 0.0412}
            ,{ 0.00, 0.0202, 0.0206, 0.0206, 0.0269, 0.0329, 0.0350, 0.0409, 0.0412, 0.0412}
            ,{ 1.00, 0.0202, 0.0206, 0.0206, 0.0269, 0.0329, 0.0350, 0.0409, 0.0412, 0.0412}
            };

            //rotortables.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 40, 2026-12-26, --extra-cols 140 150 160 180: the user's 3,000 lb
            //  torque, 0 to 130 kt, and its hovers to 3,950 lb, the peak. Past 130 kt the columns are extrapolated, not fitted. NOT FLOWN.
            liftCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0351, 0.0379, 0.0426, 0.0486, 0.0606, 0.0644, 0.0668, 0.0713, 0.0709, 0.0708, 0.0673, 0.0672, 0.0601, 0.0555, 0.0509, 0.0464, 0.0418, 0.0327}
            ,{0.850, 0.3307, 0.3571, 0.4020, 0.4585, 0.5713, 0.6079, 0.6299, 0.6727, 0.6687, 0.6679, 0.6348, 0.6341, 0.5666, 0.5237, 0.4807, 0.4377, 0.3947, 0.3087}
            ,{0.900, 0.3164, 0.3418, 0.3847, 0.4388, 0.5468, 0.5818, 0.6028, 0.6438, 0.6399, 0.6391, 0.6075, 0.6069, 0.5423, 0.5011, 0.4600, 0.4188, 0.3777, 0.2954}
            ,{0.950, 0.2920, 0.3153, 0.3549, 0.4049, 0.5045, 0.5368, 0.5562, 0.5940, 0.5904, 0.5897, 0.5605, 0.5599, 0.5003, 0.4624, 0.4244, 0.3865, 0.3485, 0.2726}
            ,{1.000, 0.2533, 0.2735, 0.3079, 0.3512, 0.4376, 0.4657, 0.4825, 0.5153, 0.5122, 0.5116, 0.4863, 0.4857, 0.4341, 0.4011, 0.3682, 0.3352, 0.3023, 0.2364}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
            ,{0.618, 0.0261, 0.0258, 0.0252, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0254, 0.0264, 0.0274, 0.0284, 0.0284, 0.0284, 0.0284, 0.0284}
            ,{0.738, 0.0321, 0.0318, 0.0310, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0313, 0.0325, 0.0337, 0.0350, 0.0350, 0.0350, 0.0350, 0.0350}
            ,{0.850, 0.0390, 0.0385, 0.0376, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0379, 0.0394, 0.0409, 0.0424, 0.0424, 0.0424, 0.0424, 0.0424}
            ,{0.900, 0.0506, 0.0501, 0.0489, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0493, 0.0512, 0.0532, 0.0551, 0.0551, 0.0551, 0.0551, 0.0551}
            ,{0.950, 0.0701, 0.0693, 0.0677, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0682, 0.0709, 0.0737, 0.0764, 0.0764, 0.0764, 0.0764, 0.0764}
            ,{1.000, 0.1013, 0.1001, 0.0978, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.0986, 0.1025, 0.1064, 0.1103, 0.1103, 0.1103, 0.1103, 0.1103}
            };

            //sidefit.py, --wings-level-from 40, 2026-12-26. Positive: pushes left. NOT FLOWN.
            sideForceCorrection[] =
            {
             //{in-plane airspeed kt, fraction of thrust}
             {  0, 0.02191}
            ,{100, 0.02153}
            ,{130, 0.04629}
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

            bladeRadius      = 0.724;     //m, 4.75 ft diameter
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
            //tailfit.py, --wings-level-from 40, 2026-12-26: an OGE hover at 3,950 lb sits on 0.90 left, 10% remaining, the user's. At 3,000 lb that is 0.58 left, and the pedal held at the left stop turns
            //  the hover 105 deg/s against the torque, no SAS. Zero cancels the torque on the ground. Level flight, ball centered from 40 kt, on the user's curve: neutral at 80 kt, 0.25 left at 130. NOT FLOWN.
            liftCoefTable[] =
            {
             {"A/S",       0,      10,      20,      30,      40,      50,      60,      70,      80,      90,     100,     110,     120,     130,     140}
            ,{-1.00, -0.4656, -0.4708, -0.4529, -0.4305, -0.5339, -0.5370, -0.5997, -0.6506, -0.7789, -0.9127, -1.1970, -1.2031, -1.4866, -1.8195, -2.6102}
            ,{ 0.00, -0.0404, -0.0751, -0.0899, -0.1004, -0.1766, -0.1969, -0.2327, -0.2480, -0.2950, -0.3354, -0.4165, -0.3954, -0.4389, -0.4528, -0.5646}
            ,{ 1.00,  0.3847,  0.3206,  0.2730,  0.2298,  0.1807,  0.1431,  0.1342,  0.1545,  0.1888,  0.2419,  0.3639,  0.4123,  0.6089,  0.9139,  1.4809}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140}
            ,{-1.00, 0.1144, 0.1145, 0.1107, 0.1024, 0.1251, 0.1241, 0.1433, 0.1558, 0.1880, 0.2220, 0.2910, 0.2950, 0.3654, 0.4455, 0.6901}
            ,{ 0.00, 0.0057, 0.0404, 0.0464, 0.0412, 0.0619, 0.0596, 0.0604, 0.0622, 0.0732, 0.0875, 0.1197, 0.1197, 0.1440, 0.1821, 0.4957}
            ,{ 1.00, 0.0395, 0.0319, 0.0352, 0.0305, 0.0493, 0.0411, 0.0373, 0.0327, 0.0351, 0.0394, 0.0497, 0.0540, 0.0581, 0.0916, 0.4794}
            };
        };
    };
