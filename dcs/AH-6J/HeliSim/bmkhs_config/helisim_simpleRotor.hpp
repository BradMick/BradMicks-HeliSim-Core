/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J: 5-blade main, 8.34 m diameter, 477 rpm; 2-blade tail rotor on the left, 1.45 m, 2848 rpm.
//Every table fitted 2026-12-28 at 1,361 kg to 75 pitch, 80 roll and 60 yaw, one second after full control, each way. Flown in Arma 2026-12-28. Record: Core's python/dev/fits/ah6j.txt.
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
    //The turn rates, deg/s at full control, the SAS off, at fitGrossMass: pitchRate and rollRate in the main rotor, yawRate, the hover
    //against the torque, in the tail. The tools tune to them, and a held key asks them, a tap a quarter. A new number needs a refit.
    //Core writes them to the RPT beside what is typical of the class, pitch / roll / yaw: cargo 10-20 / 20-40 / 20-40,
    //utility 20-35 / 40-65 / 40-60, light 30-45 / 50-80 / 50-80, attack 35-55+ / 70-110+ / 60-95+.
    rateClass = "light";
    //The user's: low at the 95% engine-out audio, 99-100% continuous, 106.5% maximum; high rotor the OH-6A's.
    nrLimits[] = {0.95, 1.00, 1.05, 1.065};
    //Pivots moved into the DCS AH-6J model's frame: + {0.001, -0.814, 0.555} m (docs/DLL_PORT_PLAN.md 3.16)
    class SimpleRotors {
        class SimpleRotor01 {
            type             = "main";
            pitchRate        = 75;        //deg/s
            rollRate         = 80;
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
            //ratefit.py, --wings-level-from 40, 2026-12-28: each side its own number, one second after full stick 75 deg/s in pitch and 80 in roll, no SAS, 0 to 120 kt. Pitch at 130 is not solved, it has 120's; 140 takes 130's. Flown in Arma 2026-12-28.
            pitchLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0232, 0.0346, 0.0314, 0.0490, 0.0335, 0.0331, 0.0060, 0.0060, 0.0060}
            ,{ 0.00, 0.0020, 0.0131, 0.0314, 0.0490, 0.0335, 0.0331, 0.0060, 0.0060, 0.0060}
            ,{ 1.00, 0.0020, 0.0131, 0.0397, 0.0525, 0.0562, 0.0610, 0.0643, 0.0643, 0.0643}
            };
            rollLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0254, 0.0243, 0.0311, 0.0284, 0.0273, 0.0273, 0.0246, 0.0248, 0.0248}
            ,{ 0.00, 0.0254, 0.0243, 0.0311, 0.0284, 0.0273, 0.0273, 0.0246, 0.0248, 0.0248}
            ,{ 1.00, 0.0329, 0.0330, 0.0327, 0.0338, 0.0343, 0.0346, 0.0339, 0.0333, 0.0333}
            };

            //rotortables.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 40, 2026-12-28, --extra-cols 140 150 160 180: the user's 3,000 lb
            //  torque, 0 to 130 kt, and its hovers to 3,950 lb, the peak. Past 130 kt the columns are extrapolated, not fitted. Flown in Arma 2026-12-28.
            liftCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0351, 0.0378, 0.0426, 0.0487, 0.0615, 0.0658, 0.0691, 0.0750, 0.0734, 0.0710, 0.0664, 0.0637, 0.0560, 0.0529, 0.0498, 0.0467, 0.0436, 0.0374}
            ,{0.850, 0.3307, 0.3570, 0.4019, 0.4599, 0.5806, 0.6206, 0.6516, 0.7073, 0.6927, 0.6700, 0.6263, 0.6012, 0.5286, 0.4993, 0.4700, 0.4407, 0.4113, 0.3527}
            ,{0.900, 0.3164, 0.3417, 0.3847, 0.4401, 0.5556, 0.5940, 0.6236, 0.6769, 0.6629, 0.6412, 0.5994, 0.5753, 0.5059, 0.4778, 0.4498, 0.4217, 0.3937, 0.3375}
            ,{0.950, 0.2920, 0.3153, 0.3549, 0.4061, 0.5126, 0.5480, 0.5754, 0.6246, 0.6117, 0.5916, 0.5530, 0.5309, 0.4668, 0.4409, 0.4150, 0.3891, 0.3632, 0.3114}
            ,{1.000, 0.2533, 0.2735, 0.3079, 0.3523, 0.4447, 0.4754, 0.4991, 0.5418, 0.5306, 0.5132, 0.4798, 0.4605, 0.4049, 0.3825, 0.3600, 0.3375, 0.3151, 0.2702}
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

            //sidefit.py, --wings-level-from 40, 2026-12-28. Positive: pushes left. Flown in Arma 2026-12-28.
            sideForceCorrection[] =
            {
             //{in-plane airspeed kt, fraction of thrust}
             {  0, 0.02117}
            ,{100, 0.02144}
            ,{130, 0.04520}
            };
        };

        class SimpleRotor02 {
            type             = "tail";
            yawRate          = 60;         //deg/s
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
            //tailfit.py, --wings-level-from 40, 2026-12-28: at 3,000 lb the pedal held at the left stop turns an OGE hover 60 deg/s against the torque one second later, no SAS; the hover sits on 0.60 left, 0.94 at 3,950 lb.
            //  Zero cancels the torque on the ground. Level flight, ball centered from 40 kt, on the user's curve: neutral at 80 kt, 0.25 left at 130. Flown in Arma 2026-12-28.
            liftCoefTable[] =
            {
             {"A/S",       0,      10,      20,      30,      40,      50,      60,      70,      80,      90,     100,     110,     120,     130,     140}
            ,{-1.00, -0.4494, -0.4544, -0.4371, -0.4155, -0.5153, -0.5183, -0.5788, -0.6279, -0.7518, -0.8809, -1.1553, -1.1612, -1.4348, -1.7561, -2.6102}
            ,{ 0.00, -0.0404, -0.0761, -0.0905, -0.1006, -0.1651, -0.1864, -0.2206, -0.2272, -0.2732, -0.3141, -0.3868, -0.3825, -0.4373, -0.4584, -0.5646}
            ,{ 1.00,  0.3685,  0.3021,  0.2560,  0.2143,  0.1850,  0.1455,  0.1375,  0.1734,  0.2053,  0.2527,  0.3818,  0.3962,  0.5602,  0.8393,  1.4809}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140}
            ,{-1.00, 0.1103, 0.1114, 0.1079, 0.0996, 0.1218, 0.1206, 0.1386, 0.1505, 0.1816, 0.2146, 0.2818, 0.2859, 0.3545, 0.4333, 0.6901}
            ,{ 0.00, 0.0057, 0.0405, 0.0465, 0.0412, 0.0615, 0.0590, 0.0599, 0.0610, 0.0723, 0.0865, 0.1179, 0.1197, 0.1454, 0.1838, 0.4957}
            ,{ 1.00, 0.0382, 0.0323, 0.0357, 0.0310, 0.0493, 0.0411, 0.0374, 0.0330, 0.0358, 0.0401, 0.0508, 0.0556, 0.0623, 0.0969, 0.4794}
            };
        };
    };
