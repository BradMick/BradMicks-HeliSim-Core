/////////////////////////////////////////////////////////////////////////////////////////////
// Rotors - Simple //////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J: 5-blade main, 8.34 m diameter, 477 rpm; 2-blade tail rotor on the left, 1.45 m, 2848 rpm.
//Every table fitted 2026-12-24 for this pack's mass, inertia, balance and speeds. NOT FLOWN. Record: Core's python/dev/fits/ah6j.txt.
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

            coneAngle        = 4.45;  //deg at full collective: 2.75 in the hover (1,361 kg, 477 rpm, CR-3144's blade inertia x R^2, 68.42 kg m2) over the 0.618 hover collective
            gndEffValue      = 1.331; //1.225 on the skids, the OH-6A's, the hub 2.68 m up. TODO(AH6J): its own, from torque in ground effect
            reacTqScalar     = 1.00;
            autoTorque       = 0.0399;    //per fpm of descent - the user's value, 2026-12-16. Not flown.

            //Rows are the stick, + forward and + left; the blades' lift changes by the stick times the cell.
            //ratefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24: 80 deg/s pitch and 100 roll at full
            //  stick each way, 0 to 130 kt; forward in the hover is at the least a cell may be and reaches 93, aft at 20 kt 87. Flown in DCS 2026-12-24.
            pitchLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0438, 0.0020, 0.0558, 0.0466, 0.0559, 0.0370, 0.0410, 0.0088, 0.0026}
            ,{ 0.00, 0.0020, 0.0020, 0.0426, 0.0466, 0.0559, 0.0370, 0.0410, 0.0088, 0.0026}
            ,{ 1.00, 0.0020, 0.0165, 0.0426, 0.0735, 0.1058, 0.1231, 0.1671, 0.2005, 0.2219}
            };
            rollLiftCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.0368, 0.0336, 0.0333, 0.0382, 0.0441, 0.0459, 0.0618, 0.0698, 0.0838}
            ,{ 0.00, 0.0368, 0.0336, 0.0333, 0.0382, 0.0441, 0.0459, 0.0618, 0.0698, 0.0838}
            ,{ 1.00, 0.0411, 0.0403, 0.0413, 0.0475, 0.0547, 0.0571, 0.0746, 0.0840, 0.1001}
            };

            //rotortables.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24: the user's 3,000 lb torque, 0 to 130 kt,
            //  and its hovers to 3,950 lb, the peak. 140 to 160 kt extended along the chart's last slope. NOT FLOWN.
            liftCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0351, 0.0370, 0.0413, 0.0468, 0.0535, 0.0564, 0.0587, 0.0621, 0.0595, 0.0578, 0.0541, 0.0616, 0.0618, 0.0632, 0.0693, 0.0787, 0.0931, 0.1218}
            ,{0.850, 0.3307, 0.3494, 0.3898, 0.4415, 0.5050, 0.5323, 0.5535, 0.5861, 0.5616, 0.5457, 0.5107, 0.5810, 0.5830, 0.5963, 0.6535, 0.7428, 0.8783, 1.1492}
            ,{0.900, 0.3164, 0.3343, 0.3730, 0.4225, 0.4833, 0.5094, 0.5297, 0.5609, 0.5374, 0.5222, 0.4887, 0.5560, 0.5580, 0.5707, 0.6254, 0.7109, 0.8405, 1.0997}
            ,{0.950, 0.2920, 0.3085, 0.3442, 0.3898, 0.4459, 0.4700, 0.4887, 0.5175, 0.4959, 0.4818, 0.4510, 0.5130, 0.5148, 0.5265, 0.5770, 0.6559, 0.7755, 1.0147}
            ,{1.000, 0.2533, 0.2676, 0.2986, 0.3382, 0.3868, 0.4077, 0.4239, 0.4489, 0.4302, 0.4180, 0.3912, 0.4450, 0.4466, 0.4568, 0.5006, 0.5690, 0.6727, 0.8803}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     10,     20,     30,     40,     50,     60,     70,     80,     90,    100,    110,    120,    130,    140,    150,    160,    180}
            ,{0.000, 0.0037, 0.0019, 0.0009, 0.0006, 0.0003, 0.0002, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001, 0.0001}
            ,{0.618, 0.0261, 0.0258, 0.0252, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0248, 0.0267, 0.0298, 0.0330, 0.0362, 0.0393, 0.0425, 0.0457, 0.0457}
            ,{0.738, 0.0321, 0.0318, 0.0310, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0305, 0.0329, 0.0367, 0.0406, 0.0445, 0.0484, 0.0523, 0.0562, 0.0562}
            ,{0.850, 0.0390, 0.0385, 0.0376, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0370, 0.0398, 0.0446, 0.0493, 0.0540, 0.0588, 0.0635, 0.0682, 0.0682}
            ,{0.900, 0.0506, 0.0501, 0.0489, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0481, 0.0518, 0.0579, 0.0641, 0.0702, 0.0764, 0.0825, 0.0887, 0.0887}
            ,{0.950, 0.0701, 0.0693, 0.0677, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0666, 0.0717, 0.0802, 0.0887, 0.0973, 0.1058, 0.1143, 0.1228, 0.1228}
            ,{1.000, 0.1013, 0.1001, 0.0978, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.0962, 0.1036, 0.1159, 0.1282, 0.1405, 0.1528, 0.1651, 0.1774, 0.1774}
            };

            //sidefit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24. Positive: pushes left. Flown in DCS 2026-12-24.
            sideForceCorrection[] =
            {
             //{in-plane airspeed kt, fraction of thrust}
             {  0, 0.02003}
            ,{100, 0.03364}
            ,{130, 0.06153}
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
            //tailfit.py --targets python/dev/fits/ah6j_targets.txt --wings-level-from 200, 2026-12-24: full left 105 deg/s in the hover, which
            //  hovers 1,792 kg on 0.90 left; zero cancels the torque on the ground; level flight on the user's pedal curve. NOT FLOWN.
            liftCoefTable[] =
            {
             {"A/S",       0,      20,      40,      70,      90,     100,     120,     130,     140}
            ,{-1.00, -0.4668, -0.5350, -0.5445, -0.7833, -1.0426, -1.2370, -1.6324, -1.9665, -2.3687}
            ,{ 0.00, -0.0404, -0.0564, -0.1584, -0.1945, -0.1509, -0.1162, -0.0027,  0.0863,  0.1081}
            ,{ 1.00,  0.3859,  0.4222,  0.2278,  0.3943,  0.7407,  1.0046,  1.6270,  2.1391,  2.5849}
            };
            dragCoefTable[] =
            {
             {"A/S",      0,     20,     40,     70,     90,    100,    120,    130,    140}
            ,{-1.00, 0.1148, 0.1360, 0.1388, 0.2018, 0.2660, 0.3142, 0.4102, 0.4905, 0.5910}
            ,{ 0.00, 0.0057, 0.0152, 0.0273, 0.0316, 0.0253, 0.0217, 0.0147, 0.0175, 0.0221}
            ,{ 1.00, 0.0395, 0.0019, 0.0029, 0.0043, 0.0050, 0.0055, 0.0099, 0.0900, 0.1076}
            };
        };
    };
