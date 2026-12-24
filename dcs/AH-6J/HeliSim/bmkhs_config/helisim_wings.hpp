/////////////////////////////////////////////////////////////////////////////////////////////
// Wings ////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Written by fm_generateAeroSurfacePoints.py from fm.p3d - re-running replaces the panels, facings and placement only.
//Placement: turn 0 pitch 0.000 roll 0.000 yaw 0.000 forward -0.708 down -1.326 right 0.000
//Panels moved into the DCS AH-6J model's frame: + {0.000, -0.082, -0.516} m (docs/DLL_PORT_PLAN.md 3.16)
//The AH-6J's tail (2026-12-17): stabilizer halves on top of the fin with end plates. From the OH-6A repo's surface-moment
//branch, flown there 2026-12-18; Flown in this pack 2026-12-24. Placed on the RHS model by its boundingCenter, then the user's nudge, 0.100 aft and 0.150 up, 2026-12-24.
//
//  name             - "leftWing", "rightWing", "horizontalStabilizer", "stabilator",
//                     "verticalFin", "leftVerticalFin" or "rightVerticalFin"; a split surface has a word
//                     after the name, here "verticalFinUpper", "horizontalStabilizerLeft", "leftVerticalFinUpper".
//  facing           - the way the lift acts.
//  numElements      - strips each quad is cut into along its span.
//  airfoil          - section name.
//  chordLinePos     - chord fraction from the leading edge the force acts at.
//  panels[]         - quads, corners {right, forward, up} m.
//  heliSimStabTable - stabilator incidence deg; rows collective 0..1, columns 30-180 kt.

    class Wings {
        //Fin split so each half scales alone. Core drops every surface whose name starts with verticalFin when the
        //fin or the boom is lost (fn_wingUpdate.sqf).
        class Wing02 {
            name           = "verticalFinUpper";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14 (the generator writes 4418)
            chordLinePos   = 0.25;
            //Scale: area, CR-3144 Table II-1 (PDF p34) 0.328 m2 over the OH-6A panel's 0.391, x short-span lift AR / (AR + 2) at its
            //aspect ratio 4.35, an estimate. Cuts its drag and top lift too. Flown 2026-12-15 17:05.
            //fm.p3d's upper fin is 0.336 m2; the scale is kept as set.
            dynPressureRatio = 0.575;
            panels[] =
            {
             {{ 0.000,-4.865, 1.310}, { 0.000,-4.410, 0.330}, { 0.000,-4.800, 0.330}, { 0.000,-5.160, 1.310}}
            };
        };
        class Wing03 {
            name           = "verticalFinLower";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14 (the generator writes 4418)
            chordLinePos   = 0.25;
            //Scale: as the upper fin's, 0.139 m2 over 0.158, aspect ratio 2.67. Flown 2026-12-15 17:05.
            dynPressureRatio = 0.505;
            panels[] =
            {
             {{ 0.000,-4.470, 0.100}, { 0.000,-4.730,-0.600}, { 0.000,-4.850,-0.600}, { 0.000,-4.800, 0.100}}
            };
        };
        class Wing04 {
            name           = "horizontalStabilizerLeft";
            facing         = "down";
            numElements    = 4;
            airfoil        = "NACA 4418";   //cambered, the user 2026-12-17; facing down, the camber pushes the tail down
            chordLinePos   = 0.25;
            //Scale: AR / (AR + 2) for the whole stabilizer, 5.4 ft span (MD 530F Plus RFM fig 1-1) over the two halves'
            //0.777 m2, AR 3.49; real area taken as fm.p3d's, none found. An estimate. Flown 2026-12-18.
            dynPressureRatio = 0.635;
            panels[] =
            {
             {{ 0.000,-4.865, 1.309}, {-0.840,-4.990, 1.309}, {-0.840,-5.390, 1.309}, { 0.000,-5.390, 1.309}}
            };
        };
        class Wing05 {
            name           = "horizontalStabilizerRight";
            facing         = "down";
            numElements    = 4;
            airfoil        = "NACA 4418";   //cambered, the user 2026-12-17; facing down, the camber pushes the tail down
            chordLinePos   = 0.25;
            dynPressureRatio = 0.635;       //as the left half's
            panels[] =
            {
             {{ 0.840,-4.990, 1.309}, { 0.000,-4.865, 1.309}, { 0.000,-5.390, 1.309}, { 0.840,-5.390, 1.309}}
            };
        };
        class Wing06 {
            name           = "leftVerticalFinUpper";
            facing         = "left";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14
            chordLinePos   = 0.25;
            //Scale: AR / (AR + 2) on fm.p3d's plate, 0.141 m span over 0.032 m2, AR 0.62. An estimate. Flown 2026-12-18.
            dynPressureRatio = 0.237;
            panels[] =
            {
             {{-0.840,-4.990, 1.309}, {-0.840,-5.131, 1.450}, {-0.840,-5.310, 1.450}, {-0.840,-5.265, 1.309}}
            };
        };
        class Wing07 {
            name           = "leftVerticalFinLower";
            facing         = "left";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14
            chordLinePos   = 0.25;
            //Scale: AR / (AR + 2) on fm.p3d's plate, 0.359 m span over 0.078 m2, AR 1.65. An estimate. Flown 2026-12-18.
            dynPressureRatio = 0.452;
            panels[] =
            {
             {{-0.840,-4.990, 0.950}, {-0.840,-4.990, 1.309}, {-0.840,-5.265, 1.309}, {-0.840,-5.150, 0.950}}
            };
        };
        class Wing08 {
            name           = "rightVerticalFinUpper";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14
            chordLinePos   = 0.25;
            dynPressureRatio = 0.237;       //as the left upper plate's
            panels[] =
            {
             {{ 0.840,-5.131, 1.450}, { 0.840,-4.990, 1.309}, { 0.840,-5.265, 1.309}, { 0.840,-5.310, 1.450}}
            };
        };
        class Wing09 {
            name           = "rightVerticalFinLower";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14
            chordLinePos   = 0.25;
            dynPressureRatio = 0.452;       //as the left lower plate's
            panels[] =
            {
             {{ 0.840,-4.990, 1.309}, { 0.840,-4.990, 0.950}, { 0.840,-5.150, 0.950}, { 0.840,-5.265, 1.309}}
            };
        };
    };
