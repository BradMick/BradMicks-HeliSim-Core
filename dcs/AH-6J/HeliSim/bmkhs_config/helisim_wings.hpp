/////////////////////////////////////////////////////////////////////////////////////////////
// Wings ////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Written by fm_generateAeroSurfacePoints.py from fm.p3d - re-running replaces the panels, facings and placement only.
//Placement: turn 0 pitch 0.000 roll 0.000 yaw 0.000 forward 0.050 down -2.470 right 0.000
//Panels moved into the DCS AH-6J model's frame: + {0.000, -0.740, -1.810} m (docs/DLL_PORT_PLAN.md 3.16)
//
//  name             - "leftWing", "rightWing", "horizontalStabilizer", "stabilator",
//                     "verticalFin", "leftVerticalFin" or "rightVerticalFin"; here "verticalFinUpper"
//                     and "verticalFinLower".
//  facing           - the way the lift acts.
//  numElements      - strips each quad is cut into along its span.
//  airfoil          - section name.
//  chordLinePos     - chord fraction from the leading edge the force acts at.
//  panels[]         - quads, corners {right, forward, up} m.
//  heliSimStabTable - stabilator incidence deg; rows collective 0..1, columns 30-180 kt.

    class Wings {
        class Wing01 {
            name           = "horizontalStabilizer";
            facing         = "up";
            numElements    = 4;
            airfoil        = "NACA 0012";
            chordLinePos   = 0.25;
            //As fm.p3d draws it: cant 25 deg, leading edge 0.8 deg up, both CR-3144 Table II-1's (PDF p34), on a level
            //fuselage. Edges level until 2026-12-15. Flown 2026-12-15 15:24.
            //Scale: area, CR-3144 Table II-1 (PDF p34) 0.678 m2 over fm.p3d's 0.792, x short-span lift 0.072 over the
            //airfoil table's 0.110 per deg, an estimate. Cuts its drag and top lift too. Flown 2026-12-15 15:24.
            dynPressureRatio = 0.560;
            panels[] = {
                 {{ 0.099,-4.350, 0.063},{ 1.730,-4.350, 0.823},{ 1.733,-4.790, 0.818},{ 0.101,-4.790, 0.057}}
            };
        };
        //Fin split so each half scales alone. Core drops every surface whose name starts with verticalFin when the
        //fin or the boom is lost (fn_wingUpdate.sqf).
        class Wing02 {
            name           = "verticalFinUpper";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";   //symmetric fin, the user 2026-12-14 (the generator writes 4418)
            chordLinePos   = 0.25;
            //Scale: area, CR-3144 Table II-1 (PDF p34) 0.328 m2 over fm.p3d's 0.391, x short-span lift AR / (AR + 2) at its
            //aspect ratio 4.35, an estimate. Cuts its drag and top lift too. Flown 2026-12-15 17:05.
            dynPressureRatio = 0.575;
            panels[] = {
                 {{ 0.000,-4.990, 1.340},{ 0.000,-4.350, 0.100},{ 0.000,-4.780, 0.100},{ 0.000,-5.190, 1.340}}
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
            panels[] = {
                 {{ 0.000,-4.370,-0.050},{ 0.000,-4.630,-0.750},{ 0.000,-4.750,-0.750},{ 0.000,-4.700,-0.050}}
            };
        };
    };
