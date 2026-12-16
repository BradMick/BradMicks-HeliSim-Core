/////////////////////////////////////////////////////////////////////////////////////////////
// Wings ////////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//Written by fm_generateAeroSurfacePoints.py from fm.p3d - re-running resets every value.
//Placement: turn 0 pitch -1.500 roll 0.000 yaw 0.000 forward 0.200 down -2.700 right 0.000
//Panels moved into the DCS AH-6J model's frame: + {-0.003, -0.786, -1.897} m (docs/DLL_PORT_PLAN.md 3.16)
//
//  name             - "leftWing", "rightWing", "horizontalStabilizer", "stabilator",
//                     "verticalFin", "leftVerticalFin" or "rightVerticalFin".
//  facing           - the way the lift acts.
//  numElements      - elements along the span.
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
            panels[] = {
                 {{-0.053,-4.655,-0.136},{ 1.617,-4.698, 0.583},{ 1.617,-5.247, 0.549},{-0.053,-5.203,-0.170}}
            };
        };
        class Wing02 {
            name           = "verticalFin";
            facing         = "right";
            numElements    = 4;
            airfoil        = "NACA 0012";
            chordLinePos   = 0.25;
            panels[] = {
                 {{-0.003,-5.333, 1.092},{-0.003,-4.663,-0.096},{-0.003,-5.143,-0.083},{-0.003,-5.593, 1.099}}
                ,{{-0.003,-4.749,-0.314},{-0.003,-4.984,-0.888},{-0.003,-5.144,-0.884},{-0.003,-5.069,-0.305}}
            };
        };
    };
