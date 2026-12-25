/////////////////////////////////////////////////////////////////////////////////////////////
// Fuel //////////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//The AH-6J's tanks, the user's, 2026-12-24.
/////////////////////////////////////////////////////////////////////////////////////////////
// Fuel tanks ///////////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
//  variableName - the aircraft names its own tank variables. Core prefixes bmkhs_ and appends
//              the field: "fwdTank" publishes bmkhs_fwdTankMass, bmkhs_fwdTankMax,
//              bmkhs_fwdTankLow. Names must be unique. Do not include the bmkhs_ prefix.
//  arm[]     - {lateral, longitudinal, vertical} in m, right-positive / nose-positive
//  capacity  - kg of usable fuel
//  lowFuelKg - low-level caution threshold in kg; 0 for no caution on this tank
//  removable - 1 if the tank can be taken out; 0 is always fitted
//  role      - "main" (an engine can draw from it) or "xfer" (feeds the mains only)

    //The user's, usable fuel: main 401.3 lb, FS 96.7; forward Goliath 412.0 lb, FS 105.0.
    //The aft Goliath is at FS 115.7. z: the main at mid height of the bay under the floor, WL 0 to
    //14.19, an estimate; the Goliath at the DCS mod's, 0.680 m under WL 49.6. TODO(AH6J): lowFuelKg.
    //Arms moved into the DCS AH-6J model's frame, as the panels: + {0.000, -0.082, -0.516} m (docs/DLL_PORT_PLAN.md 3.16)
    //The Goliath is not fitted in Arma yet: Core moves fuel out of a transfer tank only with two main tanks (fn_fuelTransfer.sqf).
    numCrossfeedModes = 1;
    class CrossfeedModes {
        class Norm { position = "NORM"; engSources[] = {"mainTank"}; };
    };

    numFuelTanks = 2;
    class FuelTanks {
        class FuelTank01 {
            variableName = "mainTank";
            arm[]     = {0.000, 0.085, -1.080};  //FS 96.7 in, fsDatum 2.622
            capacity  = 182.0;                  //kg, 401.3 lb
            lowFuelKg = 0.0;
            removable = 0;
            role      = "main";
        };
        class FuelTank02 {
            variableName = "goliathTank";
            arm[]     = {0.000, -0.127, -0.680};  //FS 105.0 in
            capacity  = 186.9;                   //kg, 412.0 lb
            lowFuelKg = 0.0;
            removable = 1;
            role      = "xfer";
        };
    };

    numAuxTanks = 0;
