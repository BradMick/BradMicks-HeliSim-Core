/////////////////////////////////////////////////////////////////////////////////////////////
// Mass and Balance /////////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////

    //Masses, empty CG, CG limits and inertia are the AH-6J's. The datum, limits and CG are placed on the
    //RHS model by its boundingCenter, {0.001, -0.732, 1.071}; seats and pylons are measured in it.

    //Empty airframe. No EmptyMassVariants - no fitted equipment changes it.
    emptyMass         = 720.0; //kg, the user's AH-6J workbook, 2026-12-24
    emptyMom          = 1982.880;   //empty CG 0.214 m aft of the mast, FS 108.4 in, model y -0.132: the same workbook

    //Maximum gross mass - bounds the fixed test weight
    maxGrossMass      = 1792.0; //kg, 3,950 lb, the user's, 2026-12-17

    //Fuselage station datum and CG limits
    //Datum from fm.p3d's refDatum, through the fm placement. Limits the AH-6J's, FS 99 to 109.5 (the user, 2026-12-24);
    //fm.p3d's two limit lines are still the OH-6A's.
    fsDatum             = 2.622;      //m, station 0 reference
    fwdCgLimit          = 0.107;    //m, FS 99.0 in
    aftCgLimit          = -0.159;    //m, FS 109.5 in
    //z: CR-3144 Fig. II-3b's WL 49.6 in, WL 0 on fm.p3d's belly (Fig. II-1), moved with the rest.
    //Its effect on the ground is untested.
    comCorrection[]     = {0.000, 0.000, 0.516};
    //Inertia tensor about the center of mass, model space, kg m2: inertia[] {pitch, roll, yaw},
    //inertiaProducts[] {xy, xz, yz}. Read with useCoreRigidBody. At fitGrossMass, calculated 2026-12-28:
    //the user's workbook figure for the fuselage at 720 kg, {1246.7, 442.3, 961.1} and 185.4, and the crew, the Light load and 21 kg of fuel
    //at their arms below, about the CG at that weight. Flown in Arma 2026-12-28.
    inertia[]           = {1575.2, 1154.1, 1592.7};
    inertiaProducts[]   = {0, 0, 216.4};

/////////////////////////////////////////////////////////////////////////////////////////////
// Indexed mass items ///////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    //Every mass item is {arm, mass}: arm[] is {lateral, longitudinal, vertical} in metres,
    //right-positive / nose-positive, in the same surveyed frame as fsDatum.

    //SEATS. Occupancy is resolved against fullCrew, so an empty seat adds no mass.
    //  role       - "driver" | "gunner" | "commander" | "turret" | "cargo"
    //  turret[]   - turret path for gunner/commander/turret seats; {} for the driver
    //  cargoIndex - cargo slot for role = "cargo"; -1 otherwise
    //Stations the user's: crew FS 73.5, BL 13.4; rear seats FS 105, BL 12.2. The pilot sits on the left, as RHS has it.
    //The rack is measured in game, tools/seats.sqf in RHS_MELB_AH6M, 2026-12-24. The MH-6M's benches are in cfgVehicles.hpp.
    numSeats = 5;
    class Seats {
        class Seat01 {  //pilot
            arm[]      = {-0.340, 0.755, 0.276};
            mass       = 100.0;
            role       = "driver";
            turret[]   = {};
            cargoIndex = -1;
        };
        class Seat02 {  //copilot
            arm[]      = {0.340, 0.755, 0.276};
            mass       = 100.0;
            role       = "turret";
            turret[]   = {0};
            cargoIndex = -1;
        };
        class Seat03 {  //cargo, the AH-6M's left rack
            arm[]      = {-1.144, 0.165, 0.192};
            mass       = 100.0;
            role       = "cargo";
            turret[]   = {};
            cargoIndex = 0;
        };
        class Seat04 {  //the OH-6M's left door, the rear seat's station
            arm[]      = {-0.310, -0.045, 0.192};
            mass       = 100.0;
            role       = "turret";
            turret[]   = {1};
            cargoIndex = -1;
        };
        class Seat05 {  //and its right
            arm[]      = {0.310, -0.045, 0.192};
            mass       = 100.0;
            role       = "turret";
            turret[]   = {2};
            cargoIndex = -1;
        };
    };

    //STATIONS - the four pylons, the user's stations. Outboard: the M260's FS 103.5 (the M261 103.9, the GAU-19 100.6), BL 50.12, the short
    //mount. Inboard: BL 35.44, the gun at the plank's FS 97.97 and its rounds at the cans' 101.64, as one full load, FS 100.5.
    numStations = 4;
    class Stations {
        class Station01 {  //left outboard
            arm[]    = {-1.273, -0.007, -0.146};
            pylons[] = {1};
        };
        class Station02 {  //left inboard, M134
            arm[]    = {-0.900, 0.070, -0.095};
            pylons[] = {2};
        };
        class Station03 {  //right inboard, M134
            arm[]    = {0.900, 0.070, -0.095};
            pylons[] = {3};
        };
        class Station04 {  //right outboard
            arm[]    = {1.273, -0.007, -0.146};
            pylons[] = {4};
        };
    };
    //MAGAZINES - none: the turrets and the driver carry only lasers and the infrared jammer.
    numMagazines = 0;

    //STORES - every magazine RHS lets on the four pylons. Real weights, never the magazine's Arma mass.
    //The user's: M260 35 lb, M261 81 lb; on the Mk 66, M151/M423 23 lb, M229 32, M257 24.
    //M310: 96 lb, Marvin Engineering (marvineng.com/?p=830).
    numStores = 13;
    class Stores {
        class Store01 { match = "rhs_mag_m151_7";  launcherMass = 15.9; massPerRound = 10.43; isTank = 0; };
        class Store02 { match = "rhs_mag_m151_19"; launcherMass = 36.7; massPerRound = 10.43; isTank = 0; };
        class Store03 { match = "rhs_mag_m229_7";  launcherMass = 15.9; massPerRound = 14.51; isTank = 0; };
        class Store04 { match = "rhs_mag_m229_19"; launcherMass = 36.7; massPerRound = 14.51; isTank = 0; };
        class Store05 { match = "rhs_mag_m257_7";  launcherMass = 15.9; massPerRound = 10.89; isTank = 0; };
        //Hellfire: K 100 lb, M 49 kg (Wikipedia, AGM-114); N 48 kg (navy.gov.au). Search summaries, the pages not read.
        class Store06 { match = "rhs_mag_agm114k_2"; launcherMass = 43.5; massPerRound = 45.4; isTank = 0; };
        class Store07 { match = "rhs_mag_agm114m_2"; launcherMass = 43.5; massPerRound = 49.0; isTank = 0; };
        class Store08 { match = "rhs_mag_agm114n_2"; launcherMass = 43.5; massPerRound = 48.0; isTank = 0; };
        //DAGR 35 lb a round. TODO(AH6J): its two four-tube launchers' weight not found, only the M310 counted.
        class Store09 { match = "rhs_mag_dagr_8"; launcherMass = 43.5; massPerRound = 15.9; isTank = 0; };
        //Stinger 35 lb. TODO(AH6J): the ATAS launcher's weight not found, not counted.
        class Store10 { match = "rhs_mag_atas_2"; launcherMass = 0.0; massPerRound = 15.9; isTank = 0; };
        //M134 85 lb (Wikipedia); 7.62 mm linked at the OH-6A pack's figure.
        class Store11 { match = "rhs_mag_m134_pylon_3000"; launcherMass = 38.6; massPerRound = 0.0275; isTank = 0; };
        //GAU-19 gun system 180 lb, 33 lb per 100 linked rounds, the user's. Its empty cans, 16 lb each, are not counted.
        class Store12 { match = "rhsusf_mag_gau19_melb_left";  launcherMass = 81.6; massPerRound = 0.150; isTank = 0; };
        class Store13 { match = "rhsusf_mag_gau19_melb_right"; launcherMass = 81.6; massPerRound = 0.150; isTank = 0; };
    };

    //TODO(AH6J): the parts the variants show - Addgunrack and Addfueltank on the AH-6M, AddBenches on the MH-6M - weigh
    //nothing until their weights and places are given.
    numEquipment = 0;
