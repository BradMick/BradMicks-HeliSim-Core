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
    //inertiaProducts[] {xy, xz, yz}. Read with useCoreRigidBody. The user's AH-6J workbook, 2026-12-24:
    //the fuselage at 720 kg about its empty CG.
    inertia[]           = {1246.7, 442.3, 961.1};
    inertiaProducts[]   = {0, 0, 185.4};

/////////////////////////////////////////////////////////////////////////////////////////////
// Indexed mass items ///////////////////////////////////////////////////////////////////////
/////////////////////////////////////////////////////////////////////////////////////////////
    //Every mass item is {arm, mass}: arm[] is {lateral, longitudinal, vertical} in metres,
    //right-positive / nose-positive, in the same surveyed frame as fsDatum.

    //SEATS. Occupancy is resolved against fullCrew, so an empty seat adds no mass.
    //  role       - "driver" | "gunner" | "commander" | "turret" | "cargo"
    //  turret[]   - turret path for gunner/commander/turret seats; {} for the driver
    //  cargoIndex - cargo slot for role = "cargo"; -1 otherwise
    //Measured with tools/seats.sqf in RHS_MELB_AH6M, 2026-12-24. The pilot sits on the left.
    //TODO(AH6J): the MH-6M's six benches and the OH-6M's two doors, turrets {1} up, are not measured and weigh nothing; those two
    //variants' own cargo seat is read here at the AH-6M's.
    numSeats = 3;
    class Seats {
        class Seat01 {  //pilot
            arm[]      = {-0.360, 0.698, 0.276};
            mass       = 100.0;
            role       = "driver";
            turret[]   = {};
            cargoIndex = -1;
        };
        class Seat02 {  //copilot
            arm[]      = {0.353, 0.700, 0.276};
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
    };

    //STATIONS - the AH-6M's four pylons, measured with tools/seats.sqf, 2026-12-24, on the short pylons.
    numStations = 4;
    class Stations {
        class Station01 {  //left outboard
            arm[]    = {-1.331, 0.159, -0.146};
            pylons[] = {1};
        };
        class Station02 {  //left inboard, M134
            arm[]    = {-0.936, 0.296, -0.095};
            pylons[] = {2};
        };
        class Station03 {  //right inboard, M134
            arm[]    = {0.936, 0.296, -0.095};
            pylons[] = {3};
        };
        class Station04 {  //right outboard
            arm[]    = {1.329, 0.159, -0.146};
            pylons[] = {4};
        };
    };

    //MAGAZINES - none: the turrets and the driver carry only lasers and the infrared jammer.
    numMagazines = 0;

    //STORES - every magazine RHS lets on the four pylons. Real weights, never the magazine's Arma mass.
    //Rockets: FAS launcher tables, M261 82 lb empty and 518 / 660 / 542 lb with 19 M151 / M229 / M257 on Mk 66
    //(man.fas.org/dod-101/sys/ac/equip/lau-hydra-7.htm); M260 35.2 lb empty (lau-hydra-19.htm: the two pages are swapped).
    //M310: 96 lb, Marvin Engineering (marvineng.com/?p=830).
    numStores = 13;
    class Stores {
        class Store01 { match = "rhs_mag_m151_7";  launcherMass = 16.0; massPerRound = 10.41; isTank = 0; };
        class Store02 { match = "rhs_mag_m151_19"; launcherMass = 37.2; massPerRound = 10.41; isTank = 0; };
        class Store03 { match = "rhs_mag_m229_7";  launcherMass = 16.0; massPerRound = 13.80; isTank = 0; };
        class Store04 { match = "rhs_mag_m229_19"; launcherMass = 37.2; massPerRound = 13.80; isTank = 0; };
        class Store05 { match = "rhs_mag_m257_7";  launcherMass = 16.0; massPerRound = 10.98; isTank = 0; };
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
        //GAU-19/A 138 lb (Wikipedia); .50 cal 0.255 lb a round (navweaps.com). TODO(AH6J): without its link, not found.
        class Store12 { match = "rhsusf_mag_gau19_melb_left";  launcherMass = 62.6; massPerRound = 0.116; isTank = 0; };
        class Store13 { match = "rhsusf_mag_gau19_melb_right"; launcherMass = 62.6; massPerRound = 0.116; isTank = 0; };
    };

    //TODO(AH6J): the parts the variants show - Addgunrack and Addfueltank on the AH-6M, AddBenches on the MH-6M - weigh
    //nothing until their weights and places are given.
    numEquipment = 0;
