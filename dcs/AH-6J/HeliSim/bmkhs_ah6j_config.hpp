//AH-6J Little Bird HeliSim configuration, for DCS. Core reads this class.
//
//The Arma AH-6J pack's flight model whole (D:\bmkhs_ah6j 0.1.0, its fit of 2026-12-24), written by dcsconfig.py and changed only
//as docs/DLL_PORT_PLAN.md 3.16 says: the panels and the rotors' pivots are moved into the DCS AH-6J model's frame, and
//useCoreRigidBody is left off - DCS moves the aircraft, with this inertia in the mod's entry.lua. This fit NOT FLOWN.
//
//Each file says where its values come from.
class BMKHS_HeliSim {
    //No systems modelled: no electrical, APU, hydraulics or drivetrain components, no
    //cockpit controls. The aircraft starts cold and wakes on the first collective input.
    useSystems = 0;

    //How many engines. No hitpoints are declared, so this is where the count comes from.
    numEngines = 1;

    #include "bmkhs_config\helisim_airfoils.hpp"
    #include "bmkhs_config\helisim_dcs.hpp"
    #include "bmkhs_config\helisim_engine.hpp"
    #include "bmkhs_config\helisim_flightControls.hpp"
    #include "bmkhs_config\helisim_fuel.hpp"
    #include "bmkhs_config\helisim_fuselage.hpp"
    #include "bmkhs_config\helisim_mass.hpp"
    #include "bmkhs_config\helisim_misc.hpp"
    #include "bmkhs_config\helisim_rotor.hpp"
    #include "bmkhs_config\helisim_simpleRotor.hpp"
    #include "bmkhs_config\helisim_wings.hpp"
};
