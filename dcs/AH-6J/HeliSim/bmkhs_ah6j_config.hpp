//AH-6J Little Bird HeliSim configuration, for DCS. Core reads this class.
//
//The OH-6A pack's declarations (BradMicks-HeliSim-OH6A 68f1164), changed only as
//docs/DLL_PORT_PLAN.md 3.16 says: every position Core reads moved into the DCS
//AH-6J model's frame, the rotors' speeds in Core 1.6's units (kt, fpm), and the
//governor's integral limit 3.0.
//The keyboard rate command rows are OH-6A 0.1.2.0's (99b0ecb).
//
//TODO(OH6A): every flight value below is the Bo 105's, as a flyable placeholder. Each
//file says what in it is still the Bo 105's.

class BMKHS_HeliSim {
    //No systems modelled: no electrical, APU, hydraulics or drivetrain components, no
    //cockpit controls. The aircraft starts cold and wakes on the first collective input.
    useSystems = 0;

    //How many engines. No hitpoints are declared, so this is where the count comes from.
    numEngines = 1;

    #include "bmkhs_config\helisim_airfoils.hpp"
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
