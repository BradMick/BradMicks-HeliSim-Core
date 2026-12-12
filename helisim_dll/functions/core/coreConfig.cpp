/* ----------------------------------------------------------------------------
Function: coreConfig

Description:
    Defines key values for the simulation from the aircraft's declarations.

    The caller names the file that declares class BMKHS_HeliSim. A file that
    cannot be read leaves the helicopter unconfigured and says why in
    coreConfigErrors.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "bmkhs_helisim_core.h"
#include "functions/config/config.h"
#include "functions/core/core.h"
#include "functions/util/util.h"

namespace bmkhs {

void coreConfig(Heli& heli, const Config& config) {
    heli.configured = true;

    //Systems gate - all or nothing
    heli.useSystems = getNumber(config, "useSystems") > 0;
    //Core turns and moves the aircraft itself in flight - rigidBodyUpdate. Off: the sim's physics does.
    heli.useCoreRigidBody = getNumber(config, "useCoreRigidBody") > 0;

    environmentVariables(heli);
    airfoilVariables(heli, config);
    stateVariables(heli);
    systemsVariables(heli);
    rigidBodyVariables(heli, config);
    engineVariables(heli, config);
    fuselageVariables(heli, config);
    wingVariables(heli, config);
    transmissionVariables(heli);
    simpleRotorVariables(heli, config);

    //The other groups' variables follow here as they are ported, in fn_coreConfig's order
}

}

void coreConfig(int heli, const char* config) {
    const std::string path = config ? config : "";

    bmkhs::Config file;
    std::string error;
    if (!bmkhs::configRead(path, file, error)) {
        bmkhs::utilConfigError(bmkhs::coreHeli(heli), "[BMKHS] CONFIG ERROR: " + error);
        return;
    }

    const bmkhs::Config* declared = bmkhs::configClass(file, "BMKHS_HeliSim");
    if (!declared) {
        bmkhs::utilConfigError(bmkhs::coreHeli(heli), "[BMKHS] CONFIG ERROR: " + path + " declares no class BMKHS_HeliSim.");
        return;
    }

    bmkhs::coreConfig(bmkhs::coreHeli(heli), *declared);
}
