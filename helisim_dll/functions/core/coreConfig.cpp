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

#include <filesystem>

namespace bmkhs {

void coreConfig(Heli& heli, const Config& config) {
    heli.configured = true;

    //Systems gate - all or nothing
    heli.useSystems = getNumber(config, "useSystems") > 0;
    //Core turns and moves the aircraft itself in flight - rigidBodyUpdate. Off: the sim's physics does.
    heli.useCoreRigidBody = getNumber(config, "useCoreRigidBody") > 0;

    environmentVariables(heli);
    //damageVariables - not ported yet
    airfoilVariables(heli, config);
    stateVariables(heli);
    inputVariables(heli, config);
    fmcVariables(heli, config);
    trimVariables(heli);
    systemsVariables(heli);
    //apuVariables, controlsVariables, systemsComponents - not ported yet
    fuelVariables(heli, config);
    dcsVariables(heli, config);
    //massVariables - not ported yet
    rigidBodyVariables(heli, config);
    //fuelSet - not ported yet
    engineVariables(heli, config);
    fuselageVariables(heli, config);
    wingVariables(heli, config);
    //suspensionVariables - not ported yet
    transmissionVariables(heli);
    simpleRotorVariables(heli, config);
    actuatorVariables(heli, config);
    //prestonVariables - not ported yet

    //rotorVariables is the blade element rotor, not in the DLL; fmDebugVariables is the sim's debug readout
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
        bmkhs::utilConfigError(bmkhs::coreHeli(heli), "[BMKHS] CONFIG ERROR: "
            + std::filesystem::path(path).filename().string() + " declares no class BMKHS_HeliSim.");
        return;
    }

    bmkhs::coreConfig(bmkhs::coreHeli(heli), *declared);
}
