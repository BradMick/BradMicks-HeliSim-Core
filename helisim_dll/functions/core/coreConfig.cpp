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
#include "functions/net/net.h"
#include "functions/util/util.h"

#include <filesystem>

namespace bmkhs {

void coreConfig(Heli& heli, const Config& config) {
    heli.configured = true;

    //Systems gate - all or nothing
    heli.useSystems = getNumber(config, "useSystems") > 0;
    //Core turns and moves the aircraft itself in flight - rigidBodyUpdate. Off: the sim's physics does. The pack's choice in Arma;
    //a sim that moves it by Core's forces, as DCS, leaves none
    heli.useCoreRigidBody = !heli.sim.movesAircraft && getNumber(config, "useCoreRigidBody") > 0;

    environmentVariables(heli);
    //Where a DCS model has the pack's, and its hitpoints
    dcsVariables(heli, config);
    damageVariables(heli, config);
    airfoilVariables(heli, config);
    stateVariables(heli);
    inputVariables(heli, config);
    fmcVariables(heli, config);
    trimVariables(heli, config);
    systemsVariables(heli);
    controlsVariables(heli, config);
    systemsComponents(heli, config);
    fuelVariables(heli, config);
    massVariables(heli, config);
    rigidBodyVariables(heli, config);
    fuelSet(heli);
    engineVariables(heli, config);
    fuselageVariables(heli, config);
    wingVariables(heli, config);
    //After the controls: the brake and lock controls it names must be declared
    suspensionVariables(heli, config);
    transmissionVariables(heli, config);
    rotorVariables(heli, config);
    actuatorVariables(heli, config);
    //prestonVariables - not ported yet

    varSeedGates(heli, config);
    netNamesMake(heli);

    //fmDebugVariables is the sim's debug readout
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
