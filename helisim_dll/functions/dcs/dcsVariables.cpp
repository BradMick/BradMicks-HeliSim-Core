/* ----------------------------------------------------------------------------
Function: dcsVariables

Description:
    Loads what the aircraft declares for DCS alone: how high its model's origin
    sits on its gear, its guns' ammunition and the parts it fits.

Parameters:
    heli   - The helicopter [Heli]
    config - Its class BMKHS_HeliSim [Config]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/config/config.h"
#include "functions/core/core.h"

#include <algorithm>

namespace bmkhs {

void dcsVariables(Heli& heli, const Config& config) {
    DcsPack pack;
    pack.originHeight = getNumber(config, "dcsOriginHeight");

    const int numGuns      = static_cast<int>(getNumber(config, "numDcsGuns"));
    const Config* declared = configClass(config, "DcsGuns");
    for (int i = 1; declared && i <= numGuns; ++i) {
        const Config* g = configClass(*declared, std::string("Gun") + (i > 9 ? "" : "0") + std::to_string(i));
        if (!g) continue;
        DcsGun gun;
        gun.station      = static_cast<int>(getNumber(*g, "station"));
        gun.roundMass    = getNumber(*g, "roundMass");
        gun.roundMassDcs = getNumber(*g, "roundMassDcs");
        const std::vector<double> arm = configNumbers(getArray(*g, "arm"));
        if (arm.size() == 3) gun.arm = frameDeclaredPosition(heli, Vec3{arm[0], arm[1], arm[2]});
        if (gun.station >= 0 && gun.station < DCS_STATIONS) pack.guns.push_back(gun);
    }

    const int numEquipment = std::min(static_cast<int>(getNumber(config, "numDcsEquipment")), DCS_EQUIPMENT);
    const Config* parts    = configClass(config, "DcsEquipment");
    for (int i = 1; parts && i <= numEquipment; ++i) {
        DcsEquipment part;
        if (const Config* e = configClass(*parts, std::string("Equipment") + (i > 9 ? "" : "0") + std::to_string(i))) {
            part.mass = getNumber(*e, "mass");
            const std::vector<double> arm = configNumbers(getArray(*e, "arm"));
            if (arm.size() == 3) part.arm = frameDeclaredPosition(heli, Vec3{arm[0], arm[1], arm[2]});
        }
        pack.equipment.push_back(part);
    }

    heli.dcsPack = pack;
}

}