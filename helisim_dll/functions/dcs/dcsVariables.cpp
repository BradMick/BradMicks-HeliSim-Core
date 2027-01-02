/* ----------------------------------------------------------------------------
Function: dcsVariables

Description:
    Loads what the aircraft declares for DCS alone: how high its model's origin
    sits on its gear, its guns' ammunition and the parts it fits. A pack written
    for another game's model also says where that model sits in DCS's (dcsFrame),
    and its hitpoints, which the other game's vehicle gives there: the systems are
    counted by them. Before everything that reads a position or a hitpoint.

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
    pack.pitch        = getNumber(config, "dcsPitch");
    pack.gearHeight   = getNumber(config, "dcsGearHeight");
    const auto place = [&config](const char* name) -> std::optional<Vec3> {
        const std::vector<double> at = configNumbers(getArray(config, name));
        return at.size() == 3 ? std::optional<Vec3>(Vec3{at[0], at[1], at[2]}) : std::nullopt;
    };
    //The pack's panels, tanks and wheels are declared about its own model's bounding center, its pivots are not
    if (const auto center = place("dcsBoundingCenter")) heli.frame.armaBoundingCenter = *center;
    pack.origin = place("dcsOrigin").value_or(Vec3{});
    if (const auto arm = place("dcsFuelArm")) pack.fuelArm = frameDeclaredPosition(heli, *arm);

    //{role, hitpoint}, each role's in order
    for (const ConfigValue& entry : getArray(config, "dcsHitPoints")) {
        const ConfigArray* pair = std::get_if<ConfigArray>(&entry.value);
        if (!pair || pair->size() < 2) continue;
        const std::string* role     = std::get_if<std::string>(&(*pair)[0].value);
        const std::string* hitPoint = std::get_if<std::string>(&(*pair)[1].value);
        if (role && hitPoint) heli.damagePoints[*role].push_back(*hitPoint);
    }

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