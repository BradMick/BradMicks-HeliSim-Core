/* ----------------------------------------------------------------------------
Function: damageSet

Description:
    Sets the damage on a system Core models, here and, through the entry, on the
    sim's aircraft. A role the aircraft did not declare, or a hitpoint the sim's
    aircraft does not have, is a no-op. A value already there is not sent again.

Parameters:
    heli   - The helicopter [Heli]
    role   - Role name, as declared in DamagePoints [String]
    damage - Damage to apply, 0 to 1 [Number]
    index  - Which member, or -1 for all of them [Number, optional]

Returns:
    Nothing
---------------------------------------------------------------------------- */
#include "functions/core/core.h"
#include "functions/damage/damage.h"

namespace bmkhs {

void damageSet(Heli& heli, const std::string& role, double damage, int index) {
    const auto declared = heli.damagePoints.find(role);
    if (declared == heli.damagePoints.end()) return;

    for (std::size_t i = 0; i < declared->second.size(); ++i) {
        if (index >= 0 && static_cast<std::size_t>(index) != i) continue;
        const std::string& hitPoint = declared->second[i];
        const auto hit = heli.sim.hitPointDamage.find(hitPoint);
        if (hit == heli.sim.hitPointDamage.end() || hit->second < 0.0 || hit->second == damage) continue;
        hit->second = damage;
        heli.damageWrites.push_back({hitPoint, damage});
    }
}

}
